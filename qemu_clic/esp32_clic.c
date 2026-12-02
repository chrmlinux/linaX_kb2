/*
 * ESP32-C61 CLIC + INTMTX model (for the LinaX kb2 QEMU verification rig).
 *
 * Register semantics follow the kernel's driver
 * (drivers/irqchip/irq-esp32p4-clic.c) and the CardKB2 DTS:
 *  - CLIC slots: 240 x 4 bytes at 0x20801000:
 *      +0 INTIP (byte; level slots mirror the source line, edge slots latch)
 *      +1 INTIE, +2 INTATTR (0xC0 level / 0xC2 edge), +3 INTCTL (level)
 *  - INTMTX core0: at 0x60010000, word per source: writel(slot) routes
 *    that peripheral source to the CLIC slot.
 * Delivery: highest INTCTL pending+enabled slot wins; the CPU side
 * (target/riscv) encodes mcause CLIC-style (bit27 = previous MIE,
 * bits[23:16] = previous level) and tracks mintstatus.
 */
#include "qemu/osdep.h"
#include "hw/sysbus.h"
#include "hw/irq.h"
#include "qemu/log.h"
#include "cpu.h"

#define TYPE_ESP32_CLIC "esp32-clic"
OBJECT_DECLARE_SIMPLE_TYPE(ESP32CLICState, ESP32_CLIC)

#define CLIC_SLOTS   240
#define CLIC_SOURCES 256

#define INTATTR_EDGE 0x02

struct ESP32CLICState {
    SysBusDevice parent_obj;
    MemoryRegion clic_region;
    MemoryRegion intmtx_region;
    uint8_t intip[CLIC_SLOTS];
    uint8_t intie[CLIC_SLOTS];
    uint8_t intattr[CLIC_SLOTS];
    uint8_t intctl[CLIC_SLOTS];
    uint8_t edge_latch[CLIC_SLOTS];
    uint8_t route[CLIC_SOURCES];     /* intmtx: source -> slot, 0 = unrouted */
    uint8_t src_line[CLIC_SOURCES];  /* current peripheral source levels */
    qemu_irq cpu_irq;                /* unused placeholder */
    RISCVCPU *cpu;
};

static void esp32_clic_update(ESP32CLICState *s)
{
    CPURISCVState *env = &s->cpu->env;
    int best = -1;
    uint8_t best_level = 0;
    int i;

    for (i = 0; i < CLIC_SLOTS; i++) {
        int src = -1, pending;
        int j;
        if (!s->intie[i]) {
            continue;
        }
        for (j = 0; j < CLIC_SOURCES; j++) {
            if (s->route[j] == i) {
                src = j;
                break;
            }
        }
        if (src < 0) {
            continue;
        }
        if (s->intattr[i] & INTATTR_EDGE) {
            pending = s->edge_latch[i];
        } else {
            pending = s->src_line[src];
        }
        if (!pending) {
            continue;
        }
        if (best < 0 || s->intctl[i] > best_level) {
            best = i;
            best_level = s->intctl[i];
        }
    }

    if (best >= 0) {
        env->clic_pending = true;
        env->clic_irq = (uint8_t)best;
        env->clic_level = best_level;
        cpu_interrupt(CPU(s->cpu), CPU_INTERRUPT_HARD);
    } else {
        env->clic_pending = false;
        cpu_reset_interrupt(CPU(s->cpu), CPU_INTERRUPT_HARD);
    }
}

static void esp32_clic_src_irq(void *opaque, int n, int level)
{
    ESP32CLICState *s = opaque;
    int slot, i;

    if (s->src_line[n] == level) {
        /* still need latch handling on rising edge below */
        if (!level) {
            s->src_line[n] = 0;
            esp32_clic_update(s);
            return;
        }
    }
    s->src_line[n] = level;
    if (level) {
        /* rising edge: latch into routed edge slots */
        slot = s->route[n];
        if (slot) {
            for (i = 0; i < CLIC_SLOTS; i++) {
                if (i == slot && (s->intattr[i] & INTATTR_EDGE)) {
                    s->edge_latch[i] = 1;
                }
            }
        }
    }
    esp32_clic_update(s);
}

static uint64_t esp32_clic_read(void *opaque, hwaddr offset, unsigned size)
{
    ESP32CLICState *s = opaque;
    int slot = offset / 4;
    int reg = offset % 4;
    if (slot >= CLIC_SLOTS) {
        return 0;
    }
    switch (reg) {
    case 0: /* INTIP: level slots mirror the source line */
        if (s->intattr[slot] & INTATTR_EDGE) {
            return s->edge_latch[slot];
        } else {
            int j;
            for (j = 0; j < CLIC_SOURCES; j++) {
                if (s->route[j] == slot) {
                    return s->src_line[j];
                }
            }
            return 0;
        }
    case 1: return s->intie[slot];
    case 2: return s->intattr[slot];
    case 3: return s->intctl[slot];
    }
    return 0;
}

static void esp32_clic_write(void *opaque, hwaddr offset, uint64_t value,
                             unsigned size)
{
    ESP32CLICState *s = opaque;
    int slot = offset / 4;
    int reg = offset % 4;
    if (slot >= CLIC_SLOTS) {
        return;
    }
    switch (reg) {
    case 0: /* INTIP write: edge latch clear (write 0) */
        if ((s->intattr[slot] & INTATTR_EDGE) && !(value & 1)) {
            s->edge_latch[slot] = 0;
        }
        break;
    case 1: s->intie[slot] = value & 1; break;
    case 2: s->intattr[slot] = value; break;
    case 3: s->intctl[slot] = value; break;
    }
    esp32_clic_update(s);
}

static const MemoryRegionOps esp32_clic_ops = {
    .read = esp32_clic_read,
    .write = esp32_clic_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 4 },
    .impl = { .min_access_size = 1, .max_access_size = 1 },
};

static uint64_t esp32_intmtx_read(void *opaque, hwaddr offset, unsigned size)
{
    ESP32CLICState *s = opaque;
    int src = offset / 4;
    if (src >= CLIC_SOURCES) {
        return 0;
    }
    return s->route[src];
}

static void esp32_intmtx_write(void *opaque, hwaddr offset, uint64_t value,
                               unsigned size)
{
    ESP32CLICState *s = opaque;
    int src = offset / 4;
    if (src >= CLIC_SOURCES) {
        return;
    }
    s->route[src] = value & 0xFF;
    esp32_clic_update(s);
}

static const MemoryRegionOps esp32_intmtx_ops = {
    .read = esp32_intmtx_read,
    .write = esp32_intmtx_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static void esp32_clic_realize(DeviceState *dev, Error **errp)
{
    ESP32CLICState *s = ESP32_CLIC(dev);
    SysBusDevice *sbd = SYS_BUS_DEVICE(dev);

    memory_region_init_io(&s->clic_region, OBJECT(dev), &esp32_clic_ops, s,
                          TYPE_ESP32_CLIC, CLIC_SLOTS * 4);
    sysbus_init_mmio(sbd, &s->clic_region);
    memory_region_init_io(&s->intmtx_region, OBJECT(dev), &esp32_intmtx_ops, s,
                          "esp32-intmtx", CLIC_SOURCES * 4);
    sysbus_init_mmio(sbd, &s->intmtx_region);
    qdev_init_gpio_in(dev, esp32_clic_src_irq, CLIC_SOURCES);
}

static Property esp32_clic_properties[] = {
    DEFINE_PROP_LINK("cpu", ESP32CLICState, cpu, TYPE_RISCV_CPU, RISCVCPU *),
    DEFINE_PROP_END_OF_LIST(),
};

static void esp32_clic_class_init(ObjectClass *klass, void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    dc->realize = esp32_clic_realize;
    device_class_set_props(dc, esp32_clic_properties);
}

static const TypeInfo esp32_clic_info = {
    .name = TYPE_ESP32_CLIC,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(ESP32CLICState),
    .class_init = esp32_clic_class_init,
};

static void esp32_clic_register_types(void)
{
    type_register_static(&esp32_clic_info);
}
type_init(esp32_clic_register_types)
