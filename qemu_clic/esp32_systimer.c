/*
 * ESP32 SYSTIMER model (subset used by timer-esp32p4-systimer.c):
 * 52-bit free-running counter at 16 MHz (QEMU_CLOCK_VIRTUAL),
 * one comparator (TARGET0) with the latch/load/int semantics the
 * driver relies on.  Interrupt output is a level line (INT_ST).
 */
#include "qemu/osdep.h"
#include "hw/sysbus.h"
#include "hw/irq.h"
#include "qemu/timer.h"
#include "qemu/log.h"

#define TYPE_ESP32_SYSTIMER "esp32-systimer"
OBJECT_DECLARE_SIMPLE_TYPE(ESP32SystimerState, ESP32_SYSTIMER)

#define ST_CONF          0x00
#define ST_UNIT0_OP      0x04
#define ST_TARGET0_HI    0x1C
#define ST_TARGET0_LO    0x20
#define ST_TARGET0_CONF  0x34
#define ST_UNIT0_VAL_HI  0x40
#define ST_UNIT0_VAL_LO  0x44
#define ST_COMP0_LOAD    0x50
#define ST_INT_ENA       0x64
#define ST_INT_RAW       0x68
#define ST_INT_CLR       0x6C
#define ST_INT_ST        0x70

#define CONF_TARGET0_EN  (1u << 24)
#define OP_UPDATE        (1u << 30)
#define OP_VALID         (1u << 29)

struct ESP32SystimerState {
    SysBusDevice parent_obj;
    MemoryRegion region;
    QEMUTimer *timer;
    qemu_irq irq;
    uint32_t conf;
    uint32_t target_hi, target_lo, target_conf;
    uint64_t target_active;
    uint32_t val_hi, val_lo;
    int op_valid;
    uint32_t int_ena, int_raw;
};

static uint64_t st_counter(ESP32SystimerState *s)
{
    /* 16 MHz: ticks = ns * 16 / 1000 */
    uint64_t ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    return (ns * 16 / 1000) & ((1ULL << 52) - 1);
}

static void st_update_irq(ESP32SystimerState *s)
{
    qemu_set_irq(s->irq, (s->int_raw & s->int_ena & 1) ? 1 : 0);
}

static void st_reschedule(ESP32SystimerState *s)
{
    if ((s->conf & CONF_TARGET0_EN) && s->target_active != UINT64_MAX) {
        uint64_t now = st_counter(s);
        if (s->target_active > now) {
            uint64_t delta_ticks = s->target_active - now;
            uint64_t delta_ns = delta_ticks * 1000 / 16;
            timer_mod(s->timer,
                      qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + delta_ns);
            return;
        }
        s->int_raw |= 1;
    }
    timer_del(s->timer);
    st_update_irq(s);
}

static void st_timer_cb(void *opaque)
{
    ESP32SystimerState *s = opaque;
    if ((s->conf & CONF_TARGET0_EN) && st_counter(s) >= s->target_active) {
        s->int_raw |= 1;
    }
    st_update_irq(s);
}

static uint64_t st_read(void *opaque, hwaddr offset, unsigned size)
{
    ESP32SystimerState *s = opaque;
    switch (offset) {
    case ST_CONF: return s->conf;
    case ST_UNIT0_OP: return s->op_valid ? OP_VALID : 0;
    case ST_TARGET0_HI: return s->target_hi;
    case ST_TARGET0_LO: return s->target_lo;
    case ST_TARGET0_CONF: return s->target_conf;
    case ST_UNIT0_VAL_HI: return s->val_hi;
    case ST_UNIT0_VAL_LO: return s->val_lo;
    case ST_INT_ENA: return s->int_ena;
    case ST_INT_RAW: return s->int_raw;
    case ST_INT_ST: return s->int_raw & s->int_ena;
    default: return 0;
    }
}

static void st_write(void *opaque, hwaddr offset, uint64_t value, unsigned size)
{
    ESP32SystimerState *s = opaque;
    switch (offset) {
    case ST_CONF:
        s->conf = value;
        st_reschedule(s);
        break;
    case ST_UNIT0_OP:
        if (value & OP_UPDATE) {
            uint64_t c = st_counter(s);
            s->val_lo = (uint32_t)c;
            s->val_hi = (uint32_t)(c >> 32) & 0xFFFFF;
            s->op_valid = 1;
        }
        break;
    case ST_TARGET0_HI: s->target_hi = value & 0xFFFFF; break;
    case ST_TARGET0_LO: s->target_lo = value; break;
    case ST_TARGET0_CONF: s->target_conf = value; break;
    case ST_COMP0_LOAD:
        if (value & 1) {
            s->target_active = ((uint64_t)s->target_hi << 32) | s->target_lo;
            st_reschedule(s);
        }
        break;
    case ST_INT_ENA:
        s->int_ena = value;
        st_update_irq(s);
        break;
    case ST_INT_CLR:
        if (value & 1) {
            s->int_raw &= ~1u;
        }
        st_update_irq(s);
        break;
    default: break;
    }
}

static const MemoryRegionOps st_ops = {
    .read = st_read,
    .write = st_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static void st_realize(DeviceState *dev, Error **errp)
{
    ESP32SystimerState *s = ESP32_SYSTIMER(dev);
    SysBusDevice *sbd = SYS_BUS_DEVICE(dev);

    memory_region_init_io(&s->region, OBJECT(dev), &st_ops, s,
                          TYPE_ESP32_SYSTIMER, 0x100);
    sysbus_init_mmio(sbd, &s->region);
    sysbus_init_irq(sbd, &s->irq);
    s->timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, st_timer_cb, s);
    s->target_active = UINT64_MAX;
}

static const TypeInfo st_info = {
    .name = TYPE_ESP32_SYSTIMER,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(ESP32SystimerState),
    .realize = st_realize,
};

static void st_register_types(void)
{
    type_register_static(&st_info);
}
type_init(st_register_types)
