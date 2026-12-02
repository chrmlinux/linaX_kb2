/*
 * ESP32 USB Serial/JTAG (CDC-ACM) register model, matching the
 * interface drivers/tty/serial/esp32_acm.c uses:
 *   0x00 EP1_REG     write: TX FIFO push; read: RX FIFO pop
 *   0x04 EP1_CONF    read bit1: TX space free; write bit0: WR_DONE flush
 *   0x0C INT_ST      bit2: RX packet avail; bit3: IN (TX) empty
 *   0x10 INT_ENA     interrupt enable mirror of INT_ST bits
 *   0x14 INT_CLR     accepted, status is derived (clears by condition)
 *   0x2C IN_EP1_ST   bits[8:2]: TX FIFO byte count
 *   0x3C OUT_EP1_ST  bits[22:16]: RX FIFO byte count
 * The host side is a QEMU chardev (the machine wires -serial here).
 */
#include "qemu/osdep.h"
#include "hw/sysbus.h"
#include "hw/irq.h"
#include "chardev/char-fe.h"
#include "qemu/fifo8.h"

#define TYPE_ESP32_USBJTAG "esp32-usbjtag"
OBJECT_DECLARE_SIMPLE_TYPE(ESP32USBJTAGState, ESP32_USBJTAG)

#define EP1_REG      0x00
#define EP1_CONF     0x04
#define INT_ST       0x0C
#define INT_ENA      0x10
#define INT_CLR      0x14
#define IN_EP1_ST    0x2C
#define OUT_EP1_ST   0x3C

#define CONF_WR_DONE   (1u << 0)
#define CONF_DATA_FREE (1u << 1)
#define ST_RX_PKT      (1u << 2)
#define ST_IN_EMPTY    (1u << 3)

#define TX_CAP 64
#define RX_CAP 1024

struct ESP32USBJTAGState {
    SysBusDevice parent_obj;
    MemoryRegion region;
    qemu_irq irq;
    CharBackend chr;
    uint8_t tx[TX_CAP];
    uint32_t tx_count;
    Fifo8 rx;
    uint32_t int_ena;
};

static void uj_update_irq(ESP32USBJTAGState *s)
{
    uint32_t st = 0;
    if (!fifo8_is_empty(&s->rx)) {
        st |= ST_RX_PKT;
    }
    if (s->tx_count == 0) {
        st |= ST_IN_EMPTY;
    }
    qemu_set_irq(s->irq, (st & s->int_ena) ? 1 : 0);
}

static uint64_t uj_read(void *opaque, hwaddr offset, unsigned size)
{
    ESP32USBJTAGState *s = opaque;
    switch (offset) {
    case EP1_REG:
        if (!fifo8_is_empty(&s->rx)) {
            uint8_t c = fifo8_pop(&s->rx);
            uj_update_irq(s);
            return c;
        }
        return 0;
    case EP1_CONF:
        return (s->tx_count < TX_CAP) ? CONF_DATA_FREE : 0;
    case INT_ST: {
        uint32_t st = 0;
        if (!fifo8_is_empty(&s->rx)) {
            st |= ST_RX_PKT;
        }
        if (s->tx_count == 0) {
            st |= ST_IN_EMPTY;
        }
        return st;
    }
    case INT_ENA: return s->int_ena;
    case IN_EP1_ST: return (s->tx_count & 0x7F) << 2;
    case OUT_EP1_ST: return (fifo8_num_used(&s->rx) & 0x7F) << 16;
    default: return 0;
    }
}

static void uj_flush(ESP32USBJTAGState *s)
{
    if (s->tx_count) {
        qemu_chr_fe_write(&s->chr, s->tx, s->tx_count);
        s->tx_count = 0;
    }
    uj_update_irq(s);
}

static void uj_write(void *opaque, hwaddr offset, uint64_t value, unsigned size)
{
    ESP32USBJTAGState *s = opaque;
    switch (offset) {
    case EP1_REG:
        if (s->tx_count < TX_CAP) {
            s->tx[s->tx_count++] = (uint8_t)value;
        }
        uj_update_irq(s);
        break;
    case EP1_CONF:
        if (value & CONF_WR_DONE) {
            uj_flush(s);
        }
        break;
    case INT_ENA:
        s->int_ena = value;
        uj_update_irq(s);
        break;
    case INT_CLR:
        /* status is derived; nothing latched */
        break;
    default: break;
    }
}

static const MemoryRegionOps uj_ops = {
    .read = uj_read,
    .write = uj_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static int uj_can_read(void *opaque)
{
    ESP32USBJTAGState *s = opaque;
    return fifo8_num_free(&s->rx);
}

static void uj_read_cb(void *opaque, const uint8_t *buf, int size)
{
    ESP32USBJTAGState *s = opaque;
    fifo8_push_all(&s->rx, buf, size);
    uj_update_irq(s);
}

static void uj_event(void *opaque, QEMUChrEvent event)
{
}

static void uj_realize(DeviceState *dev, Error **errp)
{
    ESP32USBJTAGState *s = ESP32_USBJTAG(dev);
    SysBusDevice *sbd = SYS_BUS_DEVICE(dev);

    memory_region_init_io(&s->region, OBJECT(dev), &uj_ops, s,
                          TYPE_ESP32_USBJTAG, 0x1000);
    sysbus_init_mmio(sbd, &s->region);
    sysbus_init_irq(sbd, &s->irq);
    fifo8_create(&s->rx, RX_CAP);
    qemu_chr_fe_set_handlers(&s->chr, uj_can_read, uj_read_cb, uj_event,
                             NULL, s, NULL, true);
}

static Property uj_properties[] = {
    DEFINE_PROP_CHR("chardev", ESP32USBJTAGState, chr),
    DEFINE_PROP_END_OF_LIST(),
};

static void uj_class_init(ObjectClass *klass, void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    dc->realize = uj_realize;
    device_class_set_props(dc, uj_properties);
}

static const TypeInfo uj_info = {
    .name = TYPE_ESP32_USBJTAG,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(ESP32USBJTAGState),
    .class_init = uj_class_init,
};

static void uj_register_types(void)
{
    type_register_static(&uj_info);
}
type_init(uj_register_types)
