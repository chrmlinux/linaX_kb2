/*
 * ESP32-C61 (M5Stack CardKB2) machine for LinaX(kb2) verification.
 *
 * Memory map (from esp32c61-cardkb2.dts and the merged flash image):
 *   0x00001000  reset ROM stub (jumps to the kernel entry)
 *   0x20801000  CLIC slots            0x60010000  INTMTX core0
 *   0x40800000  SRAM 320K             0x42000000  flash XIP window 4M
 *   0x60000000  UART0 (storage model) 0x6000a000  SYSTIMER
 *   0x6000f000  USB Serial/JTAG (console, wired to -serial)
 *
 * Usage:
 *   qemu-system-riscv32 -machine esp32c61 -kernel vmlinux \
 *                       -serial stdio -nographic -monitor none
 * -kernel takes the C61 kernel ELF (vmlinux): PT_LOAD segments are
 * placed at their LMA, and the data segment is additionally copied
 * to its SRAM VMA (the job the ESP-IDF boot shim does on hardware).
 */
#include "qemu/osdep.h"
#include "hw/boards.h"
#include "hw/riscv/riscv_hart.h"
#include "hw/sysbus.h"
#include "hw/qdev-properties.h"
#include "qemu/log.h"
#include "qemu/error-report.h"
#include "exec/address-spaces.h"
#include "elf.h"

#define SRAM_BASE   0x40800000u
#define SRAM_SIZE   0x50000u
#define FLASH_BASE  0x42000000u
#define FLASH_SIZE  0x400000u
#define CLIC_BASE   0x20801000u
#define INTMTX_BASE 0x60010000u
#define UART0_BASE  0x60000000u
#define SYST_BASE   0x6000a000u
#define UJTAG_BASE  0x6000f000u
#define RESET_ROM   0x00001000u

#define SYST_SRC    52
#define UART_SRC    40
#define UJTAG_SRC   44

typedef struct ESP32C61MachineState {
    MachineState parent_obj;
    MemoryRegion sram;
    MemoryRegion flash;
    MemoryRegion reset_rom;
    MemoryRegion uart0_ram;
    uint32_t entry;
} ESP32C61MachineState;

#define TYPE_ESP32C61_MACHINE "esp32c61"
OBJECT_DECLARE_SIMPLE_TYPE(ESP32C61MachineState, ESP32C61_MACHINE)

static void esp32c61_load_kernel(ESP32C61MachineState *s, const char *path)
{
    FILE *f = fopen(path, "rb");
    Elf32_Ehdr eh;
    int i;

    if (!f) {
        error_report("esp32c61: cannot open kernel %s", path);
        exit(1);
    }
    if (fread(&eh, 1, sizeof(eh), f) != sizeof(eh) ||
        memcmp(eh.e_ident, ELFMAG, SELFMAG) != 0 || eh.e_ident[EI_CLASS] != ELFCLASS32) {
        error_report("esp32c61: %s is not a 32-bit ELF", path);
        exit(1);
    }
    s->entry = eh.e_entry;
    for (i = 0; i < eh.e_phnum; i++) {
        Elf32_Phdr ph;
        uint8_t *buf;
        fseek(f, eh.e_phoff + i * sizeof(ph), SEEK_SET);
        if (fread(&ph, 1, sizeof(ph), f) != sizeof(ph)) {
            break;
        }
        if (ph.p_type != PT_LOAD || ph.p_filesz == 0) {
            continue;
        }
        buf = g_malloc(ph.p_filesz);
        fseek(f, ph.p_offset, SEEK_SET);
        if (fread(buf, 1, ph.p_filesz, f) != ph.p_filesz) {
            error_report("esp32c61: short read on %s", path);
            exit(1);
        }
        /* segment at its load address (flash) */
        rom_add_blob_fixed(path, buf, ph.p_filesz, ph.p_paddr);
        /* data segment: also place the working copy at its SRAM VMA */
        if (ph.p_vaddr >= SRAM_BASE && ph.p_vaddr < SRAM_BASE + SRAM_SIZE &&
            ph.p_paddr != ph.p_vaddr) {
            rom_add_blob_fixed(path, buf, ph.p_filesz, ph.p_vaddr);
        }
        g_free(buf);
    }
    fclose(f);
}

static void esp32c61_init(MachineState *machine)
{
    ESP32C61MachineState *s = ESP32C61_MACHINE(machine);
    MemoryRegion *sys_mem = get_system_memory();
    Object *cpuobj;
    DeviceState *clic, *syst, *ujtag;
    Chardev *chr;

    /* CPU: RV32 with the CLIC extension used by this port */
    cpuobj = object_new(TYPE_RISCV_CPU_BASE32);
    object_property_set_bool(cpuobj, "esp32-clic", true, &error_fatal);
    object_property_set_bool(cpuobj, "m", true, &error_fatal);
    object_property_set_bool(cpuobj, "a", true, &error_fatal);
    object_property_set_bool(cpuobj, "c", true, &error_fatal);
    qdev_realize(DEVICE(cpuobj), NULL, &error_fatal);

    /* SRAM */
    memory_region_init_ram(&s->sram, NULL, "esp32c61.sram",
                           SRAM_SIZE, &error_fatal);
    memory_region_add_subregion(sys_mem, SRAM_BASE, &s->sram);

    /* flash window (contents come from rom blobs) */
    memory_region_init_rom(&s->flash, NULL, "esp32c61.flash",
                           FLASH_SIZE, &error_fatal);
    memory_region_add_subregion(sys_mem, FLASH_BASE, &s->flash);

    /* reset ROM stub at the rv32 default reset vector */
    memory_region_init_rom(&s->reset_rom, NULL, "esp32c61.reset",
                           0x1000, &error_fatal);
    memory_region_add_subregion(sys_mem, RESET_ROM, &s->reset_rom);

    /* UART0: storage-only model (probe fails w/o clk on current kernels) */
    memory_region_init_ram(&s->uart0_ram, NULL, "esp32c61.uart0",
                           0x1000, &error_fatal);
    memory_region_add_subregion(sys_mem, UART0_BASE, &s->uart0_ram);

    /* CLIC + INTMTX */
    clic = qdev_new("esp32-clic");
    object_property_set_link(OBJECT(clic), "cpu", cpuobj, &error_fatal);
    sysbus_realize_and_unref(SYS_BUS_DEVICE(clic), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(clic), 0, CLIC_BASE);
    sysbus_mmio_map(SYS_BUS_DEVICE(clic), 1, INTMTX_BASE);

    /* SYSTIMER -> INTMTX source 52 */
    syst = qdev_new("esp32-systimer");
    sysbus_realize_and_unref(SYS_BUS_DEVICE(syst), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(syst), 0, SYST_BASE);
    qdev_connect_gpio_out(syst, 0,
                          qdev_get_gpio_in(clic, SYST_SRC));

    /* USB Serial/JTAG console -> INTMTX source 44 */
    ujtag = qdev_new("esp32-usbjtag");
    chr = serial_hds[0];
    if (chr) {
        qdev_prop_set_chr(ujtag, "chardev", chr);
    }
    sysbus_realize_and_unref(SYS_BUS_DEVICE(ujtag), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(ujtag), 0, UJTAG_BASE);
    qdev_connect_gpio_out(ujtag, 0,
                          qdev_get_gpio_in(clic, UJTAG_SRC));

    /* kernel image */
    if (!machine->kernel_filename) {
        error_report("esp32c61: -kernel <vmlinux ELF> is required");
        exit(1);
    }
    esp32c61_load_kernel(s, machine->kernel_filename);

    /* reset stub: auipc t0,0 ; lw t0,16(t0) ; jr t0 ; nop ; .word entry */
    {
        uint32_t stub[5] = {
            0x00000297,             /* auipc t0, 0 */
            0x0102a283,             /* lw    t0, 16(t0) */
            0x00028067,             /* jalr  zero, t0, 0 */
            0x00000013,             /* nop */
            s->entry,
        };
        rom_add_blob_fixed("esp32c61.reset", stub, sizeof(stub), RESET_ROM);
    }
}

static void esp32c61_class_init(ObjectClass *oc, void *data)
{
    MachineClass *mc = MACHINE_CLASS(oc);
    mc->desc = "ESP32-C61 CardKB2 (LinaX verification)";
    mc->init = esp32c61_init;
    mc->max_cpus = 1;
    mc->default_cpu_type = TYPE_RISCV_CPU_BASE32;
    mc->default_ram_id = "esp32c61.sram";
    mc->no_floppy = true;
    mc->no_cdrom = true;
    mc->no_parallel = true;
}

static const TypeInfo esp32c61_info = {
    .name = TYPE_ESP32C61_MACHINE,
    .parent = TYPE_MACHINE,
    .instance_size = sizeof(ESP32C61MachineState),
    .class_init = esp32c61_class_init,
};

static void esp32c61_register_types(void)
{
    type_register_static(&esp32c61_info);
}
type_init(esp32c61_register_types)
