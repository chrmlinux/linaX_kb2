/*
 * LinaX(C61) boot shim for M5Stack Unit CardKB2 (ESP32-C61).
 *
 * The Linux kernel is linked as a true-address XIP image:
 *   kernel text at flash 0x50000  -> window VA 0x42050000
 *   rootfs romfs at flash 0x200000 -> window VA 0x42200000 (DTS mtd-rom node)
 * The kernel carries a built-in DTB (CONFIG_BUILTIN_DTB), so head.S loads
 * __dtb_start itself and the a1 register passed here is ignored.
 *
 * This shim only has to:
 *   1. map the kernel and rootfs flash regions at the exact virtual
 *      addresses the kernel is linked for, by writing the cache MMU
 *      entries directly (esp_partition_mmap allocates VA pages
 *      first-fit and cannot provide a fixed VA),
 *   2. sanity-check the kernel image header,
 *   3. mask interrupts and jump to the kernel entry at 0x42050000.
 */
#include <stdio.h>
#include <stdint.h>
#include <string.h>
#include "esp_partition.h"
#include "esp_rom_sys.h"
#include "driver/gpio.h"
#include "hal/mmu_ll.h"
#include "hal/cache_ll.h"
#include "esp_flash.h"
#include "esp_task_wdt.h"
#include "esp_system.h"
#include "esp_private/interrupt_clic.h"

/*
 * Boot-progress LED: the CardKB2 RGB LED is common-anode
 * (active-low) on R=GPIO27, G=GPIO28, B=GPIO9, so a channel is
 * ON when its pin is LOW.  This gives a console-independent
 * signal of how far the boot got:
 *   white = shim app_main reached
 *   red   = shim error (no jump)
 *   green = checks passed, jumping to the kernel
 */
static void led_set(int r, int g, int b)
{
    gpio_set_level(27, !r);
    gpio_set_level(28, !g);
    gpio_set_level(9, !b);
}

static void led_init(void)
{
    gpio_config_t cfg = {
        .pin_bit_mask = (1ULL << 27) | (1ULL << 28) | (1ULL << 9),
        .mode = GPIO_MODE_OUTPUT,
    };
    gpio_config(&cfg);
    led_set(1, 1, 1);
}

/*
 * Console: the USB Serial/JTAG peripheral (ESP-IDF console is set to
 * CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG).  One USB-C cable therefore
 * serves flashing, this shim's output, and the Linux console: the
 * kernel's esp32c61-acm driver takes over the same peripheral, which
 * the ROM and this shim leave clocked and enumerated.
 */
/* CLIC_INT_INFO_REG: VERSION in bits [20:13] */
#define LINAX_CLIC_INFO_ADDR 0x20800004u

#define KERNEL_VADDR 0x42050000u
#define ROOTFS_VADDR 0x42200000u
#define RISCV_IMAGE_MAGIC 0x05435352u /* "RSC\x05" at offset 0x38 */

typedef void (*kernel_entry_t)(uint32_t hartid, uint32_t dtb);

/*
 * Map a flash region at an exact virtual address in the cache
 * window by writing the MMU entries directly.  Page size is
 * 64 KB; entry i covers VA 0x42000000 + i * 0x10000 and holds
 * the flash page number (flash offset >> 16).
 */
static void map_flash_region(uint32_t va, uint32_t flash_off, uint32_t len)
{
    uint32_t first = mmu_ll_get_entry_id(0, va);
    uint32_t pages = (len + 0xffffu) >> 16;
    for (uint32_t i = 0; i < pages; i++) {
        mmu_ll_write_entry(0, first + i,
                           mmu_ll_format_paddr(0, flash_off + (i << 16),
                                               MMU_TARGET_FLASH0),
                           MMU_TARGET_FLASH0);
    }
    cache_ll_invalidate_addr(1, CACHE_TYPE_ALL, CACHE_LL_ID_ALL, va, len);
}

/*
 * Final handover: copy the kernel's data segment from its flash
 * LMA (0x4217a000) to SRAM (0x40800000, 0x29000 bytes) and jump to
 * the kernel, without ever returning.
 *
 * The kernel's own __copy_data locks the CPU up on its first SRAM
 * store when executed in the kernel's context, while the same
 * accesses succeed from this shim (verified with an identical
 * test copy).  Doing the copy here, as the last act before the
 * jump, sidesteps that.  This routine is naked and register-only:
 * the copy overwrites this shim's own .data/.bss/stack region.
 * The kernel's __copy_data is emptied out to match.
 */
/*
 * The handover copy faults on its first store to 0x40800000
 * (mcause 7, store access fault) while stores to 0x40810000 and
 * to the stack succeed.  Dump the PMP configuration so the
 * blocking entry can be identified.
 */
#ifdef CONFIG_LINAX_SHIM_DEBUG
static void dump_pmp(const char *when)
{
    uint32_t cfg[4], addr[16];

    __asm__ volatile("csrr %0, 0x3a0" : "=r"(cfg[0]));
    __asm__ volatile("csrr %0, 0x3a1" : "=r"(cfg[1]));
    __asm__ volatile("csrr %0, 0x3a2" : "=r"(cfg[2]));
    __asm__ volatile("csrr %0, 0x3a3" : "=r"(cfg[3]));
    __asm__ volatile("csrr %0, 0x3b0" : "=r"(addr[0]));
    __asm__ volatile("csrr %0, 0x3b1" : "=r"(addr[1]));
    __asm__ volatile("csrr %0, 0x3b2" : "=r"(addr[2]));
    __asm__ volatile("csrr %0, 0x3b3" : "=r"(addr[3]));
    __asm__ volatile("csrr %0, 0x3b4" : "=r"(addr[4]));
    __asm__ volatile("csrr %0, 0x3b5" : "=r"(addr[5]));
    __asm__ volatile("csrr %0, 0x3b6" : "=r"(addr[6]));
    __asm__ volatile("csrr %0, 0x3b7" : "=r"(addr[7]));
    __asm__ volatile("csrr %0, 0x3b8" : "=r"(addr[8]));
    __asm__ volatile("csrr %0, 0x3b9" : "=r"(addr[9]));
    __asm__ volatile("csrr %0, 0x3ba" : "=r"(addr[10]));
    __asm__ volatile("csrr %0, 0x3bb" : "=r"(addr[11]));
    __asm__ volatile("csrr %0, 0x3bc" : "=r"(addr[12]));
    __asm__ volatile("csrr %0, 0x3bd" : "=r"(addr[13]));
    __asm__ volatile("csrr %0, 0x3be" : "=r"(addr[14]));
    __asm__ volatile("csrr %0, 0x3bf" : "=r"(addr[15]));
    printf("shim: PMP at %s: cfg %08x %08x %08x %08x\n", when,
           (unsigned)cfg[0], (unsigned)cfg[1], (unsigned)cfg[2],
           (unsigned)cfg[3]);
    for (int i = 0; i < 16; i += 4) {
        printf("shim: pmpaddr%d %08x %08x %08x %08x\n", i,
               (unsigned)addr[i], (unsigned)addr[i + 1],
               (unsigned)addr[i + 2], (unsigned)addr[i + 3]);
    }
}

#endif /* CONFIG_LINAX_SHIM_DEBUG */

__attribute__((naked)) static void copy_data_and_jump(void)

{
    __asm__ volatile(
        "csrci mstatus, 0x8\n"
        "csrw mie, zero\n"
        "li t0, 0x4216c000\n" /* from: kernel data LMA in flash (v111d __data_loc) */
        "li t1, 0x40800000\n" /* to: SRAM base */
        "li t2, 0x33c0\n"     /* words: ceil(data filesz 0xcefd / 4) */
        "1: lw t3, 0(t0)\n"
        "sw t3, 0(t1)\n"
        "addi t0, t0, 4\n"
        "addi t1, t1, 4\n"
        "addi t2, t2, -1\n"
        "bnez t2, 1b\n"
        /*
         * Zero [_edata, _end): the data segment's zero-fill tail
         * and all of .bss.  Copying this range from flash instead
         * filled it with 0xff (the image file ends at _edata),
         * which sent the kernel off through garbage pointers.
         * Constants are for the current kernel build; recompute
         * from vmlinux (filesz of the data LOAD segment, _edata,
         * _end) whenever the kernel changes.
         */
        "li t1, 0x4080cefd\n" /* _data + filesz (v111d) */
        "li t2, 0x40811000\n" /* _end (v111d) */
        "2: sb zero, 0(t1)\n"
        "addi t1, t1, 1\n"
        "bne t1, t2, 2b\n"
        /* LED green: copy done, entering the kernel. */
        "li t0, 0x60091008\n"
        "li t3, 0x18000200\n"
        "sw t3, 0(t0)\n"
        "li t0, 0x6009100c\n"
        "li t3, 0x10000000\n"
        "sw t3, 0(t0)\n"
        "fence.i\n"
        "li t0, 0x42050000\n"
        "li a0, 0\n"
        "li a1, 0\n"
        "jr t0\n");
}

#ifdef CONFIG_LINAX_SHIM_DEBUG
/* ---- CLIC bare-metal mret test, stage 2 (diagnostic, 2026-11-22) ----
 * v44 proved a minimal handler returns fine with plain mret.
 * These stages add one kernel feature at a time:
 *   T1: minimal handler (same as v44)
 *   T2: + exit-shim replica (sc.w, csrw mstatus/mepc/recomputed mcause)
 *   T4: + ISR body replica (clear + re-arm systimer, MMIO burn)
 *   T5: T1 handler, but the interrupted code spins in a manually
 *       MMU-mapped flash window (like the kernel's window)
 * Each stage leaves its number in the SRAM record (rec[8]) and a
 * success flag (rec[9] = 0x600D) so a wedged stage is identified
 * by the next boot's record dump.  Handlers also record the last
 * cause/epc into rec[11]/rec[12]. */
static volatile uint32_t ct_count;
static volatile uint32_t ct_last_cause;
static volatile uint32_t ct_last_epc;
static volatile uint32_t ct_saw17;
static volatile uint32_t ct_saved_cause;
static volatile uint32_t ct_saved_epc;
static volatile uint32_t ct_saved_status;

#define CT_REC ((volatile uint32_t *)0x40838000u)
#define CT_REG32(a) (*(volatile uint32_t *)(a))
#define CT_REG8(a)  (*(volatile uint8_t *)(a))

__attribute__((naked, aligned(64), section(".iram1.clictest")))
static void clic_test_handler(void)
{
    __asm__ volatile(
        "addi sp, sp, -16\n"
        "sw t0, 0(sp)\n"
        "sw t1, 4(sp)\n"
        "sw t2, 8(sp)\n"
        "sw t3, 12(sp)\n"
        "csrr t0, mcause\n"
        "la t1, ct_last_cause\n"
        "sw t0, 0(t1)\n"
        "csrr t0, mepc\n"
        "la t1, ct_last_epc\n"
        "sw t0, 0(t1)\n"
        "li t1, 0x40838000\n"
        "csrr t0, mcause\n"
        "sw t0, 44(t1)\n"
        "csrr t0, mepc\n"
        "sw t0, 48(t1)\n"
        "la t1, ct_count\n"
        "lw t2, 0(t1)\n"
        "addi t2, t2, 1\n"
        "sw t2, 0(t1)\n"
        "csrr t0, mcause\n"
        "andi t2, t0, 0x7f\n"
        "li t3, 17\n"
        "bne t2, t3, 1f\n"
        "li t1, 0x6000a06c\n"
        "li t2, 1\n"
        "sw t2, 0(t1)\n"
        "la t1, ct_saw17\n"
        "sw t2, 0(t1)\n"
        "1:\n"
        "lw t0, 0(sp)\n"
        "lw t1, 4(sp)\n"
        "lw t2, 8(sp)\n"
        "lw t3, 12(sp)\n"
        "addi sp, sp, 16\n"
        "mret\n"
    );
}

/* T2: like T1, but before mret it writes mstatus, mepc and a
 * recomputed mcause back, in the kernel exit shim's exact order
 * and with its exact recomputation, including the sc.w. */
__attribute__((naked, aligned(64), section(".iram1.clictest")))
static void clic_test_handler2(void)
{
    __asm__ volatile(
        "addi sp, sp, -32\n"
        "sw t0, 0(sp)\n"
        "sw t1, 4(sp)\n"
        "sw t2, 8(sp)\n"
        "sw t3, 12(sp)\n"
        "sw t4, 16(sp)\n"
        "sw t5, 20(sp)\n"
        "csrr t0, mcause\n"
        "la t1, ct_last_cause\n"
        "sw t0, 0(t1)\n"
        "la t1, ct_saved_cause\n"
        "sw t0, 0(t1)\n"
        "csrr t0, mepc\n"
        "la t1, ct_last_epc\n"
        "sw t0, 0(t1)\n"
        "la t1, ct_saved_epc\n"
        "sw t0, 0(t1)\n"
        "csrr t0, mstatus\n"
        "la t1, ct_saved_status\n"
        "sw t0, 0(t1)\n"
        "li t1, 0x40838000\n"
        "csrr t0, mcause\n"
        "sw t0, 44(t1)\n"
        "csrr t0, mepc\n"
        "sw t0, 48(t1)\n"
        "la t1, ct_count\n"
        "lw t2, 0(t1)\n"
        "addi t2, t2, 1\n"
        "sw t2, 0(t1)\n"
        "csrr t0, mcause\n"
        "andi t2, t0, 0x7f\n"
        "li t3, 17\n"
        "bne t2, t3, 1f\n"
        "li t1, 0x6000a06c\n"
        "li t2, 1\n"
        "sw t2, 0(t1)\n"
        "la t1, ct_saw17\n"
        "sw t2, 0(t1)\n"
        "1:\n"
        /* exit-shim replica */
        "la t1, ct_saved_epc\n"
        "lw t4, 0(t1)\n"
        "addi t5, sp, 28\n"
        "sc.w zero, t4, (t5)\n"
        "la t1, ct_saved_status\n"
        "lw t0, 0(t1)\n"
        "csrw mstatus, t0\n"
        "csrw mepc, t4\n"
        "la t1, ct_saved_cause\n"
        "lw t2, 0(t1)\n"
        "lui t3, 0x87010\n"
        "addi t3, t3, -1\n"
        "and t2, t2, t3\n"
        "srli t3, t0, 11\n"
        "andi t3, t3, 3\n"
        "slli t3, t3, 28\n"
        "or t2, t2, t3\n"
        "srli t3, t0, 7\n"
        "andi t3, t3, 1\n"
        "slli t3, t3, 27\n"
        "or t2, t2, t3\n"
        "csrw mcause, t2\n"
        "lw t0, 0(sp)\n"
        "lw t1, 4(sp)\n"
        "lw t2, 8(sp)\n"
        "lw t3, 12(sp)\n"
        "lw t4, 16(sp)\n"
        "lw t5, 20(sp)\n"
        "addi sp, sp, 32\n"
        "mret\n"
    );
}

/* T4: like T1, but the slot-17 body also re-arms the systimer
 * (counter read with update/valid, TARGET0_HI/LO, CONF, COMP0_LOAD)
 * and burns time on peripheral MMIO reads, as the kernel's do_irq
 * path does.  The re-arm is +5 s so it cannot fire during the test. */
__attribute__((naked, aligned(64), section(".iram1.clictest")))
static void clic_test_handler4(void)
{
    __asm__ volatile(
        "addi sp, sp, -32\n"
        "sw t0, 0(sp)\n"
        "sw t1, 4(sp)\n"
        "sw t2, 8(sp)\n"
        "sw t3, 12(sp)\n"
        "sw t4, 16(sp)\n"
        "sw t5, 20(sp)\n"
        "csrr t0, mcause\n"
        "la t1, ct_last_cause\n"
        "sw t0, 0(t1)\n"
        "csrr t0, mepc\n"
        "la t1, ct_last_epc\n"
        "sw t0, 0(t1)\n"
        "li t1, 0x40838000\n"
        "csrr t0, mcause\n"
        "sw t0, 44(t1)\n"
        "csrr t0, mepc\n"
        "sw t0, 48(t1)\n"
        "la t1, ct_count\n"
        "lw t2, 0(t1)\n"
        "addi t2, t2, 1\n"
        "sw t2, 0(t1)\n"
        "csrr t0, mcause\n"
        "andi t2, t0, 0x7f\n"
        "li t3, 17\n"
        "bne t2, t3, 1f\n"
        "li t1, 0x6000a06c\n"
        "li t2, 1\n"
        "sw t2, 0(t1)\n"
        /* re-arm: read counter */
        "li t1, 0x6000a004\n"
        "li t2, 0x40000000\n"
        "sw t2, 0(t1)\n"
        "2: lw t2, 0(t1)\n"
        "srli t2, t2, 29\n"
        "andi t2, t2, 1\n"
        "beqz t2, 2b\n"
        "li t1, 0x6000a040\n"
        "lw t3, 0(t1)\n"
        "li t1, 0x6000a044\n"
        "lw t2, 0(t1)\n"
        "li t4, 0x4c4b400\n"
        "add t5, t2, t4\n"
        "bgeu t5, t2, 3f\n"
        "addi t3, t3, 1\n"
        "3: li t1, 0x6000a01c\n"
        "sw t3, 0(t1)\n"
        "li t1, 0x6000a020\n"
        "sw t5, 0(t1)\n"
        "li t1, 0x6000a034\n"
        "sw zero, 0(t1)\n"
        "li t1, 0x6000a050\n"
        "li t2, 1\n"
        "sw t2, 0(t1)\n"
        /* MMIO burn: 200k reads of USB EP1_CONF */
        "li t1, 0x6000f004\n"
        "li t2, 200000\n"
        "4: lw t3, 0(t1)\n"
        "addi t2, t2, -1\n"
        "bnez t2, 4b\n"
        "la t1, ct_saw17\n"
        "li t2, 1\n"
        "sw t2, 0(t1)\n"
        "1:\n"
        "lw t0, 0(sp)\n"
        "lw t1, 4(sp)\n"
        "lw t2, 8(sp)\n"
        "lw t3, 12(sp)\n"
        "lw t4, 16(sp)\n"
        "lw t5, 20(sp)\n"
        "addi sp, sp, 32\n"
        "mret\n"
    );
}


/* T6: full kernel-style trap frame.  Saves all 31 GPRs plus
 * epc/status/cause/badaddr into a pt_regs-shaped frame on the
 * interrupted stack, calls a C body with the frame pointer
 * (like handle_exception -> do_irq), then rebuilds the CSRs
 * from the frame with the exit-shim recomputation, restores
 * every register, sp last, and mrets. */
static int ct_rearm;
static int ct_rearm_en; /* T10 only: TARGET0_EN toggle in re-arm */
/* T11 forensics: per-entry snapshots recorded inside the ISR
 * into a FIXED SRAM area at 0x40839000 (outside every loaded
 * segment, so it survives the WDT reset that kills the boot;
 * a .bss array would be re-zeroed by the loader — v68's flaw).
 * Layout: [0]=magic 0xC61D9B11, [1]=entries recorded,
 * [2]=stormed flag, [3]=total body count, [4]=handler6 ASM
 * entry count, [5]=handler6 ASM exit count (mret reached),
 * [6]=last body phase (1 entry, 2 snapshot, 3 INT_CLR done,
 * 4 reprogram done, 5 body end), [7]=ct_probe_on as seen by
 * the stage.  Entries from [8], 8 words each: INT_ST,
 * INT_RAW, CONF, UNIT0_OP, TARGET0_LO at entry, frame status,
 * TARGET0_LO readback after the reprogram, INT_ST after the
 * reprogram.  At entry 8 the ISR disarms the alarm
 * itself (EN off, INT_ENA=0, INT_CLR, CLIC INTIP17=0), so a
 * storm degrades into data instead of an interrupt-WDT panic.
 * dump_ct_probe() prints the area at the next boot.
 * Everything is gated on ct_probe_on (T11 only). */
#define CT_PROBE_BASE ((volatile uint32_t *)0x40839000u)
#define CT_PROBE_MAGIC 0xC61D9B11u
static int ct_probe_on;
static int ct_probe_n;
static int ct_stormed;
/* T13: what handler6 leaves in mscratch at its mret.
 * 0 = leave (IDF's leftover, the T6 control), 1 = zero
 * (the kernel's kernel-return state: entry.S zeroes
 * mscratch at trap entry and restores it only on the
 * user-return path), 2 = 0x40803300 (a kernel-like valid
 * SRAM pointer; init_task's address in the C61 kernel). */
static volatile uint32_t ct_mscratch_mode;
/* When set, ct_arm leaves MIE masked at the end (T15/T16). */
static int ct_arm_hold_mie;
/* T22: mtvec mode ct_arm writes (3 = CLIC, the harness
 * default everywhere so far; 0 = the kernel trap_init
 * value). */
static int ct_mtvec_mode = 3;
__attribute__((used)) static void ct_isr6_body(uint32_t *frame)
{
    /* v81 finding: csrr 0x346 (mintstatus) wedges this
     * core outright (every v81 boot died at the first
     * handler6 body).  Never read it.  The read has been
     * removed again in v82. */
    uint32_t cause = frame[34];   /* pt_regs cause @136 */
    uint32_t epc = frame[0];      /* pt_regs epc @0 */
    ct_last_cause = cause;
    ct_last_epc = epc;
    CT_REC[11] = cause;
    CT_REC[12] = epc;
    ct_count++;
    CT_PROBE_BASE[3] = (uint32_t)ct_count;
    CT_PROBE_BASE[6] = 1;
    if ((cause & 0x7fu) == 17u) {
        if (ct_probe_n < 8) {
            volatile uint32_t *p = &CT_PROBE_BASE[8 + ct_probe_n * 8];
            p[0] = CT_REG32(0x6000a070);
            p[1] = CT_REG32(0x6000a068);
            p[2] = CT_REG32(0x6000a000);
            p[3] = CT_REG32(0x6000a004);
            p[4] = CT_REG32(0x6000a020);
            p[5] = frame[32];
            p[6] = 0;
            p[7] = 0;
        }
        CT_PROBE_BASE[6] = 2;
        CT_REG32(0x6000a06c) = 1; /* systimer INT_CLR */
        CT_PROBE_BASE[6] = 3;
        if (ct_rearm) {
            /* T9: re-arm to a future target like the real
             * tick handler does; INT_CLR alone does not
             * deassert an already-expired systimer alarm.
             * T10: also toggle TARGET0_EN (ST_CONF bit 24)
             * around the reprogram, exactly as the real
             * driver's set_next_event does
             * (timer-esp32p4-systimer.c: disable EN, write
             * TARGET0_HI/LO, TARGET0_CONF=0, COMP0_LOAD=1,
             * INT_ENA|=BIT(0), re-enable EN). */
            if (ct_rearm_en)
                CT_REG32(0x6000a000) &= ~(1u << 24);
            CT_REG32(0x6000a004) = (1u << 30);
            for (uint32_t i = 0; i < 100000u; i++)
                if (CT_REG32(0x6000a004) & (1u << 29)) break;
            uint64_t now = ((uint64_t)(CT_REG32(0x6000a040) & 0xFFFFFu) << 32)
                         | CT_REG32(0x6000a044);
            uint64_t tgt = now + 800000u;
            CT_REG32(0x6000a01c) = (uint32_t)(tgt >> 32);
            CT_REG32(0x6000a020) = (uint32_t)tgt;
            CT_REG32(0x6000a034) = 0;
            CT_REG32(0x6000a050) = 1;
            CT_REG32(0x6000a064) = 1;
            if (ct_rearm_en)
                CT_REG32(0x6000a000) |= (1u << 24);
            if (ct_probe_n < 8) {
                volatile uint32_t *p = &CT_PROBE_BASE[8 + ct_probe_n * 8];
                p[6] = CT_REG32(0x6000a020);
                p[7] = CT_REG32(0x6000a070);
            }
            CT_PROBE_BASE[6] = 4;
        }
        ct_probe_n++;
        CT_PROBE_BASE[1] = (uint32_t)ct_probe_n;
        if (ct_probe_on) {
            if (ct_count >= 8 && !ct_stormed) {
                CT_REG32(0x6000a000) &= ~(1u << 24);
                CT_REG32(0x6000a064) = 0;
                CT_REG32(0x6000a06c) = 1;
                CT_REG8(0x20801044) = 0; /* CLIC slot17 INTIP */
                ct_stormed = 1;
                CT_PROBE_BASE[2] = 1;
            }
        }
        ct_saw17 = 1;
        CT_PROBE_BASE[6] = 5;
    }
}

__attribute__((naked, aligned(64), section(".iram1.clictest")))
static void clic_test_handler6(void)
{
    __asm__ volatile(
        "addi sp, sp, -144\n"
        "sw t0, 20(sp)\n"
        "addi t0, sp, 144\n"
        "sw t0, 8(sp)\n"
        "sw ra, 4(sp)\n"
        "sw gp, 12(sp)\n"
        "sw tp, 16(sp)\n"
        "sw t1, 24(sp)\n"
        "sw t2, 28(sp)\n"
        "sw s0, 32(sp)\n"
        "sw s1, 36(sp)\n"
        "sw a0, 40(sp)\n"
        "sw a1, 44(sp)\n"
        "sw a2, 48(sp)\n"
        "sw a3, 52(sp)\n"
        "sw a4, 56(sp)\n"
        "sw a5, 60(sp)\n"
        "sw a6, 64(sp)\n"
        "sw a7, 68(sp)\n"
        "sw s2, 72(sp)\n"
        "sw s3, 76(sp)\n"
        "sw s4, 80(sp)\n"
        "sw s5, 84(sp)\n"
        "sw s6, 88(sp)\n"
        "sw s7, 92(sp)\n"
        "sw s8, 96(sp)\n"
        "sw s9, 100(sp)\n"
        "sw s10, 104(sp)\n"
        "sw s11, 108(sp)\n"
        "sw t3, 112(sp)\n"
        "sw t4, 116(sp)\n"
        "sw t5, 120(sp)\n"
        "sw t6, 124(sp)\n"
        "csrr t0, mepc\n"
        "sw t0, 0(sp)\n"
        "csrr t0, mstatus\n"
        "sw t0, 128(sp)\n"
        "csrr t0, mcause\n"
        "sw t0, 136(sp)\n"
        "csrr t0, mtval\n"
        "sw t0, 132(sp)\n"
        "lui t0, 0x40839\n"
        "lw t1, 16(t0)\n"
        "addi t1, t1, 1\n"
        "sw t1, 16(t0)\n"
        "mv a0, sp\n"
        "call ct_isr6_body\n"
        "lw t0, 136(sp)\n"
        "lw t1, 128(sp)\n"
        "lui t2, 0x87010\n"
        "addi t2, t2, -1\n"
        "and t0, t0, t2\n"
        "srli t2, t1, 11\n"
        "andi t2, t2, 3\n"
        "slli t2, t2, 28\n"
        "or t0, t0, t2\n"
        "srli t2, t1, 7\n"
        "andi t2, t2, 1\n"
        "slli t2, t2, 27\n"
        "or t0, t0, t2\n"
        "csrw mcause, t0\n"
        "csrw mstatus, t1\n"
        "lw t0, 0(sp)\n"
        "csrw mepc, t0\n"
        "lui t0, 0x40839\n"
        "lw t1, 20(t0)\n"
        "addi t1, t1, 1\n"
        "sw t1, 20(t0)\n"
        "la t0, ct_mscratch_mode\n"
        "lw t0, 0(t0)\n"
        "beqz t0, 8f\n"
        "li t1, 2\n"
        "beq t0, t1, 9f\n"
        "csrw mscratch, zero\n"
        "j 8f\n"
        "9: li t1, 0x40803300\n"
        "csrw mscratch, t1\n"
        "8:\n"
        "lw ra, 4(sp)\n"
        "lw gp, 12(sp)\n"
        "lw tp, 16(sp)\n"
        "lw t0, 20(sp)\n"
        "lw t1, 24(sp)\n"
        "lw t2, 28(sp)\n"
        "lw s0, 32(sp)\n"
        "lw s1, 36(sp)\n"
        "lw a0, 40(sp)\n"
        "lw a1, 44(sp)\n"
        "lw a2, 48(sp)\n"
        "lw a3, 52(sp)\n"
        "lw a4, 56(sp)\n"
        "lw a5, 60(sp)\n"
        "lw a6, 64(sp)\n"
        "lw a7, 68(sp)\n"
        "lw s2, 72(sp)\n"
        "lw s3, 76(sp)\n"
        "lw s4, 80(sp)\n"
        "lw s5, 84(sp)\n"
        "lw s6, 88(sp)\n"
        "lw s7, 92(sp)\n"
        "lw s8, 96(sp)\n"
        "lw s9, 100(sp)\n"
        "lw s10, 104(sp)\n"
        "lw s11, 108(sp)\n"
        "lw t3, 112(sp)\n"
        "lw t4, 116(sp)\n"
        "lw t5, 120(sp)\n"
        "lw t6, 124(sp)\n"
        "lw sp, 8(sp)\n"
        "mret\n"
    );
}

/* T18: manual-return (no mret) exit + CLIC in-service pop
 * search.  The kernel now returns from its first trap with
 * a plain jr (v42d/v84: the boot survives), but a manual
 * return does not pop the CLIC's running level the way
 * mret does, so later interrupts may never be delivered.
 * ct_isr9_body clears + re-arms the tick (+10 ms) and then
 * applies one candidate pop action selected by
 * ct_pop_mode:
 *   0 = nothing          1 = slot17 INTIE 0->1
 *   2 = slot17 INTIP = 0 3 = read mnxti (0x345)
 *   4 = mintthresh (0x347) <- 0
 * If the pop works, the tick keeps firing and ct_fires
 * climbs (~40 in the 400 ms window); if the in-service
 * state sticks, ct_fires stays 1. */
static void ct_arm(void *handler);
static void ct_disarm(void);

static volatile int ct_pop_mode;
static volatile uint32_t ct_fires;
static volatile uint32_t ct_last_cause9;
/* First T18 mode whose tick kept firing (the stage saw
 * 3 fires and clean returns); -1 while none has passed.
 * Written to the kernel diag page [30] just before the
 * jump so the kernel's manual-return path applies the
 * same pop. */
static int ct_pop_winner = -1;

__attribute__((used)) static void ct_isr9_body(uint32_t *frame)
{
    uint32_t cause = frame[34];   /* pt_regs cause @136 */
    ct_last_cause9 = cause;
    if ((cause & 0xff) != 17)
        return;
    CT_REG32(0x6000a06c) = 1;                    /* INT_CLR */
    /* Re-arm +10 ms, driver-style (EN toggle around the
     * reprogram, like esp32p4_clkevt_set_next). */
    CT_REG32(0x6000a000) &= ~(1u << 24);
    CT_REG32(0x6000a004) = (1u << 30);
    for (uint32_t i = 0; i < 100000u; i++)
        if (CT_REG32(0x6000a004) & (1u << 29)) break;
    uint64_t now = ((uint64_t)(CT_REG32(0x6000a040) & 0xFFFFFu) << 32)
                 | CT_REG32(0x6000a044);
    uint64_t tgt = now + 160000u;
    CT_REG32(0x6000a01c) = (uint32_t)(tgt >> 32);
    CT_REG32(0x6000a020) = (uint32_t)tgt;
    CT_REG32(0x6000a034) = 0;
    CT_REG32(0x6000a050) = 1;
    CT_REG32(0x6000a064) = 1;
    CT_REG32(0x6000a000) |= (1u << 24);
    switch (ct_pop_mode) {
    case 1: {
        volatile uint8_t *ie = (volatile uint8_t *)(0x20801000u + 17 * 4 + 1);
        *ie = 0;
        *ie = 1;
        break;
    }
    case 2: {
        volatile uint8_t *ip = (volatile uint8_t *)(0x20801000u + 17 * 4 + 0);
        *ip = 0;
        break;
    }
    case 3: {
        uint32_t dummy;
        __asm__ volatile("csrr %0, 0x345" : "=r"(dummy));
        (void)dummy;
        break;
    }
    case 4:
        __asm__ volatile("csrw 0x347, zero");
        break;
    default:
        break;
    }
    ct_fires++;
}

/* handler9: handler6's frame + exit-shim CSR recomputation,
 * but the return is manual — restore everything, set MIE
 * by hand, and jr to the frame's epc (stashed in mscratch
 * across the restores, restored to zero before the jump;
 * only t0 is sacrificed).  NO mret anywhere. */
__attribute__((naked, aligned(64), section(".iram1.clictest")))
static void clic_test_handler9(void)
{
    __asm__ volatile(
        "addi sp, sp, -144\n"
        "sw t0, 20(sp)\n"
        "addi t0, sp, 144\n"
        "sw t0, 8(sp)\n"
        "sw ra, 4(sp)\n"
        "sw gp, 12(sp)\n"
        "sw tp, 16(sp)\n"
        "sw t1, 24(sp)\n"
        "sw t2, 28(sp)\n"
        "sw s0, 32(sp)\n"
        "sw s1, 36(sp)\n"
        "sw a0, 40(sp)\n"
        "sw a1, 44(sp)\n"
        "sw a2, 48(sp)\n"
        "sw a3, 52(sp)\n"
        "sw a4, 56(sp)\n"
        "sw a5, 60(sp)\n"
        "sw a6, 64(sp)\n"
        "sw a7, 68(sp)\n"
        "sw s2, 72(sp)\n"
        "sw s3, 76(sp)\n"
        "sw s4, 80(sp)\n"
        "sw s5, 84(sp)\n"
        "sw s6, 88(sp)\n"
        "sw s7, 92(sp)\n"
        "sw s8, 96(sp)\n"
        "sw s9, 100(sp)\n"
        "sw s10, 104(sp)\n"
        "sw s11, 108(sp)\n"
        "sw t3, 112(sp)\n"
        "sw t4, 116(sp)\n"
        "sw t5, 120(sp)\n"
        "sw t6, 124(sp)\n"
        "csrr t0, mepc\n"
        "sw t0, 0(sp)\n"
        "csrr t0, mstatus\n"
        "sw t0, 128(sp)\n"
        "csrr t0, mcause\n"
        "sw t0, 136(sp)\n"
        "csrr t0, mtval\n"
        "sw t0, 132(sp)\n"
        "lui t0, 0x40839\n"
        "lw t1, 16(t0)\n"
        "addi t1, t1, 1\n"
        "sw t1, 16(t0)\n"
        "mv a0, sp\n"
        "call ct_isr9_body\n"
        "lw t0, 136(sp)\n"
        "lw t1, 128(sp)\n"
        "lui t2, 0x87010\n"
        "addi t2, t2, -1\n"
        "and t0, t0, t2\n"
        "srli t2, t1, 11\n"
        "andi t2, t2, 3\n"
        "slli t2, t2, 28\n"
        "or t0, t0, t2\n"
        "srli t2, t1, 7\n"
        "andi t2, t2, 1\n"
        "slli t2, t2, 27\n"
        "or t0, t0, t2\n"
        "csrw mcause, t0\n"
        "csrw mstatus, t1\n"
        "li t1, 0x8\n"
        "csrs mstatus, t1\n"
        "lui t0, 0x40839\n"
        "lw t1, 20(t0)\n"
        "addi t1, t1, 1\n"
        "sw t1, 20(t0)\n"
        "lw t0, 0(sp)\n"
        "csrw mscratch, t0\n"
        "lw ra, 4(sp)\n"
        "lw gp, 12(sp)\n"
        "lw tp, 16(sp)\n"
        "lw t0, 20(sp)\n"
        "lw t1, 24(sp)\n"
        "lw t2, 28(sp)\n"
        "lw s0, 32(sp)\n"
        "lw s1, 36(sp)\n"
        "lw a0, 40(sp)\n"
        "lw a1, 44(sp)\n"
        "lw a2, 48(sp)\n"
        "lw a3, 52(sp)\n"
        "lw a4, 56(sp)\n"
        "lw a5, 60(sp)\n"
        "lw a6, 64(sp)\n"
        "lw a7, 68(sp)\n"
        "lw s2, 72(sp)\n"
        "lw s3, 76(sp)\n"
        "lw s4, 80(sp)\n"
        "lw s5, 84(sp)\n"
        "lw s6, 88(sp)\n"
        "lw s7, 92(sp)\n"
        "lw s8, 96(sp)\n"
        "lw s9, 100(sp)\n"
        "lw s10, 104(sp)\n"
        "lw s11, 108(sp)\n"
        "lw t3, 112(sp)\n"
        "lw t4, 116(sp)\n"
        "lw t5, 120(sp)\n"
        "lw t6, 124(sp)\n"
        "lw sp, 8(sp)\n"
        "csrr t0, mscratch\n"
        "csrw mscratch, zero\n"
        "jr t0\n"
    );
}

/* Wait loop for the T18 stages, in asm on purpose: it
 * keeps its state in s0/s1 (callee-saved — handler9's
 * frame restore preserves them exactly) and reloads
 * ct_fires through t0 on every iteration, so the manual
 * return's t0 sacrifice cannot corrupt it.  A C wait loop
 * (v86) and the ROM delay (v85) both kept live state in
 * t0 across the trap and were corrupted by the return —
 * in v86 an IDF lock abort followed.  Loops until
 * ct_fires >= 3 or ~400 ms elapse. */
__attribute__((naked)) static void ct_wait_fires_asm(void)
{
    /* s0/s1 are callee-saved: the C caller keeps live
     * values in them across this call, so save and
     * restore them here.  The v87 build did not, and
     * ct_run_t18_stage resumed with garbage s0/s1 —
     * the IDF lock abort that followed was that
     * corruption surfacing in the result printf. */
    __asm__ volatile(
        "addi sp, sp, -8\n"
        "sw s0, 0(sp)\n"
        "sw s1, 4(sp)\n"
        "la s0, ct_fires\n"
        "li s1, 6000000\n"
        "1: lw t0, 0(s0)\n"
        "li t1, 3\n"
        "bge t0, t1, 2f\n"
        "addi s1, s1, -1\n"
        "bnez s1, 1b\n"
        "2: lw s0, 0(sp)\n"
        "lw s1, 4(sp)\n"
        "addi sp, sp, 8\n"
        "ret\n"
    );
}

/* Lock-free progress markers for the T18 stages: one
 * byte straight into the USB Serial/JTAG endpoint,
 * bypassing printf and its locks, so the log shows
 * exactly which stage step the boot reached. */
static void ct_raw_mark(char c)
{
    /* EP1_CONF: bit0 = wr_done (WT), bit1 = in_ep_data_free
     * (RO) — verified in soc/usb_serial_jtag_struct.h. */
    volatile uint32_t *conf = (volatile uint32_t *)0x6000f004;
    for (int i = 0; i < 100000 && !(*conf & 2u); i++)
        ;
    *(volatile uint32_t *)0x6000f000 = (uint32_t)c;
    *conf = 1u;
}

/* T19: handler10 — handler9's frame and body, but the
 * exit jumps to a fixed trampoline that restores the
 * one sacrificed register (t0, stashed in probe [34])
 * and finishes with a real mret whose mepc/mstatus/
 * mcause the exit already wrote.  If a manufactured
 * mret (reached via jr, not as the trap's own exit)
 * transfers control correctly on this core, this is
 * the universal return: full register fidelity and
 * the CLIC level popped by the mret itself.  In the
 * kernel's own trap path the direct mret goes to 0
 * (v74); whether the jr detour changes that is what
 * this stage measures. */
__attribute__((naked, aligned(64), section(".iram1.clictest"), used))
static void ct_tramp10(void)
{
    __asm__ volatile(
        "lui t0, 0x40839\n"
        "lw t0, 136(t0)\n"
        "mret\n"
    );
}

__attribute__((naked, aligned(64), section(".iram1.clictest")))
static void clic_test_handler10(void)
{
    __asm__ volatile(
        "addi sp, sp, -144\n"
        "sw t0, 20(sp)\n"
        "addi t0, sp, 144\n"
        "sw t0, 8(sp)\n"
        "sw ra, 4(sp)\n"
        "sw gp, 12(sp)\n"
        "sw tp, 16(sp)\n"
        "sw t1, 24(sp)\n"
        "sw t2, 28(sp)\n"
        "sw s0, 32(sp)\n"
        "sw s1, 36(sp)\n"
        "sw a0, 40(sp)\n"
        "sw a1, 44(sp)\n"
        "sw a2, 48(sp)\n"
        "sw a3, 52(sp)\n"
        "sw a4, 56(sp)\n"
        "sw a5, 60(sp)\n"
        "sw a6, 64(sp)\n"
        "sw a7, 68(sp)\n"
        "sw s2, 72(sp)\n"
        "sw s3, 76(sp)\n"
        "sw s4, 80(sp)\n"
        "sw s5, 84(sp)\n"
        "sw s6, 88(sp)\n"
        "sw s7, 92(sp)\n"
        "sw s8, 96(sp)\n"
        "sw s9, 100(sp)\n"
        "sw s10, 104(sp)\n"
        "sw s11, 108(sp)\n"
        "sw t3, 112(sp)\n"
        "sw t4, 116(sp)\n"
        "sw t5, 120(sp)\n"
        "sw t6, 124(sp)\n"
        "csrr t0, mepc\n"
        "sw t0, 0(sp)\n"
        "csrr t0, mstatus\n"
        "sw t0, 128(sp)\n"
        "csrr t0, mcause\n"
        "sw t0, 136(sp)\n"
        "csrr t0, mtval\n"
        "sw t0, 132(sp)\n"
        "lui t0, 0x40839\n"
        "lw t1, 16(t0)\n"
        "addi t1, t1, 1\n"
        "sw t1, 16(t0)\n"
        "mv a0, sp\n"
        "call ct_isr9_body\n"
        "lw t0, 136(sp)\n"
        "lw t1, 128(sp)\n"
        "lui t2, 0x87010\n"
        "addi t2, t2, -1\n"
        "and t0, t0, t2\n"
        "srli t2, t1, 11\n"
        "andi t2, t2, 3\n"
        "slli t2, t2, 28\n"
        "or t0, t0, t2\n"
        "srli t2, t1, 7\n"
        "andi t2, t2, 1\n"
        "slli t2, t2, 27\n"
        "or t0, t0, t2\n"
        "csrw mcause, t0\n"
        "csrw mstatus, t1\n"
        "li t1, 0x8\n"
        "csrs mstatus, t1\n"
        "lui t0, 0x40839\n"
        "lw t1, 20(t0)\n"
        "addi t1, t1, 1\n"
        "sw t1, 20(t0)\n"
        "lw t0, 20(sp)\n"
        "lui t1, 0x40839\n"
        "sw t0, 136(t1)\n"
        "lw ra, 4(sp)\n"
        "lw gp, 12(sp)\n"
        "lw tp, 16(sp)\n"
        "lw t1, 24(sp)\n"
        "lw t2, 28(sp)\n"
        "lw s0, 32(sp)\n"
        "lw s1, 36(sp)\n"
        "lw a0, 40(sp)\n"
        "lw a1, 44(sp)\n"
        "lw a2, 48(sp)\n"
        "lw a3, 52(sp)\n"
        "lw a4, 56(sp)\n"
        "lw a5, 60(sp)\n"
        "lw a6, 64(sp)\n"
        "lw a7, 68(sp)\n"
        "lw s2, 72(sp)\n"
        "lw s3, 76(sp)\n"
        "lw s4, 80(sp)\n"
        "lw s5, 84(sp)\n"
        "lw s6, 88(sp)\n"
        "lw s7, 92(sp)\n"
        "lw s8, 96(sp)\n"
        "lw s9, 100(sp)\n"
        "lw s10, 104(sp)\n"
        "lw s11, 108(sp)\n"
        "lw t3, 112(sp)\n"
        "lw t4, 116(sp)\n"
        "lw t5, 120(sp)\n"
        "lw t6, 124(sp)\n"
        "lw sp, 8(sp)\n"
        "la t0, ct_tramp10\n"
        "jr t0\n"
    );
}

static void ct_run_t22_stage(void)
{
    ct_mtvec_mode = 0;
    ct_pop_mode = 0;
    ct_fires = 0;
    ct_last_cause9 = 0;
    CT_PROBE_BASE[4] = 0;
    CT_PROBE_BASE[5] = 0;
    printf("ct2: T22-mode0 arming\n");
    ct_arm((void *)&clic_test_handler10);
    ct_wait_fires_asm();
    ct_disarm();
    ct_mtvec_mode = 3;
    printf("ct2: T22-mode0 fires=%u hin=%u hout=%u\n",
           (unsigned)ct_fires, (unsigned)CT_PROBE_BASE[4],
           (unsigned)CT_PROBE_BASE[5]);
}

static void ct_run_t19_stage(void)
{
    ct_pop_mode = 0;
    ct_fires = 0;
    ct_last_cause9 = 0;
    CT_PROBE_BASE[4] = 0;
    CT_PROBE_BASE[5] = 0;
    printf("ct2: T19-tramp-mret arming\n");
    ct_arm((void *)&clic_test_handler10);
    ct_wait_fires_asm();
    ct_disarm();
    uint32_t mil = rv_utils_get_interrupt_level();
    CT_PROBE_BASE[30] = 0xC61D1919u;
    CT_PROBE_BASE[31] = ct_fires;
    CT_PROBE_BASE[32] = CT_PROBE_BASE[4];
    CT_PROBE_BASE[33] = CT_PROBE_BASE[5];
    CT_PROBE_BASE[35] = mil;
    if (mil == 0)
        printf("ct2: T19-tramp-mret fires=%u hin=%u hout=%u\n",
               (unsigned)ct_fires, (unsigned)CT_PROBE_BASE[4],
               (unsigned)CT_PROBE_BASE[5]);
}

static int ct_run_t18_stage(int mode)
{
    static const char *names[] = {
        "none", "intie", "intip", "mnxti", "thresh"
    };
    ct_pop_mode = mode;
    ct_fires = 0;
    ct_last_cause9 = 0;
    CT_PROBE_BASE[4] = 0;
    CT_PROBE_BASE[5] = 0;
    printf("ct2: T18-pop-%s arming\n", names[mode]);
    ct_arm((void *)&clic_test_handler9);
    ct_raw_mark('a');
    /* Wait in the dedicated asm loop (see above) until
     * the tick has fired 3 times or ~400 ms pass.  If
     * the handler wedges, the probe counters
     * ([4]=entries, [5]=exits) survive for the next
     * boot's dump. */
    ct_wait_fires_asm();
    ct_raw_mark('b');
    ct_disarm();
    ct_raw_mark('c');
    if (ct_fires >= 3 && ct_pop_winner < 0)
        ct_pop_winner = mode;
    /* Record the result in SRAM BEFORE printing: if
     * this mode did not pop the CLIC running level, the
     * core still believes it is inside an interrupt and
     * IDF's lock code aborts any printf (locks.c:
     * recursive mutex taken while xPortCanYield() is
     * false because mintstatus.mil != 0).  The next
     * boot's probe dump then still carries the numbers.
     * The level is read here in task context, where the
     * csrr of mintstatus is safe (IDF does it in every
     * lock call); in trap context that read wedges the
     * core (v42/v81).  Returns 1 when the level is still
     * raised ("poisoned") — the caller then restarts
     * into the next mode instead of printing. */
    CT_PROBE_BASE[16] = (uint32_t)mode;
    CT_PROBE_BASE[17] = ct_fires;
    CT_PROBE_BASE[18] = CT_PROBE_BASE[4];
    CT_PROBE_BASE[19] = CT_PROBE_BASE[5];
    CT_PROBE_BASE[20] = 0xC61D1818u;
    uint32_t mil = rv_utils_get_interrupt_level();
    CT_PROBE_BASE[23] = mil;
    if (mil == 0) {
        printf("ct2: T18-pop-%s fires=%u cause=0x%08x hin=%u hout=%u\n",
               names[mode], (unsigned)ct_fires,
               (unsigned)ct_last_cause9,
               (unsigned)CT_PROBE_BASE[4], (unsigned)CT_PROBE_BASE[5]);
        return 0;
    }
    return 1;
}

/* T5 spin routine: position-independent except for the flag
 * address, which arrives in a0.  Its bytes are copied into a
 * scratch flash page at runtime and executed from a manually
 * MMU-mapped window, replicating the kernel's interrupted side. */
__asm__(
    ".globl ct_flash_spin\n"
    ".type ct_flash_spin, @function\n"
    "ct_flash_spin:\n"
    "li t3, 0\n"
    "1: lw t2, 0(a0)\n"
    "bnez t2, 2f\n"
    "addi t3, t3, 1\n"
    "srli t4, t3, 25\n"
    "bnez t4, 2f\n"
    "j 1b\n"
    "2: ret\n"
    ".globl ct_flash_spin_end\n"
    "ct_flash_spin_end:\n");
extern void ct_flash_spin(volatile uint32_t *flag);
extern char ct_flash_spin_end;

static uint32_t ct_mtvec_saved;

static int ct_arm_past;
static void ct_arm(void *handler)
{
    CT_REC[13] = 1;
    /* SYSTIMER target0 one-shot at now + 50 ms (16 MHz unit).
     * The counter latch can hold a stale value with the valid
     * bit already set (left by IDF), which would put the target
     * in the past and fire mid-arm into IDF's handler.  Latch
     * twice with delays so the value read is unambiguously
     * fresh. */
    CT_REG32(0x6000a000) |= (1u << 31) | (1u << 30) | (1u << 24);
    CT_REG32(0x6000a004) = (1u << 30);
    for (volatile int i = 0; i < 4000; i++) { }
    CT_REG32(0x6000a004) = (1u << 30);
    for (uint32_t i = 0; i < 1000000u; i++)
        if (CT_REG32(0x6000a004) & (1u << 29)) break;
    for (volatile int i = 0; i < 4000; i++) { }
    uint64_t now = ((uint64_t)(CT_REG32(0x6000a040) & 0xFFFFFu) << 32)
                 | CT_REG32(0x6000a044);
    CT_REC[13] = 2;
    __asm__ volatile("csrc mstatus, 0x8");
    uint64_t tgt = ct_arm_past ? (now - 16000u) : (now + 800000u);
    if (ct_arm_past) {
        /* T12: clear stale state and enable the interrupt
         * BEFORE loading the past target.  The systimer alarm
         * latch is set by the match event and TARGET0_EN is
         * already on (top of this function), so the match
         * fires at the COMP0_LOAD below; the pre-v71 order
         * wrote INT_CLR after the load, consuming the
         * already-fired alarm and leaving nothing pending
         * when MIE opened — the interrupt never arrived and
         * the stage's own spin-wait outlasted the 300 ms
         * interrupt WDT, masquerading as a livelock. */
        CT_REG32(0x6000a06c) = 1;
        CT_REG32(0x6000a064) = 1;
    }
    CT_REG32(0x6000a01c) = (uint32_t)(tgt >> 32);
    CT_REC[13] = 0x20;
    CT_REG32(0x6000a020) = (uint32_t)tgt;
    CT_REC[13] = 0x21;
    CT_REG32(0x6000a034) = 0;
    CT_REC[13] = 0x22;
    CT_REG32(0x6000a050) = 1;
    CT_REC[13] = 0x23;
    if (!ct_arm_past) {
        CT_REG32(0x6000a06c) = 1;
        CT_REC[13] = 0x24;
        CT_REG32(0x6000a064) = 1;
    }
    CT_REC[13] = 0x25;
    CT_REG32(0x600100d0) = 17;
    CT_REC[13] = 0x26;
    CT_REG8(0x20801047) = 0xFF;
    CT_REG8(0x20801046) = 0xC0;
    CT_REG8(0x20801044) = 0;
    CT_REG8(0x20801045) = 1;
    CT_REC[13] = 3;
    uintptr_t h = (uintptr_t)handler;
    uint32_t new_mtvec = (uint32_t)(h & ~0x3fu) | (uint32_t)ct_mtvec_mode;
    __asm__ volatile("csrw mtvec, %0" :: "r"(new_mtvec));
    /* T15/T16 hold MIE masked after arming so the target can
     * expire with the level line asserted before acceptance —
     * the kernel's first-tick pattern (time_init arms, the
     * line expires during the masked window, local_irq_enable
     * accepts it at the next instruction). */
    if (!ct_arm_hold_mie)
        __asm__ volatile("csrs mstatus, 0x8");
    CT_REC[13] = 4;
}

static void ct_disarm(void)
{
    __asm__ volatile("csrc mstatus, 0x8");
    __asm__ volatile("csrw mtvec, %0" :: "r"(ct_mtvec_saved));
    CT_REG8(0x20801045) = 0;        /* slot 17 ie off */
    CT_REG32(0x600100d0) = 0;       /* INTMTX source 52 unmapped */
    CT_REG32(0x6000a064) = 0;       /* systimer INT_ENA off */
    CT_REG32(0x6000a000) &= ~(1u << 24); /* target0 work off */
    CT_REG32(0x6000a06c) = 1;       /* clear any pending */
}

static void ct_run_spin_stage(int stage, const char *name, void *handler)
{
    CT_REC[9] = 0; CT_REC[8] = (uint32_t)stage; CT_REC[10] = 0;
    ct_count = 0; ct_last_cause = 0; ct_last_epc = 0; ct_saw17 = 0;
    printf("ct2: %s arming\n", name);
    ct_arm(handler);
    CT_REC[14] = 6;
    uint32_t mv;
    __asm__ volatile("csrr %0, mtvec" : "=r"(mv));
    printf("ct2: %s armed mtvec=0x%08x st=0x%08x raw=0x%08x op=0x%08x conf=0x%08x\n",
           name, (unsigned)mv, (unsigned)CT_REG32(0x6000a070),
           (unsigned)CT_REG32(0x6000a068), (unsigned)CT_REG32(0x6000a004),
           (unsigned)CT_REG32(0x6000a000));
    volatile uint32_t spin = 0;
    while (!ct_saw17 && spin < 6000000u)
        spin++;
    CT_REC[14] = 7;
    ct_disarm();
    CT_REC[14] = 8;
    CT_REC[10] = ct_count;
    if (ct_saw17) { CT_REC[9] = 0x600Du; CT_REC[15] |= (1u << stage); }
    printf("ct2: %s saw=%u n=%u cause=0x%08x epc=0x%08x spin=%u st=0x%08x\n",
           name, (unsigned)ct_saw17, (unsigned)ct_count,
           (unsigned)ct_last_cause, (unsigned)ct_last_epc,
           (unsigned)spin, (unsigned)CT_REG32(0x6000a070));
}

static void ct_run_flash_stage(void)
{
    CT_REC[9] = 0; CT_REC[8] = 5; CT_REC[10] = 0;
    ct_count = 0; ct_last_cause = 0; ct_last_epc = 0; ct_saw17 = 0;
    uint32_t words[8];
    size_t n = (size_t)((char *)&ct_flash_spin_end
                        - (char *)&ct_flash_spin);
    memset(words, 0, sizeof(words));
    memcpy(words, (const void *)&ct_flash_spin, n);
    printf("ct2: T7 prep begin\n");
    esp_err_t e1 = esp_flash_erase_region(NULL, 0x3F0000u, 0x1000u);
    esp_err_t e2 = esp_flash_write(NULL, words, 0x3F0000u,
                                   (n + 3u) & ~3u);
    map_flash_region(0x42300000u, 0x3F0000u, 0x1000u);
    uint32_t rb0 = *(volatile uint32_t *)0x42300000u;
    printf("ct2: T5 prep n=%u erase=%d write=%d rb0=0x%08x w0=0x%08x\n",
           (unsigned)n, (int)e1, (int)e2, (unsigned)rb0,
           (unsigned)words[0]);
    ct_arm((void *)&clic_test_handler);
    ((void (*)(volatile uint32_t *))0x42300000u)(&ct_saw17);
    ct_disarm();
    CT_REC[10] = ct_count;
    if (ct_saw17) { CT_REC[9] = 0x600Du; CT_REC[15] |= (1u << 5); }
    printf("ct2: T5-flash saw=%u n=%u cause=0x%08x epc=0x%08x\n",
           (unsigned)ct_saw17, (unsigned)ct_count,
           (unsigned)ct_last_cause, (unsigned)ct_last_epc);
}


/* T7: like T6 (full pt_regs frame + exit-shim CSR rebuild),
 * but the handler itself is copied into the manually mapped
 * flash window at 0x42300000 and executed from there — the
 * kernel's handler likewise lives in a shim-mapped window.
 * Fully position-independent: no la, no calls; results go to
 * the SRAM record (rec[11]/rec[12] cause/epc, rec[16] count,
 * rec[17] saw17) via absolute addresses only. */
__asm__(
    ".section .iram1.clictest,\"ax\",@progbits\n"
    ".globl clic_test_handler7\n"
    ".type clic_test_handler7, @function\n"
    ".balign 64\n"
    "clic_test_handler7:\n"
    "addi sp, sp, -144\n"
    "sw t0, 20(sp)\n"
    "addi t0, sp, 144\n"
    "sw t0, 8(sp)\n"
    "sw ra, 4(sp)\n"
    "sw gp, 12(sp)\n"
    "sw tp, 16(sp)\n"
    "sw t1, 24(sp)\n"
    "sw t2, 28(sp)\n"
    "sw s0, 32(sp)\n"
    "sw s1, 36(sp)\n"
    "sw a0, 40(sp)\n"
    "sw a1, 44(sp)\n"
    "sw a2, 48(sp)\n"
    "sw a3, 52(sp)\n"
    "sw a4, 56(sp)\n"
    "sw a5, 60(sp)\n"
    "sw a6, 64(sp)\n"
    "sw a7, 68(sp)\n"
    "sw s2, 72(sp)\n"
    "sw s3, 76(sp)\n"
    "sw s4, 80(sp)\n"
    "sw s5, 84(sp)\n"
    "sw s6, 88(sp)\n"
    "sw s7, 92(sp)\n"
    "sw s8, 96(sp)\n"
    "sw s9, 100(sp)\n"
    "sw s10, 104(sp)\n"
    "sw s11, 108(sp)\n"
    "sw t3, 112(sp)\n"
    "sw t4, 116(sp)\n"
    "sw t5, 120(sp)\n"
    "sw t6, 124(sp)\n"
    "csrr t0, mepc\n"
    "sw t0, 0(sp)\n"
    "csrr t0, mstatus\n"
    "sw t0, 128(sp)\n"
    "csrr t0, mcause\n"
    "sw t0, 136(sp)\n"
    "csrr t0, mtval\n"
    "sw t0, 132(sp)\n"
    "lw t0, 136(sp)\n"
    "li t1, 0x40838000\n"
    "sw t0, 44(t1)\n"
    "lw t0, 0(sp)\n"
    "sw t0, 48(t1)\n"
    "lw t0, 64(t1)\n"
    "addi t0, t0, 1\n"
    "sw t0, 64(t1)\n"
    "lw t0, 136(sp)\n"
    "andi t0, t0, 0x7f\n"
    "li t1, 17\n"
    "bne t0, t1, 9f\n"
    "li t1, 0x6000a06c\n"
    "li t2, 1\n"
    "sw t2, 0(t1)\n"
    "li t1, 0x40838000\n"
    "sw t2, 68(t1)\n"
    "9:\n"
    "lw t0, 136(sp)\n"
    "lw t1, 128(sp)\n"
    "lui t2, 0x87010\n"
    "addi t2, t2, -1\n"
    "and t0, t0, t2\n"
    "srli t2, t1, 11\n"
    "andi t2, t2, 3\n"
    "slli t2, t2, 28\n"
    "or t0, t0, t2\n"
    "srli t2, t1, 7\n"
    "andi t2, t2, 1\n"
    "slli t2, t2, 27\n"
    "or t0, t0, t2\n"
    "csrw mcause, t0\n"
    "csrw mstatus, t1\n"
    "lw t0, 0(sp)\n"
    "csrw mepc, t0\n"
    "lw ra, 4(sp)\n"
    "lw gp, 12(sp)\n"
    "lw tp, 16(sp)\n"
    "lw t0, 20(sp)\n"
    "lw t1, 24(sp)\n"
    "lw t2, 28(sp)\n"
    "lw s0, 32(sp)\n"
    "lw s1, 36(sp)\n"
    "lw a0, 40(sp)\n"
    "lw a1, 44(sp)\n"
    "lw a2, 48(sp)\n"
    "lw a3, 52(sp)\n"
    "lw a4, 56(sp)\n"
    "lw a5, 60(sp)\n"
    "lw a6, 64(sp)\n"
    "lw a7, 68(sp)\n"
    "lw s2, 72(sp)\n"
    "lw s3, 76(sp)\n"
    "lw s4, 80(sp)\n"
    "lw s5, 84(sp)\n"
    "lw s6, 88(sp)\n"
    "lw s7, 92(sp)\n"
    "lw s8, 96(sp)\n"
    "lw s9, 100(sp)\n"
    "lw s10, 104(sp)\n"
    "lw s11, 108(sp)\n"
    "lw t3, 112(sp)\n"
    "lw t4, 116(sp)\n"
    "lw t5, 120(sp)\n"
    "lw t6, 124(sp)\n"
    "lw sp, 8(sp)\n"
    "mret\n"
    ".globl ct_h7_end\n"
    "ct_h7_end:\n");
extern void clic_test_handler7(void);
extern char ct_h7_end;



static void ct_run_flash7_stage(void)
{
    CT_REC[9] = 0; CT_REC[8] = 7; CT_REC[10] = 0;
    CT_REC[16] = 0; CT_REC[17] = 0;
    size_t n = (size_t)((char *)&ct_h7_end - (char *)&clic_test_handler7);
    esp_err_t e1 = esp_flash_erase_region(NULL, 0x3F0000u, 0x1000u);
    esp_err_t e2 = esp_flash_write(NULL, (const void *)&clic_test_handler7,
                                   0x3F0000u, (n + 3u) & ~3u);
    map_flash_region(0x42300000u, 0x3F0000u, 0x1000u);
    uint32_t rb0 = *(volatile uint32_t *)0x42300000u;
    uint32_t w0 = *(volatile uint32_t *)&clic_test_handler7;
    printf("ct2: T7 prep n=%u erase=%d write=%d rb0=0x%08x w0=0x%08x\n",
           (unsigned)n, (int)e1, (int)e2, (unsigned)rb0, (unsigned)w0);
    printf("ct2: T7-hflash arming\n");
    ct_arm((void *)0x42300000u);
    volatile uint32_t spin = 0;
    while (!CT_REC[17] && spin < 6000000u)
        spin++;
    ct_disarm();
    CT_REC[10] = CT_REC[16];
    if (CT_REC[17]) { CT_REC[9] = 0x600Du; CT_REC[15] |= (1u << 7); }
    printf("ct2: T7-hflash saw=%u n=%u cause=0x%08x epc=0x%08x spin=%u\n",
           (unsigned)CT_REC[17], (unsigned)CT_REC[16],
           (unsigned)CT_REC[11], (unsigned)CT_REC[12], (unsigned)spin);
}

/* T14: the kernel's exact location cell — the full-frame
 * handler (handler7) AND the interrupted code (ct_flash_spin)
 * both execute from the manually MMU-mapped flash page, so
 * the trap entry, the mret and the return target all live in
 * a shim-mapped window.  Every other cell of the matrix
 * passes (T5: target in the window, handler in IRAM; T6:
 * handler in IRAM, target in the IDF window; T7: handler in
 * the window, target in the IDF window), and the kernel's
 * v74 stub redirect proved the mret fails even with the
 * target in the handler's own window page.  If the return
 * fetches at 0 here, the fault re-enters handler7 and the
 * boot wedges with CT_REC[11]=0x30000001 in the record —
 * the kernel's signature, reproduced in the harness. */
static void ct_run_t14_stage(void)
{
    /* v76: banner FIRST (in v75 the stage's first print came
     * after the flash operations and nothing appeared at
     * all), and both images are staged through RAM buffers:
     * ct_flash_spin lives in the shim's own flash text, and
     * writing flash from a flash source while the chip is in
     * programming mode is not a safe source path. */
    printf("ct2: T14-allflash start\n");
    CT_REC[9] = 0; CT_REC[8] = 14; CT_REC[10] = 0;
    CT_REC[16] = 0; CT_REC[17] = 0;
    size_t nh = (size_t)((char *)&ct_h7_end
                         - (char *)&clic_test_handler7);
    size_t ns = (size_t)((char *)&ct_flash_spin_end
                         - (char *)&ct_flash_spin);
    static uint32_t hbuf[128];
    static uint32_t sbuf[32];
    memcpy(hbuf, (const void *)&clic_test_handler7, nh);
    memcpy(sbuf, (const void *)&ct_flash_spin, ns);
    esp_err_t e1 = esp_flash_erase_region(NULL, 0x3F0000u, 0x1000u);
    esp_err_t e2 = esp_flash_write(NULL, hbuf,
                                   0x3F0000u, (nh + 3u) & ~3u);
    esp_err_t e3 = esp_flash_write(NULL, sbuf,
                                   0x3F0400u, (ns + 3u) & ~3u);
    map_flash_region(0x42300000u, 0x3F0000u, 0x1000u);
    uint32_t rbh = *(volatile uint32_t *)0x42300000u;
    uint32_t rbs = *(volatile uint32_t *)0x42300400u;
    printf("ct2: T14 prep nh=%u ns=%u erase=%d wh=%d ws=%d rbh=0x%08x rbs=0x%08x\n",
           (unsigned)nh, (unsigned)ns, (int)e1, (int)e2, (int)e3,
           (unsigned)rbh, (unsigned)rbs);
    printf("ct2: T14-allflash arming\n");
    ct_arm((void *)0x42300000u);
    ((void (*)(volatile uint32_t *))0x42300400u)(
        (volatile uint32_t *)0x40838044u);   /* CT_REC[17] */
    ct_disarm();
    CT_REC[10] = CT_REC[16];
    if (CT_REC[17]) { CT_REC[9] = 0x600Du; CT_REC[15] |= (1u << 14); }
    printf("ct2: T14-allflash saw=%u n=%u cause=0x%08x epc=0x%08x\n",
           (unsigned)CT_REC[17], (unsigned)CT_REC[16],
           (unsigned)CT_REC[11], (unsigned)CT_REC[12]);
}


/* T8: like T6, but the systimer target is written in the PAST
 * while MIE is masked, so the interrupt is already pending
 * when MIE is set at the end of ct_arm and the trap fires
 * synchronously at the enable — exactly the kernel's first
 * tick (alarm armed in time_init, expired before
 * local_irq_enable). */
static void ct_run_t8_stage(void)
{
    CT_REC[9] = 0; CT_REC[8] = 9; CT_REC[10] = 0;
    ct_count = 0; ct_last_cause = 0; ct_last_epc = 0; ct_saw17 = 0;
    printf("ct2: T9-past+rearm arming\n");
    ct_arm_past = 1;
    ct_rearm = 1;
    ct_arm((void *)&clic_test_handler6);
    ct_arm_past = 0;
    ct_rearm = 0;
    volatile uint32_t spin = 0;
    while (!ct_saw17 && spin < 6000000u)
        spin++;
    ct_disarm();
    CT_REC[10] = ct_count;
    if (ct_saw17) { CT_REC[9] = 0x600Du; CT_REC[15] |= (1u << 9); }
    printf("ct2: T9-past+rearm saw=%u n=%u cause=0x%08x epc=0x%08x spin=%u\n",
           (unsigned)ct_saw17, (unsigned)ct_count,
           (unsigned)ct_last_cause, (unsigned)ct_last_epc, (unsigned)spin);
}

/* T10: like T9 (past target + re-arm), but the re-arm also
 * toggles TARGET0_EN off before reprogramming and back on
 * after, exactly as the real driver's set_next_event does.
 * This closes the last timing line left open by T9. */
static void ct_run_t10_stage(void)
{
    CT_REC[9] = 0; CT_REC[8] = 10; CT_REC[10] = 0;
    ct_count = 0; ct_last_cause = 0; ct_last_epc = 0; ct_saw17 = 0;
    printf("ct2: T10-past+rearm+en arming\n");
    ct_arm_past = 1;
    ct_rearm = 1;
    ct_rearm_en = 1;
    ct_arm((void *)&clic_test_handler6);
    ct_arm_past = 0;
    ct_rearm = 0;
    ct_rearm_en = 0;
    volatile uint32_t spin = 0;
    while (!ct_saw17 && spin < 6000000u)
        spin++;
    ct_disarm();
    CT_REC[10] = ct_count;
    if (ct_saw17) { CT_REC[9] = 0x600Du; CT_REC[15] |= (1u << 10); }
    printf("ct2: T10-past+rearm+en saw=%u n=%u cause=0x%08x epc=0x%08x spin=%u\n",
           (unsigned)ct_saw17, (unsigned)ct_count,
           (unsigned)ct_last_cause, (unsigned)ct_last_epc, (unsigned)spin);
}

/* T11: T10's exact sequence, plus in-ISR forensics.  v67 showed
 * T10 still storms to the interrupt WDT, so the question is no
 * longer "does it storm" but "which register refuses to move".
 * The body snapshots INT_ST/INT_RAW/CONF/TARGET0_LO on entry
 * and TARGET0_LO/INT_ST after the reprogram for the first 8
 * entries, and disarms the alarm itself at entry 8 so the
 * main context survives to print the snapshots. */
static void ct_run_t12_stage(void)
{
    CT_REC[9] = 0; CT_REC[8] = 12; CT_REC[10] = 0;
    ct_count = 0; ct_last_cause = 0; ct_last_epc = 0; ct_saw17 = 0;
    ct_probe_n = 0; ct_stormed = 0;
    for (int i = 0; i < 72; i++)
        CT_PROBE_BASE[i] = 0;
    CT_PROBE_BASE[0] = CT_PROBE_MAGIC;
    printf("ct2: T12-past+rearm+en+probe arming\n");
    CT_PROBE_BASE[7] = 1; /* ct_probe_on value seen by the stage */
    ct_arm_past = 1;
    ct_rearm = 1;
    ct_rearm_en = 1;
    ct_probe_on = 1;
    ct_arm((void *)&clic_test_handler6);
    ct_arm_past = 0;
    ct_rearm = 0;
    ct_rearm_en = 0;
    ct_probe_on = 0;
    printf("ct2: T12 post-arm st=%08x raw=%08x\n",
           (unsigned)CT_REG32(0x6000a070), (unsigned)CT_REG32(0x6000a068));
    volatile uint32_t spin = 0;
    while (!ct_saw17 && spin < 1200000u)
        spin++;
    printf("ct2: T12 post-spin st=%08x raw=%08x\n",
           (unsigned)CT_REG32(0x6000a070), (unsigned)CT_REG32(0x6000a068));
    /* give a storming CPU a moment to reach the in-ISR disarm */
    for (volatile uint32_t i = 0; i < 100000u; i++) { }
    ct_disarm();
    CT_REC[10] = ct_count;
    if (ct_saw17) { CT_REC[9] = 0x600Du; CT_REC[15] |= (1u << 11); }
    printf("ct2: T12-past+rearm+en+probe saw=%u n=%u stormed=%u cause=0x%08x epc=0x%08x spin=%u\n",
           (unsigned)ct_saw17, (unsigned)ct_count, (unsigned)ct_stormed,
           (unsigned)ct_last_cause, (unsigned)ct_last_epc, (unsigned)spin);
    for (int i = 0; i < 8; i++) {
        volatile uint32_t *p = &CT_PROBE_BASE[8 + i * 8];
        printf("ct2: T12 probe[%d] st=%08x raw=%08x conf=%08x op=%08x tgt_in=%08x fstat=%08x tgt_out=%08x st_out=%08x\n",
               i, (unsigned)p[0], (unsigned)p[1], (unsigned)p[2],
               (unsigned)p[3], (unsigned)p[4], (unsigned)p[5],
               (unsigned)p[6], (unsigned)p[7]);
    }
}

/* T13: T6's exact configuration (full kernel-style frame,
 * future target, no re-arm) except handler6's mret is
 * preceded by a controlled mscratch value (see
 * ct_mscratch_mode).  The kernel's first tick returns with
 * mscratch = 0 — the one register-state difference between
 * the kernel's mret and every harness mret that works.
 * If the return fetches at 0, the fault re-enters handler6
 * with an exception cause, the body records it in CT_REC,
 * and the ASM counters in the probe area keep climbing;
 * the stage then times out and prints saw=0 instead of a
 * result, and the next boot's dumps carry the evidence. */
static void ct_run_t13_stage(uint32_t mode)
{
    CT_REC[9] = 0; CT_REC[8] = 13; CT_REC[10] = 0;
    ct_count = 0; ct_last_cause = 0; ct_last_epc = 0; ct_saw17 = 0;
    CT_PROBE_BASE[4] = 0;
    CT_PROBE_BASE[5] = 0;
    CT_PROBE_BASE[0] = CT_PROBE_MAGIC;
    printf("ct2: T13-mscratch%u arming\n", (unsigned)mode);
    ct_mscratch_mode = mode;
    ct_arm((void *)&clic_test_handler6);
    volatile uint32_t spin = 0;
    while (!ct_saw17 && spin < 1200000u)
        spin++;
    ct_disarm();
    ct_mscratch_mode = 0;
    CT_REC[10] = ct_count;
    if (ct_saw17) { CT_REC[9] = 0x600Du; CT_REC[15] |= (1u << 13); }
    printf("ct2: T13-mscratch%u saw=%u n=%u cause=0x%08x epc=0x%08x spin=%u st=%08x hin=%u hout=%u\n",
           (unsigned)mode, (unsigned)ct_saw17, (unsigned)ct_count,
           (unsigned)ct_last_cause, (unsigned)ct_last_epc, (unsigned)spin,
           (unsigned)CT_REG32(0x6000a070),
           (unsigned)CT_PROBE_BASE[4], (unsigned)CT_PROBE_BASE[5]);
}

/* T15/T16/T17: the kernel's first-tick pattern, decomposed.
 * The kernel arms its first tick in time_init() with IRQs
 * still masked; the target expires during the masked window,
 * so the level line is already asserted when
 * local_irq_enable() runs and the trap is accepted at the
 * very next instruction — the recorded mepc (the
 * kmem_cache_init_late call site, immediately after the
 * enable) proves this is what happens.  No passing harness
 * stage ever replicated it: T6 & co. accept at a crossing
 * with MIE long on, and T8-T12 loaded past targets, which
 * never assert at all (v71).
 *   T16: masked-expire acceptance, body = INT_CLR only.
 *   T15: masked-expire acceptance, body = INT_CLR + re-arm
 *        (the kernel ISR's full pattern).
 *   T17: crossing acceptance, body = INT_CLR + re-arm
 *        (isolates the re-arm from the acceptance pattern).
 * A return that fetches at 0 loops the fault through
 * handler6; the ASM counters in the probe area (magic set
 * below) and CT_REC carry the evidence to the next boot. */
static void ct_run_expire_stage(int stage, int hold, int rearm)
{
    CT_REC[9] = 0; CT_REC[8] = (uint32_t)stage; CT_REC[10] = 0;
    ct_count = 0; ct_last_cause = 0; ct_last_epc = 0; ct_saw17 = 0;
    ct_rearm = rearm;
    CT_PROBE_BASE[4] = 0;
    CT_PROBE_BASE[5] = 0;
    CT_PROBE_BASE[0] = CT_PROBE_MAGIC;
    printf("ct2: T%d-expire hold=%d rearm=%d arming\n",
           stage, hold, rearm);
    ct_arm_hold_mie = hold;
    ct_arm((void *)&clic_test_handler6);
    ct_arm_hold_mie = 0;
    uint32_t pre_raw = 0, pre_st = 0;
    if (hold) {
        /* ~125 ms with MIE masked: the 50 ms target expires
         * and the level line asserts and stays. */
        volatile uint32_t wait = 0;
        while (wait < 2000000u)
            wait++;
        pre_raw = CT_REG32(0x6000a068);
        pre_st = CT_REG32(0x6000a070);
        __asm__ volatile("csrs mstatus, 0x8");
    }
    volatile uint32_t spin = 0;
    while (!ct_saw17 && spin < 1200000u)
        spin++;
    ct_disarm();
    ct_rearm = 0;
    CT_REC[10] = ct_count;
    if (ct_saw17) { CT_REC[9] = 0x600Du; CT_REC[15] |= (1u << stage); }
    printf("ct2: T%d-expire saw=%u n=%u cause=0x%08x epc=0x%08x spin=%u pre_raw=%08x pre_st=%08x hin=%u hout=%u\n",
           stage, (unsigned)ct_saw17, (unsigned)ct_count,
           (unsigned)ct_last_cause, (unsigned)ct_last_epc,
           (unsigned)spin, (unsigned)pre_raw, (unsigned)pre_st,
           (unsigned)CT_PROBE_BASE[4], (unsigned)CT_PROBE_BASE[5]);
}

static const uint32_t handler8_bytes[] __attribute__((aligned(64))) = {
    0xca167175, 0x09010293, 0xc206c416, 0xc812c60e, 0xce1ecc1a, 0xd226d022,
    0xd62ed42a, 0xda36d832, 0xde3edc3a, 0xc2c6c0c2, 0xc6cec4ca, 0xcad6c8d2,
    0xcedeccda, 0xd2e6d0e2, 0xd6eed4ea, 0xdaf6d8f2, 0xdefedcfa, 0x341022f3,
    0x22f3c016, 0xc1163000, 0x342022f3, 0x22f3c516, 0xc3163430, 0x833742aa,
    0x26234083, 0x42820253, 0x02532823, 0x04032283, 0x20230285, 0x42aa0453,
    0x07f2f293, 0x9d634345, 0xa3370062, 0x03136000, 0x438506c3, 0x00732023,
    0x40838337, 0x04732223, 0x430a42aa, 0x870103b7, 0xf2b313fd, 0x53930072,
    0xf39300b3, 0x03f20033, 0x0072e2b3, 0x00735393, 0x0013f393, 0xe2b303ee,
    0x90730072, 0x10733422, 0x42823003, 0x34129073, 0x41b24092, 0x42d24242,
    0x43f24362, 0x54925402, 0x55b25522, 0x56d25642, 0x57f25762, 0x48964806,
    0x49b64926, 0x4ad64a46, 0x4bf64b66, 0x5c965c06, 0x5db65d26, 0x5ed65e46,
    0x5ff65f66, 0x00734122, 0x00003020,
};

/* T14R: the same-manual-window cell, without runtime flash
 * writes (the erase/write variant never completed reliably:
 * TG0 resets and serial garbage inside the flash ops).  A
 * flash-resident copy of the handler (handler8) and
 * ct_flash_spin already sit in the shim's own flash text;
 * their flash page is read back from the IDF MMU entry and
 * re-mapped at a manual VA window (0x42400000) with
 * map_flash_region — pure MMIO.  The whole trap loop
 * (interrupted spin, handler, mret, return target) then
 * runs inside one shim-mapped window: the kernel's
 * arrangement, and the one matrix cell still untested.
 * A return that fetches at 0 loops the fault through the
 * handler; CT_REC carries the evidence to the next boot. */
static void ct_run_t14r_stage(void)
{
    CT_REC[9] = 0; CT_REC[8] = 18; CT_REC[10] = 0;
    CT_REC[16] = 0; CT_REC[17] = 0;
    uintptr_t h_va = (uintptr_t)handler8_bytes;
    uintptr_t s_va = (uintptr_t)&ct_flash_spin;
    uint32_t h_id = mmu_ll_get_entry_id(0, (uint32_t)h_va);
    uint32_t s_id = mmu_ll_get_entry_id(0, (uint32_t)s_va);
    uint32_t h_page = mmu_ll_read_entry(0, h_id) << 16;
    uint32_t s_page = mmu_ll_read_entry(0, s_id) << 16;
    printf("ct2: T14R hva=%08x sva=%08x hpage=%08x spage=%08x\n",
           (unsigned)h_va, (unsigned)s_va,
           (unsigned)h_page, (unsigned)s_page);
    map_flash_region(0x42400000u, h_page, 0x10000u);
    if (s_page != h_page)
        map_flash_region(0x42410000u, s_page, 0x10000u);
    uintptr_t h_win = 0x42400000u + (h_va & 0xFFFFu);
    uintptr_t s_win = (s_page == h_page ? 0x42400000u : 0x42410000u)
                      + (s_va & 0xFFFFu);
    uint32_t rbh = *(volatile uint32_t *)h_win;
    uint32_t rbs = *(volatile uint32_t *)s_win;
    printf("ct2: T14R hwin=%08x swin=%08x rbh=%08x rbs=%08x w0h=%08x w0s=%08x\n",
           (unsigned)h_win, (unsigned)s_win, (unsigned)rbh,
           (unsigned)rbs,
           (unsigned)*(volatile uint32_t *)h_va,
           (unsigned)*(volatile uint32_t *)s_va);
    printf("ct2: T14R-allwindow arming\n");
    ct_arm((void *)h_win);
    ((void (*)(volatile uint32_t *))s_win)(
        (volatile uint32_t *)0x40838044u);   /* CT_REC[17] */
    ct_disarm();
    CT_REC[10] = CT_REC[16];
    if (CT_REC[17]) { CT_REC[9] = 0x600Du; CT_REC[15] |= (1u << 18); }
    printf("ct2: T14R-allwindow saw=%u n=%u cause=0x%08x epc=0x%08x\n",
           (unsigned)CT_REC[17], (unsigned)CT_REC[16],
           (unsigned)CT_REC[11], (unsigned)CT_REC[12]);
}

/* Print the kernel trap-forensics area (0x40839800) left by
 * the previous boot's kernel: entry.S records every trap
 * (entry / ret_from_exception / pre-mret counts, CSR
 * readbacks, mtvt, mintthresh).  The kernel reserves the page
 * via a no-map DTS node so the buddy allocator never reuses
 * it.  Clear the magic after printing. */
static void dump_kernel_diag(void)
{
    volatile uint32_t *d = (volatile uint32_t *)0x40839800u;
    if (d[0] != 0xC61D9B22u) {
        /* v83: zero even without the magic — the page sits
         * inside the IDF heap range and gets scribbled by
         * heap traffic; stale garbage in the counter slots
         * defeated the v82 experiment's count==1 gate. */
        for (int i = 0; i < 64; i++)
            d[i] = 0;
        return;
    }
    printf("shim: kdiag entries=%u ret=%u premret=%u phase=%u\n",
           (unsigned)d[1], (unsigned)d[2], (unsigned)d[3],
           (unsigned)d[10]);
    printf("shim: kdiag mepc=%08x mstatus=%08x mcause=%08x\n",
           (unsigned)d[4], (unsigned)d[5], (unsigned)d[6]);
    printf("shim: kdiag scratch=%08x mtvt=%08x mintthresh=%08x rawcause=%08x rawepc=%08x status=%08x stub=%08x ms_in=%08x ms_out=%08x\n",
           (unsigned)d[7], (unsigned)d[8], (unsigned)d[9],
           (unsigned)d[11], (unsigned)d[12], (unsigned)d[13],
           (unsigned)d[20], (unsigned)d[14], (unsigned)d[15]);
    printf("shim: kdiag freeprof mm=%u sched=%u time=%u kmem=%u cons=%u vfs=%u rest=%u\n",
           (unsigned)d[36], (unsigned)d[37], (unsigned)d[38],
           (unsigned)d[39], (unsigned)d[40], (unsigned)d[41],
           (unsigned)d[42]);
    printf("shim: kdiag freeprof2 radix=%u house=%u wq=%u rcu=%u trace=%u eirq=%u irq=%u tick=%u timers=%u srcu=%u hrt=%u soft=%u timekeep=%u\n",
           (unsigned)d[43], (unsigned)d[44], (unsigned)d[45],
           (unsigned)d[46], (unsigned)d[47], (unsigned)d[48],
           (unsigned)d[49], (unsigned)d[50], (unsigned)d[51],
           (unsigned)d[52], (unsigned)d[53], (unsigned)d[54],
           (unsigned)d[55]);
    printf("shim: kdiag freeprof3 wq_first=%u wq_end=%u\n",
           (unsigned)d[56], (unsigned)d[57]);
    printf("shim: kdiag freeprof4 percpu=%u linked=%u\n",
           (unsigned)d[58], (unsigned)d[59]);
    printf("shim: kdiag freeprof5 entry=%u pwqcache=%u pools=%u presys=%u wqkz=%u\n",
           (unsigned)d[60], (unsigned)d[61], (unsigned)d[62],
           (unsigned)d[63], (unsigned)d[64]);
    /* Zero the whole page so the next kernel boot's counters
     * start from 0 (the counters accumulate onto whatever
     * SRAM holds; the single-write slots were unaffected). */
    for (int i = 0; i < 96; i++)
        d[i] = 0;
}

/* Print the T11 probe area left by the previous boot (it sits
 * at a fixed SRAM address and survives WDT resets), then
 * clear its magic so a stale area is not printed twice. */
static void dump_ct_probe(void)
{
    if (CT_PROBE_BASE[0] != CT_PROBE_MAGIC)
        return;
    printf("shim: T12 probe from prev boot: entries=%u total=%u stormed=%u hdl_in=%u hdl_out=%u phase=%u pgate=%u\n",
           (unsigned)CT_PROBE_BASE[1], (unsigned)CT_PROBE_BASE[3],
           (unsigned)CT_PROBE_BASE[2], (unsigned)CT_PROBE_BASE[4],
           (unsigned)CT_PROBE_BASE[5], (unsigned)CT_PROBE_BASE[6],
           (unsigned)CT_PROBE_BASE[7]);
    for (int i = 0; i < 8; i++) {
        volatile uint32_t *p = &CT_PROBE_BASE[8 + i * 8];
        printf("shim: T12 probe[%d] st=%08x raw=%08x conf=%08x op=%08x tgt_in=%08x fstat=%08x tgt_out=%08x st_out=%08x\n",
               i, (unsigned)p[0], (unsigned)p[1], (unsigned)p[2],
               (unsigned)p[3], (unsigned)p[4], (unsigned)p[5],
               (unsigned)p[6], (unsigned)p[7]);
    }
    if (CT_PROBE_BASE[20] == 0xC61D1818u) {
        printf("shim: T18 last mode=%u fires=%u hin=%u hout=%u mil=%u\n",
               (unsigned)CT_PROBE_BASE[16], (unsigned)CT_PROBE_BASE[17],
               (unsigned)CT_PROBE_BASE[18], (unsigned)CT_PROBE_BASE[19],
               (unsigned)CT_PROBE_BASE[23]);
        CT_PROBE_BASE[20] = 0;
    }
    if (CT_PROBE_BASE[72] == 0xC61D9090u) {
        printf("shim: T18 chain next=%u winner=%u fires=[%u %u %u %u %u]\n",
               (unsigned)CT_PROBE_BASE[73], (unsigned)CT_PROBE_BASE[74],
               (unsigned)CT_PROBE_BASE[75], (unsigned)CT_PROBE_BASE[76],
               (unsigned)CT_PROBE_BASE[77], (unsigned)CT_PROBE_BASE[78],
               (unsigned)CT_PROBE_BASE[79]);
    }
    if (CT_PROBE_BASE[30] == 0xC61D1919u) {
        printf("shim: T19 tramp fires=%u hin=%u hout=%u mil=%u\n",
               (unsigned)CT_PROBE_BASE[31], (unsigned)CT_PROBE_BASE[32],
               (unsigned)CT_PROBE_BASE[33], (unsigned)CT_PROBE_BASE[35]);
        CT_PROBE_BASE[30] = 0;
    }
    CT_PROBE_BASE[0] = 0;
}

static void clic_mret_test(void)
{
    printf("ct: suite v92\n");
    /* The task watchdog (TG0) is fed by the idle task, which
     * never runs while this suite spins in app_main; the
     * flash erase in T7/T14 then intermittently trips it
     * (rst:0x7 TG0_WDT_HPSYS — v75 log boot B died inside
     * T7's erase, both v76 boots died inside T14's).  Drop
     * the task WDT for the suite's duration. */
    esp_err_t twdt_rc = esp_task_wdt_deinit();
    printf("ct: task_wdt_deinit rc=%d\n", (int)twdt_rc);
    CT_REC[15] = 0;
    __asm__ volatile("csrr %0, mtvec" : "=r"(ct_mtvec_saved));
    printf("ct: mtvec 0x%08x cfg 0x%08x s17 0x%08x\n",
           (unsigned)ct_mtvec_saved, (unsigned)CT_REG32(0x20801000),
           (unsigned)CT_REG32(0x20801044));
    ct_run_spin_stage(1, "T1-min", (void *)&clic_test_handler);
    ct_run_spin_stage(2, "T2-csr", (void *)&clic_test_handler2);
    ct_run_spin_stage(4, "T4-isr", (void *)&clic_test_handler4);
    ct_run_spin_stage(6, "T6-full", (void *)&clic_test_handler6);
    ct_run_t13_stage(1);
    ct_run_t13_stage(2);
    ct_run_expire_stage(16, 1, 0);
    ct_run_expire_stage(15, 1, 1);
    ct_run_expire_stage(17, 0, 1);
    ct_run_t14r_stage();
    /* T18: manual-return pop search (v85).  Runs before
     * T7, whose runtime flash erase keeps dying silently;
     * T7's cell is long proven, it stays last.  A mode
     * that does not pop leaves the CLIC running level
     * raised, after which IDF cannot take locks (any
     * printf aborts) — so the search is a chain across
     * software restarts: progress lives in the SRAM
     * probe page ([72] = chain magic, [73] = next order
     * index, [74] = winner mode or 0xFF, [75+i] = fires
     * of order index i).  Mode order: mnxti claim (3)
     * first (already measured failed in v89), then
     * intie (1), intip (2), thresh (4), none (0). */
    static const int t18_order[5] = { 3, 1, 2, 4, 0 };
    uint32_t t18_start = 0;
    if (CT_PROBE_BASE[72] == 0xC61D9090u &&
        CT_PROBE_BASE[73] <= 5) {
        t18_start = CT_PROBE_BASE[73];
    } else {
        CT_PROBE_BASE[72] = 0xC61D9090u;
        CT_PROBE_BASE[73] = 0;
        CT_PROBE_BASE[74] = 0xFFu;
        for (int i = 0; i < 5; i++)
            CT_PROBE_BASE[75 + i] = 0xFFFFFFFFu;
    }
    for (uint32_t idx = t18_start; idx < 5; idx++) {
        int poisoned = ct_run_t18_stage(t18_order[idx]);
        CT_PROBE_BASE[75 + idx] = ct_fires;
        CT_PROBE_BASE[73] = idx + 1;
        if (!poisoned && ct_fires >= 3) {
            CT_PROBE_BASE[74] = (uint32_t)t18_order[idx];
            if (ct_pop_winner < 0)
                ct_pop_winner = t18_order[idx];
        }
        if (poisoned && idx < 4) {
            /* No printf here: with the level raised, the
             * stdio lock would abort.  'R' marks the
             * restart in the log; the state is already
             * recorded, and the next boot resumes at
             * [21]. */
            ct_raw_mark('R');
            esp_restart();
        }
    }
    if (CT_PROBE_BASE[74] != 0xFFu && ct_pop_winner < 0)
        ct_pop_winner = (int)CT_PROBE_BASE[74];
    printf("ct: T18 winner=%d\n", ct_pop_winner);
    /* T19: trampoline-mret return (v90). */
    ct_run_t22_stage();
    ct_run_t19_stage();
    /* v97: T7 (ct_run_flash7_stage) REMOVED from the suite
     * tail.  Its runtime flash erase dies silently in this
     * binary's layout (the documented layout-sensitive T7
     * death), which kept the suite from ever reaching the
     * kernel jump.  T7's cell was proven in November; the
     * stage is not needed for delivery builds. */
    /* The past-target stages (T8-T12) are retired as of v72.
     * v70's gate-free counters proved the trap never reached
     * the handler in that scenario, and v71 proved why: the
     * systimer match is a crossing event — a target loaded
     * already behind the counter never sets INT_RAW, in any
     * clear/enable order.  The Guru dumps of v64-v71 were the
     * stages' own spin-waits outlasting the 300 ms interrupt
     * WDT (now disabled in sdkconfig), not a livelock.  The
     * kernel never relies on a past target (future arming +
     * -ETIME), so nothing kernel-relevant remains on this
     * line; the hunt moved into the kernel's own trap path
     * (see dump_kernel_diag). */
    /* T5 (ct_run_flash_stage) removed: in the v58/v59 images
     * the shim wedged after T7, before T5 printed anything,
     * and never reached the kernel jump.  T5 itself is proven
     * (v52/v53); the T7->T5 sequence is not needed anymore. */
    printf("ct: done\n");
}


/* Dump the previous boot's kernel printk text ring (survives
 * in SRAM across WDT resets).  printk_rb_static (vmlinux_v29)
 * is at 0x40808040; the text_data_ring data pointer is at
 * struct offset 20.  The oops text that never reached a
 * console should be readable here as ASCII. */
static void dump_printk_ring(void)
{
    uint32_t text_ptr = *(volatile uint32_t *)(0x40808040u + 28u);
    if (text_ptr < 0x40800000u || text_ptr >= 0x40825000u)
        text_ptr = 0x4081d9bcu; /* __log_buf fallback (vmlinux_v29) */
    if (text_ptr < 0x40800000u || text_ptr >= 0x40825000u) {
        printf("shim: prb text ptr 0x%08x (invalid)\n", (unsigned)text_ptr);
        return;
    }
    volatile uint8_t *t = (volatile uint8_t *)text_ptr;
    int any = 0;
    for (int i = 0; i < 4096; i++)
        if (t[i] >= 0x20 && t[i] < 0x7f) { any = 1; break; }
    if (!any) {
        printf("shim: prb ring empty\n");
        return;
    }
    printf("shim: prb ring @0x%08x dump begin\n", (unsigned)text_ptr);
    char line[97];
    for (int off = 0; off < 4096; off += 96) {
        for (int i = 0; i < 96; i++) {
            uint8_t c = t[off + i];
            line[i] = (c == '\n' || (c >= 0x20 && c < 0x7f)) ? (char)c : '.';
        }
        line[96] = 0;
        printf("%s\n", line);
    }
    printf("shim: prb ring dump end\n");
}


/* Dump the kernel console tee ring (0x40838500, head/magic
 * at 0x40838400): every char the kernel sent to its console
 * was also recorded here by esp32_acm, and this area survives
 * WDT resets (same neighborhood as the trap record). */
static void dump_tee_ring(void)
{
    uint32_t magic = *(volatile uint32_t *)0x40838084u;
    uint32_t head = *(volatile uint32_t *)0x40838080u;
    uint32_t calls = *(volatile uint32_t *)0x40838088u;
    if (magic != 0xC61DEC0Du) {
        printf("shim: tee ring absent (magic 0x%08x)\n", (unsigned)magic);
        return;
    }
    printf("shim: tee ring head=%u calls=%u dump begin\n",
           (unsigned)head, (unsigned)calls);
    volatile uint8_t *t = (volatile uint8_t *)0x40838100u;
    char line[97];
    for (int off = 0; off < 3072; off += 96) {
        for (int i = 0; i < 96; i++) {
            uint8_t c = t[off + i];
            line[i] = (c == '\n' || (c >= 0x20 && c < 0x7f)) ? (char)c : '.';
        }
        line[96] = 0;
        printf("%s\n", line);
    }
    printf("shim: tee ring dump end\n");
}


/* If the previous kernel left a trap record B, dump the top
 * of the init stack (0x40801e00-0x40802000): the tick frame,
 * the fault frame and start_kernel's frame all live there,
 * and the content survives the reset. */
static void dump_stack_top(void)
{
    uint32_t magic = *(volatile uint32_t *)0x40838020u;
    if (magic != 0xC61D15E7u)
        return;
    printf("shim: stack top dump begin\n");
    /* the forwarder copied the stack top to 0x40838e00;
     * the original location is overwritten by this shim's
     * own load image on every boot. */
    volatile uint32_t *p = (volatile uint32_t *)0x40838e00u;
    for (int i = 0; i < 128; i += 8) {
        printf("%08x: %08x %08x %08x %08x %08x %08x %08x %08x\n",
               0x40801e00u + (unsigned)i * 4u,
               (unsigned)p[i], (unsigned)p[i + 1], (unsigned)p[i + 2],
               (unsigned)p[i + 3], (unsigned)p[i + 4], (unsigned)p[i + 5],
               (unsigned)p[i + 6], (unsigned)p[i + 7]);
    }
    printf("shim: stack top dump end\n");
}

#endif /* CONFIG_LINAX_SHIM_DEBUG */

void app_main(void)
{
    led_init();
    printf("\nLinaX(C61) boot shim\n");
    /* The task watchdog is armed at startup and watches the
     * idle task; after the handover nothing ever feeds it, so
     * it would reset the SoC on a timer for ever.  The test
     * suite used to deinit it as a side effect; with the suite
     * behind CONFIG_LINAX_SHIM_DEBUG this deinit must be
     * unconditional -- it is part of the handover, not debug. */
    esp_task_wdt_deinit();
#ifdef CONFIG_LINAX_SHIM_DEBUG
    /* LinaX(C61) debug: dump the SRAM trap record every boot. */
    {
        volatile uint32_t *rec = (volatile uint32_t *)0x40838000u;
        printf("shim: rec raw: %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x\n",
               (unsigned)rec[0], (unsigned)rec[1], (unsigned)rec[2],
               (unsigned)rec[3], (unsigned)rec[4], (unsigned)rec[5],
               (unsigned)rec[6], (unsigned)rec[7], (unsigned)rec[8],
               (unsigned)rec[9], (unsigned)rec[10], (unsigned)rec[11],
               (unsigned)rec[12], (unsigned)rec[13], (unsigned)rec[14],
               (unsigned)rec[15]);
        if (rec[0] == 0xC61D15E7u) {
            printf("shim: PREV marker '%c' trap %u cause 0x%08x epc 0x%08x tval 0x%08x\n",
                   (int)(rec[1] & 0xff), (unsigned)rec[5],
                   (unsigned)rec[2], (unsigned)rec[3], (unsigned)rec[4]);
            rec[0] = 0;
        }
    }
    dump_printk_ring();
    dump_tee_ring();
    dump_stack_top();
    dump_ct_probe();
    dump_kernel_diag();
    clic_mret_test();

#endif /* CONFIG_LINAX_SHIM_DEBUG */
    uint32_t clic_info = *(volatile uint32_t *)LINAX_CLIC_INFO_ADDR;
    printf("shim: CLIC info 0x%08x version field 0x%02x\n",
           (unsigned)clic_info, (unsigned)((clic_info >> 13) & 0xff));

    const esp_partition_t *kpart = esp_partition_find_first(
        ESP_PARTITION_TYPE_DATA, 0x82, "kernel");
    if (!kpart) {
        printf("shim: kernel partition not found\n");
        led_set(1, 1, 0);
        for (;;) { printf("shim: E1 no kernel partition\n"); esp_rom_delay_us(1000000); }
    }
    map_flash_region(KERNEL_VADDR, kpart->address, kpart->size);
    const void *kptr = (const void *)KERNEL_VADDR;
    printf("shim: kernel partition flash 0x%x mapped at VA 0x%x (%u pages)\n",
           (unsigned)kpart->address, KERNEL_VADDR,
           (unsigned)((kpart->size + 0xffffu) >> 16));
    if (!mmu_ll_check_entry_valid(0, mmu_ll_get_entry_id(0, KERNEL_VADDR))) {
        printf("shim: MMU entry for kernel VA is invalid\n");
        led_set(0, 1, 1);
        for (;;) { printf("shim: E3 MMU entry invalid\n"); esp_rom_delay_us(1000000); }
    }
    uint32_t magic = *(const uint32_t *)((const uint8_t *)kptr + 0x38);
    uint64_t image_size = *(const uint64_t *)((const uint8_t *)kptr + 0x10);
    printf("shim: kernel magic 0x%08x image_size %llu\n", (unsigned)magic,
           (unsigned long long)image_size);
    if (magic != RISCV_IMAGE_MAGIC) {
        printf("shim: bad kernel magic, not jumping\n");
        led_set(1, 0, 0);
        for (;;) { printf("shim: E4 bad magic 0x%08x\n", (unsigned)magic); esp_rom_delay_us(1000000); }
    }

#ifdef CONFIG_LINAX_SHIM_DEBUG
    /* Diagnostics: verify the MMU entries and the mapped data path.
     * The kernel dies on a store inside the __copy_data memcpy;
     * run the identical copy here to learn whether the mapping
     * itself is sound in this context. */
    {
        uint32_t bad = 0;
        for (uint32_t i = 0; i < 27; i++) {
            uint32_t e = mmu_ll_read_entry(0, 5 + i);
            uint32_t want = (uint32_t)(kpart->address >> 16) + i;
            if (!(e & (1u << 10)) || (e & 0x1ffu) != want) {
                printf("shim: MMU entry %u = 0x%x want page %u\n",
                       (unsigned)(5 + i), (unsigned)e, (unsigned)want);
                bad++;
            }
        }
        printf("shim: MMU entries %s\n", bad ? "MISMATCH" : "all OK");
        uint32_t cs = 0;
        for (uint32_t va = KERNEL_VADDR; va < KERNEL_VADDR + 0x147bad; va += 0x10000) {
            cs += *(volatile uint32_t *)va;
        }
        printf("shim: kernel page checksum 0x%08x\n",
               (unsigned)cs);
        printf("shim: test copy 0x29000 bytes from data LMA...\n");
        memcpy((void *)0x40810000, (const void *)0x4216b000, 0x29000);
        printf("shim: test copy OK\n");
    }

#endif /* CONFIG_LINAX_SHIM_DEBUG */

    const esp_partition_t *rpart = esp_partition_find_first(
        ESP_PARTITION_TYPE_DATA, 0x83, "rootfs");
    if (rpart) {
        map_flash_region(ROOTFS_VADDR, rpart->address, rpart->size);
        const void *rptr = (const void *)ROOTFS_VADDR;
        printf("shim: rootfs partition flash 0x%x mapped at VA 0x%x\n",
               (unsigned)rpart->address, ROOTFS_VADDR);
        if (memcmp(rptr, "-rom1fs-", 8) != 0) {
            printf("shim: warning: no romfs magic at rootfs start\n");
        }
    }

    /* v84: print the kernel diag dump AGAIN here, at the
     * handover.  The copy at app_main entry sits in the
     * first lines of the boot, which the terminal capture
     * keeps losing across the reset/reconnect; the suite's
     * output flows continuously into this point, so this
     * copy is captured reliably.  Same data (the previous
     * kernel run's records). */
#ifdef CONFIG_LINAX_SHIM_DEBUG
    dump_kernel_diag();
    dump_pmp("handover");
#endif /* CONFIG_LINAX_SHIM_DEBUG */

#ifdef CONFIG_LINAX_SHIM_DEBUG
    /* LinaX(C61) debug: plant the SRAM breadcrumb (marker 'S'). */
    {
        volatile uint32_t *rec = (volatile uint32_t *)0x40838000u;
        rec[5] = 0;
        rec[1] = 'S';
        rec[0] = 0xC61D15E7u;
        printf("shim: rec readback: %08x %08x\n",
               (unsigned)rec[0], (unsigned)rec[1]);
    }

#endif /* CONFIG_LINAX_SHIM_DEBUG */
    printf("shim: copying kernel data and jumping to kernel at 0x%x\n",
           KERNEL_VADDR);
    /* Let the UART drain at 115200 baud before handing it to the kernel. */
    esp_rom_delay_us(100000);
#ifdef CONFIG_LINAX_SHIM_DEBUG
    printf("shim: flash check: prb src 0x%08x (want 40808040), cd src 0x%08x (want 420a61ca)\n",
           (unsigned)*(volatile uint32_t *)0x42194180u,
           (unsigned)*(volatile uint32_t *)0x421867a0u);

#endif /* CONFIG_LINAX_SHIM_DEBUG */
#ifdef CONFIG_LINAX_SHIM_DEBUG
    /* v83: zero the kernel diag page as the LAST action
     * before the jump.  The page lies inside the IDF heap
     * range, so heap traffic during app_main scribbles the
     * counter slots; the kernel's counters (and the v42d
     * manual-return gate on premret==1) need a clean page
     * at kernel entry, every boot. */
    {
        volatile uint32_t *d = (volatile uint32_t *)0x40839800u;
        for (int i = 0; i < 64; i++)
            d[i] = 0;
        /* v85: hand the T18 pop winner to the kernel's
         * manual-return path ([30]); 0 = no pop passed,
         * apply none. */
        d[30] = (uint32_t)(ct_pop_winner < 0 ? 0 : ct_pop_winner);
        printf("shim: kernel pop mode %u\n", (unsigned)d[30]);
    }

#endif /* CONFIG_LINAX_SHIM_DEBUG */
#ifdef CONFIG_LINAX_SHIM_DEBUG
    {
        /* v47: SRAM return trampoline for the kernel at
         * 0x40839880 (diag page [32..34]):
         *   lui t0, 0x40839 ; lw t0, 0x88c(t0) ; mret
         * It reloads the interrupted context's t0 from diag
         * [35] (0x4083988c), the cell the kernel exit
         * stashes to, and executes the mret the exit
         * prepared.  Same composition as the T19 stage,
         * whose trampoline lived in SRAM and whose mret
         * transferred control correctly on this core. */
        volatile uint32_t *tr = (volatile uint32_t *)0x40839880u;
        tr[0] = 0x408392b7u;
        tr[1] = 0x88c2a283u;
        tr[2] = 0x30200073u;
        printf("shim: SRAM trampoline installed\n");
    }

#endif /* CONFIG_LINAX_SHIM_DEBUG */
    copy_data_and_jump();
}
