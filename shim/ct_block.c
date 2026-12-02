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

/* T5 spin routine: position-independent except for the flag
 * address, which arrives in a0.  Its bytes are copied into a
 * scratch flash page at runtime and executed from a manually
 * MMU-mapped window, replicating the kernel's interrupted side. */
__asm__(
    ".globl ct_flash_spin\n"
    ".type ct_flash_spin, @function\n"
    "ct_flash_spin:\n"
    "1: lw t2, 0(a0)\n"
    "bnez t2, 2f\n"
    "j 1b\n"
    "2: ret\n"
    ".globl ct_flash_spin_end\n"
    "ct_flash_spin_end:\n");
extern void ct_flash_spin(volatile uint32_t *flag);
extern char ct_flash_spin_end;

static uint32_t ct_mtvec_saved;

static void ct_arm(void *handler)
{
    /* SYSTIMER target0 one-shot at now + 50 ms (16 MHz unit) */
    CT_REG32(0x6000a000) |= (1u << 31) | (1u << 30) | (1u << 24);
    CT_REG32(0x6000a004) = (1u << 30);
    while (!(CT_REG32(0x6000a004) & (1u << 29))) { }
    uint64_t now = ((uint64_t)(CT_REG32(0x6000a040) & 0xFFFFFu) << 32)
                 | CT_REG32(0x6000a044);
    uint64_t tgt = now + 800000u;
    CT_REG32(0x6000a01c) = (uint32_t)(tgt >> 32) & 0xFFFFFu;
    CT_REG32(0x6000a020) = (uint32_t)tgt;
    CT_REG32(0x6000a034) = 0;
    CT_REG32(0x6000a050) = 1;
    CT_REG32(0x6000a06c) = 1;
    CT_REG32(0x6000a064) = 1;

    CT_REG32(0x600100d0) = 17;      /* INTMTX: source 52 -> slot 17 */
    CT_REG8(0x20801047) = 0xFF;     /* ctl  */
    CT_REG8(0x20801046) = 0xC0;     /* attr: level, M-mode */
    CT_REG8(0x20801044) = 0;        /* ip   */
    CT_REG8(0x20801045) = 1;        /* ie   */

    uintptr_t h = (uintptr_t)handler;
    uint32_t new_mtvec = (uint32_t)(h & ~0x3fu) | 3u;
    __asm__ volatile("csrw mtvec, %0" :: "r"(new_mtvec));
    __asm__ volatile("csrs mstatus, 0x8");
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
    ct_arm(handler);
    volatile uint32_t spin = 0;
    while (!ct_saw17 && spin < 60000000u)
        spin++;
    ct_disarm();
    CT_REC[10] = ct_count;
    if (ct_saw17) CT_REC[9] = 0x600Du;
    printf("ct2: %s saw=%u n=%u cause=0x%08x epc=0x%08x spin=%u\n",
           name, (unsigned)ct_saw17, (unsigned)ct_count,
           (unsigned)ct_last_cause, (unsigned)ct_last_epc,
           (unsigned)spin);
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
    if (ct_saw17) CT_REC[9] = 0x600Du;
    printf("ct2: T5-flash saw=%u n=%u cause=0x%08x epc=0x%08x\n",
           (unsigned)ct_saw17, (unsigned)ct_count,
           (unsigned)ct_last_cause, (unsigned)ct_last_epc);
}

static void clic_mret_test(void)
{
    __asm__ volatile("csrr %0, mtvec" : "=r"(ct_mtvec_saved));
    printf("ct: mtvec 0x%08x cfg 0x%08x s17 0x%08x\n",
           (unsigned)ct_mtvec_saved, (unsigned)CT_REG32(0x20801000),
           (unsigned)CT_REG32(0x20801044));
    ct_run_spin_stage(1, "T1-min", (void *)&clic_test_handler);
    ct_run_spin_stage(2, "T2-csr", (void *)&clic_test_handler2);
    ct_run_spin_stage(4, "T4-isr", (void *)&clic_test_handler4);
    ct_run_flash_stage();
    printf("ct: done\n");
}
