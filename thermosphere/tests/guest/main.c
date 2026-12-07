/*
 * Copyright (c) Atmosphère-NX
 *
 * This program is free software; you can redistribute it and/or modify it
 * under the terms and conditions of the GNU General Public License,
 * version 2, as published by the Free Software Foundation.
 *
 * This program is distributed in the hope it will be useful, but WITHOUT
 * ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or
 * FITNESS FOR A PARTICULAR PURPOSE.  See the GNU General Public License for
 * more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */

/*
    Minimal EL1 test guest for Thermosphère, for the QEMU "virt" machine (GICv2), or for running as a secondary
    guest on the Switch (built with GUEST_PLATFORM=tegra, see the Makefile).

    It exercises what a real guest kernel relies on the hypervisor for: the emulated GIC distributor,
    the virtual CPU interface, the virtual timer, the (trapped & emulated) physical timer, PSCI CPU_ON
    and SGIs between cores. The result is reported on the UART as "[guest] PASS" or "[guest] FAIL: ...".

    It only uses what every guest has, primary or not, so that the same binary can be run as any of them.
*/

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define NUM_CORES           4

// What the guest sees: the GIC where the platform's is, a console (a PL011's transmit side)
#if defined(GUEST_PLATFORM_TEGRA)
#define UART_BASE           0x70006000ul
#define GICD_BASE           0x50041000ul
#define GICC_BASE           0x50042000ul
#else
#define UART_BASE           0x09000000ul
#define GICD_BASE           0x08000000ul
#define GICC_BASE           0x08010000ul
#endif

#define UART_DR             (UART_BASE + 0x00)
#define UART_FR             (UART_BASE + 0x18)
#define UART_FR_TXFF        (1u << 5)

#define GICD_CTLR           (GICD_BASE + 0x000)
#define GICD_TYPER          (GICD_BASE + 0x004)
#define GICD_ISENABLER(n)   (GICD_BASE + 0x100 + 4 * (n))
#define GICD_IPRIORITYR(i)  (GICD_BASE + 0x400 + (i))
#define GICD_ITARGETSR(i)   (GICD_BASE + 0x800 + (i))
#define GICD_SGIR           (GICD_BASE + 0xF00)

#define GICC_CTLR           (GICC_BASE + 0x00)
#define GICC_PMR            (GICC_BASE + 0x04)
#define GICC_IAR            (GICC_BASE + 0x0C)
#define GICC_EOIR           (GICC_BASE + 0x10)

#define IRQ_SGI_CORE_UP     1
#define IRQ_SGI_PING        2
#define IRQ_VIRT_TIMER      27
#define IRQ_PHYS_TIMER      30
#define IRQ_SPURIOUS        1023

// SGIs we don't use: their priority can be played with
#define FIRST_SCRATCH_SGI   8

#define PSCI_CPU_ON         0xC4000003ul

#define READ_SYSREG(reg)        ({ uint64_t v_; __asm__ __volatile__("mrs %0, " #reg : "=r"(v_)); v_; })
#define WRITE_SYSREG(reg, val)  do { uint64_t v_ = (val); __asm__ __volatile__("msr " #reg ", %0" :: "r"(v_)); } while (0)

void _start(void);
void fpFill(uint64_t seed);
uint64_t fpCheck(uint64_t seed);

static volatile bool g_uartLock;
static volatile uint32_t g_virtTimerTicks;
static volatile uint32_t g_physTimerTicks;
static volatile uint32_t g_coreUpMask;
static volatile uint32_t g_pingAckMask;
static uint64_t g_timerInterval;
static volatile uint64_t g_memoryCanary;

/*
    Device register accesses. When a device is emulated, the hypervisor relies on the CPU telling it
    which register and access size the faulting instruction used, which it only does for the simplest
    forms of load and store: like every kernel out there, don't leave the choice to the compiler.
*/

static inline uint32_t mmioRead32(uintptr_t addr)
{
    uint32_t val;
    __asm__ __volatile__("ldr %w0, [%1]" : "=r"(val) : "r"(addr) : "memory");
    return val;
}

static inline void mmioWrite32(uintptr_t addr, uint32_t val)
{
    __asm__ __volatile__("str %w0, [%1]" :: "r"(val), "r"(addr) : "memory");
}

static inline uint8_t mmioRead8(uintptr_t addr)
{
    uint32_t val;
    __asm__ __volatile__("ldrb %w0, [%1]" : "=r"(val) : "r"(addr) : "memory");
    return (uint8_t)val;
}

static inline void mmioWrite8(uintptr_t addr, uint8_t val)
{
    __asm__ __volatile__("strb %w0, [%1]" :: "r"((uint32_t)val), "r"(addr) : "memory");
}

static void uartPutChar(char c)
{
    while (mmioRead32(UART_FR) & UART_FR_TXFF);
    mmioWrite32(UART_DR, (uint8_t)c);
}

static void uartLock(void)
{
    while (__atomic_test_and_set(&g_uartLock, __ATOMIC_ACQUIRE));
}

static void uartUnlock(void)
{
    __atomic_clear(&g_uartLock, __ATOMIC_RELEASE);
}

static void putString(const char *s)
{
    for (; *s != 0; s++) {
        if (*s == '\n') {
            uartPutChar('\r');
        }
        uartPutChar(*s);
    }
}

static void putHex(uint64_t v)
{
    putString("0x");
    for (int shift = 60; shift >= 0; shift -= 4) {
        uartPutChar("0123456789abcdef"[(v >> shift) & 0xF]);
    }
}

// Prints "[guest] core N: <msg> <value>\n" atomically.
static void report(const char *msg, bool hasValue, uint64_t value)
{
    uint32_t core = READ_SYSREG(mpidr_el1) & 0xFF;
    uartLock();
    putString("[guest] core ");
    uartPutChar('0' + core);
    putString(": ");
    putString(msg);
    if (hasValue) {
        uartPutChar(' ');
        putHex(value);
    }
    putString("\n");
    uartUnlock();
}

static void fail(const char *what)
{
    uartLock();
    putString("[guest] FAIL: ");
    putString(what);
    putString("\n");
    uartUnlock();
    for (;;) {
        __asm__ __volatile__("wfi");
    }
}

static inline void unmaskIrq(void)
{
    __asm__ __volatile__("msr daifclr, #2");
}

// Busy-waits (no wfi: if the interrupt we wait for never comes, we want to report it).
static bool waitUntil(bool (*predicate)(void), uint64_t timeoutMs)
{
    uint64_t freq = READ_SYSREG(cntfrq_el0);
    uint64_t deadline = READ_SYSREG(cntvct_el0) + (freq / 1000) * timeoutMs;
    while (!predicate()) {
        if (READ_SYSREG(cntvct_el0) > deadline) {
            return false;
        }
    }
    return true;
}

static void gicInitCpuInterface(void)
{
    mmioWrite32(GICC_PMR, 0xFF);
    mmioWrite32(GICC_CTLR, 1);
}

static void gicEnableInterrupt(uint32_t id)
{
    mmioWrite8(GICD_IPRIORITYR(id), 0x80);
    mmioWrite32(GICD_ISENABLER(id / 32), 1u << (id % 32));
}

void guestHandleBadException(uint64_t esr, uint64_t elr, uint64_t far)
{
    uartLock();
    putString("[guest] FAIL: unexpected exception esr=");
    putHex(esr);
    putString(" elr=");
    putHex(elr);
    putString(" far=");
    putHex(far);
    putString("\n");
    uartUnlock();
}

void guestHandleIrq(void)
{
    uint32_t iar = mmioRead32(GICC_IAR);
    uint32_t id = iar & 0x3FF;
    uint32_t srcCore = (iar >> 10) & 7;
    uint32_t core = READ_SYSREG(mpidr_el1) & 0xFF;

    switch (id) {
        case IRQ_SPURIOUS:
            return;
        case IRQ_VIRT_TIMER:
            // Rearm
            WRITE_SYSREG(cntv_tval_el0, g_timerInterval);
            ++g_virtTimerTicks;
            break;
        case IRQ_PHYS_TIMER:
            // Rearm
            WRITE_SYSREG(cntp_tval_el0, g_timerInterval);
            ++g_physTimerTicks;
            break;
        case IRQ_SGI_CORE_UP:
            __atomic_or_fetch(&g_coreUpMask, 1u << srcCore, __ATOMIC_SEQ_CST);
            break;
        case IRQ_SGI_PING:
            if (srcCore != 0) {
                report("ping SGI came from the wrong core", true, srcCore);
            }
            __atomic_or_fetch(&g_pingAckMask, 1u << core, __ATOMIC_SEQ_CST);
            break;
        default:
            report("unexpected interrupt", true, id);
            break;
    }

    mmioWrite32(GICC_EOIR, iar);
}

static bool virtTimerHasTicked(void)    { return g_virtTimerTicks >= 3; }
static bool physTimerHasTicked(void)    { return g_physTimerTicks >= 3; }
static bool allCoresAreUp(void)         { return g_coreUpMask == ((1u << NUM_CORES) - 2); }
static bool allPingsAcked(void)         { return g_pingAckMask == ((1u << NUM_CORES) - 2); }

static uint64_t g_busyUntil;
static bool busyTimeIsOver(void)        { return READ_SYSREG(cntvct_el0) >= g_busyUntil; }

// Puts a pattern of our own in state the hypervisor has to switch (or keep apart) between guests,
// stays busy for long enough to be preempted many times if we aren't alone, then checks it is intact.
static void checkContextIsolation(void)
{
    // Whatever else runs this very code got a different view of time, hence a different pattern
    const uint64_t seed = (READ_SYSREG(cntvct_el0) * 0x9E3779B97F4A7C15ull) | 1;

    // Enable FP/SIMD at EL1 and EL0
    WRITE_SYSREG(cpacr_el1, 3ul << 20);
    __asm__ __volatile__("isb");

    fpFill(seed);
    WRITE_SYSREG(tpidr_el1, seed);
    WRITE_SYSREG(tpidr_el0, ~seed);
    g_memoryCanary = seed;

    g_busyUntil = READ_SYSREG(cntvct_el0) + READ_SYSREG(cntfrq_el0) / 20; // 50ms
    waitUntil(busyTimeIsOver, 1000);

    uint64_t fpMismatches = fpCheck(seed);
    if (fpMismatches != 0) {
        report("FP/SIMD registers which changed", true, fpMismatches);
        fail("FP/SIMD registers not preserved");
    }
    if (READ_SYSREG(tpidr_el1) != seed || READ_SYSREG(tpidr_el0) != ~seed) {
        fail("system registers not preserved");
    }
    if (g_memoryCanary != seed) {
        fail("memory changed under us");
    }

    report("context isolation ok", false, 0);
}

static uint64_t psciCpuOn(uint64_t targetCore, void (*entrypoint)(void), uint64_t contextId)
{
    register uint64_t x0 __asm__("x0") = PSCI_CPU_ON;
    register uint64_t x1 __asm__("x1") = targetCore;
    register uint64_t x2 __asm__("x2") = (uint64_t)entrypoint;
    register uint64_t x3 __asm__("x3") = contextId;
    __asm__ __volatile__("smc #0" : "+r"(x0), "+r"(x1), "+r"(x2), "+r"(x3) :: "x4", "x5", "x6", "x7", "memory");
    return x0;
}

static void bootCoreMain(uint64_t arg)
{
    uint64_t currentEl = READ_SYSREG(CurrentEL) >> 2;
    report("hello, running at EL", true, currentEl);
    report("boot argument", true, arg);
    if (currentEl != 1) {
        fail("not running at EL1");
    }

    // GIC distributor (trapped and emulated) and virtual CPU interface
    mmioWrite32(GICD_CTLR, 1);
    if ((mmioRead32(GICD_CTLR) & 1) != 1) {
        fail("GICD_CTLR did not read back as enabled");
    }
    report("GICD_TYPER", true, mmioRead32(GICD_TYPER));

    // Word and byte accesses to the byte-accessible registers
    mmioWrite32(GICD_IPRIORITYR(FIRST_SCRATCH_SGI), 0xA0A0A0A0);
    if (mmioRead32(GICD_IPRIORITYR(FIRST_SCRATCH_SGI)) != 0xA0A0A0A0) {
        fail("GICD_IPRIORITYR word access");
    }
    mmioWrite8(GICD_IPRIORITYR(FIRST_SCRATCH_SGI + 1), 0x40);
    if (mmioRead32(GICD_IPRIORITYR(FIRST_SCRATCH_SGI)) != 0xA0A040A0) {
        fail("GICD_IPRIORITYR byte access");
    }
    if (mmioRead8(GICD_ITARGETSR(IRQ_VIRT_TIMER)) != 1) {
        fail("GICD_ITARGETSR of a PPI should read as our own CPU interface");
    }

    gicInitCpuInterface();
    unmaskIrq();

    // Counters: the physical counter is trapped and must never go backwards
    uint64_t pct1 = READ_SYSREG(cntpct_el0);
    uint64_t pct2 = READ_SYSREG(cntpct_el0);
    if (pct2 < pct1) {
        fail("cntpct_el0 went backwards");
    }

    g_timerInterval = READ_SYSREG(cntfrq_el0) / 200; // 5ms

    // Virtual timer: not trapped, its interrupt goes through the virtual GIC
    gicEnableInterrupt(IRQ_VIRT_TIMER);
    WRITE_SYSREG(cntv_tval_el0, g_timerInterval);
    WRITE_SYSREG(cntv_ctl_el0, 1);
    if (!waitUntil(virtTimerHasTicked, 2000)) {
        fail("virtual timer interrupts not received");
    }
    WRITE_SYSREG(cntv_ctl_el0, 0);
    report("virtual timer ok", false, 0);

    // Physical timer: trapped and emulated
    gicEnableInterrupt(IRQ_PHYS_TIMER);
    WRITE_SYSREG(cntp_tval_el0, g_timerInterval);
    WRITE_SYSREG(cntp_ctl_el0, 1);
    if (!waitUntil(physTimerHasTicked, 2000)) {
        fail("physical timer interrupts not received");
    }
    WRITE_SYSREG(cntp_ctl_el0, 0);
    report("physical timer ok", false, 0);

    checkContextIsolation();

    // Start the other cores. Each one sends us an SGI once it is up.
    for (uint32_t core = 1; core < NUM_CORES; core++) {
        uint64_t ret = psciCpuOn(core, _start, 0x1000 + core);
        if (ret != 0) {
            report("PSCI CPU_ON returned", true, ret);
            fail("PSCI CPU_ON");
        }
    }
    if (!waitUntil(allCoresAreUp, 5000)) {
        report("core up mask", true, g_coreUpMask);
        fail("secondary cores did not all come up");
    }
    report("all cores are up", false, 0);

    // SGI to all the other cores
    mmioWrite32(GICD_SGIR, (1u << 24) | IRQ_SGI_PING);
    if (!waitUntil(allPingsAcked, 5000)) {
        report("ping ack mask", true, g_pingAckMask);
        fail("SGI to all other cores not received everywhere");
    }
    report("SGI broadcast ok", false, 0);

    uartLock();
    putString("[guest] PASS\n");
    uartUnlock();
}

static void secondaryCoreMain(uint32_t core, uint64_t arg)
{
    if (arg != 0x1000 + core) {
        report("wrong context id", true, arg);
        fail("PSCI CPU_ON context id");
    }

    gicInitCpuInterface();
    report("up", false, 0);
    unmaskIrq();

    // Tell the boot core (core 0) we're alive
    mmioWrite32(GICD_SGIR, (1u << 16) | IRQ_SGI_CORE_UP);
}

/*
    Identity-maps the first 4GB (1GB blocks): the block we're loaded in as normal cacheable memory, the rest as
    devices. With the MMU off, all data accesses are to Device memory, on which exclusive accesses (our atomics
    and locks) aren't guaranteed to work: on the Tegra X1, they cause asynchronous external aborts.
    The tables are walked uncached, so that what the boot core writes with its MMU off is what the others see.
*/
static uint64_t g_ttbl[512] __attribute__((aligned(4096)));

void guestEnableMmu(uint32_t core)
{
    enum {
        BLOCK       = 1ul << 0,
        ATTR_DEVICE = 0ul << 2,     // MAIR attribute 0: Device-nGnRnE
        ATTR_NORMAL = 1ul << 2,     // MAIR attribute 1: Normal, write-back
        SH_INNER    = 3ul << 8,
        AF          = 1ul << 10,
        PXN         = 1ul << 53,
        UXN         = 1ul << 54,
    };

    if (core == 0) {
        const uintptr_t ourBlock = (uintptr_t)_start >> 30;
        for (uintptr_t i = 0; i < 4; i++) {
            const uint64_t attribs = i == ourBlock ? (ATTR_NORMAL | SH_INNER) : (ATTR_DEVICE | PXN | UXN);
            g_ttbl[i] = (i << 30) | attribs | AF | BLOCK;
        }
    }
    __asm__ __volatile__("dsb sy" ::: "memory");

    WRITE_SYSREG(mair_el1, 0xFF00ul);
    // T0SZ = 32 (4GB, starting at level 1), walks uncached and non-shareable, 4KB granule, no TTBR1 walks
    WRITE_SYSREG(tcr_el1, 32ul | (1ul << 23));
    WRITE_SYSREG(ttbr0_el1, (uintptr_t)g_ttbl);
    __asm__ __volatile__("isb\n tlbi vmalle1\n dsb nsh\n isb" ::: "memory");

    // M, C, I
    WRITE_SYSREG(sctlr_el1, READ_SYSREG(sctlr_el1) | (1ul << 0) | (1ul << 2) | (1ul << 12));
    __asm__ __volatile__("isb" ::: "memory");
}

void guestMain(uint32_t core, uint64_t arg)
{
    if (core == 0) {
        bootCoreMain(arg);
    } else {
        secondaryCoreMain(core, arg);
    }
}
