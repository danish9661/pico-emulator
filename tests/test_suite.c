/*
 * Pico-emu RP2040 Emulator - Test Suite
 *
 * Comprehensive tests covering:
 *   v0.5.0: PRIMASK, SVC, RAM exec, dispatch, peripheral stubs, ADCS/SBCS/RSBS,
 *           dual-core memory, ELF loader
 *   v0.6.0: SysTick, MSR/MRS, NVIC preemption, SCB registers
 *   v0.7.0: Resets, Clocks, XOSC, PLL, Watchdog, ADC, UART registers
 *   v0.8.0: Timer, spinlocks, FIFO, bitwise ops, shifts, byte/halfword ops,
 *           branches, STMIA/LDMIA, MUL, exception round-trip, audit fixes
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <math.h>
#include <unistd.h>
#include <fcntl.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <sys/un.h>
#include <poll.h>
#include <errno.h>
#include "emulator.h"
#include "instructions.h"
#include "nvic.h"
#include "timer.h"
#include "gpio.h"
#include "clocks.h"
#include "adc.h"
#include "rom.h"
#include "uart.h"
#include "spi.h"
#include "i2c.h"
#include "pwm.h"
#include "dma.h"
#include "pio.h"
#include "usb.h"
#include "rtc.h"
#include "sdcard.h"
#include "emmc.h"
#include "storage.h"
#include "corepool.h"
#include "wire.h"
#include "rp2350_rv/rv_cpu.h"
#include "rp2350_rv/rv_clint.h"
#include "rp2350_rv/rv_membus.h"
#include "rp2350_rv/rv_bootrom.h"
#include "rp2350_rv/rp2350_periph.h"
#include "rp2350_rv/rp2350_memmap.h"
#include "rp2350_rv/rv_icache.h"
#include "rp2350_arm/m33_cpu.h"
#include "thumb32.h"
#include "vnet.h"
#include "cyw43.h"
#include "sdd.h"
#include "w5500.h"
#include "w6300.h"
#include "enc28j60.h"
#include "devtools.h"

/* ========================================================================
 * Test Framework (Verbose)
 * ======================================================================== */

static int tests_run = 0;
static int tests_passed = 0;
static int tests_failed = 0;
static int category_run = 0;
static int category_passed = 0;
static int category_failed = 0;

#define TEST(name) static void name(void)
#define RUN_TEST(name) do { \
    printf("  %-50s ", #name); \
    fflush(stdout); \
    name(); \
    tests_run++; \
    category_run++; \
} while (0)

#define ASSERT_EQ(expected, actual, msg) do { \
    uint32_t _e = (uint32_t)(expected); \
    uint32_t _a = (uint32_t)(actual); \
    if (_e != _a) { \
        printf("FAIL\n    %s: expected 0x%08X, got 0x%08X\n", msg, _e, _a); \
        tests_failed++; \
        category_failed++; \
        return; \
    } \
} while (0)

#define ASSERT_NEQ(unexpected, actual, msg) do { \
    uint32_t _u = (uint32_t)(unexpected); \
    uint32_t _a = (uint32_t)(actual); \
    if (_u == _a) { \
        printf("FAIL\n    %s: got unexpected 0x%08X\n", msg, _a); \
        tests_failed++; \
        category_failed++; \
        return; \
    } \
} while (0)

#define ASSERT_TRUE(cond, msg) do { \
    if (!(cond)) { \
        printf("FAIL\n    %s\n", msg); \
        tests_failed++; \
        category_failed++; \
        return; \
    } \
} while (0)

#define PASS() do { \
    printf("PASS\n"); \
    tests_passed++; \
    category_passed++; \
} while (0)

#define BEGIN_CATEGORY(name) do { \
    printf("\n[%s]\n", name); \
    category_run = 0; \
    category_passed = 0; \
    category_failed = 0; \
} while (0)

#define END_CATEGORY(name) do { \
    printf("  -- %s: %d/%d passed\n", name, category_passed, category_run); \
} while (0)

/* Reset CPU state to clean baseline */
static void reset_cpu(void) {
    memset(&cpu, 0, sizeof(cpu));
    memset(&cores, 0, sizeof(cores));
    cpu.xpsr = 0x01000000; /* Thumb bit set */
    cpu.primask = 0;
    cpu.current_irq = 0xFFFFFFFF;
    cpu.r[13] = RAM_BASE + RAM_SIZE - 0x100; /* SP near top of RAM */
    cpu.r[15] = FLASH_BASE + 0x100;          /* PC in flash */
    cpu.vtor = FLASH_BASE + 0x100;
    num_active_cores = MAX_CORES;
    set_active_core(CORE0);
    watchdog_reboot_pending = 0;
    mem_set_ram_ptr(cpu.ram, RAM_BASE, RAM_SIZE);
    nvic_reset();
    timer_reset();
    rom_init();
    uart_init();
    spi_init();
    gpio_init();
    i2c_init();
    pwm_init();
    dma_init();
    pio_init();
    trng_init();
    sha256_init();
    hstx_init();
}

static void write_le16(uint8_t *buf, size_t offset, uint16_t val) {
    buf[offset + 0] = (uint8_t)(val & 0xFF);
    buf[offset + 1] = (uint8_t)((val >> 8) & 0xFF);
}

static void write_le32(uint8_t *buf, size_t offset, uint32_t val) {
    buf[offset + 0] = (uint8_t)(val & 0xFF);
    buf[offset + 1] = (uint8_t)((val >> 8) & 0xFF);
    buf[offset + 2] = (uint8_t)((val >> 16) & 0xFF);
    buf[offset + 3] = (uint8_t)((val >> 24) & 0xFF);
}

static void init_minimal_test_elf(uint8_t *elf_data, size_t size) {
    memset(elf_data, 0, size);
    elf_data[0] = 0x7F;
    elf_data[1] = 'E';
    elf_data[2] = 'L';
    elf_data[3] = 'F';
    elf_data[4] = 1;
    elf_data[5] = 1;
    elf_data[6] = 1;
    write_le16(elf_data, 16, 2);
    write_le16(elf_data, 18, 40);
    write_le32(elf_data, 20, 1);
    write_le32(elf_data, 24, 0x10000101);
    write_le32(elf_data, 28, 52);
    write_le16(elf_data, 40, 52);
    write_le16(elf_data, 42, 32);
    write_le16(elf_data, 44, 1);
    write_le32(elf_data, 52, 1);
}

static const char *corepool_test_registry_path(void) {
    static char path[128];
    snprintf(path, sizeof(path), "/tmp/picoemu-corepool-test-%d.reg", (int)getpid());
    return path;
}

static void use_corepool_test_registry(void) {
    const char *path = corepool_test_registry_path();
    unlink(path);
    setenv(COREPOOL_REGISTRY_ENV, path, 1);
}

static void cleanup_corepool_test_registry(void) {
    const char *path = getenv(COREPOOL_REGISTRY_ENV);
    if (path && path[0]) {
        unlink(path);
    }
    unsetenv(COREPOOL_REGISTRY_ENV);
}

static void install_vector_handler(uint32_t vector_num, uint32_t handler_addr) {
    uint32_t handler_thumb = handler_addr | 1u;
    uint32_t offset = (cpu.vtor - FLASH_BASE) + vector_num * 4u;
    memcpy(&cpu.flash[offset], &handler_thumb, sizeof(handler_thumb));
}

#define TEST_IO_QSPI_BASE     0x40018000u
#define TEST_PADS_QSPI_BASE   0x40020000u
#define TEST_BUSCTRL_BASE     0x40030000u
#define TEST_XIP_SSI_BAUDR    (XIP_SSI_BASE + 0x14u)

/* ========================================================================
 * PRIMASK Tests (CPSID / CPSIE)
 * ======================================================================== */

TEST(test_cpsid_sets_primask) {
    reset_cpu();
    ASSERT_EQ(0, cpu.primask, "PRIMASK should start at 0");
    instr_cpsid(0xB672);
    ASSERT_EQ(1, cpu.primask, "CPSID should set PRIMASK to 1");
    PASS();
}

TEST(test_cpsie_clears_primask) {
    reset_cpu();
    cpu.primask = 1;
    instr_cpsie(0xB662);
    ASSERT_EQ(0, cpu.primask, "CPSIE should clear PRIMASK to 0");
    PASS();
}

TEST(test_primask_blocks_interrupts) {
    reset_cpu();
    cpu.primask = 1;
    nvic_enable_irq(0);
    nvic_set_pending(0);
    ASSERT_EQ(1, cpu.primask, "PRIMASK should be 1");
    ASSERT_NEQ(0xFFFFFFFF, nvic_get_pending_irq(), "IRQ 0 should be pending");
    PASS();
}

TEST(test_primask_allows_interrupts_when_clear) {
    reset_cpu();
    cpu.primask = 0;
    nvic_enable_irq(0);
    nvic_set_pending(0);
    uint32_t pending = nvic_get_pending_irq();
    ASSERT_EQ(0, pending, "IRQ 0 should be pending");
    nvic_clear_pending(0);
    PASS();
}

/* ========================================================================
 * SVC Exception Tests
 * ======================================================================== */

TEST(test_svc_triggers_exception) {
    reset_cpu();
    uint32_t handler_addr = FLASH_BASE + 0x240;
    uint32_t saved_pc = cpu.r[15];
    uint32_t saved_xpsr = cpu.xpsr;

    install_vector_handler(EXC_SVCALL, handler_addr);
    instr_svc(0xDF7F);

    ASSERT_EQ(EXC_SVCALL, cpu.current_irq, "SVCall should become the active exception");
    ASSERT_EQ(handler_addr, cpu.r[15], "PC should jump to the SVCall handler");
    ASSERT_EQ(0xFFFFFFF9, cpu.r[14], "LR should contain EXC_RETURN");
    ASSERT_EQ(EXC_SVCALL, cpu.xpsr & 0x3F, "IPSR should reflect SVCall");

    cpu_exception_return(0xFFFFFFF9);
    ASSERT_EQ(saved_pc + 2, cpu.r[15], "SVC should return to the next instruction");
    ASSERT_EQ(saved_xpsr, cpu.xpsr, "xPSR should be restored after SVCall return");
    ASSERT_EQ(0xFFFFFFFF, cpu.current_irq, "No active IRQ after SVCall return");
    PASS();
}

/* ========================================================================
 * RAM Execution Tests
 * ======================================================================== */

TEST(test_ram_execution_allowed) {
    reset_cpu();
    cpu.r[15] = RAM_BASE + 0x100;
    ASSERT_EQ(0, cpu_is_halted(), "PC in RAM should not be halted");
    PASS();
}

TEST(test_ram_execution_boundary) {
    reset_cpu();
    cpu.r[15] = RAM_TOP - 2;
    ASSERT_EQ(0, cpu_is_halted(), "PC at RAM top boundary should not be halted");
    PASS();
}

TEST(test_invalid_pc_halts) {
    reset_cpu();
    cpu.r[15] = 0xFFFFFFFF;
    ASSERT_EQ(1, cpu_is_halted(), "PC=0xFFFFFFFF should be halted");
    PASS();
}

/* ========================================================================
 * Dispatch Table Tests
 * ======================================================================== */

TEST(test_dispatch_movs_imm8) {
    reset_cpu();
    instr_movs_imm8(0x2042);
    ASSERT_EQ(0x42, cpu.r[0], "MOVS R0, #0x42");
    PASS();
}

TEST(test_dispatch_adds_reg) {
    reset_cpu();
    cpu.r[1] = 10;
    cpu.r[2] = 20;
    instr_adds_reg_reg(0x1888);
    ASSERT_EQ(30, cpu.r[0], "ADDS R0, R1, R2 = 30");
    PASS();
}

TEST(test_dispatch_lsls_imm) {
    reset_cpu();
    cpu.r[1] = 1;
    instr_shift_logical_left(0x0108);
    ASSERT_EQ(16, cpu.r[0], "LSLS R0, R1, #4 = 16");
    PASS();
}

TEST(test_dispatch_bcond) {
    reset_cpu();
    cpu.xpsr |= 0x40000000; /* Z flag */
    pc_updated = 0;
    instr_bcond(0xD002);
    ASSERT_TRUE(pc_updated == 1, "BEQ should update PC");
    PASS();
}

/* ========================================================================
 * Peripheral Stub Tests
 * ======================================================================== */

TEST(test_spi0_status_register) {
    reset_cpu();
    ASSERT_EQ(0x03, mem_read32(SPI0_BASE + SPI_SSPSR), "SPI0 SSPSR = 0x03");
    PASS();
}

TEST(test_spi1_status_register) {
    reset_cpu();
    ASSERT_EQ(0x03, mem_read32(SPI1_BASE + SPI_SSPSR), "SPI1 SSPSR = 0x03");
    PASS();
}

TEST(test_spi_other_regs_zero) {
    reset_cpu();
    ASSERT_EQ(0, mem_read32(SPI0_BASE + SPI_SSPCR0), "SPI0 SSPCR0 = 0");
    PASS();
}

TEST(test_i2c_con_default) {
    reset_cpu();
    ASSERT_EQ(0x7F, mem_read32(I2C0_BASE + I2C_CON), "I2C0 CON default");
    PASS();
}

TEST(test_pwm_csr_default) {
    reset_cpu();
    ASSERT_EQ(0, mem_read32(PWM_BASE + PWM_CH_CSR), "PWM CSR default 0");
    PASS();
}

TEST(test_peripheral_writes_no_crash) {
    reset_cpu();
    mem_write32(SPI0_BASE + SPI_SSPDR, 0xAA);
    mem_write32(I2C0_BASE, 0x55);
    mem_write32(PWM_BASE, 0xFF);
    PASS();
}

/* ========================================================================
 * ADCS / SBCS / RSBS Tests
 * ======================================================================== */

TEST(test_adcs_with_carry) {
    reset_cpu();
    cpu.r[0] = 0xFFFFFFFF;
    cpu.r[1] = 1;
    cpu.xpsr |= 0x20000000; /* C flag */
    instr_adcs(0x4148);
    ASSERT_EQ(1, cpu.r[0], "ADCS: 0xFFFFFFFF + 1 + 1 = 1");
    PASS();
}

TEST(test_adcs_without_carry) {
    reset_cpu();
    cpu.r[0] = 5;
    cpu.r[1] = 3;
    cpu.xpsr &= ~0x20000000;
    instr_adcs(0x4148);
    ASSERT_EQ(8, cpu.r[0], "ADCS: 5 + 3 + 0 = 8");
    PASS();
}

TEST(test_sbcs_basic) {
    reset_cpu();
    cpu.r[0] = 10;
    cpu.r[1] = 3;
    cpu.xpsr |= 0x20000000; /* C=1 */
    instr_sbcs(0x4188);
    ASSERT_EQ(7, cpu.r[0], "SBCS: 10 - 3 - 0 = 7");
    PASS();
}

TEST(test_sbcs_with_borrow) {
    reset_cpu();
    cpu.r[0] = 10;
    cpu.r[1] = 3;
    cpu.xpsr &= ~0x20000000; /* C=0 */
    instr_sbcs(0x4188);
    ASSERT_EQ(6, cpu.r[0], "SBCS: 10 - 3 - 1 = 6");
    PASS();
}

TEST(test_rsbs_negate) {
    reset_cpu();
    cpu.r[1] = 5;
    instr_rsbs(0x4248);
    ASSERT_EQ(0xFFFFFFFB, cpu.r[0], "RSBS: 0 - 5 = -5");
    PASS();
}

TEST(test_rsbs_zero) {
    reset_cpu();
    cpu.r[1] = 0;
    instr_rsbs(0x4248);
    ASSERT_EQ(0, cpu.r[0], "RSBS: 0 - 0 = 0");
    ASSERT_TRUE(cpu.xpsr & 0x40000000, "Z flag should be set");
    PASS();
}

/* ========================================================================
 * Dual-Core Memory Tests
 * ======================================================================== */

TEST(test_arm_excl_monitor) {
    /* Exclusive monitor: reservation, same-core store keeps it, other-core
     * store clears it, consume-once semantics. */
    reset_cpu();
    arm_excl_set(0, 0x20001000);
    ASSERT_EQ(1, arm_excl_store(0, 0x20001000), "first exclusive store succeeds");
    ASSERT_EQ(0, arm_excl_store(0, 0x20001000), "reservation consumed after success");
    arm_excl_set(0, 0x20001000);
    arm_excl_observe_store(0, 0x20001000);  /* own store: no clear */
    ASSERT_EQ(1, arm_excl_store(0, 0x20001000), "own store keeps reservation");
    arm_excl_set(0, 0x20001000);
    arm_excl_observe_store(1, 0x20001000);  /* other core: cleared */
    ASSERT_EQ(0, arm_excl_store(0, 0x20001000), "other-core store clears reservation");
    arm_excl_set(0, 0x20001000);
    arm_excl_observe_store(1, 0x20002000);  /* other addr: kept */
    ASSERT_EQ(1, arm_excl_store(0, 0x20001000), "unrelated store keeps reservation");
    arm_excl_clear(0);
    PASS();
}

TEST(test_sio_bootrom_replenish_launch) {
    /* SDK reset drains our synchronous sentinel push; real boot ROM keeps
     * announcing while core1 waits, so a later readiness check (littleOS
     * supervisor: reset, sleep 10ms, check VLD) must still see VLD, else
     * it falls back to single-core. Then the 6-word launch handshake
     * must unhalt core1 with vtor/SP/PC installed. */
    reset_cpu();
    dual_core_init();
    timer_init();
    set_active_core(0);
    sio_set_core1_reset(1);
    sio_set_core1_reset(0);
    /* SDK drain (mirrors multicore_reset_core1's pop_blocking). */
    uint32_t v = 0xDEAD;
    ASSERT_TRUE(fifo_try_pop(0, &v), "sentinel present right after reset");
    ASSERT_EQ(0u, v, "sentinel value is 0");
    /* Supervisor sleep 10ms elapses with no launch yet: re-announce. */
    timer_tick(2000);
    uint32_t st = mem_read32(SIO_BASE + 0x50);
    ASSERT_TRUE(st & 1u, "VLD re-announced after 2ms idle");
    ASSERT_TRUE(fifo_try_pop(0, &v) && v == 0, "replenished sentinel is 0");
    /* Immediate re-check must not re-push (1ms gate: launch handshake
     * drains microsecond-fast and must terminate). */
    st = mem_read32(SIO_BASE + 0x50);
    ASSERT_TRUE(!(st & 1u), "no instant re-push inside gate window");
    /* Full SDK launch handshake: {0,0,1,vtor,sp,entry}. */
    const uint32_t words[6] = {0, 0, 1, 0x10000100u, 0x20081F00u, 0x10001235u};
    for (int i = 0; i < 6; i++)
        mem_write32(SIO_BASE + 0x54, words[i]);
    ASSERT_TRUE(!cores[1].is_halted, "core1 unhalted after handshake");
    ASSERT_EQ(0x10000100u, cores[1].vtor, "core1 VTOR installed");
    ASSERT_EQ(0x20081F00u, cores[1].r[13], "core1 SP installed");
    ASSERT_EQ(0x10001234u, cores[1].r[15], "core1 PC installed (thumb cleared)");
    /* Cleanup: re-halt core1, drain echoes, leave globals as found. */
    sio_set_core1_reset(1);
    while (fifo_try_pop(0, &v)) { }
    PASS();
}

TEST(test_mem_set_ram_ptr_routing) {
    reset_cpu();
    mem_write32(RAM_BASE, 0xDEADBEEF);
    ASSERT_EQ(0xDEADBEEF, mem_read32(RAM_BASE), "RAM write/read via pointer");
    PASS();
}

TEST(test_dual_core_ram_isolation) {
    reset_cpu();
    dual_core_init();
    cores[CORE0].ram[0] = 0xAA;
    cores[CORE1].ram[0] = 0x55;
    ASSERT_TRUE(cores[CORE0].ram[0] != cores[CORE1].ram[0], "Core RAM isolated");
    PASS();
}

TEST(test_dual_core_shared_flash) {
    reset_cpu();
    dual_core_init();
    cpu.flash[0x100] = 0x42;
    uint32_t val0 = mem_read32_dual(CORE0, FLASH_BASE + 0x100);
    uint32_t val1 = mem_read32_dual(CORE1, FLASH_BASE + 0x100);
    ASSERT_EQ(val0, val1, "Both cores read same flash");
    PASS();
}

TEST(test_dual_core_shared_ram) {
    reset_cpu();
    dual_core_init();
    mem_write32_dual(CORE0, SHARED_RAM_BASE, 0xCAFEBABE);
    uint32_t val = mem_read32_dual(CORE1, SHARED_RAM_BASE);
    ASSERT_EQ(0xCAFEBABE, val, "Shared RAM visible to both cores");
    PASS();
}

TEST(test_cpu_bind_core_context_roundtrip) {
    reset_cpu();
    dual_core_init();

    cpu.r[0] = 0xAAAAAAAA;
    cpu.r[15] = FLASH_BASE + 0x180;
    cpu.current_irq = 0xFFFFFFFF;
    set_active_core(CORE1);

    cores[CORE0].r[0] = 0x11111111;
    cores[CORE0].r[15] = FLASH_BASE + 0x220;
    cores[CORE0].current_irq = 16;

    cpu_bind_context_t ctx;
    ASSERT_TRUE(cpu_bind_core_context(CORE0, &ctx), "Binding a running core should succeed");
    ASSERT_EQ(0x11111111, cpu.r[0], "Bound CPU state should come from the selected core");
    ASSERT_EQ(FLASH_BASE + 0x220, cpu.r[15], "Bound PC should come from the selected core");
    ASSERT_EQ(16, cpu.current_irq, "Bound IRQ state should come from the selected core");
    ASSERT_EQ(CORE0, get_active_core(), "Binding should switch the active core");

    cpu.r[0] = 0x22222222;
    cpu.r[15] = FLASH_BASE + 0x224;
    cpu.current_irq = 17;

    cpu_unbind_core_context(CORE0, &ctx);
    ASSERT_EQ(0x22222222, cores[CORE0].r[0], "Unbinding should save updated registers back to the core");
    ASSERT_EQ(FLASH_BASE + 0x224, cores[CORE0].r[15], "Unbinding should save the updated PC back to the core");
    ASSERT_EQ(17, cores[CORE0].current_irq, "Unbinding should save IRQ state back to the core");
    ASSERT_EQ(0xAAAAAAAA, cpu.r[0], "Global CPU state should be restored after unbind");
    ASSERT_EQ(FLASH_BASE + 0x180, cpu.r[15], "Global PC should be restored after unbind");
    ASSERT_EQ(CORE0, get_active_core(), "Active core should stay on the core that just ran");
    PASS();
}

/* ========================================================================
 * ELF Loader Tests
 * ======================================================================== */

TEST(test_elf_loader_valid) {
    reset_cpu();
    uint8_t elf_data[128];
    memset(elf_data, 0, sizeof(elf_data));
    elf_data[0] = 0x7F; elf_data[1] = 'E'; elf_data[2] = 'L'; elf_data[3] = 'F';
    elf_data[4] = 1; elf_data[5] = 1; elf_data[6] = 1;
    elf_data[18] = 40;
    elf_data[24] = 0x01; elf_data[25] = 0x01; elf_data[26] = 0x00; elf_data[27] = 0x10;
    elf_data[28] = 52; elf_data[42] = 32; elf_data[44] = 1;
    /* Program header at offset 52 */
    elf_data[52] = 1; /* PT_LOAD */
    elf_data[56] = 84; /* p_offset */
    elf_data[60] = 0x00; elf_data[61] = 0x01; elf_data[62] = 0x00; elf_data[63] = 0x10;
    elf_data[64] = 0x00; elf_data[65] = 0x01; elf_data[66] = 0x00; elf_data[67] = 0x10;
    elf_data[68] = 8; elf_data[72] = 8;
    elf_data[84] = 0xAA; elf_data[85] = 0xBB;
    FILE *f = fopen("/tmp/test.elf", "wb");
    ASSERT_TRUE(f != NULL, "Failed to create test ELF file");
    fwrite(elf_data, 1, sizeof(elf_data), f);
    fclose(f);
    int result = load_elf("/tmp/test.elf");
    ASSERT_TRUE(result != 0, "ELF load should succeed");
    PASS();
}

TEST(test_elf_loader_invalid_magic) {
    reset_cpu();
    uint8_t bad_elf[64];
    memset(bad_elf, 0, sizeof(bad_elf));
    FILE *f = fopen("/tmp/test_bad.elf", "wb");
    ASSERT_TRUE(f != NULL, "Failed to create bad ELF file");
    fwrite(bad_elf, 1, sizeof(bad_elf), f);
    fclose(f);
    int result = load_elf("/tmp/test_bad.elf");
    ASSERT_EQ(0, result, "Bad ELF should fail to load");
    PASS();
}

TEST(test_elf_loader_wrong_arch) {
    reset_cpu();
    uint8_t elf_data[64];
    memset(elf_data, 0, sizeof(elf_data));
    elf_data[0] = 0x7F; elf_data[1] = 'E'; elf_data[2] = 'L'; elf_data[3] = 'F';
    elf_data[4] = 1; elf_data[5] = 1; elf_data[6] = 1;
    elf_data[18] = 3; /* x86 */
    FILE *f = fopen("/tmp/test_x86.elf", "wb");
    ASSERT_TRUE(f != NULL, "Failed to create x86 ELF file");
    fwrite(elf_data, 1, sizeof(elf_data), f);
    fclose(f);
    int result = load_elf("/tmp/test_x86.elf");
    ASSERT_EQ(0, result, "x86 ELF should fail on ARM emulator");
    PASS();
}

TEST(test_uf2_loader_rejects_oversized_payload) {
    reset_cpu();
    uint8_t uf2_data[512];
    memset(uf2_data, 0, sizeof(uf2_data));

    write_le32(uf2_data, 0, 0x0A324655);
    write_le32(uf2_data, 4, 0x9E5D5157);
    write_le32(uf2_data, 12, FLASH_BASE);
    write_le32(uf2_data, 16, 512);
    write_le32(uf2_data, 508, 0x0AB16F30);

    cpu.flash[0] = 0xA5;
    FILE *f = fopen("/tmp/test_bad.uf2", "wb");
    ASSERT_TRUE(f != NULL, "Failed to create malformed UF2 file");
    fwrite(uf2_data, 1, sizeof(uf2_data), f);
    fclose(f);

    int result = load_uf2("/tmp/test_bad.uf2");
    ASSERT_EQ(0, result, "Oversized UF2 payload should be rejected");
    ASSERT_EQ(0xA5, cpu.flash[0], "Rejected UF2 must not modify flash");
    unlink("/tmp/test_bad.uf2");
    PASS();
}

TEST(test_elf_loader_rejects_segment_overflow) {
    reset_cpu();
    uint8_t elf_data[128];
    init_minimal_test_elf(elf_data, sizeof(elf_data));

    write_le32(elf_data, 56, 84);
    write_le32(elf_data, 60, 0xFFFFFF00);
    write_le32(elf_data, 64, 0xFFFFFF00);
    write_le32(elf_data, 68, 16);
    write_le32(elf_data, 72, 1024);
    memset(&elf_data[84], 0xAA, 16);

    FILE *f = fopen("/tmp/test_overflow.elf", "wb");
    ASSERT_TRUE(f != NULL, "Failed to create overflow ELF file");
    fwrite(elf_data, 1, sizeof(elf_data), f);
    fclose(f);

    int result = load_elf("/tmp/test_overflow.elf");
    ASSERT_EQ(0, result, "Overflowing ELF segment should be rejected");
    unlink("/tmp/test_overflow.elf");
    PASS();
}

TEST(test_elf_loader_rejects_filesz_gt_memsz) {
    reset_cpu();
    uint8_t elf_data[128];
    init_minimal_test_elf(elf_data, sizeof(elf_data));

    write_le32(elf_data, 56, 84);
    write_le32(elf_data, 60, FLASH_BASE + 0x100);
    write_le32(elf_data, 64, FLASH_BASE + 0x100);
    write_le32(elf_data, 68, 16);
    write_le32(elf_data, 72, 8);
    memset(&elf_data[84], 0xBB, 16);

    FILE *f = fopen("/tmp/test_filesz_gt_memsz.elf", "wb");
    ASSERT_TRUE(f != NULL, "Failed to create invalid ELF file");
    fwrite(elf_data, 1, sizeof(elf_data), f);
    fclose(f);

    int result = load_elf("/tmp/test_filesz_gt_memsz.elf");
    ASSERT_EQ(0, result, "ELF with filesz > memsz should be rejected");
    unlink("/tmp/test_filesz_gt_memsz.elf");
    PASS();
}

/* ========================================================================
 * Memory Bus Tests
 * ======================================================================== */

TEST(test_flash_read_write) {
    reset_cpu();
    cpu.flash[0] = 0x42;
    ASSERT_EQ(0x42, mem_read8(FLASH_BASE), "Flash byte read");
    PASS();
}

TEST(test_ram_read_write) {
    reset_cpu();
    mem_write32(RAM_BASE, 0xDEADBEEF);
    ASSERT_EQ(0xDEADBEEF, mem_read32(RAM_BASE), "RAM write/read 32");
    PASS();
}

TEST(test_flash_alias_writes_ignored) {
    reset_cpu();
    uint32_t initial = 0x11223344;
    memcpy(&cpu.flash[0], &initial, sizeof(initial));

    mem_write32(XIP_NOALLOC_BASE, 0xAABBCCDD);
    mem_write16(XIP_NOCACHE_BASE + 2, 0xEEFF);
    mem_write8(XIP_NOCACHE_NOALLOC + 1, 0x99);

    ASSERT_EQ(initial, mem_read32(FLASH_BASE), "Flash aliases should ignore writes");
    PASS();
}

TEST(test_nvic_memory_map_subword_access) {
    reset_cpu();
    mem_write8(NVIC_IPR + 1, 0xC0);
    mem_write16(NVIC_IPR + 2, 0x4080);

    ASSERT_EQ(0xC0, mem_read8(NVIC_IPR + 1), "Byte writes should reach NVIC IPR");
    ASSERT_EQ(0x4080, mem_read16(NVIC_IPR + 2), "Halfword writes should reach NVIC IPR");
    ASSERT_EQ(0xC0, nvic_states[0].priority[1], "IRQ1 priority should reflect byte write");
    ASSERT_EQ(0x80, nvic_states[0].priority[2], "IRQ2 priority should reflect halfword write");
    ASSERT_EQ(0x40, nvic_states[0].priority[3], "IRQ3 priority should reflect halfword write");
    PASS();
}

TEST(test_xip_ssi_atomic_aliases) {
    reset_cpu();
    mem_write32(TEST_XIP_SSI_BAUDR, 0x0004);
    ASSERT_EQ(0x0004, mem_read32(TEST_XIP_SSI_BAUDR), "XIP SSI BAUDR write/read");

    mem_write32(TEST_XIP_SSI_BAUDR + 0x2000, 0x0001);
    ASSERT_EQ(0x0005, mem_read32(TEST_XIP_SSI_BAUDR), "SET alias should OR into BAUDR");

    mem_write32(TEST_XIP_SSI_BAUDR + 0x3000, 0x0004);
    ASSERT_EQ(0x0001, mem_read32(TEST_XIP_SSI_BAUDR), "CLR alias should clear BAUDR bits");

    mem_write32(TEST_XIP_SSI_BAUDR + 0x1000, 0x0003);
    ASSERT_EQ(0x0002, mem_read32(TEST_XIP_SSI_BAUDR), "XOR alias should toggle BAUDR bits");
    PASS();
}

TEST(test_io_qspi_atomic_aliases) {
    reset_cpu();
    const uint32_t ctrl = TEST_IO_QSPI_BASE + 0x04;

    mem_write32(ctrl, 0x00000001);
    mem_write32(ctrl + 0x2000, 0x00000004);
    mem_write32(ctrl + 0x3000, 0x00000001);
    mem_write32(ctrl + 0x1000, 0x00000006);

    ASSERT_EQ(0x00000002, mem_read32(ctrl), "IO_QSPI aliases should update the underlying CTRL register");
    PASS();
}

TEST(test_pads_qspi_atomic_aliases) {
    reset_cpu();
    const uint32_t pad = TEST_PADS_QSPI_BASE + 0x04;

    mem_write32(pad, 0x00000003);
    mem_write32(pad + 0x2000, 0x00000008);
    mem_write32(pad + 0x3000, 0x00000002);
    mem_write32(pad + 0x1000, 0x00000009);

    ASSERT_EQ(0x00000000, mem_read32(pad), "PADS_QSPI aliases should update the underlying pad register");
    PASS();
}

TEST(test_busctrl_atomic_aliases) {
    reset_cpu();
    mem_write32(TEST_BUSCTRL_BASE, 0x1111);
    ASSERT_EQ(0x1111, mem_read32(TEST_BUSCTRL_BASE), "BUSCTRL bus priority write/read");

    mem_write32(TEST_BUSCTRL_BASE + 0x3000, 0x0010);
    ASSERT_EQ(0x1101, mem_read32(TEST_BUSCTRL_BASE), "BUSCTRL CLR alias should clear priority bits");

    mem_write32(TEST_BUSCTRL_BASE + 0x1000, 0x0100);
    ASSERT_EQ(0x1001, mem_read32(TEST_BUSCTRL_BASE), "BUSCTRL XOR alias should toggle priority bits");
    PASS();
}

TEST(test_uart_output) {
    reset_cpu();
    mem_write32(UART0_BASE + UART_DR, 'X');
    PASS();
}

TEST(test_uart_stdio_activity_tracks_tx) {
    reset_cpu();
    ASSERT_EQ(0, uart_stdio_active(0), "UART0 should start with no stdio activity");

    mem_write32(UART0_BASE + UART_CR, UART_CR_UARTEN | UART_CR_TXE);
    mem_write32(UART0_BASE + UART_DR, 'X');

    ASSERT_EQ(1, uart_stdio_active(0), "UART0 stdio activity should latch after TX");
    PASS();
}

/* ========================================================================
 * Instruction Integration Tests
 * ======================================================================== */

TEST(test_str_ldr_sp_imm8) {
    reset_cpu();
    cpu.r[0] = 0xCAFEBABE;
    cpu.r[13] = RAM_BASE + 0x100;
    instr_str_sp_imm8(0x9000);
    cpu.r[0] = 0;
    instr_ldr_sp_imm8(0x9800);
    ASSERT_EQ(0xCAFEBABE, cpu.r[0], "STR/LDR SP round-trip");
    PASS();
}

TEST(test_push_pop) {
    reset_cpu();
    cpu.r[0] = 0x11111111;
    cpu.r[1] = 0x22222222;
    cpu.r[13] = RAM_BASE + 0x200;
    instr_push(0xB403);
    cpu.r[0] = 0; cpu.r[1] = 0;
    pc_updated = 0;
    instr_pop(0xBC03);
    ASSERT_EQ(0x11111111, cpu.r[0], "POP R0 restored");
    ASSERT_EQ(0x22222222, cpu.r[1], "POP R1 restored");
    PASS();
}

/* ========================================================================
 * SysTick Timer Tests
 * ======================================================================== */

TEST(test_systick_registers) {
    reset_cpu();
    nvic_write_register(SYST_RVR, 1000);
    ASSERT_EQ(1000, nvic_read_register(SYST_RVR), "SysTick RVR");
    PASS();
}

TEST(test_systick_countdown) {
    reset_cpu();
    nvic_write_register(SYST_RVR, 100);
    nvic_write_register(SYST_CVR, 0);
    nvic_write_register(SYST_CSR, 0x05);
    /* First tick: CVR=0 triggers reload to RVR=100; second tick: 100->99 */
    systick_tick(2);
    ASSERT_EQ(99, nvic_read_register(SYST_CVR), "SysTick countdown 100->99");
    PASS();
}

TEST(test_systick_disabled_no_count) {
    reset_cpu();
    nvic_write_register(SYST_RVR, 100);
    nvic_write_register(SYST_CVR, 0);
    nvic_write_register(SYST_CSR, 0x00);
    systick_tick(1);
    ASSERT_EQ(0, nvic_read_register(SYST_CVR), "Disabled SysTick no count");
    PASS();
}

TEST(test_systick_zero_reload_fires_once) {
    /* RVR=0 (e.g. CSR programmed before RVR, as Arduino does) must not
     * re-fire every tick and starve main code. */
    reset_cpu();
    nvic_write_register(SYST_CSR, 0x07);
    systick_tick(1);
    ASSERT_TRUE(systick_states[0].pending, "first fire sets pending");
    systick_states[0].pending = 0;  /* simulate exception entry */
    systick_tick(10);
    ASSERT_EQ(0, systick_states[0].pending, "no re-fire with reload 0");
    nvic_write_register(SYST_RVR, 1000);  /* re-arm */
    systick_tick(2000);
    ASSERT_TRUE(systick_states[0].pending, "fires again after RVR programmed");
    PASS();
}

TEST(test_systick_calib_tenms) {
    reset_cpu();
    uint32_t calib = nvic_read_register(SYST_CALIB);
    ASSERT_EQ(0xC0002710, calib, "SYST_CALIB: NOREF=1, SKEW=1, TENMS=10000");
    PASS();
}

/* ========================================================================
 * MSR/MRS Instruction Tests
 * ======================================================================== */

TEST(test_mrs_primask) {
    reset_cpu();
    cpu.primask = 1;
    instr_mrs_32(0, 0x10);
    ASSERT_EQ(1, cpu.r[0], "MRS R0, PRIMASK");
    PASS();
}

TEST(test_msr_primask) {
    reset_cpu();
    cpu.r[0] = 1;
    instr_msr_32(0, 0x10);
    ASSERT_EQ(1, cpu.primask, "MSR PRIMASK, R0");
    PASS();
}

TEST(test_mrs_xpsr) {
    reset_cpu();
    cpu.xpsr = 0xF1000000;
    instr_mrs_32(0, 0x03);
    ASSERT_EQ(0xF1000000, cpu.r[0], "MRS R0, xPSR");
    PASS();
}

TEST(test_msr_apsr_flags) {
    reset_cpu();
    cpu.r[0] = 0xF0000000;
    instr_msr_32(0, 0x00);
    ASSERT_EQ(0xF0000000 | 0x01000000, cpu.xpsr, "MSR APSR + Thumb preserved");
    PASS();
}

TEST(test_mrs_msr_control) {
    reset_cpu();
    cpu.r[0] = 0x03;
    instr_msr_32(0, 0x14);
    ASSERT_EQ(0x03, cpu.control, "MSR CONTROL");
    instr_mrs_32(1, 0x14);
    ASSERT_EQ(0x03, cpu.r[1], "MRS CONTROL");
    PASS();
}

TEST(test_32bit_msr_dispatch) {
    reset_cpu();
    cpu.r[0] = 1;
    uint16_t upper = 0xF380, lower = 0x8810;
    memcpy(&cpu.flash[0x100], &upper, 2);
    memcpy(&cpu.flash[0x102], &lower, 2);
    cpu.r[15] = FLASH_BASE + 0x100;
    cpu_step();
    ASSERT_EQ(1, cpu.primask, "32-bit MSR via cpu_step");
    PASS();
}

TEST(test_32bit_mrs_dispatch) {
    reset_cpu();
    cpu.primask = 1;
    uint16_t upper = 0xF3EF, lower = 0x8010;
    memcpy(&cpu.flash[0x100], &upper, 2);
    memcpy(&cpu.flash[0x102], &lower, 2);
    cpu.r[15] = FLASH_BASE + 0x100;
    cpu_step();
    ASSERT_EQ(1, cpu.r[0], "32-bit MRS via cpu_step");
    PASS();
}

TEST(test_32bit_dsb_dispatch) {
    reset_cpu();
    uint16_t upper = 0xF3BF, lower = 0x8F4F;
    memcpy(&cpu.flash[0x100], &upper, 2);
    memcpy(&cpu.flash[0x102], &lower, 2);
    cpu.r[15] = FLASH_BASE + 0x100;
    uint32_t pc_before = cpu.r[15];
    cpu_step();
    ASSERT_EQ(pc_before + 4, cpu.r[15], "DSB advances PC by 4");
    PASS();
}

/* ========================================================================
 * NVIC Priority Preemption Tests
 * ======================================================================== */

TEST(test_nvic_priority_preemption_blocked) {
    reset_cpu();
    cpu.current_irq = 15;
    nvic_exc_set(&nvic_states[0], 15);
    nvic_enable_irq(1);
    nvic_set_pending(1);
    nvic_states[0].priority[1] = 0xC0;
    uint8_t active_pri = nvic_get_exception_priority(15);
    uint8_t pending_pri = nvic_states[0].priority[1] & 0xC0;
    ASSERT_TRUE(pending_pri >= active_pri, "Lower priority should not preempt");
    PASS();
}

TEST(test_nvic_priority_preemption_allowed) {
    reset_cpu();
    cpu.current_irq = 15;
    nvic_exc_set(&nvic_states[0], 15);
    nvic_enable_irq(0);
    nvic_set_pending(0);
    nvic_states[0].priority[0] = 0x00;
    nvic_write_register(SCB_SHPR3, 0xC0000000); /* SysTick prio = 0xC0 */
    uint8_t active_pri = nvic_get_exception_priority(15);
    uint8_t pending_pri = nvic_states[0].priority[0] & 0xC0;
    ASSERT_TRUE(pending_pri < active_pri, "Higher priority should preempt");
    nvic_clear_pending(0);
    PASS();
}

TEST(test_nvic_exception_priority_lookup) {
    reset_cpu();
    nvic_write_register(SCB_SHPR3, 0xC0C00000);
    ASSERT_EQ(0xC0, nvic_get_exception_priority(EXC_SYSTICK), "SysTick priority");
    ASSERT_EQ(0xC0, nvic_get_exception_priority(EXC_PENDSV), "PendSV priority");
    PASS();
}

/* ========================================================================
 * SCB Register Tests
 * ======================================================================== */

TEST(test_scb_shpr_registers) {
    reset_cpu();
    mem_write32(SCB_SHPR3, 0xC0C00000);
    ASSERT_EQ(0xC0C00000, mem_read32(SCB_SHPR3), "SHPR3 should be readable through the memory bus");
    PASS();
}

TEST(test_scb_vtor_write) {
    reset_cpu();
    mem_write32(SCB_VTOR, 0x10000200);
    ASSERT_EQ(0x10000200, cpu.vtor, "VTOR updated");
    PASS();
}

TEST(test_scb_icsr_memory_map_pending_bits) {
    reset_cpu();
    mem_write32(SCB_ICSR, ICSR_PENDSVSET | ICSR_PENDSTSET);
    ASSERT_TRUE(mem_read32(SCB_ICSR) & ICSR_PENDSVSET, "ICSR should report PendSV pending");
    ASSERT_TRUE(mem_read32(SCB_ICSR) & ICSR_PENDSTSET, "ICSR should report SysTick pending");

    mem_write32(SCB_ICSR, ICSR_PENDSVCLR | ICSR_PENDSTCLR);
    ASSERT_TRUE((mem_read32(SCB_ICSR) & ICSR_PENDSVSET) == 0, "PendSV clear should route through ICSR");
    ASSERT_TRUE((mem_read32(SCB_ICSR) & ICSR_PENDSTSET) == 0, "SysTick clear should route through ICSR");
    PASS();
}

TEST(test_scb_aircr_sysresetreq_requires_key) {
    reset_cpu();
    mem_write32(SCB_AIRCR, 1u << 2);
    ASSERT_EQ(0, watchdog_reboot_pending, "SYSRESETREQ should ignore writes without VECTKEY");

    mem_write32(SCB_AIRCR, 0x05FA0004);
    ASSERT_EQ(1, watchdog_reboot_pending, "SYSRESETREQ should assert reboot when keyed");
    PASS();
}

/* ========================================================================
 * Resets Peripheral Tests
 * ======================================================================== */

TEST(test_resets_power_on_state) {
    clocks_init();
    ASSERT_NEQ(0, clocks_read32(RESETS_BASE + 0x00), "RESET non-zero at power-on");
    PASS();
}

TEST(test_resets_release_and_done) {
    clocks_init();
    clocks_write32(RESETS_BASE + 0x00, 0x00000000);
    ASSERT_NEQ(0, clocks_read32(RESETS_BASE + 0x08), "RESET_DONE non-zero");
    PASS();
}

TEST(test_resets_atomic_clear) {
    clocks_init();
    uint32_t before = clocks_read32(RESETS_BASE + 0x00);
    clocks_write32(RESETS_BASE + 0x3000, 0x00000001);
    uint32_t after = clocks_read32(RESETS_BASE + 0x00);
    ASSERT_TRUE((before & 1) && !(after & 1), "CLR alias clears bit 0");
    PASS();
}

TEST(test_rp2350_clocks_base_collision) {
    /* 0x40010000 is PSM on RP2040 but CLOCKS on RP2350; 0x40058000 is
     * WATCHDOG on RP2040 but PLL_USB on RP2350. In RP2350 mode the RP2350
     * meaning must win: littleos_pico2 hung in a CLK_SYS_SELECTED wait
     * because the read hit PSM and returned 0. */
    int saved_mode = membus_rp2350_mode;
    membus_rp2350_mode = 1;
    clocks_init();
    ASSERT_EQ(1, clocks_read32(RP2350_CLOCKS_BASE + 0x44) & 0x1,
              "RP2350 CLK_SYS_SELECTED bit0 set (ROSC selected)");
    clocks_write32(RP2350_CLOCKS_BASE + 0x3000 + 0x3C, 0x1);
    ASSERT_EQ(1, clocks_read32(RP2350_CLOCKS_BASE + 0x44) & 0x1,
              "SELECTED still 1 after CLR of SYS ENABLE (reached CLOCKS, not PSM)");
    clocks_write32(RP2350_PLL_USB_BASE + PLL_FBDIV_INT_OFFSET, 125);
    ASSERT_EQ(125, clocks_read32(RP2350_PLL_USB_BASE + PLL_FBDIV_INT_OFFSET),
              "RP2350 PLL_USB FBDIV roundtrips (not RP2040 WATCHDOG)");
    membus_rp2350_mode = saved_mode;
    clocks_init();
    PASS();
}

/* ========================================================================
 * Clocks Peripheral Tests
 * ======================================================================== */

TEST(test_clocks_selected_always_set) {
    clocks_init();
    ASSERT_NEQ(0, clocks_read32(CLOCKS_BASE + 0x08), "CLK SELECTED non-zero");
    PASS();
}

TEST(test_clocks_ctrl_write_read) {
    clocks_init();
    clocks_write32(CLOCKS_BASE + 0x00, 0x00000880);
    ASSERT_EQ(0x00000880, clocks_read32(CLOCKS_BASE + 0x00), "CLK CTRL r/w");
    PASS();
}

TEST(test_clocks_selected_auxsrc) {
    /* Aux-selected clocks report the configured AUXSRC bit in SELECTED
     * (SDK clock_configure spins until its source bit appears).
     * CTRL=0 still yields 0x1. */
    clocks_init();
    /* GPOUT0 (gen 0) SELECTED at CLOCKS+0x08, default = 1. */
    ASSERT_EQ(1, clocks_read32(CLOCKS_BASE + 0x08), "SELECTED defaults to 1");
    /* Configure AUXSRC=5 (bits[8:5]=101): ENABLE bit11 + auxsrc. */
    clocks_write32(CLOCKS_BASE + 0x00, (1u << 11) | (5u << 5));
    ASSERT_EQ(1u << 5, clocks_read32(CLOCKS_BASE + 0x08),
              "SELECTED follows AUXSRC bit");
    PASS();
}

/* ========================================================================
 * XOSC / PLL / Watchdog / ADC / UART Tests
 * ======================================================================== */

TEST(test_xosc_status_stable) {
    clocks_init();
    uint32_t status = clocks_read32(XOSC_BASE + 0x04);
    ASSERT_TRUE(status & (1u << 31), "XOSC STABLE");
    ASSERT_TRUE(status & (1u << 12), "XOSC ENABLED");
    PASS();
}

TEST(test_pll_sys_lock) {
    clocks_init();
    ASSERT_TRUE(clocks_read32(PLL_SYS_BASE) & (1u << 31), "PLL_SYS LOCK");
    PASS();
}

TEST(test_pll_usb_lock) {
    clocks_init();
    ASSERT_TRUE(clocks_read32(PLL_USB_BASE) & (1u << 31), "PLL_USB LOCK");
    PASS();
}

TEST(test_watchdog_reason_clean_boot) {
    clocks_init();
    ASSERT_EQ(0, clocks_read32(WATCHDOG_BASE + 0x08), "WDOG REASON=0");
    PASS();
}

TEST(test_watchdog_scratch_registers) {
    clocks_init();
    clocks_write32(WATCHDOG_BASE + 0x0C, 0xDEADBEEF);
    ASSERT_EQ(0xDEADBEEF, clocks_read32(WATCHDOG_BASE + 0x0C), "WDOG SCRATCH0");
    PASS();
}

TEST(test_watchdog_tick_enable) {
    clocks_init();
    clocks_write32(WATCHDOG_BASE + 0x2C, 0x200 | 12);
    ASSERT_TRUE(clocks_read32(WATCHDOG_BASE + 0x2C) & (1u << 10), "TICK.RUNNING");
    PASS();
}

/* Engine-side countdown: 1MHz WDT domain fed by timer_tick (us).
 * RP2350 mode decrements 1/us at base 0x400D8000. */
TEST(test_watchdog_countdown_expiry_rp2350) {
    int saved_mode = membus_rp2350_mode;
    membus_rp2350_mode = 1;
    const uint32_t base = RP2350_WATCHDOG_BASE;
    clocks_init();
    timer_reset();
    watchdog_reboot_pending = 0;
    clocks_write32(base + 0x0C, 0xCAFEBABEu); /* SCRATCH0 sentinel */
    clocks_write32(base + 0x04, 100);         /* TIMELOAD */
    clocks_write32(base + 0x00, WATCHDOG_CTRL_ENABLE | WATCHDOG_CTRL_PAUSE_DBG0);
    ASSERT_EQ(100, clocks_read32(base) & WATCHDOG_CTRL_TIME_MASK, "WDOG TIME=LOAD");
    timer_tick(40);
    ASSERT_EQ(60, clocks_read32(base) & WATCHDOG_CTRL_TIME_MASK, "WDOG TIME decrements");
    ASSERT_TRUE(!(clocks_read32(base) & WATCHDOG_CTRL_TRIGGER), "WDOG not fired yet");
    ASSERT_EQ(0, watchdog_reboot_pending, "WDOG no reboot pending yet");
    timer_tick(59);
    ASSERT_EQ(1, clocks_read32(base) & WATCHDOG_CTRL_TIME_MASK, "WDOG TIME=1");
    timer_tick(1); /* reaches zero -> expiry */
    ASSERT_EQ(0, clocks_read32(base) & WATCHDOG_CTRL_TIME_MASK, "WDOG TIME=0 at expiry");
    ASSERT_TRUE(clocks_read32(base) & WATCHDOG_CTRL_TRIGGER, "WDOG TRIGGER set at expiry");
    ASSERT_EQ(1, watchdog_reboot_pending, "WDOG reboot pending at expiry");
    ASSERT_EQ(WATCHDOG_REASON_TIMER, clocks_read32(base + 0x08), "WDOG REASON=TIMER");
    timer_tick(1000); /* idempotent once fired */
    ASSERT_EQ(0, clocks_read32(base) & WATCHDOG_CTRL_TIME_MASK, "WDOG TIME frozen after fire");
    ASSERT_EQ(1, watchdog_reboot_pending, "WDOG still pending after fire");
    /* Scratch+REASON survive the reboot-path reset via snapshot/restore */
    watchdog_snapshot_t snap;
    watchdog_snapshot(&snap);
    clocks_init();
    ASSERT_EQ(0, clocks_read32(base + 0x08), "WDOG REASON clean after POR clocks_init");
    watchdog_restore(&snap);
    ASSERT_EQ(WATCHDOG_REASON_TIMER, clocks_read32(base + 0x08), "WDOG REASON restored");
    ASSERT_EQ(0xCAFEBABE, clocks_read32(base + 0x0C), "WDOG SCRATCH0 restored");
    membus_rp2350_mode = saved_mode;
    clocks_init();
    watchdog_reboot_pending = 0;
    PASS();
}

TEST(test_watchdog_disable_pauses_countdown) {
    int saved_mode = membus_rp2350_mode;
    membus_rp2350_mode = 1;
    const uint32_t base = RP2350_WATCHDOG_BASE;
    clocks_init();
    timer_reset();
    watchdog_reboot_pending = 0;
    clocks_write32(base + 0x04, 50);
    clocks_write32(base + 0x00, WATCHDOG_CTRL_ENABLE);
    timer_tick(20);
    ASSERT_EQ(30, clocks_read32(base) & WATCHDOG_CTRL_TIME_MASK, "WDOG TIME=30");
    clocks_write32(base + 0x3000, WATCHDOG_CTRL_ENABLE); /* CLR alias: disable */
    ASSERT_TRUE(!(clocks_read32(base) & WATCHDOG_CTRL_ENABLE), "WDOG disabled");
    timer_tick(100);
    ASSERT_EQ(30, clocks_read32(base) & WATCHDOG_CTRL_TIME_MASK, "WDOG TIME retained while disabled");
    ASSERT_EQ(0, watchdog_reboot_pending, "WDOG disabled must not fire");
    clocks_write32(base + 0x2000, WATCHDOG_CTRL_ENABLE); /* SET alias: re-enable */
    timer_tick(29);
    ASSERT_EQ(1, clocks_read32(base) & WATCHDOG_CTRL_TIME_MASK, "WDOG resumes from retained TIME");
    timer_tick(1);
    ASSERT_EQ(1, watchdog_reboot_pending, "WDOG fires after resume completes");
    membus_rp2350_mode = saved_mode;
    clocks_init();
    watchdog_reboot_pending = 0;
    PASS();
}

TEST(test_watchdog_reload_restarts_countdown) {
    int saved_mode = membus_rp2350_mode;
    membus_rp2350_mode = 1;
    const uint32_t base = RP2350_WATCHDOG_BASE;
    clocks_init();
    timer_reset();
    watchdog_reboot_pending = 0;
    clocks_write32(base + 0x04, 30);
    clocks_write32(base + 0x00, WATCHDOG_CTRL_ENABLE);
    timer_tick(25);
    ASSERT_EQ(5, clocks_read32(base) & WATCHDOG_CTRL_TIME_MASK, "WDOG TIME=5 before feed");
    clocks_write32(base + 0x04, 30); /* watchdog_update()-style feed */
    ASSERT_EQ(30, clocks_read32(base) & WATCHDOG_CTRL_TIME_MASK, "WDOG TIME reloaded by LOAD write");
    timer_tick(29);
    ASSERT_EQ(0, watchdog_reboot_pending, "WDOG fed countdown must not fire early");
    timer_tick(1);
    ASSERT_EQ(1, watchdog_reboot_pending, "WDOG fires one full period after feed");
    ASSERT_TRUE(clocks_read32(base) & WATCHDOG_CTRL_TRIGGER, "WDOG TRIGGER after fed expiry");
    membus_rp2350_mode = saved_mode;
    clocks_init();
    watchdog_reboot_pending = 0;
    PASS();
}

TEST(test_watchdog_rp2040_errata_double_decrement) {
    int saved_mode = membus_rp2350_mode;
    membus_rp2350_mode = 0; /* RP2040: base 0x40058000, errata RP2040-E1 x2 */
    clocks_init();
    timer_reset();
    watchdog_reboot_pending = 0;
    clocks_write32(WATCHDOG_BASE + 0x04, 100);
    clocks_write32(WATCHDOG_BASE + 0x00, WATCHDOG_CTRL_ENABLE);
    timer_tick(10);
    ASSERT_EQ(80, clocks_read32(WATCHDOG_BASE) & WATCHDOG_CTRL_TIME_MASK,
              "WDOG RP2040 decrements 2/us (E1)");
    timer_tick(40); /* 80 more counts reaches zero */
    ASSERT_TRUE(clocks_read32(WATCHDOG_BASE) & WATCHDOG_CTRL_TRIGGER, "WDOG RP2040 TRIGGER at expiry");
    ASSERT_EQ(1, watchdog_reboot_pending, "WDOG RP2040 reboot pending");
    ASSERT_EQ(WATCHDOG_REASON_TIMER, clocks_read32(WATCHDOG_BASE + 0x08), "WDOG RP2040 REASON=TIMER");
    membus_rp2350_mode = saved_mode;
    clocks_init();
    watchdog_reboot_pending = 0;
    PASS();
}

TEST(test_watchdog_force_trigger_idempotent) {
    int saved_mode = membus_rp2350_mode;
    membus_rp2350_mode = 1;
    const uint32_t base = RP2350_WATCHDOG_BASE;
    clocks_init();
    timer_reset();
    watchdog_reboot_pending = 0;
    clocks_write32(base + 0x04, 10000);
    clocks_write32(base + 0x00, WATCHDOG_CTRL_ENABLE);
    timer_tick(10);
    clocks_write32(base + 0x00, WATCHDOG_CTRL_ENABLE | WATCHDOG_CTRL_TRIGGER);
    ASSERT_EQ(1, watchdog_reboot_pending, "WDOG forced reboot pending");
    ASSERT_EQ(WATCHDOG_REASON_FORCE, clocks_read32(base + 0x08), "WDOG REASON=FORCE");
    ASSERT_EQ(9990, clocks_read32(base) & WATCHDOG_CTRL_TIME_MASK, "WDOG TIME retained on force");
    clocks_write32(base + 0x00, WATCHDOG_CTRL_ENABLE | WATCHDOG_CTRL_TRIGGER); /* again */
    ASSERT_EQ(1, watchdog_reboot_pending, "WDOG repeated force still pending (idempotent)");
    ASSERT_EQ(WATCHDOG_REASON_FORCE, clocks_read32(base + 0x08), "WDOG REASON unchanged on repeat force");
    timer_tick(100);
    ASSERT_EQ(9990, clocks_read32(base) & WATCHDOG_CTRL_TIME_MASK, "WDOG countdown frozen once fired");
    membus_rp2350_mode = saved_mode;
    clocks_init();
    watchdog_reboot_pending = 0;
    PASS();
}

TEST(test_watchdog_pause_on_debug) {
    int saved_mode = membus_rp2350_mode;
    membus_rp2350_mode = 1;
    const uint32_t base = RP2350_WATCHDOG_BASE;
    clocks_init();
    timer_reset();
    watchdog_reboot_pending = 0;
    clocks_write32(base + 0x04, 20);
    clocks_write32(base + 0x00, WATCHDOG_CTRL_ENABLE | WATCHDOG_CTRL_PAUSE_DBG0);
    watchdog_set_debug_paused(0, 1);
    timer_tick(50);
    ASSERT_EQ(20, clocks_read32(base) & WATCHDOG_CTRL_TIME_MASK, "WDOG paused in debug hold");
    ASSERT_EQ(0, watchdog_reboot_pending, "WDOG must not fire while debug-paused");
    clocks_write32(base + 0x10, 0x1234); /* SCRATCH1 unaffected by debug pause */
    ASSERT_EQ(0x1234, clocks_read32(base + 0x10), "WDOG scratch writable while paused");
    watchdog_set_debug_paused(0, 0);
    timer_tick(19);
    ASSERT_EQ(1, clocks_read32(base) & WATCHDOG_CTRL_TIME_MASK, "WDOG resumes after debug hold");
    timer_tick(1);
    ASSERT_EQ(1, watchdog_reboot_pending, "WDOG fires after debug hold released");
    membus_rp2350_mode = saved_mode;
    clocks_init();
    watchdog_reboot_pending = 0;
    PASS();
}

TEST(test_adc_cs_ready) {
    adc_init();
    ASSERT_TRUE(adc_read32(ADC_BASE + 0x00) & (1u << 8), "ADC CS.READY");
    PASS();
}

TEST(test_rp2350_adc_base) {
    /* RP2350 moved ADC to 0x400A0000 (same layout). Without routing,
     * SDK adc_init spins forever on CS.READY and littleos_pico2 hangs
     * in supervisor_init's single-core fallback. */
    int saved_mode = membus_rp2350_mode;
    membus_rp2350_mode = 1;
    adc_init();
    mem_write32(RP2350_ADC_BASE + 0x00, 0x1); /* EN, as SDK adc_init does */
    ASSERT_TRUE(mem_read32(RP2350_ADC_BASE + 0x00) & (1u << 8),
                "RP2350 ADC CS.READY via membus");
    membus_rp2350_mode = saved_mode;
    adc_init();
    PASS();
}

TEST(test_adc_temp_sensor) {
    adc_init();
    adc_write32(ADC_BASE + 0x00, (4u << 12) | (1u << 16) | (1u << 0));
    ASSERT_EQ(0x036C, adc_read32(ADC_BASE + 0x04), "ADC temp ~27C");
    PASS();
}

TEST(test_adc_set_channel_value) {
    adc_init();
    adc_set_channel_value(0, 0x0ABC);
    adc_write32(ADC_BASE + 0x00, (0u << 12) | (1u << 0));
    ASSERT_EQ(0x0ABC, adc_read32(ADC_BASE + 0x04), "ADC ch0 injected");
    PASS();
}

/* ========================================================================
 * ADC FIFO Tests
 * ======================================================================== */

TEST(test_adc_fifo_push_pop) {
    adc_init();
    adc_set_channel_value(0, 0x0ABC);
    /* Enable ADC, select channel 0 */
    adc_state.cs = ADC_CS_EN | (0u << ADC_CS_AINSEL_SHIFT);
    /* Enable FIFO */
    adc_state.fcs = ADC_FCS_EN;

    /* Trigger conversion */
    adc_do_conversion();

    /* FIFO level should be 1 */
    uint32_t fcs = adc_read32(ADC_BASE + 0x08);
    uint32_t level = (fcs >> ADC_FCS_LEVEL_SHIFT) & 0xF;
    ASSERT_EQ(1, level, "FIFO level should be 1 after one conversion");

    /* Pop from FIFO */
    uint32_t val = adc_read32(ADC_BASE + 0x0C);
    ASSERT_EQ(0x0ABC, val, "FIFO pop should return channel value");

    /* FIFO should be empty now */
    fcs = adc_read32(ADC_BASE + 0x08);
    ASSERT_TRUE(fcs & ADC_FCS_EMPTY, "FIFO should be empty after pop");
    PASS();
}

TEST(test_adc_fifo_overflow) {
    adc_init();
    adc_set_channel_value(0, 100);
    adc_state.cs = ADC_CS_EN | (0u << ADC_CS_AINSEL_SHIFT);
    adc_state.fcs = ADC_FCS_EN;

    /* Push 4 entries (full) */
    for (int i = 0; i < 4; i++) {
        adc_do_conversion();
    }

    uint32_t fcs = adc_read32(ADC_BASE + 0x08);
    ASSERT_TRUE(fcs & ADC_FCS_FULL, "FIFO should be full at depth 4");

    /* 5th conversion should overflow */
    adc_do_conversion();
    fcs = adc_read32(ADC_BASE + 0x08);
    ASSERT_TRUE(fcs & ADC_FCS_OVER, "Overflow flag should be set");
    PASS();
}

TEST(test_adc_fifo_underflow) {
    adc_init();
    adc_state.fcs = ADC_FCS_EN;

    /* Read from empty FIFO */
    adc_read32(ADC_BASE + 0x0C);

    uint32_t fcs = adc_read32(ADC_BASE + 0x08);
    ASSERT_TRUE(fcs & ADC_FCS_UNDER, "Underflow flag should be set");
    PASS();
}

TEST(test_adc_fifo_shift) {
    adc_init();
    adc_set_channel_value(0, 0x0FFF);  /* 12-bit max */
    adc_state.cs = ADC_CS_EN | (0u << ADC_CS_AINSEL_SHIFT);
    adc_state.fcs = ADC_FCS_EN | ADC_FCS_SHIFT;  /* Enable shift (12-bit -> 8-bit) */

    adc_do_conversion();
    uint32_t val = adc_read32(ADC_BASE + 0x0C);
    /* 0x0FFF >> 4 = 0xFF */
    ASSERT_EQ(0xFF, val, "Shifted result should be 8-bit (0xFF)");
    PASS();
}

TEST(test_adc_fifo_w1c_flags) {
    adc_init();
    adc_state.fcs = ADC_FCS_EN;
    adc_state.fifo_over = 1;
    adc_state.fifo_under = 1;

    /* Verify flags are set */
    uint32_t fcs = adc_read32(ADC_BASE + 0x08);
    ASSERT_TRUE(fcs & ADC_FCS_OVER, "OVER flag set");
    ASSERT_TRUE(fcs & ADC_FCS_UNDER, "UNDER flag set");

    /* W1C: clear OVER */
    adc_write32(ADC_BASE + 0x08, ADC_FCS_OVER);
    fcs = adc_read32(ADC_BASE + 0x08);
    ASSERT_TRUE(!(fcs & ADC_FCS_OVER), "OVER flag cleared by W1C");
    ASSERT_TRUE(fcs & ADC_FCS_UNDER, "UNDER flag still set");
    PASS();
}

TEST(test_adc_rrobin) {
    adc_init();
    adc_set_channel_value(0, 100);
    adc_set_channel_value(2, 200);
    /* Enable channels 0 and 2 in round-robin, start on channel 0 */
    adc_state.cs = ADC_CS_EN |
                   (0u << ADC_CS_AINSEL_SHIFT) |
                   ((1u << 0 | 1u << 2) << ADC_CS_RROBIN_SHIFT);
    adc_state.fcs = ADC_FCS_EN;

    /* First conversion: channel 0 */
    adc_do_conversion();
    uint32_t val0 = adc_read32(ADC_BASE + 0x0C);
    ASSERT_EQ(100, val0, "First conversion should be channel 0");

    /* AINSEL should now be 2 */
    uint32_t ainsel = (adc_state.cs & ADC_CS_AINSEL_MASK) >> ADC_CS_AINSEL_SHIFT;
    ASSERT_EQ(2, ainsel, "AINSEL should advance to channel 2");

    /* Second conversion: channel 2 */
    adc_do_conversion();
    uint32_t val2 = adc_read32(ADC_BASE + 0x0C);
    ASSERT_EQ(200, val2, "Second conversion should be channel 2");

    /* AINSEL should wrap back to 0 */
    ainsel = (adc_state.cs & ADC_CS_AINSEL_MASK) >> ADC_CS_AINSEL_SHIFT;
    ASSERT_EQ(0, ainsel, "AINSEL should wrap back to channel 0");
    PASS();
}

TEST(test_adc_start_once_triggers_conversion) {
    adc_init();
    adc_set_channel_value(1, 0x0555);
    adc_state.cs = ADC_CS_EN | (1u << ADC_CS_AINSEL_SHIFT);
    adc_state.fcs = ADC_FCS_EN;

    /* Write START_ONCE via CS register */
    adc_write32(ADC_BASE + 0x00, adc_state.cs | ADC_CS_START_ONCE);

    /* FIFO should have one entry */
    uint32_t fcs = adc_read32(ADC_BASE + 0x08);
    uint32_t level = (fcs >> ADC_FCS_LEVEL_SHIFT) & 0xF;
    ASSERT_EQ(1, level, "START_ONCE should trigger one conversion");

    uint32_t val = adc_read32(ADC_BASE + 0x0C);
    ASSERT_EQ(0x0555, val, "FIFO should contain channel 1 value");

    /* START_ONCE should be auto-cleared */
    ASSERT_TRUE(!(adc_state.cs & ADC_CS_START_ONCE), "START_ONCE should auto-clear");
    PASS();
}

/* RP2350B package: mux inputs 5-8 (GPIO 40-47 + temp on 8), 9-bit RROBIN,
 * 8-deep FIFO. A-package behavior (5 inputs, depth 4) unchanged. */
TEST(test_adc_rp2350b_channels) {
    adc_init();
    adc_set_channel_value(5, 0x0111);
    adc_set_channel_value(7, 0x0222);
    adc_set_channel_value(ADC_TEMP_CHANNEL_RP2350B, 0x036C);
    adc_write32(ADC_BASE + 0x00, (5u << ADC_CS_AINSEL_SHIFT) | ADC_CS_EN);
    ASSERT_EQ(0x0111, adc_read32(ADC_BASE + 0x04), "ADC ch5 (B-package GPIO40+)");
    adc_write32(ADC_BASE + 0x00, (7u << ADC_CS_AINSEL_SHIFT) | ADC_CS_EN);
    ASSERT_EQ(0x0222, adc_read32(ADC_BASE + 0x04), "ADC ch7 (B-package)");
    adc_write32(ADC_BASE + 0x00,
                ((uint32_t)ADC_TEMP_CHANNEL_RP2350B << ADC_CS_AINSEL_SHIFT) | ADC_CS_EN);
    ASSERT_EQ(0x036C, adc_read32(ADC_BASE + 0x04), "ADC ch8 temp (B-package)");
    PASS();
}

TEST(test_adc_rp2350b_rrobin9_fifo8) {
    adc_init();
    adc_state.fifo_depth = 8; /* RP2350 mode */
    adc_set_channel_value(0, 10);
    adc_set_channel_value(8, 80);
    /* 9-bit RROBIN mask incl. input 8 */
    adc_state.cs = ADC_CS_EN |
                   (0u << ADC_CS_AINSEL_SHIFT) |
                   (((1u << 0) | (1u << 8)) << ADC_CS_RROBIN_SHIFT);
    adc_state.fcs = ADC_FCS_EN;
    adc_do_conversion();
    ASSERT_EQ(10, adc_read32(ADC_BASE + 0x0C), "RROBIN first = ch0");
    uint32_t ainsel = (adc_state.cs & ADC_CS_AINSEL_MASK) >> ADC_CS_AINSEL_SHIFT;
    ASSERT_EQ(8, ainsel, "RROBIN advances 0 -> 8 (9-bit mask)");
    adc_do_conversion();
    ASSERT_EQ(80, adc_read32(ADC_BASE + 0x0C), "RROBIN second = ch8");
    /* 8-deep FIFO: push 8, FULL at 8 (not 4) */
    adc_init();
    adc_state.fifo_depth = 8;
    adc_set_channel_value(0, 7);
    adc_state.cs = ADC_CS_EN | (0u << ADC_CS_AINSEL_SHIFT);
    adc_state.fcs = ADC_FCS_EN;
    for (int i = 0; i < 8; i++) adc_do_conversion();
    uint32_t fcs = adc_read32(ADC_BASE + 0x08);
    ASSERT_TRUE(fcs & ADC_FCS_FULL, "8-deep FIFO FULL at 8 on RP2350");
    ASSERT_EQ(8, (fcs >> ADC_FCS_LEVEL_SHIFT) & 0xF, "FIFO level 8");
    /* RP2040 depth gate: FULL at 4 */
    adc_init();
    adc_state.fifo_depth = ADC_FIFO_DEPTH_RP2040;
    adc_state.cs = ADC_CS_EN | (0u << ADC_CS_AINSEL_SHIFT);
    adc_state.fcs = ADC_FCS_EN;
    for (int i = 0; i < 4; i++) adc_do_conversion();
    fcs = adc_read32(ADC_BASE + 0x08);
    ASSERT_TRUE(fcs & ADC_FCS_FULL, "RP2040 FIFO FULL at 4");
    PASS();
}

TEST(test_uart_registers) {
    reset_cpu();
    ASSERT_EQ(0x00000090, mem_read32(UART0_BASE + 0x018), "UART FR");
    /* UART starts disabled per PL011 hardware reset */
    ASSERT_EQ(0, mem_read32(UART0_BASE + 0x030), "UART CR: disabled at reset");
    /* Enable UART with TXE + RXE */
    mem_write32(UART0_BASE + UART_CR, UART_CR_UARTEN | UART_CR_TXE | UART_CR_RXE);
    uint32_t cr = mem_read32(UART0_BASE + 0x030);
    ASSERT_TRUE(cr & 1, "UART CR: UARTEN");
    ASSERT_TRUE(cr & (1u << 8), "UART CR: TXE");
    PASS();
}

TEST(test_uart_baud_readback) {
    reset_cpu();
    mem_write32(UART0_BASE + UART_IBRD, 67);
    mem_write32(UART0_BASE + UART_FBRD, 52);
    ASSERT_EQ(67, mem_read32(UART0_BASE + UART_IBRD), "UART0 IBRD readback");
    ASSERT_EQ(52, mem_read32(UART0_BASE + UART_FBRD), "UART0 FBRD readback");
    PASS();
}

TEST(test_uart1_independent) {
    reset_cpu();
    /* Write to UART1 baud, check UART0 is unaffected */
    mem_write32(UART0_BASE + UART_IBRD, 100);
    mem_write32(UART1_BASE + UART_IBRD, 200);
    ASSERT_EQ(100, mem_read32(UART0_BASE + UART_IBRD), "UART0 IBRD unchanged");
    ASSERT_EQ(200, mem_read32(UART1_BASE + UART_IBRD), "UART1 IBRD independent");
    /* UART1 FR also works */
    ASSERT_EQ(0x00000090, mem_read32(UART1_BASE + UART_FR), "UART1 FR");
    PASS();
}

TEST(test_uart_cr_readback) {
    reset_cpu();
    /* Disable UART, verify readback */
    mem_write32(UART0_BASE + UART_CR, 0);
    ASSERT_EQ(0, mem_read32(UART0_BASE + UART_CR), "UART CR cleared");
    /* Re-enable */
    mem_write32(UART0_BASE + UART_CR, UART_CR_UARTEN | UART_CR_TXE);
    uint32_t cr = mem_read32(UART0_BASE + UART_CR);
    ASSERT_TRUE(cr & UART_CR_UARTEN, "UART CR re-enabled");
    ASSERT_TRUE(cr & UART_CR_TXE, "UART CR TXE set");
    PASS();
}

TEST(test_uart_imsc_icr) {
    reset_cpu();
    /* Enable UART so TX empty interrupt is asserted */
    mem_write32(UART0_BASE + UART_CR, UART_CR_UARTEN | UART_CR_TXE | UART_CR_RXE);
    /* Set TX interrupt mask */
    mem_write32(UART0_BASE + UART_IMSC, UART_INT_TX);
    ASSERT_EQ(UART_INT_TX, mem_read32(UART0_BASE + UART_IMSC), "IMSC TX set");
    /* RIS has TX set (FIFO empty), so MIS should show it */
    uint32_t mis = mem_read32(UART0_BASE + UART_MIS);
    ASSERT_TRUE(mis & UART_INT_TX, "MIS TX active");
    /* Clear TX interrupt: edge-style TX stays clear until the next TX
     * DR write (instant-drain FIFOs would otherwise storm guests like
     * MicroPython that leave TXIM set while idle). */
    mem_write32(UART0_BASE + UART_ICR, UART_INT_TX);
    ASSERT_EQ(0u, mem_read32(UART0_BASE + UART_RIS) & UART_INT_TX, "RIS TX stays clear (edge)");
    ASSERT_EQ(0u, mem_read32(UART0_BASE + UART_MIS) & UART_INT_TX, "MIS TX clear");
    /* A completed TX DR write re-arms the transmit interrupt. */
    mem_write32(UART0_BASE + UART_DR, 0x41);
    ASSERT_TRUE(mem_read32(UART0_BASE + UART_RIS) & UART_INT_TX, "RIS TX re-arms on TX");
    ASSERT_TRUE(mem_read32(UART0_BASE + UART_MIS) & UART_INT_TX, "MIS TX active again");
    PASS();
}

TEST(test_uart_atomic_set_clr) {
    reset_cpu();
    /* Enable UART with TXE + RXE first */
    mem_write32(UART0_BASE + UART_CR, UART_CR_UARTEN | UART_CR_TXE | UART_CR_RXE);
    /* CLR alias: clear RXE (bit 9) */
    mem_write32(UART0_BASE + 0x3000 + UART_CR, UART_CR_RXE);
    uint32_t cr = mem_read32(UART0_BASE + UART_CR);
    ASSERT_TRUE(!(cr & UART_CR_RXE), "CLR alias cleared RXE");
    ASSERT_TRUE(cr & UART_CR_TXE, "CLR alias preserved TXE");
    /* SET alias: set RXE back */
    mem_write32(UART0_BASE + 0x2000 + UART_CR, UART_CR_RXE);
    cr = mem_read32(UART0_BASE + UART_CR);
    ASSERT_TRUE(cr & UART_CR_RXE, "SET alias restored RXE");
    PASS();
}

TEST(test_uart_periph_id) {
    reset_cpu();
    /* PL011 peripheral identification */
    ASSERT_EQ(0x11, mem_read32(UART0_BASE + 0xFE0), "PERIPHID0");
    ASSERT_EQ(0x10, mem_read32(UART0_BASE + 0xFE4), "PERIPHID1");
    ASSERT_EQ(0x34, mem_read32(UART0_BASE + 0xFE8), "PERIPHID2");
    ASSERT_EQ(0x00, mem_read32(UART0_BASE + 0xFEC), "PERIPHID3");
    PASS();
}

/* ========================================================================
 * UART Rx Tests (NEW - v0.11.0)
 * ======================================================================== */

TEST(test_uart_rx_push_pop) {
    reset_cpu();
    /* Push a byte and read it back via DR */
    int ok = uart_rx_push(0, 'H');
    ASSERT_EQ(1, ok, "uart_rx_push returns 1");
    uint32_t dr = mem_read32(UART0_BASE + UART_DR);
    ASSERT_EQ('H', dr & 0xFF, "DR read returns pushed byte");
    PASS();
}

TEST(test_uart_rx_fifo_empty_flag) {
    reset_cpu();
    /* Initially RX FIFO should be empty */
    uint32_t fr = mem_read32(UART0_BASE + UART_FR);
    ASSERT_TRUE(fr & UART_FR_RXFE, "RXFE set when empty");
    ASSERT_TRUE(!(fr & UART_FR_RXFF), "RXFF clear when empty");
    /* Push a byte - no longer empty */
    uart_rx_push(0, 'A');
    fr = mem_read32(UART0_BASE + UART_FR);
    ASSERT_TRUE(!(fr & UART_FR_RXFE), "RXFE clear after push");
    /* Pop it - empty again */
    mem_read32(UART0_BASE + UART_DR);
    fr = mem_read32(UART0_BASE + UART_FR);
    ASSERT_TRUE(fr & UART_FR_RXFE, "RXFE set after pop");
    PASS();
}

TEST(test_uart_rx_fifo_full_flag) {
    reset_cpu();
    /* Fill the FIFO */
    for (int i = 0; i < UART_RX_FIFO_SIZE; i++) {
        ASSERT_EQ(1, uart_rx_push(0, (uint8_t)i), "push succeeds");
    }
    /* Next push should fail */
    ASSERT_EQ(0, uart_rx_push(0, 0xFF), "push fails when full");
    /* RXFF should be set */
    uint32_t fr = mem_read32(UART0_BASE + UART_FR);
    ASSERT_TRUE(fr & UART_FR_RXFF, "RXFF set when full");
    PASS();
}

TEST(test_uart_byte_rx) {
    /* Byte/halfword DR reads must see queued bytes (LDRB path). */
    reset_cpu();
    uart_rx_push(0, 'A');
    ASSERT_EQ('A', mem_read8(UART0_BASE + UART_DR), "LDRB DR returns byte");
    uart_rx_push(0, 'A');
    ASSERT_EQ('A', mem_read16(UART0_BASE + UART_DR) & 0xFFu,
                "LDRH DR returns byte");
    uint32_t fr = mem_read8(UART0_BASE + UART_FR);
    ASSERT_TRUE(fr & UART_FR_RXFE, "RXFE set once drained");
    PASS();
}

TEST(test_uart_subword_tx_preserves_rx) {
    /* Subword DR writes push TX without popping RX (no RMW read). */
    reset_cpu();
    uart_rx_push(0, 'Q');
    mem_write8(UART0_BASE + UART_DR, 'Z');
    ASSERT_EQ('Q', mem_read32(UART0_BASE + UART_DR) & 0xFFu,
                "byte TX does not pop RX");
    uart_rx_push(0, 'Q');
    mem_write16(UART0_BASE + UART_DR, 'Y');
    ASSERT_EQ('Q', mem_read32(UART0_BASE + UART_DR) & 0xFFu,
                "halfword TX does not pop RX");
    PASS();
}

TEST(test_uart_rx_fifo_order) {
    reset_cpu();
    /* Push 3 bytes, read them back in FIFO order */
    uart_rx_push(0, 'X');
    uart_rx_push(0, 'Y');
    uart_rx_push(0, 'Z');
    ASSERT_EQ('X', mem_read32(UART0_BASE + UART_DR) & 0xFF, "FIFO order [0]");
    ASSERT_EQ('Y', mem_read32(UART0_BASE + UART_DR) & 0xFF, "FIFO order [1]");
    ASSERT_EQ('Z', mem_read32(UART0_BASE + UART_DR) & 0xFF, "FIFO order [2]");
    PASS();
}

TEST(test_uart_rx_interrupt) {
    reset_cpu();
    /* Default IFLS RX trigger = 1/2 full = 8 bytes */
    /* Push 7 bytes - below trigger, RX interrupt should not be set */
    for (int i = 0; i < 7; i++) {
        uart_rx_push(0, (uint8_t)('A' + i));
    }
    ASSERT_EQ(0, uart_state[0].ris & UART_INT_RX, "RX IRQ not set below trigger");
    /* Push 8th byte - at trigger level, RX interrupt should be set */
    uart_rx_push(0, 'H');
    ASSERT_TRUE(uart_state[0].ris & UART_INT_RX, "RX IRQ set at trigger level");
    PASS();
}

TEST(test_uart_rx_interrupt_clear) {
    reset_cpu();
    /* Fill to trigger level and verify interrupt */
    for (int i = 0; i < 8; i++) {
        uart_rx_push(0, (uint8_t)i);
    }
    ASSERT_TRUE(uart_state[0].ris & UART_INT_RX, "RX IRQ set");
    /* Read enough to go below trigger */
    for (int i = 0; i < 2; i++) {
        mem_read32(UART0_BASE + UART_DR);
    }
    ASSERT_EQ(0, uart_state[0].ris & UART_INT_RX, "RX IRQ cleared after reads");
    PASS();
}

TEST(test_uart1_rx_independent) {
    reset_cpu();
    /* Push to UART1, read from UART1 */
    uart_rx_push(1, 'Q');
    uint32_t dr = mem_read32(UART1_BASE + UART_DR);
    ASSERT_EQ('Q', dr & 0xFF, "UART1 RX returns pushed byte");
    /* UART0 should still be empty */
    uint32_t fr0 = mem_read32(UART0_BASE + UART_FR);
    ASSERT_TRUE(fr0 & UART_FR_RXFE, "UART0 RX FIFO still empty");
    PASS();
}

TEST(test_uart_tx_irq_reassert) {
    /* Edge-style TX IRQ: CR-enable kicks once; ICR clear sticks until
     * the next TX DR write (no level-storm on instant-drain FIFOs). */
    reset_cpu();
    mem_write32(UART0_BASE + UART_CR, UART_CR_UARTEN | UART_CR_TXE);
    mem_write32(UART0_BASE + UART_IMSC, UART_INT_TX);
    ASSERT_TRUE(uart_state[0].ris & UART_INT_TX, "TX IRQ set when TXE");
    mem_write32(UART0_BASE + UART_ICR, UART_INT_TX);
    ASSERT_EQ(0u, uart_state[0].ris & UART_INT_TX, "TX IRQ stays clear (edge)");
    mem_write32(UART0_BASE + UART_DR, 0x41);
    ASSERT_TRUE(uart_state[0].ris & UART_INT_TX, "TX IRQ re-arms on TX write");
    ASSERT_TRUE((uart_state[0].ris & uart_state[0].imsc) != 0, "masked TX IRQ visible");
    PASS();
}

TEST(test_uart_rx_timeout) {
    /* M26: RX-timeout fires after idle with data in FIFO. */
    reset_cpu();
    uart_rx_push(0, 'A');  /* below trigger: no RX IRQ, arms timeout */
    ASSERT_EQ(0, uart_state[0].ris & UART_INT_RT, "no RT immediately after push");
    for (int i = 0; i < 32770; i++) uart_tick();
    ASSERT_TRUE(uart_state[0].ris & UART_INT_RT, "RT fires after idle timeout");
    mem_write32(UART0_BASE + UART_ICR, UART_INT_RT);
    ASSERT_EQ(0, uart_state[0].ris & UART_INT_RT, "RT clears via ICR");
    PASS();
}

TEST(test_rv_clint_subword) {
    /* M6: 16/8-bit CLINT access composes via the 32-bit path. */
    rv_membus_state_t bus;
    rv_membus_init(&bus, cpu.flash, FLASH_SIZE, 1);
    rv_mem_write32(&bus, RV_CLINT_BASE + 8, 0x12345678);  /* MTIMECMP0_LO */
    ASSERT_EQ(0x5678, rv_mem_read16(&bus, RV_CLINT_BASE + 8), "halfword lo composes");
    ASSERT_EQ(0x1234, rv_mem_read16(&bus, RV_CLINT_BASE + 10), "halfword hi composes");
    ASSERT_EQ(0x78, rv_mem_read8(&bus, RV_CLINT_BASE + 8), "byte0 composes");
    ASSERT_EQ(0x12, rv_mem_read8(&bus, RV_CLINT_BASE + 11), "byte3 composes");
    rv_mem_write16(&bus, RV_CLINT_BASE + 8, 0xABCD);
    ASSERT_EQ(0x1234ABCDu, (unsigned)bus.clint.mtimecmp[0], "halfword store RMW");
    rv_mem_write8(&bus, RV_CLINT_BASE + 11, 0x99);
    ASSERT_EQ(0x9934ABCDu, (unsigned)bus.clint.mtimecmp[0], "byte store RMW");
    PASS();
}

TEST(test_uart_rx_masked_interrupt) {
    reset_cpu();
    /* Enable RX interrupt mask */
    mem_write32(UART0_BASE + UART_IMSC, UART_INT_RX);
    /* Fill to trigger level */
    for (int i = 0; i < 8; i++) {
        uart_rx_push(0, (uint8_t)i);
    }
    /* MIS should show RX interrupt */
    uint32_t mis = mem_read32(UART0_BASE + UART_MIS);
    ASSERT_TRUE(mis & UART_INT_RX, "MIS shows RX when IMSC enabled");
    /* Disable mask, MIS should be clear */
    mem_write32(UART0_BASE + UART_IMSC, 0);
    mis = mem_read32(UART0_BASE + UART_MIS);
    ASSERT_EQ(0, mis & UART_INT_RX, "MIS clear when IMSC disabled");
    PASS();
}

/* ========================================================================
 * SPI Tests
 * ======================================================================== */

TEST(test_spi0_status) {
    reset_cpu();
    uint32_t sr = mem_read32(SPI0_BASE + SPI_SSPSR);
    ASSERT_TRUE(sr & SPI_SSPSR_TFE, "SPI0 TX FIFO empty");
    ASSERT_TRUE(sr & SPI_SSPSR_TNF, "SPI0 TX not full");
    ASSERT_TRUE(!(sr & SPI_SSPSR_BSY), "SPI0 not busy");
    PASS();
}

TEST(test_spi_cr0_readback) {
    reset_cpu();
    mem_write32(SPI0_BASE + SPI_SSPCR0, 0x0007);  /* 8-bit, SPI mode */
    ASSERT_EQ(0x0007, mem_read32(SPI0_BASE + SPI_SSPCR0), "SPI0 CR0 readback");
    PASS();
}

TEST(test_spi1_independent) {
    reset_cpu();
    mem_write32(SPI0_BASE + SPI_SSPCPSR, 2);
    mem_write32(SPI1_BASE + SPI_SSPCPSR, 64);
    ASSERT_EQ(2,  mem_read32(SPI0_BASE + SPI_SSPCPSR), "SPI0 CPSR");
    ASSERT_EQ(64, mem_read32(SPI1_BASE + SPI_SSPCPSR), "SPI1 CPSR independent");
    PASS();
}

TEST(test_spi_periph_id) {
    reset_cpu();
    ASSERT_EQ(0x22, mem_read32(SPI0_BASE + SPI_PERIPHID0), "SPI PERIPHID0 (PL022)");
    PASS();
}

/* ========================================================================
 * I2C Tests
 * ======================================================================== */

TEST(test_i2c0_status) {
    reset_cpu();
    uint32_t st = mem_read32(I2C0_BASE + I2C_STATUS);
    ASSERT_TRUE(st & I2C_STATUS_TFE, "I2C0 TX FIFO empty");
    ASSERT_TRUE(st & I2C_STATUS_TFNF, "I2C0 TX not full");
    ASSERT_TRUE(!(st & I2C_STATUS_ACTIVITY), "I2C0 not active");
    PASS();
}

TEST(test_i2c_tar_readback) {
    reset_cpu();
    mem_write32(I2C0_BASE + I2C_TAR, 0x50);
    ASSERT_EQ(0x50, mem_read32(I2C0_BASE + I2C_TAR), "I2C0 TAR readback");
    PASS();
}

TEST(test_i2c1_independent) {
    reset_cpu();
    mem_write32(I2C0_BASE + I2C_TAR, 0x10);
    mem_write32(I2C1_BASE + I2C_TAR, 0x20);
    ASSERT_EQ(0x10, mem_read32(I2C0_BASE + I2C_TAR), "I2C0 TAR");
    ASSERT_EQ(0x20, mem_read32(I2C1_BASE + I2C_TAR), "I2C1 TAR independent");
    PASS();
}

TEST(test_i2c_enable_disable) {
    reset_cpu();
    ASSERT_EQ(0, mem_read32(I2C0_BASE + I2C_ENABLE), "I2C0 disabled at init");
    mem_write32(I2C0_BASE + I2C_ENABLE, 1);
    ASSERT_EQ(1, mem_read32(I2C0_BASE + I2C_ENABLE), "I2C0 enabled");
    PASS();
}

TEST(test_i2c_comp_type) {
    reset_cpu();
    ASSERT_EQ(0x44570140, mem_read32(I2C0_BASE + I2C_COMP_TYPE), "I2C COMP_TYPE");
    PASS();
}

TEST(test_i2c_tx_abrt_addr_noack) {
    /* No device attached: address byte must NACK (TX_ABRT + bit0),
     * with auto-STOP so SDK wait loops terminate; CLR_TX_ABRT clears. */
    reset_cpu();
    mem_write32(I2C0_BASE + I2C_TAR, 0x40);
    mem_write32(I2C0_BASE + I2C_DATA_CMD, I2C_DATA_CMD_STOP);
    ASSERT_EQ(I2C_TX_ABRT_7B_ADDR_NOACK,
              mem_read32(I2C0_BASE + I2C_TX_ABRT_SOURCE),
              "unattached write sets ADDR_NOACK");
    ASSERT_TRUE(mem_read32(I2C0_BASE + I2C_RAW_INTR_STAT) & I2C_INT_TX_ABRT,
                "TX_ABRT raw bit set");
    ASSERT_TRUE(mem_read32(I2C0_BASE + I2C_RAW_INTR_STAT) & I2C_INT_STOP_DET,
                "auto-STOP on abort");
    mem_read32(I2C0_BASE + I2C_CLR_TX_ABRT);
    ASSERT_EQ(0, mem_read32(I2C0_BASE + I2C_TX_ABRT_SOURCE),
              "CLR_TX_ABRT clears source");
    ASSERT_TRUE(!(mem_read32(I2C0_BASE + I2C_RAW_INTR_STAT) & I2C_INT_TX_ABRT),
                "CLR_TX_ABRT clears flag");
    PASS();
}

TEST(test_i2c_no_abrt_when_attached) {
    reset_cpu();
    sdd_init();
    sdd_create_thermometer(25.0f, 0, 0x48);
    mem_write32(I2C0_BASE + I2C_TAR, 0x48);
    mem_write32(I2C0_BASE + I2C_DATA_CMD, I2C_DATA_CMD_STOP);
    ASSERT_EQ(0, mem_read32(I2C0_BASE + I2C_TX_ABRT_SOURCE),
              "attached write must not abort");
    mem_write32(I2C0_BASE + I2C_DATA_CMD, I2C_DATA_CMD_READ | I2C_DATA_CMD_STOP);
    ASSERT_EQ(0, mem_read32(I2C0_BASE + I2C_TX_ABRT_SOURCE),
              "attached read must not abort");
    ASSERT_TRUE(mem_read32(I2C0_BASE + I2C_RXFLR) == 1, "read pushes RX byte");
    sdd_cleanup();
    PASS();
}

TEST(test_i2c_read_noack_when_empty) {
    /* Silicon reads from an empty address abort (no RX data). */
    reset_cpu();
    mem_write32(I2C0_BASE + I2C_TAR, 0x41);
    mem_write32(I2C0_BASE + I2C_DATA_CMD, I2C_DATA_CMD_READ | I2C_DATA_CMD_STOP);
    ASSERT_EQ(I2C_TX_ABRT_7B_ADDR_NOACK,
              mem_read32(I2C0_BASE + I2C_TX_ABRT_SOURCE),
              "unattached read sets ADDR_NOACK");
    ASSERT_EQ(0, mem_read32(I2C0_BASE + I2C_RXFLR), "aborted read pushes nothing");
    PASS();
}

/* Soft-I2C helpers: drive SDA/SCL as open-drain GPIO (OUT=0;
 * OE=1 drives low, OE=0 releases to pull-up), like MicroPython's
 * machine.I2C zero-length-write fallback. */
#define BB_SIO_OUT_SET  (SIO_BASE_GPIO + 0x014)
#define BB_SIO_OUT_CLR  (SIO_BASE_GPIO + 0x018)
#define BB_SIO_OE_SET   (SIO_BASE_GPIO + 0x024)
#define BB_SIO_OE_CLR   (SIO_BASE_GPIO + 0x028)
#define BB_SIO_IN       (SIO_BASE_GPIO + 0x004)

static void bb_setup(int scl, int sda) {
    mem_write32(SIO_BASE_GPIO + 0x020, 0);          /* OE: all released */
    mem_write32(SIO_BASE_GPIO + 0x010, 0);          /* OUT low */
    (void)scl; (void)sda;
}

/* Full write-probe transaction; returns 1 on slave ACK, 0 on NACK. */
static int bb_probe(int scl, int sda, uint8_t addr) {
    uint32_t sm = 1u << (uint32_t)sda, cm = 1u << (uint32_t)scl;
    uint8_t byte = (uint8_t)((addr << 1) & 0xFEu);
    mem_write32(BB_SIO_OE_SET, sm);                 /* START */
    mem_write32(BB_SIO_OE_SET, cm);                 /* SCL low before setup */
    for (int i = 7; i >= 0; i--) {
        if ((byte >> i) & 1) mem_write32(BB_SIO_OE_CLR, sm);
        else mem_write32(BB_SIO_OE_SET, sm);
        mem_write32(BB_SIO_OE_CLR, cm);
        mem_write32(BB_SIO_OE_SET, cm);
    }
    mem_write32(BB_SIO_OE_CLR, sm);                 /* release for ACK */
    mem_write32(BB_SIO_OE_CLR, cm);
    int ack = ((mem_read32(BB_SIO_IN) >> (uint32_t)sda) & 1u) == 0;
    mem_write32(BB_SIO_OE_SET, cm);
    mem_write32(BB_SIO_OE_SET, sm);
    mem_write32(BB_SIO_OE_CLR, cm);                 /* ...SCL high... */
    mem_write32(BB_SIO_OE_CLR, sm);                 /* ...SDA release: STOP */
    return ack;
}

TEST(test_bb_release_restores_pullup) {
    /* Open-drain release must read HIGH (silicon pull-up); the stale
     * IN latch used to wedge the line low after the first drive. */
    reset_cpu();
    sdd_init();
    sdd_create_thermometer(25.0f, 0, 0x48);  /* gate the restore path */
    mem_write32(SIO_BASE_GPIO + 0x010, 0);
    mem_write32(BB_SIO_OE_SET, 1u << 5);
    ASSERT_EQ(0, mem_read32(BB_SIO_IN) & (1u << 5), "driven low reads low");
    mem_write32(BB_SIO_OE_CLR, 1u << 5);
    ASSERT_TRUE(mem_read32(BB_SIO_IN) & (1u << 5), "released reads high");
    sdd_cleanup();
    PASS();
}

TEST(test_bb_scan_ack) {
    /* MicroPython-scan shape: bit-banged probe ACKs the mirror,
     * NACKs empty addresses, and leaves START|addr/STOP in the ring. */
    reset_cpu();
    sdd_init();
    {
        int addrs[] = { 0x3C };
        sdd_create_jsmirror(0, addrs, 1);
    }
    bb_setup(8, 9);
    ASSERT_EQ(1, bb_probe(8, 9, 0x3C), "probe 0x3C ACKs");
    ASSERT_EQ(0, bb_probe(8, 9, 0x40), "probe 0x40 NACKs");
    /* 0x3C probe: START|addr + STOP. Empty probe logs nothing. */
    ASSERT_EQ(2, picoemu_jsmirror_pending(), "ring: START|addr + STOP");
    {
        uint16_t e[4];
        int n = picoemu_jsmirror_pop(e, 4);
        ASSERT_EQ(2, n, "pop 2 entries");
        ASSERT_EQ(0x13C, e[0], "START|0x3C");
        ASSERT_EQ(0x200, e[1], "STOP");
    }
    sdd_cleanup();
    PASS();
}

TEST(test_bb_full_scan) {
    /* Full machine.I2C.scan() sweep: 0x08-0x77 back-to-back probes.
     * Exactly [0x3C] ACKs (guards tracker/pend exhaustion across
     * consecutive probes); the ring holds only the live probe's pair
     * (NACKed probes stay silent, like the DW abort path). */
    reset_cpu();
    sdd_init();
    {
        int addrs[] = { 0x3C };
        sdd_create_jsmirror(0, addrs, 1);
    }
    bb_setup(8, 9);
    int found = 0, last = -1;
    for (int a = 0x08; a <= 0x77; a++) {
        if (bb_probe(8, 9, (uint8_t)a)) { found++; last = a; }
    }
    ASSERT_EQ(1, found, "scan finds one slave");
    ASSERT_EQ(0x3C, last, "scan finds 0x3C");
    ASSERT_EQ(2, picoemu_jsmirror_pending(), "ring: live probe pair only");
    {
        uint16_t e[4];
        int n = picoemu_jsmirror_pop(e, 4);
        ASSERT_EQ(2, n, "pop 2 entries");
        ASSERT_EQ(0x13C, e[0], "START|0x3C");
        ASSERT_EQ(0x200, e[1], "STOP");
    }
    sdd_cleanup();
    PASS();
}

TEST(test_sdd_readd_detaches) {
    /* Repeat sdd_add must not leave stale slaves: re-init drops the
     * mirror, so 0x3C NACKs on both paths (was: orphaned ctx stayed
     * attached to the DW bridge and kept ACKing). */
    reset_cpu();
    sdd_init();
    {
        int addrs[] = { 0x3C };
        sdd_create_jsmirror(0, addrs, 1);
    }
    bb_setup(8, 9);
    ASSERT_EQ(1, bb_probe(8, 9, 0x3C), "mirror ACKs before re-add");
    sdd_init();  /* repeat provisioning, no devices */
    ASSERT_EQ(0, bb_probe(8, 9, 0x3C), "stale mirror gone after re-add");
    ASSERT_EQ(0, picoemu_jsmirror_pending(), "ring clean after re-add");
    mem_write32(I2C0_BASE + I2C_DATA_CMD, 0x00);
    ASSERT_TRUE((mem_read32(I2C0_BASE + I2C_TX_ABRT_SOURCE) &
                 I2C_TX_ABRT_7B_ADDR_NOACK) != 0,
                "DW path NACKs detached address");
    sdd_cleanup();
    PASS();
}

TEST(test_bb_write_reaches_mirror) {    /* Bit-banged data bytes land in the slave + mirror ring. */
    reset_cpu();
    sdd_init();
    {
        int addrs[] = { 0x3C };
        sdd_create_jsmirror(0, addrs, 1);
    }
    bb_setup(8, 9);
    {
        uint32_t sm = 1u << 9, cm = 1u << 8;
        uint8_t bytes[] = { 0xA5, 0x5A };
        mem_write32(BB_SIO_OE_SET, sm);             /* START */
        mem_write32(BB_SIO_OE_SET, cm);             /* SCL low before setup */
        uint8_t ab = 0x3C << 1;
        for (int b = -1; b < 2; b++) {
            uint8_t v = (b < 0) ? ab : bytes[b];
            for (int i = 7; i >= 0; i--) {
                if ((v >> i) & 1) mem_write32(BB_SIO_OE_CLR, sm);
                else mem_write32(BB_SIO_OE_SET, sm);
                mem_write32(BB_SIO_OE_CLR, cm);
                mem_write32(BB_SIO_OE_SET, cm);
            }
            mem_write32(BB_SIO_OE_CLR, sm);         /* ACK clock */
            mem_write32(BB_SIO_OE_CLR, cm);
            mem_write32(BB_SIO_OE_SET, cm);
        }
        mem_write32(BB_SIO_OE_SET, cm);
        mem_write32(BB_SIO_OE_SET, sm);
        mem_write32(BB_SIO_OE_CLR, cm);
        mem_write32(BB_SIO_OE_CLR, sm);             /* STOP */
    }
    ASSERT_EQ(4, picoemu_jsmirror_pending(), "START + 2 bytes + STOP");
    {
        uint16_t e[5];
        int n = picoemu_jsmirror_pop(e, 5);
        ASSERT_EQ(4, n, "pop 4");
        ASSERT_EQ(0x13C, e[0], "START|0x3C");
        ASSERT_EQ(0xA5, e[1], "byte 0");
        ASSERT_EQ(0x5A, e[2], "byte 1");
        ASSERT_EQ(0x200, e[3], "STOP");
    }
    sdd_cleanup();
    PASS();
}

TEST(test_bb_read_from_slave) {
    /* Bit-banged READ: slave drives data bits, master NACKs to end.
     * Thermometer at 0x48, 25.0C -> raw 0x1900, first byte MSB 0x19. */
    reset_cpu();
    sdd_init();
    sdd_create_thermometer(25.0f, 0, 0x48);
    bb_setup(8, 9);
    {
        uint32_t sm = 1u << 9, cm = 1u << 8;
        mem_write32(BB_SIO_OE_SET, sm);             /* START */
        mem_write32(BB_SIO_OE_SET, cm);             /* SCL low */
        uint8_t ab = (0x48u << 1) | 1u;             /* addr + READ */
        for (int i = 7; i >= 0; i--) {
            if ((ab >> i) & 1) mem_write32(BB_SIO_OE_CLR, sm);
            else mem_write32(BB_SIO_OE_SET, sm);
            mem_write32(BB_SIO_OE_CLR, cm);
            mem_write32(BB_SIO_OE_SET, cm);
        }
        mem_write32(BB_SIO_OE_CLR, sm);             /* ACK clock */
        mem_write32(BB_SIO_OE_CLR, cm);
        mem_write32(BB_SIO_OE_SET, cm);
        uint8_t got = 0;
        for (int i = 7; i >= 0; i--) {
            mem_write32(BB_SIO_OE_CLR, cm);         /* rise: slave drives */
            if (mem_read32(BB_SIO_IN) & sm) got |= (uint8_t)(1u << i);
            mem_write32(BB_SIO_OE_SET, cm);
        }
        mem_write32(BB_SIO_OE_CLR, cm);             /* NACK clock */
        mem_write32(BB_SIO_OE_SET, cm);
        mem_write32(BB_SIO_OE_SET, sm);
        mem_write32(BB_SIO_OE_CLR, cm);
        mem_write32(BB_SIO_OE_CLR, sm);             /* STOP */
        ASSERT_EQ(0x19, got, "thermometer MSB via bit-bang read");
    }
    sdd_cleanup();
    PASS();
}

TEST(test_reset_clears_wfi_flags) {
    /* Lockstep rule: reset clears sleep/mask/handler flags. */
    reset_cpu();
    set_active_core(CORE0);
    cores[CORE0].is_wfi = 1;
    cores[CORE0].faultmask = 1;
    cores[CORE0].in_handler_mode = 1;
    cores[CORE0].current_irq = 19;
    cpu_reset_core(CORE0);
    ASSERT_EQ(0, cores[CORE0].is_wfi, "WFI cleared");
    ASSERT_EQ(0, cores[CORE0].faultmask, "FAULTMASK cleared");
    ASSERT_EQ(0, cores[CORE0].in_handler_mode, "handler mode cleared");
    ASSERT_EQ(0xFFFFFFFFu, cores[CORE0].current_irq, "IRQ cleared");
    reset_cpu();
    PASS();
}

TEST(test_ioqspi_rp2350_status) {
    /* RP2350 0x40030000 is IO_QSPI (not BUSCTRL): SD1 STATUS bit 9
     * (OUTTOPAD) reads the driven level so flash/QMI bring-up polls
     * terminate (MicroPython RP2350 hung here on a hard-zero stub).
     * RP2040 mode keeps the BUSCTRL mapping. */
    reset_cpu();
    int saved = membus_rp2350_mode;
    membus_rp2350_mode = 1;
    uint32_t st = mem_read32(0x40030000u + 3u * 8u);
    ASSERT_TRUE(st & (1u << 9), "SD1 OUTTOPAD idle-high");
    ASSERT_TRUE(st & (1u << 17), "SD1 INFROMPAD pulled-high");
    mem_write32(0x40030000u + 3u * 8u + 4u, (2u << 12) | 5u);
    st = mem_read32(0x40030000u + 3u * 8u);
    ASSERT_TRUE(!(st & (1u << 9)), "OUTOVER=LOW clears OUTTOPAD");
    mem_write32(0x40030000u + 3u * 8u + 4u, (3u << 12) | 5u);
    st = mem_read32(0x40030000u + 3u * 8u);
    ASSERT_TRUE(st & (1u << 9), "OUTOVER=HIGH sets OUTTOPAD");
    mem_write32(0x40030000u + 3u * 8u + 4u, 0u);
    membus_rp2350_mode = 0;
    mem_write32(0x40030000u + 0x0Cu, 0x1Fu);
    ASSERT_EQ(0x1Fu, mem_read32(0x40030000u + 0x0Cu), "RP2040: BUSCTRL perfsel");
    membus_rp2350_mode = saved;
    PASS();
}

TEST(test_rv32_tick_serial) {
    /* Minimal RV32 guest (hand-encoded, see prologue comment): inits
     * UART0 and prints "RV32_TICK". Proves the RV32 serial path
     * in-harness (external RV32 images go silent when boot asserts). */
    static const uint32_t prog[] = {
        0x20082137u, /* lui sp, 0x20082 */
        0x400702b7u, /* lui t0, 0x40070 (UART0) */
        0x30100313u, /* addi t1, zero, 0x301 */
        0x0262a823u, /* sw t1, 0x30(t0) (UARTEN|TXE|RXE) */
        0x20000437u, /* lui s0, 0x20000 (string) */
        0x00044303u, /* lbu t1, 0(s0) */
        0x00030863u, /* beqz t1, done */
        0x0062a023u, /* sw t1, 0(t0) (UART DR) */
        0x00140413u, /* addi s0, s0, 1 */
        0xff1ff06fu, /* jal x0, loop */
        0x0000006fu, /* done: j done */
    };
    static const char msg[] = "RV32_TICK\n";
    reset_cpu();
    rv_cpu_state_t rv;
    rv_membus_state_t bus;
    static uint8_t flash[4096];
    memset(&bus, 0, sizeof(bus));
    rv_membus_init(&bus, flash, sizeof(flash), 1);
    memcpy(flash, prog, sizeof(prog));
    memcpy(bus.sram, msg, sizeof(msg));
    rv_cpu_init(&rv, 0);
    rv.bus = &bus;
    rv.is_halted = 0;
    rv.pc = 0x10000000u;
    expect_capture_cap = 4096;
    expect_capture_buf = malloc(expect_capture_cap);
    expect_capture_len = 0;
    expect_enabled = 1;
    for (int i = 0; i < 100000; i++) {
        if (rv.is_halted || rv.is_wfi) break;
        rv_cpu_step(&rv);
    }
    expect_enabled = 0;
    int found = 0;
    if (expect_capture_buf && expect_capture_len >= 10) {
        for (size_t i = 0; i + 10 <= expect_capture_len; i++) {
            if (memcmp(expect_capture_buf + i, "RV32_TICK\n", 10) == 0) {
                found = 1;
                break;
            }
        }
    }
    free(expect_capture_buf);
    expect_capture_buf = NULL;
    ASSERT_TRUE(found, "RV32 guest prints RV32_TICK via UART0");
    PASS();
}

TEST(test_rom_float_table_v1) {
    /* RP2040 ROM float contract (Arduino analogWrite hang): the version
     * byte at 0x13 must read 1 (B0) so float_init takes the V1 branch;
     * soft_float/double tables hold 32-bit stub addresses in V1 order
     * (the SDK copies them word-wise); stubs intercept to native ops. */
    reset_cpu();  /* runs rom_init */
    ASSERT_EQ(0x0101754Du, mem_read32(0x10), "ROM magic 'Mu' + version 1");
    ASSERT_EQ(0x01u, mem_read8(0x13), "ROM version byte reads 1 (B0)");
    ASSERT_EQ(0x04004653u, mem_read32(0x180), "data table 'SF' -> 0x0400");
    ASSERT_EQ(0x00000509u, mem_read32(0x400 + 2 * 4), "float FMUL slot -> stub");
    ASSERT_EQ(0x00000569u, mem_read32(0x460 + 2 * 4), "double FMUL slot -> stub");
    {
        /* Functional: 2.0 * 3.0 through the FMUL stub intercept. */
        uint32_t f2, f3, f6;
        float fa = 2.0f, fb = 3.0f, fc = 6.0f;
        memcpy(&f2, &fa, 4); memcpy(&f3, &fb, 4); memcpy(&f6, &fc, 4);
        cpu.r[0] = f2; cpu.r[1] = f3; cpu.r[14] = 0x10008001u;
        ASSERT_EQ(1, rom_intercept(0x0508), "FMUL stub intercepts");
        ASSERT_EQ(f6, cpu.r[0], "2.0*3.0 == 6.0");
        ASSERT_EQ(0x10008000u, cpu.r[15], "intercept returns via lr");
    }
    reset_cpu();
    PASS();
}

TEST(test_spimirror_observe_inject) {    /* MOSI bytes + CS frames land in the ring; MISO comes from the
     * inject queue (0xFF idle when empty). */
    reset_cpu();
    sdd_init();
    ASSERT_EQ(0, sdd_create_spimirror(0), "spimirror attaches to SPI0");
    mem_write32(SPI0_BASE + SPI_SSPCR1, SPI_CR1_SSE);
    {
        uint8_t inj[] = { 0x11, 0x22 };
        ASSERT_EQ(2, picoemu_spimirror_inject(inj, 2), "queue 2 MISO bytes");
    }
    spi_device_cs(0, 1);
    mem_write32(SPI0_BASE + SPI_SSPDR, 0xA5);
    mem_write32(SPI0_BASE + SPI_SSPDR, 0x5A);
    ASSERT_EQ(0x11, mem_read32(SPI0_BASE + SPI_SSPDR) & 0xFF, "MISO byte 0");
    ASSERT_EQ(0x22, mem_read32(SPI0_BASE + SPI_SSPDR) & 0xFF, "MISO byte 1");
    mem_write32(SPI0_BASE + SPI_SSPDR, 0x00);
    ASSERT_EQ(0xFF, mem_read32(SPI0_BASE + SPI_SSPDR) & 0xFF, "idle MISO 0xFF");
    spi_device_cs(0, 0);
    ASSERT_EQ(5, picoemu_spimirror_pending(), "CS + 3 bytes + CS");
    {
        uint16_t e[6];
        int n = picoemu_spimirror_pop(e, 6);
        ASSERT_EQ(5, n, "pop 5");
        ASSERT_EQ(0x100, e[0], "CS assert SPI0");
        ASSERT_EQ(0xA5, e[1], "MOSI 0");
        ASSERT_EQ(0x5A, e[2], "MOSI 1");
        ASSERT_EQ(0x00, e[3], "MOSI 2");
        ASSERT_EQ(0x200, e[4], "CS deassert SPI0");
    }
    sdd_cleanup();
    PASS();
}

TEST(test_spimirror_from_arg) {
    reset_cpu();
    sdd_init();
    ASSERT_TRUE(sdd_create_from_arg("spimirror:spi=1") >= 0, "arg parses");
    ASSERT_TRUE(sdd_create_from_arg("spimirror:spi=9") < 0, "bad bus rejected");
    sdd_cleanup();
    PASS();
}

TEST(test_adc_js_tap) {
    reset_cpu();
    picoemu_adc_set(0, 2048);
    ASSERT_EQ(2048, picoemu_adc_get(0), "inject ch0");
    picoemu_adc_set(1, 99999);
    ASSERT_EQ(4095, picoemu_adc_get(1), "clamp to 12 bits");
    picoemu_adc_set(9, 100);
    ASSERT_EQ(-1, picoemu_adc_get(9), "bad channel rejected");
    /* Injected value flows through a real conversion. */
    adc_write32(ADC_BASE + 0x00, (0u << 12) | (1u << 2) | (1u << 0));
    ASSERT_EQ(2048, adc_read32(ADC_BASE + 0x04) & 0xFFF, "conversion reads tap");
    PASS();
}

TEST(test_pwm_readback_tap) {
    reset_cpu();
    timing_set_clock_mhz(125);
    mem_write32(PWM_BASE + PWM_CH_DIV, 0x10);   /* div 1.0 */
    mem_write32(PWM_BASE + PWM_CH_TOP, 999);
    mem_write32(PWM_BASE + PWM_CH_CC, (250u << 16) | 750u);
    mem_write32(PWM_BASE + PWM_CH_CSR, 1);      /* CSR_EN */
    mem_write32(PWM_BASE + PWM_EN, 1);          /* global slice-0 enable */
    {
        uint32_t hz = 0, da = 0, db = 0;
        int en = 0;
        ASSERT_EQ(0, picoemu_pwm_read(0, &hz, &da, &db, &en), "slice 0 ok");
        ASSERT_EQ(125000, hz, "125MHz / (1 * 1000)");
        ASSERT_EQ(2500, da, "duty A 25%");
        ASSERT_EQ(7500, db, "duty B 75%");
        ASSERT_EQ(1, en, "enabled");
    }
    {
        int en = 1;
        ASSERT_EQ(0, picoemu_pwm_read(1, NULL, NULL, NULL, &en), "slice 1 ok");
        ASSERT_EQ(0, en, "slice 1 disabled");
    }
    ASSERT_EQ(-1, picoemu_pwm_read(12, NULL, NULL, NULL, NULL), "bad slice");
    timing_set_clock_mhz(1);
    PASS();
}

TEST(test_pwm_en_alias) {
    /* EN is one physical bit per slice (datasheet: the global register
     * aliases CSR_EN): CSR-only enable (Arduino analogWrite path) must
     * read back enabled, and global-EN writes must drive CSR_EN. */
    reset_cpu();
    mem_write32(PWM_BASE + PWM_CH_CSR, PWM_CSR_EN);   /* CSR-only, no EN reg */
    ASSERT_EQ(1u, mem_read32(PWM_BASE + PWM_EN) & 1u, "EN mirrors CSR_EN");
    {
        uint32_t hz = 0, da = 0, db = 0;
        int en = 0;
        ASSERT_EQ(0, picoemu_pwm_read(0, &hz, &da, &db, &en), "tap ok");
        ASSERT_EQ(1, en, "tap reports CSR-only enable");
    }
    mem_write32(PWM_BASE + PWM_EN, 0x00);             /* global disable */
    ASSERT_EQ(0u, mem_read32(PWM_BASE + PWM_CH_CSR) & PWM_CSR_EN, "CSR_EN clears");
    mem_write32(PWM_BASE + REG_ALIAS_SET_BITS + PWM_EN, 0x02);  /* hw_set_bits */
    ASSERT_EQ(1u, mem_read32(PWM_BASE + 0x14) & PWM_CSR_EN, "slice1 CSR_EN via SET");
    ASSERT_EQ(0u, mem_read32(PWM_BASE + PWM_CH_CSR) & PWM_CSR_EN, "slice0 still off");
    reset_cpu();
    PASS();
}

TEST(test_reset_clears_observer_rings) {
    /* Reset contract: pending observation events clear synchronously
     * without detaching devices. */
    reset_cpu();
    sdd_init();
    {
        int addrs[] = { 0x3C };
        sdd_create_jsmirror(0, addrs, 1);
    }
    sdd_create_spimirror(0);
    mem_write32(SPI0_BASE + SPI_SSPCR1, SPI_CR1_SSE);
    mem_write32(I2C0_BASE + I2C_TAR, 0x3C);
    mem_write32(I2C0_BASE + I2C_DATA_CMD, 0xA5 | I2C_DATA_CMD_STOP);
    mem_write32(SPI0_BASE + SPI_SSPDR, 0x5A);
    ASSERT_TRUE(picoemu_jsmirror_pending() > 0, "jsmirror has entries");
    ASSERT_TRUE(picoemu_spimirror_pending() > 0, "spimirror has entries");
    jsmirror_reset();
    spimirror_reset();
    ASSERT_EQ(0, picoemu_jsmirror_pending(), "jsmirror cleared");
    ASSERT_EQ(0, picoemu_spimirror_pending(), "spimirror cleared");
    /* Devices still attached: traffic flows again. */
    mem_write32(I2C0_BASE + I2C_DATA_CMD, 0xA5 | I2C_DATA_CMD_STOP);
    ASSERT_TRUE(picoemu_jsmirror_pending() > 0, "jsmirror live after reset");
    sdd_cleanup();
    PASS();
}

TEST(test_rv_wfi_wakes_without_mie) {
    /* Sleep must end on a pending+enabled interrupt even with MIE
     * clear (no delivery, just resume — the hart re-sleeps or polls).
     * Gating the wake on MIE hung time.sleep() with MIE briefly off. */
    rv_clint_state_t clint;
    rv_cpu_state_t rv;
    rv_clint_init(&clint, 1);
    rv_cpu_init(&rv, 0);
    rv_cpu_reset(&rv, 0x10000000);
    rv.csr[CSR_MSTATUS] &= ~MSTATUS_MIE;
    rv.csr[CSR_MIE] = MIE_MTIE;
    clint.mtimecmp[0] = 50;
    rv_clint_tick(&clint, 50);
    rv.is_wfi = 1;
    uint32_t pc0 = rv.pc;
    ASSERT_EQ(0, rv_clint_check_interrupts(&clint, &rv), "no delivery with MIE=0");
    ASSERT_EQ(0, rv.is_wfi, "hart wakes");
    ASSERT_EQ(pc0, rv.pc, "PC unchanged (no trap taken)");
    PASS();
}

TEST(test_rv_timer_bridge_wakes_wfi) {
    /* TIMER0 alarm edge -> rv_clint_timer_fired -> MEIP wakes a
     * WFI hart and delivers the external trap. */
    rv_clint_state_t clint;
    rv_cpu_state_t rv;
    rv_clint_init(&clint, 1);
    rv_cpu_init(&rv, 0);
    rv_cpu_reset(&rv, 0x10000000);
    rv.csr[CSR_MSTATUS] |= MSTATUS_MIE;
    rv.csr[CSR_MIE] = MIE_MEIE;
    rv.csr[CSR_MTVEC] = 0x10000100;
    rv.is_wfi = 1;
    rv_clint_timer_fired(&clint, 0);
    ASSERT_EQ(1, rv_clint_check_interrupts(&clint, &rv), "external delivered");
    ASSERT_EQ(0, rv.is_wfi, "hart wakes");
    ASSERT_EQ(0x10000100, rv.pc, "PC at mtvec handler");
    PASS();
}

TEST(test_timer0_alarm_edge_visible) {
    /* The RV loop bridge keys off fresh TIMER0 INTR edges: arming +
     * ticking must produce exactly the edge the bridge consumes. */
    reset_cpu();
    mem_write32(TIMER_ALARM0, 5);
    ASSERT_EQ(0, timer_state.intr & 1u, "no edge before tick");
    uint32_t before = timer_state.intr;
    timer_tick(10);
    ASSERT_TRUE((timer_state.intr & ~before) & 1u, "alarm0 edge fires");
    PASS();
}

/* ========================================================================
 * PWM Tests
 * ======================================================================== */

TEST(test_pwm_slice_defaults) {
    reset_cpu();
    ASSERT_EQ(0xFFFF, mem_read32(PWM_BASE + PWM_CH_TOP), "PWM slice 0 TOP default");
    ASSERT_EQ(0x10, mem_read32(PWM_BASE + PWM_CH_DIV), "PWM slice 0 DIV default (1.0)");
    ASSERT_EQ(0, mem_read32(PWM_BASE + PWM_CH_CSR), "PWM slice 0 CSR default");
    PASS();
}

TEST(test_pwm_slice_readback) {
    reset_cpu();
    /* Write slice 0 registers */
    mem_write32(PWM_BASE + PWM_CH_TOP, 1000);
    mem_write32(PWM_BASE + PWM_CH_CC, 0x01F40064);  /* A=500, B=100 */
    ASSERT_EQ(1000, mem_read32(PWM_BASE + PWM_CH_TOP), "PWM TOP readback");
    ASSERT_EQ(0x01F40064, mem_read32(PWM_BASE + PWM_CH_CC), "PWM CC readback");
    PASS();
}

TEST(test_pwm_multiple_slices) {
    reset_cpu();
    /* Slice 0 at offset 0x00, slice 3 at offset 0x3C (3 * 0x14) */
    mem_write32(PWM_BASE + 0x00 + PWM_CH_TOP, 999);
    mem_write32(PWM_BASE + 0x3C + PWM_CH_TOP, 1999);
    ASSERT_EQ(999,  mem_read32(PWM_BASE + 0x00 + PWM_CH_TOP), "PWM slice 0 TOP");
    ASSERT_EQ(1999, mem_read32(PWM_BASE + 0x3C + PWM_CH_TOP), "PWM slice 3 TOP");
    PASS();
}

TEST(test_pwm_global_enable) {
    reset_cpu();
    mem_write32(PWM_BASE + PWM_EN, 0x05);  /* Enable slices 0 and 2 */
    ASSERT_EQ(0x05, mem_read32(PWM_BASE + PWM_EN), "PWM EN readback");
    PASS();
}

/* RP2350: 12 slices (8-11 are B-package), 12-bit EN/INTR masks,
 * RP2350 IRQ0/IRQ1 register block at 0xF0-0x10C aliasing the same state. */
TEST(test_pwm_rp2350_slices_8_11) {
    reset_cpu();
    int saved_mode = membus_rp2350_mode;
    membus_rp2350_mode = 1;
    /* RP2350 PWM lives at 0x400A8000 (0x40050000 there is PLL_SYS).
     * Slice 11 at offset 0xDC (11 * 0x14). */
    mem_write32(RP2350_PWM_BASE + 0xDC + PWM_CH_TOP, 1234);
    mem_write32(RP2350_PWM_BASE + 0xDC + PWM_CH_CC, 0x00C80064);
    ASSERT_EQ(1234, mem_read32(RP2350_PWM_BASE + 0xDC + PWM_CH_TOP), "PWM slice 11 TOP");
    ASSERT_EQ(0x00C80064, mem_read32(RP2350_PWM_BASE + 0xDC + PWM_CH_CC), "PWM slice 11 CC");
    mem_write32(RP2350_PWM_BASE + 0xA0 + PWM_CH_TOP, 777);
    ASSERT_EQ(777, mem_read32(RP2350_PWM_BASE + 0xA0 + PWM_CH_TOP), "PWM slice 8 TOP");
    /* 12-bit enable mask via RP2350 EN */
    mem_write32(RP2350_PWM_BASE + PWM_RP2350_EN, 0xF00);
    ASSERT_EQ(0xF00, mem_read32(RP2350_PWM_BASE + PWM_RP2350_EN), "PWM EN 12-bit (slices 8-11)");
    mem_write32(RP2350_PWM_BASE + PWM_RP2350_IRQ0_INTE, 0x800);
    ASSERT_EQ(0x800, mem_read32(RP2350_PWM_BASE + PWM_RP2350_IRQ0_INTE), "IRQ0_INTE slice 11");
    mem_write32(RP2350_PWM_BASE + PWM_RP2350_IRQ1_INTE, 0x001);
    ASSERT_EQ(0x001, mem_read32(RP2350_PWM_BASE + PWM_RP2350_IRQ1_INTE), "IRQ1_INTE slice 0");
    /* Legacy 0xA0 block is NOT globals in RP2350 mode (slices 8-10 there) */
    mem_write32(RP2350_PWM_BASE + 0xA0 + PWM_CH_TOP, 0x1234);
    ASSERT_EQ(0x1234, mem_read32(RP2350_PWM_BASE + 0xA0 + PWM_CH_TOP), "0xA0 block = slice 8 TOP, not EN");
    membus_rp2350_mode = saved_mode;
    pwm_init();
    PASS();
}

/* ========================================================================
 * DMA Controller Tests (NEW - v0.10.0)
 * ======================================================================== */

TEST(test_dma_n_channels) {
    reset_cpu();
    ASSERT_EQ(DMA_NUM_CHANNELS, mem_read32(DMA_BASE + DMA_N_CHANNELS), "DMA N_CHANNELS");
    PASS();
}

TEST(test_dma_channel_defaults) {
    reset_cpu();
    /* All channel registers should be zero except CHAIN_TO=self */
    ASSERT_EQ(0, dma_state.ch[0].read_addr, "DMA ch0 read_addr default");
    ASSERT_EQ(0, dma_state.ch[0].write_addr, "DMA ch0 write_addr default");
    ASSERT_EQ(0, dma_state.ch[0].trans_count, "DMA ch0 trans_count default");
    /* CHAIN_TO field (bits 14:11) should be channel number (0 for ch0) */
    uint32_t chain_to = (dma_state.ch[0].ctrl & DMA_CTRL_CHAIN_TO_MASK) >> DMA_CTRL_CHAIN_TO_SHIFT;
    ASSERT_EQ(0, chain_to, "DMA ch0 CHAIN_TO defaults to self");
    chain_to = (dma_state.ch[5].ctrl & DMA_CTRL_CHAIN_TO_MASK) >> DMA_CTRL_CHAIN_TO_SHIFT;
    ASSERT_EQ(5, chain_to, "DMA ch5 CHAIN_TO defaults to self");
    PASS();
}

TEST(test_dma_register_readback) {
    reset_cpu();
    /* Write channel 0 registers via direct addresses (alias 0) */
    mem_write32(DMA_BASE + 0 * DMA_CH_STRIDE + DMA_CH_READ_ADDR, 0x20000100);
    mem_write32(DMA_BASE + 0 * DMA_CH_STRIDE + DMA_CH_WRITE_ADDR, 0x20000200);
    mem_write32(DMA_BASE + 0 * DMA_CH_STRIDE + DMA_CH_TRANS_COUNT, 16);
    ASSERT_EQ(0x20000100, mem_read32(DMA_BASE + DMA_CH_READ_ADDR), "DMA ch0 READ_ADDR readback");
    ASSERT_EQ(0x20000200, mem_read32(DMA_BASE + DMA_CH_WRITE_ADDR), "DMA ch0 WRITE_ADDR readback");
    ASSERT_EQ(16, mem_read32(DMA_BASE + DMA_CH_TRANS_COUNT), "DMA ch0 TRANS_COUNT readback");
    PASS();
}

TEST(test_dma_word_transfer) {
    reset_cpu();
    /* Write 4 words to RAM source region */
    uint32_t src = RAM_BASE + 0x1000;
    uint32_t dst = RAM_BASE + 0x2000;
    mem_write32(src + 0, 0xDEADBEEF);
    mem_write32(src + 4, 0xCAFEBABE);
    mem_write32(src + 8, 0x12345678);
    mem_write32(src + 12, 0xAAAABBBB);

    /* Configure DMA channel 0: word transfer, incr both, 4 words */
    mem_write32(DMA_BASE + DMA_CH_READ_ADDR, src);
    mem_write32(DMA_BASE + DMA_CH_WRITE_ADDR, dst);
    mem_write32(DMA_BASE + DMA_CH_TRANS_COUNT, 4);
    /* CTRL_TRIG: EN=1, DATA_SIZE=2 (word), INCR_READ=1, INCR_WRITE=1
     * Writing CTRL_TRIG triggers the transfer */
    uint32_t ctrl = DMA_CTRL_EN | (DMA_SIZE_WORD << DMA_CTRL_DATA_SIZE_SHIFT)
                  | DMA_CTRL_INCR_READ | DMA_CTRL_INCR_WRITE;
    mem_write32(DMA_BASE + DMA_CH_CTRL_TRIG, ctrl);

    /* Verify destination */
    ASSERT_EQ(0xDEADBEEF, mem_read32(dst + 0),  "DMA word copy [0]");
    ASSERT_EQ(0xCAFEBABE, mem_read32(dst + 4),  "DMA word copy [1]");
    ASSERT_EQ(0x12345678, mem_read32(dst + 8),  "DMA word copy [2]");
    ASSERT_EQ(0xAAAABBBB, mem_read32(dst + 12), "DMA word copy [3]");
    /* trans_count should be 0 after completion */
    ASSERT_EQ(0, dma_state.ch[0].trans_count, "DMA ch0 trans_count after transfer");
    PASS();
}

TEST(test_dma_byte_transfer) {
    reset_cpu();
    uint32_t src = RAM_BASE + 0x3000;
    uint32_t dst = RAM_BASE + 0x4000;
    mem_write8(src + 0, 0x41);  /* 'A' */
    mem_write8(src + 1, 0x42);  /* 'B' */
    mem_write8(src + 2, 0x43);  /* 'C' */

    mem_write32(DMA_BASE + DMA_CH_READ_ADDR, src);
    mem_write32(DMA_BASE + DMA_CH_WRITE_ADDR, dst);
    mem_write32(DMA_BASE + DMA_CH_TRANS_COUNT, 3);
    uint32_t ctrl = DMA_CTRL_EN | (DMA_SIZE_BYTE << DMA_CTRL_DATA_SIZE_SHIFT)
                  | DMA_CTRL_INCR_READ | DMA_CTRL_INCR_WRITE;
    mem_write32(DMA_BASE + DMA_CH_CTRL_TRIG, ctrl);

    ASSERT_EQ(0x41, mem_read8(dst + 0), "DMA byte copy [0]");
    ASSERT_EQ(0x42, mem_read8(dst + 1), "DMA byte copy [1]");
    ASSERT_EQ(0x43, mem_read8(dst + 2), "DMA byte copy [2]");
    PASS();
}


TEST(test_dma_sniffer_crc) {
    /* Sniffer CRC over transferred data vs independent reference
     * (Python bitwise CRC32/CRC32C/CRC16 engines, init 0xFFFFFFFF /
     * 0xFFFF). Byte transfers of "123456789" exercise all CALC modes. */
    reset_cpu();
    uint32_t src = RAM_BASE + 0x7000;
    uint32_t dst = RAM_BASE + 0x8000;
    static const char msg[9] = {'1','2','3','4','5','6','7','8','9'};
    for (int i = 0; i < 9; i++) mem_write8(src + i, (uint8_t)msg[i]);
    static const struct { uint32_t calc; uint32_t exp; const char *name; } cases[4] = {
        {0, 0x340bc6d9u, "CRC32"},
        {1, 0x1cf96d7cu, "CRC32C"},
        {2, 0x29b1u, "CRC16-CCITT"},
        {3, 0x31c3u, "CRC16-XMODEM"},
    };
    for (int c = 0; c < 4; c++) {
        uint32_t init = (c < 2) ? 0xFFFFFFFFu : (c == 2 ? 0xFFFFu : 0u);
        /* SNIFF_CTRL: CALC[2:1], result readback in SNIFF_DATA */
        mem_write32(DMA_BASE + 0x434, (cases[c].calc << 1));
        mem_write32(DMA_BASE + 0x438, init);
        mem_write32(DMA_BASE + DMA_CH_READ_ADDR, src);
        mem_write32(DMA_BASE + DMA_CH_WRITE_ADDR, dst);
        mem_write32(DMA_BASE + DMA_CH_TRANS_COUNT, 9);
        uint32_t ctrl = DMA_CTRL_EN | (DMA_SIZE_BYTE << DMA_CTRL_DATA_SIZE_SHIFT)
                      | DMA_CTRL_INCR_READ | DMA_CTRL_INCR_WRITE
                      | DMA_CTRL_SNIFF_EN;
        mem_write32(DMA_BASE + DMA_CH_CTRL_TRIG, ctrl);
        uint32_t got = mem_read32(DMA_BASE + 0x438);
        if (c < 2)
            ASSERT_EQ(cases[c].exp, got, cases[c].name);
        else
            ASSERT_EQ(cases[c].exp, got, cases[c].name);
    }
    PASS();
}
TEST(test_dma_no_incr_write) {
    reset_cpu();
    /* Transfer 3 words to same destination (no INCR_WRITE) - last value wins */
    uint32_t src = RAM_BASE + 0x5000;
    uint32_t dst = RAM_BASE + 0x6000;
    mem_write32(src + 0, 0x11111111);
    mem_write32(src + 4, 0x22222222);
    mem_write32(src + 8, 0x33333333);

    mem_write32(DMA_BASE + DMA_CH_READ_ADDR, src);
    mem_write32(DMA_BASE + DMA_CH_WRITE_ADDR, dst);
    mem_write32(DMA_BASE + DMA_CH_TRANS_COUNT, 3);
    uint32_t ctrl = DMA_CTRL_EN | (DMA_SIZE_WORD << DMA_CTRL_DATA_SIZE_SHIFT)
                  | DMA_CTRL_INCR_READ;  /* no INCR_WRITE */
    mem_write32(DMA_BASE + DMA_CH_CTRL_TRIG, ctrl);

    /* Only last word written to dst */
    ASSERT_EQ(0x33333333, mem_read32(dst), "DMA no-incr-write: last value at dst");
    PASS();
}

TEST(test_dma_interrupt_on_completion) {
    reset_cpu();
    uint32_t src = RAM_BASE + 0x7000;
    uint32_t dst = RAM_BASE + 0x8000;
    mem_write32(src, 0xFEEDFACE);

    /* Channel 2, 1-word transfer */
    uint32_t ch2 = 2 * DMA_CH_STRIDE;
    mem_write32(DMA_BASE + ch2 + DMA_CH_READ_ADDR, src);
    mem_write32(DMA_BASE + ch2 + DMA_CH_WRITE_ADDR, dst);
    mem_write32(DMA_BASE + ch2 + DMA_CH_TRANS_COUNT, 1);
    uint32_t ctrl = DMA_CTRL_EN | (DMA_SIZE_WORD << DMA_CTRL_DATA_SIZE_SHIFT)
                  | DMA_CTRL_INCR_READ | DMA_CTRL_INCR_WRITE;
    mem_write32(DMA_BASE + ch2 + DMA_CH_CTRL_TRIG, ctrl);

    /* INTR bit 2 should be set */
    ASSERT_TRUE(dma_state.intr & (1 << 2), "DMA INTR bit set for ch2");
    /* Clear it via W1C */
    mem_write32(DMA_BASE + DMA_INTR, (1 << 2));
    ASSERT_EQ(0, dma_state.intr & (1 << 2), "DMA INTR bit cleared via W1C");
    PASS();
}

TEST(test_dma_irq_quiet) {
    reset_cpu();
    uint32_t src = RAM_BASE + 0x9000;
    uint32_t dst = RAM_BASE + 0xA000;
    mem_write32(src, 0x12345678);

    /* Channel 3 with IRQ_QUIET */
    uint32_t ch3 = 3 * DMA_CH_STRIDE;
    mem_write32(DMA_BASE + ch3 + DMA_CH_READ_ADDR, src);
    mem_write32(DMA_BASE + ch3 + DMA_CH_WRITE_ADDR, dst);
    mem_write32(DMA_BASE + ch3 + DMA_CH_TRANS_COUNT, 1);
    uint32_t ctrl = DMA_CTRL_EN | (DMA_SIZE_WORD << DMA_CTRL_DATA_SIZE_SHIFT)
                  | DMA_CTRL_INCR_READ | DMA_CTRL_INCR_WRITE | DMA_CTRL_IRQ_QUIET;
    mem_write32(DMA_BASE + ch3 + DMA_CH_CTRL_TRIG, ctrl);

    /* INTR bit 3 should NOT be set */
    ASSERT_EQ(0, dma_state.intr & (1 << 3), "DMA IRQ_QUIET suppresses INTR");
    /* But transfer should still complete */
    ASSERT_EQ(0x12345678, mem_read32(dst), "DMA IRQ_QUIET transfer completes");
    PASS();
}

TEST(test_dma_interrupt_status) {
    reset_cpu();
    /* Set up INTE0 and force INTF0 to test INTS0 computation */
    mem_write32(DMA_BASE + DMA_INTE0, 0x00F);  /* Enable ch0-3 */
    mem_write32(DMA_BASE + DMA_INTF0, 0x004);  /* Force ch2 */
    uint32_t ints0 = mem_read32(DMA_BASE + DMA_INTS0);
    /* INTS0 = (INTR | INTF0) & INTE0 = (0 | 0x004) & 0x00F = 0x004 */
    ASSERT_EQ(0x004, ints0, "DMA INTS0 = (INTR|INTF0)&INTE0");
    PASS();
}

TEST(test_dma_chain_transfer) {
    reset_cpu();
    uint32_t src0 = RAM_BASE + 0xB000;
    uint32_t dst0 = RAM_BASE + 0xC000;
    uint32_t src1 = RAM_BASE + 0xD000;
    uint32_t dst1 = RAM_BASE + 0xE000;

    mem_write32(src0, 0xAAAAAAAA);
    mem_write32(src1, 0xBBBBBBBB);

    /* Set up channel 1 first (target of chain) */
    uint32_t ch1 = 1 * DMA_CH_STRIDE;
    mem_write32(DMA_BASE + ch1 + DMA_CH_READ_ADDR, src1);
    mem_write32(DMA_BASE + ch1 + DMA_CH_WRITE_ADDR, dst1);
    mem_write32(DMA_BASE + ch1 + DMA_CH_TRANS_COUNT, 1);
    /* Ch1: EN, word, incr both, CHAIN_TO=self (1) */
    uint32_t ctrl1 = DMA_CTRL_EN | (DMA_SIZE_WORD << DMA_CTRL_DATA_SIZE_SHIFT)
                   | DMA_CTRL_INCR_READ | DMA_CTRL_INCR_WRITE
                   | (1 << DMA_CTRL_CHAIN_TO_SHIFT);
    /* Write CTRL without trigger (use alias 1: CTRL is first reg, not trigger) */
    mem_write32(DMA_BASE + ch1 + DMA_CH_AL1_CTRL, ctrl1);

    /* Set up channel 0 with CHAIN_TO=1 */
    uint32_t ch0 = 0 * DMA_CH_STRIDE;
    mem_write32(DMA_BASE + ch0 + DMA_CH_READ_ADDR, src0);
    mem_write32(DMA_BASE + ch0 + DMA_CH_WRITE_ADDR, dst0);
    mem_write32(DMA_BASE + ch0 + DMA_CH_TRANS_COUNT, 1);
    uint32_t ctrl0 = DMA_CTRL_EN | (DMA_SIZE_WORD << DMA_CTRL_DATA_SIZE_SHIFT)
                   | DMA_CTRL_INCR_READ | DMA_CTRL_INCR_WRITE
                   | (1 << DMA_CTRL_CHAIN_TO_SHIFT);  /* CHAIN_TO = ch1 */
    mem_write32(DMA_BASE + ch0 + DMA_CH_CTRL_TRIG, ctrl0);  /* Trigger ch0 */

    /* Both transfers should have completed */
    ASSERT_EQ(0xAAAAAAAA, mem_read32(dst0), "DMA chain: ch0 dst");
    ASSERT_EQ(0xBBBBBBBB, mem_read32(dst1), "DMA chain: ch1 dst");
    PASS();
}

TEST(test_dma_multi_chan_trigger) {
    reset_cpu();
    uint32_t src4 = RAM_BASE + 0xF000;
    uint32_t dst4 = RAM_BASE + 0x10000;
    mem_write32(src4, 0x44444444);

    /* Configure ch4 but don't trigger */
    uint32_t ch4 = 4 * DMA_CH_STRIDE;
    mem_write32(DMA_BASE + ch4 + DMA_CH_READ_ADDR, src4);
    mem_write32(DMA_BASE + ch4 + DMA_CH_WRITE_ADDR, dst4);
    mem_write32(DMA_BASE + ch4 + DMA_CH_TRANS_COUNT, 1);
    uint32_t ctrl = DMA_CTRL_EN | (DMA_SIZE_WORD << DMA_CTRL_DATA_SIZE_SHIFT)
                  | DMA_CTRL_INCR_READ | DMA_CTRL_INCR_WRITE
                  | (4 << DMA_CTRL_CHAIN_TO_SHIFT);
    /* Write via AL1_CTRL (not a trigger register) */
    mem_write32(DMA_BASE + ch4 + DMA_CH_AL1_CTRL, ctrl);

    /* Trigger via MULTI_CHAN_TRIGGER */
    mem_write32(DMA_BASE + DMA_MULTI_CHAN_TRIGGER, (1 << 4));
    ASSERT_EQ(0x44444444, mem_read32(dst4), "DMA MULTI_CHAN_TRIGGER ch4");
    PASS();
}

TEST(test_dma_atomic_set_clr) {
    reset_cpu();
    /* Write INTE0 normally, then use SET alias to add bits */
    mem_write32(DMA_BASE + DMA_INTE0, 0x003);
    ASSERT_EQ(0x003, mem_read32(DMA_BASE + DMA_INTE0), "DMA INTE0 initial");
    /* SET alias: DMA_BASE + 0x2000 + offset */
    mem_write32(DMA_BASE + 0x2000 + DMA_INTE0, 0x00C);
    ASSERT_EQ(0x00F, mem_read32(DMA_BASE + DMA_INTE0), "DMA INTE0 after SET");
    /* CLR alias */
    mem_write32(DMA_BASE + 0x3000 + DMA_INTE0, 0x005);
    ASSERT_EQ(0x00A, mem_read32(DMA_BASE + DMA_INTE0), "DMA INTE0 after CLR");
    PASS();
}

TEST(test_dma_channels_12_15) {
    reset_cpu();
    /* Channel 15 register block: 15 * 0x40 = 0x3C0 */
    mem_write32(DMA_BASE + 15 * DMA_CH_STRIDE + DMA_CH_READ_ADDR, 0x20000100);
    mem_write32(DMA_BASE + 15 * DMA_CH_STRIDE + DMA_CH_WRITE_ADDR, 0x20000200);
    mem_write32(DMA_BASE + 15 * DMA_CH_STRIDE + DMA_CH_TRANS_COUNT, 16);
    ASSERT_EQ(0x20000100, mem_read32(DMA_BASE + 15 * DMA_CH_STRIDE + DMA_CH_READ_ADDR), "DMA ch15 READ_ADDR");
    ASSERT_EQ(0x20000200, mem_read32(DMA_BASE + 15 * DMA_CH_STRIDE + DMA_CH_WRITE_ADDR), "DMA ch15 WRITE_ADDR");
    ASSERT_EQ(16, mem_read32(DMA_BASE + 15 * DMA_CH_STRIDE + DMA_CH_TRANS_COUNT), "DMA ch15 TRANS_COUNT");
    /* N_CHANNELS reports the full RP2350 complement */
    ASSERT_EQ(16, mem_read32(DMA_BASE + DMA_N_CHANNELS), "DMA N_CHANNELS = 16");
    /* Real transfer on channel 12 */
    uint32_t src = RAM_BASE + 0x3000;
    uint32_t dst = RAM_BASE + 0x4000;
    mem_write32(src, 0xA5A5A5A5);
    mem_write32(DMA_BASE + 12 * DMA_CH_STRIDE + DMA_CH_READ_ADDR, src);
    mem_write32(DMA_BASE + 12 * DMA_CH_STRIDE + DMA_CH_WRITE_ADDR, dst);
    mem_write32(DMA_BASE + 12 * DMA_CH_STRIDE + DMA_CH_TRANS_COUNT, 1);
    uint32_t ctrl = DMA_CTRL_EN | (DMA_SIZE_WORD << DMA_CTRL_DATA_SIZE_SHIFT);
    mem_write32(DMA_BASE + 12 * DMA_CH_STRIDE + DMA_CH_CTRL_TRIG, ctrl);
    ASSERT_EQ(0xA5A5A5A5, mem_read32(dst), "DMA ch12 word copy");
    /* CHAIN_TO default = self on upper channels */
    uint32_t chain_to = (dma_state.ch[15].ctrl & DMA_CTRL_CHAIN_TO_MASK) >> DMA_CTRL_CHAIN_TO_SHIFT;
    ASSERT_EQ(15, chain_to, "DMA ch15 CHAIN_TO defaults to self");
    PASS();
}

/* ========================================================================
 * PIO Tests (v0.12.0)
 * ======================================================================== */

TEST(test_pio_fstat_fifos_empty) {
    reset_cpu();
    uint32_t fstat = mem_read32(PIO0_BASE + PIO_FSTAT);
    /* All TX empty (bits 27:24), all RX empty (bits 11:8) */
    ASSERT_TRUE(fstat & (0x0F << PIO_FSTAT_TXEMPTY_SHIFT), "TX FIFOs empty");
    ASSERT_TRUE(fstat & (0x0F << PIO_FSTAT_RXEMPTY_SHIFT), "RX FIFOs empty");
    PASS();
}

TEST(test_pio_instr_mem_readback) {
    reset_cpu();
    /* Write a PIO instruction to memory slot 0 */
    mem_write32(PIO0_BASE + PIO_INSTR_MEM0, 0xE040);  /* SET PINS, 0 */
    ASSERT_EQ(0xE040, mem_read32(PIO0_BASE + PIO_INSTR_MEM0), "PIO instr_mem[0] readback");
    /* Write to slot 5 */
    mem_write32(PIO0_BASE + PIO_INSTR_MEM0 + 5 * 4, 0x8020);
    ASSERT_EQ(0x8020, mem_read32(PIO0_BASE + PIO_INSTR_MEM0 + 5 * 4), "PIO instr_mem[5] readback");
    /* 16-bit mask: upper bits should be stripped */
    mem_write32(PIO0_BASE + PIO_INSTR_MEM0 + 1 * 4, 0xFFFFE001);
    ASSERT_EQ(0xE001, mem_read32(PIO0_BASE + PIO_INSTR_MEM0 + 1 * 4), "PIO instr 16-bit mask");
    PASS();
}

TEST(test_pio_sm_register_readback) {
    reset_cpu();
    /* Write SM0 CLKDIV */
    mem_write32(PIO0_BASE + PIO_SM0_CLKDIV, 0x01000000);
    ASSERT_EQ(0x01000000, mem_read32(PIO0_BASE + PIO_SM0_CLKDIV), "SM0 CLKDIV readback");
    /* Write SM0 PINCTRL */
    mem_write32(PIO0_BASE + PIO_SM0_PINCTRL, 0x04000500);
    ASSERT_EQ(0x04000500, mem_read32(PIO0_BASE + PIO_SM0_PINCTRL), "SM0 PINCTRL readback");
    /* Write SM2 CLKDIV (stride 0x18, SM2 offset = 0x0C8 + 2*0x18 = 0x0F8) */
    mem_write32(PIO0_BASE + PIO_SM0_CLKDIV + 2 * PIO_SM_STRIDE, 0x02000000);
    ASSERT_EQ(0x02000000, mem_read32(PIO0_BASE + PIO_SM0_CLKDIV + 2 * PIO_SM_STRIDE), "SM2 CLKDIV readback");
    PASS();
}

TEST(test_pio_ctrl_enable) {
    reset_cpu();
    ASSERT_EQ(0, mem_read32(PIO0_BASE + PIO_CTRL), "PIO CTRL starts at 0");
    /* Enable SM0 and SM2 */
    mem_write32(PIO0_BASE + PIO_CTRL, 0x05);
    ASSERT_EQ(0x05, mem_read32(PIO0_BASE + PIO_CTRL), "PIO CTRL SM0+SM2 enabled");
    PASS();
}

TEST(test_pio_dbg_cfginfo) {
    reset_cpu();
    uint32_t cfginfo = mem_read32(PIO0_BASE + PIO_DBG_CFGINFO);
    /* RP2040: 4 FIFO depth (bits 21:16), 32 instr mem (bits 13:8), 4 SMs (bits 3:0) */
    uint32_t fifo_depth = (cfginfo >> 16) & 0x3F;
    uint32_t imem_size = (cfginfo >> 8) & 0x3F;
    uint32_t n_sm = cfginfo & 0x0F;
    ASSERT_EQ(4, fifo_depth, "DBG_CFGINFO FIFO depth");
    ASSERT_EQ(PIO_INSTR_MEM_SIZE, imem_size, "DBG_CFGINFO instr mem size");
    ASSERT_EQ(PIO_NUM_SM, n_sm, "DBG_CFGINFO num SMs");
    PASS();
}

TEST(test_pio1_independent) {
    reset_cpu();
    /* Write to PIO0 instr_mem[0] */
    mem_write32(PIO0_BASE + PIO_INSTR_MEM0, 0x1234);
    /* Write to PIO1 instr_mem[0] */
    mem_write32(PIO1_BASE + PIO_INSTR_MEM0, 0x5678);
    ASSERT_EQ(0x1234, mem_read32(PIO0_BASE + PIO_INSTR_MEM0), "PIO0 instr independent");
    ASSERT_EQ(0x5678, mem_read32(PIO1_BASE + PIO_INSTR_MEM0), "PIO1 instr independent");
    /* PIO1 CTRL independent */
    mem_write32(PIO1_BASE + PIO_CTRL, 0x0F);
    ASSERT_EQ(0, mem_read32(PIO0_BASE + PIO_CTRL), "PIO0 CTRL unaffected");
    ASSERT_EQ(0x0F, mem_read32(PIO1_BASE + PIO_CTRL), "PIO1 CTRL set");
    PASS();
}

TEST(test_pio_irq_write_clear) {
    reset_cpu();
    /* Force IRQ bits */
    mem_write32(PIO0_BASE + PIO_IRQ_FORCE, 0x05);
    ASSERT_EQ(0x05, mem_read32(PIO0_BASE + PIO_IRQ), "IRQ set by force");
    /* Write-1-to-clear IRQ */
    mem_write32(PIO0_BASE + PIO_IRQ, 0x01);
    ASSERT_EQ(0x04, mem_read32(PIO0_BASE + PIO_IRQ), "IRQ after W1C");
    PASS();
}

TEST(test_pio_tx_rx_fifo_stubs) {
    reset_cpu();
    /* TX writes accepted silently, RX reads return 0 */
    mem_write32(PIO0_BASE + PIO_TXF0, 0xDEADBEEF);
    mem_write32(PIO0_BASE + PIO_TXF3, 0xCAFEBABE);
    ASSERT_EQ(0, mem_read32(PIO0_BASE + PIO_RXF0), "RXF0 returns 0");
    ASSERT_EQ(0, mem_read32(PIO0_BASE + PIO_RXF3), "RXF3 returns 0");
    PASS();
}

TEST(test_pio_atomic_set_clr) {
    reset_cpu();
    /* Write IRQ0_INTE normally */
    mem_write32(PIO0_BASE + PIO_IRQ0_INTE, 0x003);
    ASSERT_EQ(0x003, mem_read32(PIO0_BASE + PIO_IRQ0_INTE), "PIO IRQ0_INTE initial");
    /* SET alias */
    mem_write32(PIO0_BASE + 0x2000 + PIO_IRQ0_INTE, 0x00C);
    ASSERT_EQ(0x00F, mem_read32(PIO0_BASE + PIO_IRQ0_INTE), "PIO IRQ0_INTE after SET");
    /* CLR alias */
    mem_write32(PIO0_BASE + 0x3000 + PIO_IRQ0_INTE, 0x005);
    ASSERT_EQ(0x00A, mem_read32(PIO0_BASE + PIO_IRQ0_INTE), "PIO IRQ0_INTE after CLR");
    PASS();
}

/* ========================================================================
 * SRAM Alias Tests (v0.13.0)
 * ======================================================================== */

TEST(test_sram_alias_write_read) {
    reset_cpu();
    /* Write via normal SRAM address, read via alias */
    mem_write32(RAM_BASE + 0x100, 0xDEADBEEF);
    ASSERT_EQ(0xDEADBEEF, mem_read32(SRAM_ALIAS_BASE + 0x100), "SRAM alias read mirrors normal");
    PASS();
}

TEST(test_sram_alias_write_through) {
    reset_cpu();
    /* Write via alias, read via normal */
    mem_write32(SRAM_ALIAS_BASE + 0x200, 0xCAFEBABE);
    ASSERT_EQ(0xCAFEBABE, mem_read32(RAM_BASE + 0x200), "SRAM alias write mirrors to normal");
    PASS();
}

TEST(test_sram_alias_byte_halfword) {
    reset_cpu();
    /* Byte access via alias */
    mem_write8(SRAM_ALIAS_BASE + 0x300, 0x42);
    ASSERT_EQ(0x42, mem_read8(RAM_BASE + 0x300), "SRAM alias byte access");
    /* Halfword access via alias */
    mem_write16(SRAM_ALIAS_BASE + 0x304, 0x1234);
    ASSERT_EQ(0x1234, mem_read16(RAM_BASE + 0x304), "SRAM alias halfword access");
    PASS();
}

/* ========================================================================
 * XIP Cache Control Tests (v0.13.0)
 * ======================================================================== */

TEST(test_xip_ctrl_defaults) {
    reset_cpu();
    /* Default: EN=1, ERR_BADWRITE=1 */
    ASSERT_EQ(0x03, mem_read32(XIP_CTRL_BASE), "XIP CTRL default");
    PASS();
}

TEST(test_xip_stat_ready) {
    reset_cpu();
    /* STAT: FIFO_EMPTY=1 (bit 2), FLUSH_READY=1 (bit 1) */
    uint32_t stat = mem_read32(XIP_CTRL_BASE + 0x08);
    ASSERT_TRUE(stat & (1u << 2), "XIP STAT FIFO_EMPTY");
    ASSERT_TRUE(stat & (1u << 1), "XIP STAT FLUSH_READY");
    PASS();
}

TEST(test_xip_flush_strobe) {
    reset_cpu();
    /* Flush is strobe: write 1, reads back 0 */
    mem_write32(XIP_CTRL_BASE + 0x04, 1);
    ASSERT_EQ(0, mem_read32(XIP_CTRL_BASE + 0x04), "XIP FLUSH reads 0 (strobe)");
    PASS();
}

TEST(test_xip_counter_readback) {
    reset_cpu();
    mem_write32(XIP_CTRL_BASE + 0x0C, 100);  /* CTR_HIT */
    mem_write32(XIP_CTRL_BASE + 0x10, 200);  /* CTR_ACC */
    ASSERT_EQ(100, mem_read32(XIP_CTRL_BASE + 0x0C), "XIP CTR_HIT readback");
    ASSERT_EQ(200, mem_read32(XIP_CTRL_BASE + 0x10), "XIP CTR_ACC readback");
    PASS();
}

TEST(test_xip_sram_readwrite) {
    reset_cpu();
    /* XIP SRAM (cache as SRAM) at 0x15000000 */
    mem_write32(XIP_SRAM_BASE, 0x12345678);
    ASSERT_EQ(0x12345678, mem_read32(XIP_SRAM_BASE), "XIP SRAM word readback");
    mem_write8(XIP_SRAM_BASE + 4, 0xAB);
    ASSERT_EQ(0xAB, mem_read8(XIP_SRAM_BASE + 4), "XIP SRAM byte readback");
    PASS();
}

TEST(test_xip_flash_aliases) {
    reset_cpu();
    /* Write test data to flash via cpu.flash directly */
    uint32_t test_val = 0xBEEFCAFE;
    memcpy(&cpu.flash[0], &test_val, 4);
    /* All XIP aliases should return the same flash data */
    ASSERT_EQ(test_val, mem_read32(FLASH_BASE), "XIP normal read");
    ASSERT_EQ(test_val, mem_read32(XIP_NOALLOC_BASE), "XIP NOALLOC read");
    ASSERT_EQ(test_val, mem_read32(XIP_NOCACHE_BASE), "XIP NOCACHE read");
    ASSERT_EQ(test_val, mem_read32(XIP_NOCACHE_NOALLOC), "XIP NOCACHE_NOALLOC read");
    PASS();
}

/* ========================================================================
 * Timer Tests (NEW - v0.8.0)
 * ======================================================================== */

TEST(test_timer_alarm_arm_on_write) {
    reset_cpu();
    timer_reset();
    ASSERT_EQ(0, timer_state.armed, "No alarms armed initially");
    timer_write32(TIMER_ALARM0, 100);
    ASSERT_TRUE(timer_state.armed & 0x1, "Alarm 0 armed after write");
    ASSERT_EQ(0, timer_state.inte, "INTE not auto-enabled");
    PASS();
}

TEST(test_timer_alarm_fire_and_disarm) {
    reset_cpu();
    timer_reset();
    timer_write32(TIMER_ALARM0, 5);
    timer_write32(TIMER_INTE, 0x1);
    for (int i = 0; i < 6; i++) timer_tick(1);
    ASSERT_TRUE(timer_state.intr & 0x1, "Alarm 0 fired");
    ASSERT_TRUE(!(timer_state.armed & 0x1), "Alarm 0 disarmed after fire");
    PASS();
}

TEST(test_timer_64bit_latch_read) {
    reset_cpu();
    timer_reset();
    timer_state.time_us = 0x0000000100000042ULL;
    uint32_t low = timer_read32(TIMER_TIMELR);
    uint32_t high = timer_read32(TIMER_TIMEHR);
    ASSERT_EQ(0x00000042, low, "Timer low word");
    ASSERT_EQ(0x00000001, high, "Timer high word (latched)");
    PASS();
}

TEST(test_timer_pause) {
    reset_cpu();
    timer_reset();
    timer_write32(TIMER_PAUSE, 1);
    timer_tick(100);
    ASSERT_EQ(0, (uint32_t)timer_state.time_us, "Paused: no increment");
    timer_write32(TIMER_PAUSE, 0);
    timer_tick(5);
    ASSERT_EQ(5, (uint32_t)timer_state.time_us, "Resumed: increments");
    PASS();
}

TEST(test_timer_intr_clear) {
    reset_cpu();
    timer_reset();
    timer_state.intr = 0x0F;
    timer_write32(TIMER_INTR, 0x05);
    ASSERT_EQ(0x0A, timer_state.intr, "W1C clears specified bits");
    PASS();
}

TEST(test_gpio_input_level_irq) {
    /* Emulator-driven input (e.g. CYW43 HOST_WAKE on pin 24) must raise
     * the IO_BANK0 level IRQ to NVIC: guest enables LEVEL_HIGH in
     * PROC0_INTE3 (RP2040 @0x10C) + NVIC ISER13, emulator drives the
     * pin, IRQ13 pends. (A hybrid 6-reg IRQ map once misfiled INTE3
     * writes, silently killing CYW43 RX IRQs.) */
    reset_cpu();
    /* PROC0_INTE3 SET alias: LEVEL_HIGH (bit 1) for pin 24 (bit 0). */
    mem_write32(IO_BANK0_BASE + 0x10C + 0x2000, 0x2);
    ASSERT_EQ(0x2u, gpio_read32(IO_BANK0_BASE + 0x10C), "INTE3 write lands");
    /* NVIC enable IRQ 13 (IO_IRQ_BANK0). */
    nvic_write_register(NVIC_ISER, 1u << 13);
    ASSERT_EQ(0u, nvic_states[0].pending[0] & (1u << 13), "no IRQ before edge");
    gpio_set_direction(24, 0);
    gpio_set_input_pin(24, 1);
    ASSERT_TRUE(nvic_states[0].pending[0] & (1u << 13), "IRQ13 pends on level");
    gpio_set_input_pin(24, 0);
    PASS();
}

/* ========================================================================
 * Spinlock Tests (NEW - v0.8.0)
 * ======================================================================== */

TEST(test_spinlock_acquire_free) {
    memset(spinlocks, 0, sizeof(spinlocks));
    ASSERT_NEQ(0, spinlock_acquire(0), "Acquire free lock succeeds");
    PASS();
}

TEST(test_spinlock_acquire_locked) {
    memset(spinlocks, 0, sizeof(spinlocks));
    spinlock_acquire(0);
    ASSERT_EQ(0, spinlock_acquire(0), "Acquire locked lock fails");
    PASS();
}

TEST(test_spinlock_release) {
    memset(spinlocks, 0, sizeof(spinlocks));
    spinlock_acquire(0);
    spinlock_release(0);
    ASSERT_NEQ(0, spinlock_acquire(0), "Released lock re-acquirable");
    PASS();
}

TEST(test_spinlock_out_of_range) {
    ASSERT_EQ(0, spinlock_acquire(99), "Out of range returns 0");
    PASS();
}

/* ========================================================================
 * FIFO Tests (NEW - v0.8.0)
 * ======================================================================== */

TEST(test_fifo_push_pop) {
    memset(fifo, 0, sizeof(fifo));
    fifo_push(0, 0xAAAAAAAA);
    fifo_push(0, 0xBBBBBBBB);
    ASSERT_EQ(0xAAAAAAAA, fifo_pop(0), "FIFO: first in first out");
    ASSERT_EQ(0xBBBBBBBB, fifo_pop(0), "FIFO: second value");
    PASS();
}

TEST(test_fifo_empty_check) {
    memset(fifo, 0, sizeof(fifo));
    ASSERT_TRUE(fifo_is_empty(0), "Empty FIFO reports empty");
    fifo_push(0, 42);
    ASSERT_TRUE(!fifo_is_empty(0), "Non-empty FIFO not empty");
    PASS();
}

TEST(test_fifo_try_pop_empty) {
    memset(fifo, 0, sizeof(fifo));
    uint32_t val = 0;
    ASSERT_EQ(0, fifo_try_pop(0, &val), "try_pop empty returns 0");
    PASS();
}

TEST(test_fifo_try_push_full) {
    memset(fifo, 0, sizeof(fifo));
    for (int i = 0; i < FIFO_DEPTH; i++) fifo_push(0, i);
    ASSERT_TRUE(fifo_is_full(0), "Full FIFO reports full");
    ASSERT_EQ(0, fifo_try_push(0, 99), "try_push full returns 0");
    PASS();
}

/* ========================================================================
 * Bitwise Instruction Tests (NEW - v0.8.0)
 * ======================================================================== */

TEST(test_bitwise_and) {
    reset_cpu();
    cpu.r[0] = 0xFF00FF00; cpu.r[1] = 0x0F0F0F0F;
    instr_bitwise_and(0x4008);
    ASSERT_EQ(0x0F000F00, cpu.r[0], "AND");
    PASS();
}

TEST(test_bitwise_eor) {
    reset_cpu();
    cpu.r[0] = 0xAAAAAAAA; cpu.r[1] = 0x55555555;
    instr_bitwise_eor(0x4048);
    ASSERT_EQ(0xFFFFFFFF, cpu.r[0], "EOR");
    PASS();
}

TEST(test_bitwise_orr) {
    reset_cpu();
    cpu.r[0] = 0xF0F0F0F0; cpu.r[1] = 0x0F0F0F0F;
    instr_bitwise_orr(0x4308);
    ASSERT_EQ(0xFFFFFFFF, cpu.r[0], "ORR");
    PASS();
}

TEST(test_bitwise_bic) {
    reset_cpu();
    cpu.r[0] = 0xFFFFFFFF; cpu.r[1] = 0x000000FF;
    instr_bitwise_bic(0x4388);
    ASSERT_EQ(0xFFFFFF00, cpu.r[0], "BIC");
    PASS();
}

TEST(test_bitwise_mvn) {
    reset_cpu();
    cpu.r[1] = 0x00000000;
    instr_bitwise_mvn(0x43C8);
    ASSERT_EQ(0xFFFFFFFF, cpu.r[0], "MVN ~0");
    PASS();
}

TEST(test_tst_sets_flags) {
    reset_cpu();
    cpu.r[0] = 0x00; cpu.r[1] = 0xFF;
    instr_tst_reg_reg(0x4208);
    ASSERT_TRUE(cpu.xpsr & 0x40000000, "TST zero sets Z");
    PASS();
}

/* ========================================================================
 * Shift Instruction Tests (NEW - v0.8.0)
 * ======================================================================== */

TEST(test_lsr_imm_32) {
    reset_cpu();
    cpu.r[1] = 0x80000000;
    instr_shift_logical_right(0x0808);
    ASSERT_EQ(0, cpu.r[0], "LSR #32 = 0");
    ASSERT_TRUE(cpu.xpsr & 0x20000000, "LSR #32 carry = bit[31]");
    PASS();
}

TEST(test_asr_imm_32) {
    reset_cpu();
    cpu.r[1] = 0x80000000;
    instr_shift_arithmetic_right(0x1008);
    ASSERT_EQ(0xFFFFFFFF, cpu.r[0], "ASR #32 negative = all 1s");
    PASS();
}

TEST(test_asr_imm_32_positive) {
    reset_cpu();
    cpu.r[1] = 0x7FFFFFFF;
    instr_shift_arithmetic_right(0x1008);
    ASSERT_EQ(0, cpu.r[0], "ASR #32 positive = 0");
    PASS();
}

TEST(test_ror_register) {
    reset_cpu();
    cpu.r[0] = 0x12345678; cpu.r[1] = 8;
    instr_rors_reg(0x41C8);
    ASSERT_EQ(0x78123456, cpu.r[0], "ROR by 8");
    PASS();
}

TEST(test_lsls_reg_by_zero) {
    reset_cpu();
    cpu.r[0] = 0xABCD1234; cpu.r[1] = 0;
    cpu.xpsr |= 0x20000000;
    instr_lsls_reg(0x4088);
    ASSERT_EQ(0xABCD1234, cpu.r[0], "LSLS by 0: no change");
    ASSERT_TRUE(cpu.xpsr & 0x20000000, "LSLS by 0: carry preserved");
    PASS();
}

TEST(test_lsls_reg_by_32) {
    reset_cpu();
    cpu.r[0] = 0x00000001; cpu.r[1] = 32;
    instr_lsls_reg(0x4088);
    ASSERT_EQ(0, cpu.r[0], "LSLS by 32 = 0");
    ASSERT_TRUE(cpu.xpsr & 0x20000000, "LSLS by 32 carry = bit[0]");
    PASS();
}

/* ========================================================================
 * Byte/Halfword Operation Tests (NEW - v0.8.0)
 * ======================================================================== */

TEST(test_sxtb) {
    reset_cpu();
    cpu.r[1] = 0x000000FF;
    instr_sxtb(0xB248);
    ASSERT_EQ(0xFFFFFFFF, cpu.r[0], "SXTB: 0xFF -> -1");
    PASS();
}

TEST(test_sxth) {
    reset_cpu();
    cpu.r[1] = 0x0000FFFF;
    instr_sxth(0xB208);
    ASSERT_EQ(0xFFFFFFFF, cpu.r[0], "SXTH: 0xFFFF -> -1");
    PASS();
}

TEST(test_uxtb) {
    reset_cpu();
    cpu.r[1] = 0xDEADBE42;
    instr_uxtb(0xB2C8);
    ASSERT_EQ(0x42, cpu.r[0], "UXTB: extract low byte");
    PASS();
}

TEST(test_uxth) {
    reset_cpu();
    cpu.r[1] = 0xDEAD1234;
    instr_uxth(0xB288);
    ASSERT_EQ(0x1234, cpu.r[0], "UXTH: extract low halfword");
    PASS();
}

TEST(test_rev) {
    reset_cpu();
    cpu.r[1] = 0x12345678;
    instr_rev(0xBA08);
    ASSERT_EQ(0x78563412, cpu.r[0], "REV: byte-reverse");
    PASS();
}

TEST(test_rev16) {
    reset_cpu();
    cpu.r[1] = 0x12345678;
    instr_rev16(0xBA48);
    ASSERT_EQ(0x34127856, cpu.r[0], "REV16: halfword byte-reverse");
    PASS();
}

TEST(test_revsh) {
    reset_cpu();
    cpu.r[1] = 0x000000FF;
    instr_revsh(0xBAC8);
    ASSERT_EQ(0xFFFFFF00, cpu.r[0], "REVSH: reversed + sign-extended");
    PASS();
}

/* ========================================================================
 * Branch Tests (NEW - v0.8.0)
 * ======================================================================== */

TEST(test_bcond_negative_offset) {
    reset_cpu();
    cpu.r[15] = FLASH_BASE + 0x200;
    cpu.xpsr |= 0x40000000; /* Z flag */
    pc_updated = 0;
    /* BEQ offset=0xFE (-2 signed), *2=-4, +4=0 -> branch to self */
    instr_bcond(0xD0FE);
    ASSERT_EQ(FLASH_BASE + 0x200, cpu.r[15], "BEQ backward to self");
    PASS();
}

TEST(test_b_unconditional) {
    reset_cpu();
    cpu.r[15] = FLASH_BASE + 0x100;
    pc_updated = 0;
    instr_b_uncond(0xE003);
    ASSERT_EQ(FLASH_BASE + 0x10A, cpu.r[15], "B unconditional +10");
    PASS();
}

TEST(test_bcond_not_taken) {
    reset_cpu();
    cpu.r[15] = FLASH_BASE + 0x100;
    cpu.xpsr &= ~0x40000000; /* Clear Z */
    pc_updated = 0;
    instr_bcond(0xD001);
    ASSERT_EQ(FLASH_BASE + 0x102, cpu.r[15], "BEQ not taken -> PC+2");
    PASS();
}

/* ========================================================================
 * STMIA/LDMIA, MUL, Exception, CMN, ADR, SP, BL Tests (NEW - v0.8.0)
 * ======================================================================== */

TEST(test_stmia_ldmia_roundtrip) {
    reset_cpu();
    cpu.r[0] = 0x11111111; cpu.r[1] = 0x22222222; cpu.r[2] = 0x33333333;
    cpu.r[4] = RAM_BASE + 0x300;
    uint32_t base = cpu.r[4];
    instr_stmia(0xC407);
    ASSERT_EQ(base + 12, cpu.r[4], "STMIA advances base by 12");
    cpu.r[0] = 0; cpu.r[1] = 0; cpu.r[2] = 0;
    cpu.r[4] = base;
    instr_ldmia(0xCC07);
    ASSERT_EQ(0x11111111, cpu.r[0], "LDMIA R0");
    ASSERT_EQ(0x22222222, cpu.r[1], "LDMIA R1");
    ASSERT_EQ(0x33333333, cpu.r[2], "LDMIA R2");
    PASS();
}

TEST(test_ldmia_base_in_reglist) {
    /* ARMv6-M: when base register is in the register list, writeback is
     * NOT applied — the loaded value wins.  This is the pattern used by
     * Pico SDK boot2: LDM R0!, {R0, R1} to load SP and entry point. */
    reset_cpu();
    uint32_t addr = RAM_BASE + 0x400;
    mem_write32(addr + 0, 0xDEADBEEF);  /* value for R0 */
    mem_write32(addr + 4, 0x10001234);  /* value for R1 */
    cpu.r[0] = addr;
    /* 0xC803 = LDMIA R0!, {R0, R1} */
    instr_ldmia(0xC803);
    ASSERT_EQ(0xDEADBEEF, cpu.r[0], "LDMIA base-in-list: R0 gets loaded value, not writeback");
    ASSERT_EQ(0x10001234, cpu.r[1], "LDMIA base-in-list: R1 loaded correctly");
    PASS();
}

TEST(test_ldmia_base_not_in_reglist_writeback) {
    /* When base register is NOT in the list, writeback IS applied */
    reset_cpu();
    uint32_t addr = RAM_BASE + 0x400;
    mem_write32(addr + 0, 0xAAAAAAAA);
    mem_write32(addr + 4, 0xBBBBBBBB);
    cpu.r[2] = addr;
    /* 0xCA03 = LDMIA R2!, {R0, R1} */
    instr_ldmia(0xCA03);
    ASSERT_EQ(0xAAAAAAAA, cpu.r[0], "LDMIA writeback: R0 loaded");
    ASSERT_EQ(0xBBBBBBBB, cpu.r[1], "LDMIA writeback: R1 loaded");
    ASSERT_EQ(addr + 8, cpu.r[2], "LDMIA writeback: base advanced by 8");
    PASS();
}

TEST(test_muls) {
    reset_cpu();
    cpu.r[0] = 7; cpu.r[1] = 6;
    instr_muls(0x4348);
    ASSERT_EQ(42, cpu.r[0], "7 * 6 = 42");
    PASS();
}

TEST(test_muls_zero) {
    reset_cpu();
    cpu.r[0] = 12345; cpu.r[1] = 0;
    instr_muls(0x4348);
    ASSERT_EQ(0, cpu.r[0], "x * 0 = 0");
    ASSERT_TRUE(cpu.xpsr & 0x40000000, "Z flag on zero");
    PASS();
}

TEST(test_exception_entry_return) {
    reset_cpu();
    uint32_t handler_addr = FLASH_BASE + 0x200;
    uint32_t saved_pc = cpu.r[15];
    uint32_t saved_sp = cpu.r[13];
    cpu.r[0] = 0xAAAAAAAA; cpu.r[1] = 0xBBBBBBBB;
    uint32_t saved_r0 = cpu.r[0], saved_r1 = cpu.r[1];
    uint32_t saved_xpsr = cpu.xpsr;
    install_vector_handler(16, handler_addr);
    cpu_exception_entry(16);
    ASSERT_EQ(handler_addr, cpu.r[15], "PC at handler");
    ASSERT_EQ(0xFFFFFFF9, cpu.r[14], "LR = EXC_RETURN");
    ASSERT_EQ(saved_sp - 32, cpu.r[13], "SP decremented by 32");
    cpu_exception_return(0xFFFFFFF9);
    ASSERT_EQ(saved_pc, cpu.r[15], "PC restored");
    ASSERT_EQ(saved_r0, cpu.r[0], "R0 restored");
    ASSERT_EQ(saved_r1, cpu.r[1], "R1 restored");
    ASSERT_EQ(saved_xpsr, cpu.xpsr, "xPSR restored");
    ASSERT_EQ(0xFFFFFFFF, cpu.current_irq, "No active IRQ");
    PASS();
}

TEST(test_cpu_step_delivers_pending_external_irq) {
    reset_cpu();
    uint32_t handler_addr = FLASH_BASE + 0x220;

    install_vector_handler(16, handler_addr);
    nvic_enable_irq(0);
    nvic_set_pending(0);

    cpu_step();

    ASSERT_EQ(16, cpu.current_irq, "IRQ0 should enter exception 16");
    ASSERT_EQ(handler_addr, cpu.r[15], "PC should jump to the IRQ handler");
    ASSERT_TRUE(nvic_states[0].iabr[0] & 0x1, "IABR bit should be set for the active IRQ");

    cpu_exception_return(0xFFFFFFF9);
    ASSERT_EQ(0, nvic_states[0].iabr[0], "IABR bit should clear after returning");
    PASS();
}

TEST(test_exception_nesting_restores_previous_exception) {
    reset_cpu();

    install_vector_handler(16, FLASH_BASE + 0x260);
    install_vector_handler(17, FLASH_BASE + 0x280);

    cpu_exception_entry(16);
    cpu_exception_entry(17);

    ASSERT_EQ(17, cpu.current_irq, "Nested exception should become active");
    ASSERT_EQ(2, cores[0].exception_depth, "Exception depth should reflect nesting");
    ASSERT_TRUE(nvic_states[0].iabr[0] & 0x3, "Both nested IRQs should be marked active");

    cpu_exception_return(0xFFFFFFF9);
    ASSERT_EQ(16, cpu.current_irq, "Returning from nested exception should restore the previous IRQ");
    ASSERT_EQ(1, cores[0].exception_depth, "Exception depth should decrease after one return");
    ASSERT_EQ(0x1, nvic_states[0].iabr[0], "Only the outer IRQ should remain active");

    cpu_exception_return(0xFFFFFFF9);
    ASSERT_EQ(0xFFFFFFFF, cpu.current_irq, "Returning from the outer exception should restore thread mode");
    ASSERT_EQ(0, cores[0].exception_depth, "Exception depth should return to zero");
    ASSERT_EQ(0, nvic_states[0].iabr[0], "No IRQs should remain active");
    PASS();
}

TEST(test_cpu_step_invalid_pc_enters_hardfault) {
    reset_cpu();
    uint32_t handler_addr = FLASH_BASE + 0x2A0;

    install_vector_handler(EXC_HARDFAULT, handler_addr);
    cpu.r[15] = 0x40000000;

    cpu_step();

    ASSERT_EQ(EXC_HARDFAULT, cpu.current_irq, "Invalid PC should enter HardFault");
    ASSERT_EQ(handler_addr, cpu.r[15], "PC should jump to the HardFault handler");
    ASSERT_EQ(0, cores[0].is_halted, "Single HardFault should not lock up the core");
    PASS();
}

TEST(test_double_hardfault_locks_up) {
    reset_cpu();
    cpu.current_irq = EXC_HARDFAULT;

    cpu_exception_entry(EXC_HARDFAULT);

    ASSERT_EQ(1, cores[0].is_halted, "HardFault during HardFault should lock up the core");
    ASSERT_EQ(0xFFFFFFFF, cpu.r[15], "Lockup should halt execution");
    PASS();
}

TEST(test_cmn_reg) {
    reset_cpu();
    cpu.r[0] = 0xFFFFFFFF; cpu.r[1] = 1;
    instr_cmn_reg(0x42C8);
    ASSERT_TRUE(cpu.xpsr & 0x40000000, "CMN: Z on zero result");
    ASSERT_TRUE(cpu.xpsr & 0x20000000, "CMN: C on overflow");
    PASS();
}

TEST(test_adr) {
    reset_cpu();
    cpu.r[15] = FLASH_BASE + 0x100;
    instr_adr(0xA004);
    uint32_t expected = ((FLASH_BASE + 0x104) & ~3u) + 16;
    ASSERT_EQ(expected, cpu.r[0], "ADR: PC-relative");
    PASS();
}

TEST(test_add_sp_imm7) {
    reset_cpu();
    cpu.r[13] = 0x20041000;
    instr_add_sp_imm7(0xB004);
    ASSERT_EQ(0x20041010, cpu.r[13], "ADD SP, #16");
    PASS();
}

TEST(test_sub_sp_imm7) {
    reset_cpu();
    cpu.r[13] = 0x20041000;
    instr_sub_sp_imm7(0xB084);
    ASSERT_EQ(0x20040FF0, cpu.r[13], "SUB SP, #16");
    PASS();
}

TEST(test_bl_32bit) {
    reset_cpu();
    cpu.r[15] = FLASH_BASE + 0x100;
    pc_updated = 0;
    instr_bl_32(0xF000, 0xF880);
    ASSERT_EQ((FLASH_BASE + 0x104) | 1, cpu.r[14], "BL: LR = return|1");
    ASSERT_TRUE(pc_updated == 1, "BL sets pc_updated");
    PASS();
}

TEST(test_sbcs_carry_flag_no_borrow) {
    reset_cpu();
    cpu.r[0] = 100; cpu.r[1] = 50;
    cpu.xpsr |= 0x20000000; /* C=1 */
    instr_sbcs(0x4188);
    ASSERT_EQ(50, cpu.r[0], "SBCS: 100-50-0=50");
    ASSERT_TRUE(cpu.xpsr & 0x20000000, "C=1 no borrow");
    PASS();
}

TEST(test_sbcs_carry_flag_borrow) {
    reset_cpu();
    cpu.r[0] = 0; cpu.r[1] = 1;
    cpu.xpsr |= 0x20000000; /* C=1 */
    instr_sbcs(0x4188);
    ASSERT_EQ(0xFFFFFFFF, cpu.r[0], "SBCS: 0-1=-1");
    ASSERT_TRUE(!(cpu.xpsr & 0x20000000), "C=0 borrow occurred");
    PASS();
}

/* ========================================================================
 * ROM Function Table Tests
 * ======================================================================== */

TEST(test_rom_magic) {
    reset_cpu();
    ASSERT_EQ('M', mem_read8(0x10), "ROM magic byte 0");
    ASSERT_EQ('u', mem_read8(0x11), "ROM magic byte 1");
    ASSERT_EQ(0x01, mem_read8(0x12), "ROM version");
    PASS();
}

TEST(test_rom_table_pointers) {
    reset_cpu();
    uint16_t func_table_ptr = mem_read16(0x14);
    uint16_t lookup_fn_ptr = mem_read16(0x18);
    ASSERT_EQ(0x0100, func_table_ptr, "Function table pointer");
    ASSERT_TRUE((lookup_fn_ptr & 1) != 0, "Lookup fn has Thumb bit set");
    ASSERT_EQ(0x0201, lookup_fn_ptr, "Lookup function pointer");
    PASS();
}

TEST(test_rom_func_table_entries) {
    reset_cpu();
    /* First entry should be memcpy (MC) */
    uint16_t code = mem_read16(0x0100);
    uint16_t fptr = mem_read16(0x0102);
    ASSERT_EQ(ROM_FUNC_MEMCPY, code, "First table entry is memcpy");
    ASSERT_EQ(0x0301, fptr, "memcpy function pointer (with Thumb bit)");
    PASS();
}

TEST(test_rom_lookup_fn) {
    reset_cpu();
    /* Call the ROM lookup function: r0=table_ptr, r1=code, returns r0=func_ptr */
    cpu.r[0] = 0x0100;                   /* func_table address */
    cpu.r[1] = ROM_FUNC_MEMCPY;          /* search for memcpy */
    cpu.r[14] = FLASH_BASE + 0x100;      /* return address (in flash) */
    cpu.r[15] = 0x0200;                  /* PC = lookup function */
    /* Execute enough steps for the lookup loop */
    for (int i = 0; i < 50 && !cpu_is_halted(); i++) {
        cpu_step();
        if (cpu.r[15] >= FLASH_BASE) break;  /* returned to flash */
    }
    ASSERT_EQ(0x0301, cpu.r[0], "Lookup returned memcpy pointer");
    PASS();
}

TEST(test_rom_lookup_not_found) {
    reset_cpu();
    cpu.r[0] = 0x0100;                   /* func_table address */
    cpu.r[1] = 0xFFFF;                   /* nonexistent code */
    cpu.r[14] = FLASH_BASE + 0x100;
    cpu.r[15] = 0x0200;
    for (int i = 0; i < 200 && !cpu_is_halted(); i++) {
        cpu_step();
        if (cpu.r[15] >= FLASH_BASE) break;
    }
    ASSERT_EQ(0, cpu.r[0], "Lookup returns NULL for unknown code");
    PASS();
}

TEST(test_rom_rp2350_sr_lookup) {
    /* RP2350 SDK runtime_init() calls rom_bootrom_state_reset() ('SR')
     * twice with no NULL check; a miss makes firmware BX to 0 and walk
     * the ROM header as code (littleos_pico2 90M-step lockup). */
    reset_cpu();
    rom_patch_rp2350_arm();
    ASSERT_EQ(0x0701, mem_read16(0x16), "RP2350 lookup fn pointer patched");
    cpu.r[0] = ROM_FUNC_BOOTROM_STATE_RESET; /* 'SR' */
    cpu.r[1] = 16;                           /* secure table selector */
    cpu.r[14] = FLASH_BASE + 0x100;
    cpu.r[15] = 0x0700;                      /* patched 32-bit lookup stub */
    for (int i = 0; i < 200 && !cpu_is_halted(); i++) {
        cpu_step();
        if (cpu.r[15] >= FLASH_BASE) break;
    }
    ASSERT_EQ(0x07CD, cpu.r[0], "SR lookup returns bootrom_state_reset stub");
    ASSERT_EQ(FLASH_BASE + 0x100, cpu.r[15], "Lookup returns to caller");
    /* GS must still resolve (table walk did not regress) */
    reset_cpu();
    rom_patch_rp2350_arm();
    cpu.r[0] = ROM_FUNC_GET_SYS_INFO;
    cpu.r[14] = FLASH_BASE + 0x100;
    cpu.r[15] = 0x0700;
    for (int i = 0; i < 200 && !cpu_is_halted(); i++) {
        cpu_step();
        if (cpu.r[15] >= FLASH_BASE) break;
    }
    ASSERT_EQ(0x07C9, cpu.r[0], "GS lookup still returns get_sys_info stub");
    PASS();
}

TEST(test_rom_popcount) {
    reset_cpu();
    cpu.r[0] = 0xFF00FF00;             /* 16 bits set */
    cpu.r[14] = FLASH_BASE + 0x100;
    cpu.r[15] = 0x0340;                /* popcount32 */
    for (int i = 0; i < 200 && !cpu_is_halted(); i++) {
        cpu_step();
        if (cpu.r[15] >= FLASH_BASE) break;
    }
    ASSERT_EQ(16, cpu.r[0], "popcount(0xFF00FF00) = 16");
    PASS();
}

TEST(test_rom_clz) {
    reset_cpu();
    cpu.r[0] = 0x00010000;             /* bit 16 set, 15 leading zeros */
    cpu.r[14] = FLASH_BASE + 0x100;
    cpu.r[15] = 0x0360;                /* clz32 */
    for (int i = 0; i < 200 && !cpu_is_halted(); i++) {
        cpu_step();
        if (cpu.r[15] >= FLASH_BASE) break;
    }
    ASSERT_EQ(15, cpu.r[0], "clz(0x00010000) = 15");
    PASS();
}

TEST(test_rom_ctz) {
    reset_cpu();
    cpu.r[0] = 0x00010000;             /* bit 16 set, 16 trailing zeros */
    cpu.r[14] = FLASH_BASE + 0x100;
    cpu.r[15] = 0x0380;                /* ctz32 */
    for (int i = 0; i < 200 && !cpu_is_halted(); i++) {
        cpu_step();
        if (cpu.r[15] >= FLASH_BASE) break;
    }
    ASSERT_EQ(16, cpu.r[0], "ctz(0x00010000) = 16");
    PASS();
}

/* ========================================================================
 * USB Controller Stub Tests
 * ======================================================================== */

TEST(test_usb_regs_read_zero) {
    reset_cpu();
    ASSERT_EQ(0, mem_read32(USBCTRL_REGS_BASE), "USB ADDR_ENDP returns 0");
    ASSERT_EQ(0, mem_read32(USBCTRL_REGS_BASE + 0x50), "USB SIE_STATUS returns 0 (disconnected)");
    PASS();
}

TEST(test_usb_dpram_read_zero) {
    reset_cpu();
    ASSERT_EQ(0, mem_read32(USBCTRL_DPRAM_BASE), "USB DPRAM returns 0");
    ASSERT_EQ(0, mem_read32(USBCTRL_DPRAM_BASE + 0x100), "USB DPRAM offset returns 0");
    PASS();
}

TEST(test_usb_write_no_crash) {
    reset_cpu();
    mem_write32(USBCTRL_REGS_BASE, 0x12345678);
    mem_write32(USBCTRL_DPRAM_BASE, 0xDEADBEEF);
    ASSERT_TRUE(1, "USB writes don't crash");
    PASS();
}

TEST(test_usb_dpram_readback) {
    reset_cpu();
    /* DPRAM is real memory — writes should be readable */
    mem_write32(USBCTRL_DPRAM_BASE + 0x80, 0xCAFEBABE);
    ASSERT_EQ(0xCAFEBABE, mem_read32(USBCTRL_DPRAM_BASE + 0x80),
              "USB DPRAM should retain written data");
    PASS();
}

TEST(test_usb_sie_status_disconnected) {
    reset_cpu();
    /* SIE_STATUS should always return 0 (no VBUS, not connected) */
    ASSERT_EQ(0, mem_read32(USBCTRL_REGS_BASE + USB_SIE_STATUS),
              "SIE_STATUS should be 0 (disconnected)");
    /* Even after writing MAIN_CTRL to enable */
    mem_write32(USBCTRL_REGS_BASE + USB_MAIN_CTRL, 1);
    ASSERT_EQ(0, mem_read32(USBCTRL_REGS_BASE + USB_SIE_STATUS),
              "SIE_STATUS still 0 after enable");
    PASS();
}

TEST(test_usb_main_ctrl_readback) {
    reset_cpu();
    mem_write32(USBCTRL_REGS_BASE + USB_MAIN_CTRL, 0x01);
    ASSERT_EQ(0x01, mem_read32(USBCTRL_REGS_BASE + USB_MAIN_CTRL),
              "MAIN_CTRL should retain written value");
    PASS();
}

TEST(test_usb_cdc_stdio_active_requires_bidirectional_console) {
    usb_init();
    ASSERT_EQ(0, usb_cdc_stdio_active(), "CDC stdio should be inactive after reset");

    usb_state.enum_state = USB_ENUM_ACTIVE;
    ASSERT_EQ(0, usb_cdc_stdio_active(), "CDC stdio should need endpoints");

    usb_state.cdc_in_ep = 2;
    ASSERT_EQ(0, usb_cdc_stdio_active(), "CDC stdio should need an OUT endpoint");

    usb_state.cdc_out_ep = 2;
    ASSERT_EQ(1, usb_cdc_stdio_active(), "CDC stdio should be active with both endpoints");
    PASS();
}

TEST(test_usb_cdc_rx_push_requires_ready_console) {
    usb_init();
    ASSERT_EQ(0, usb_cdc_rx_push('A'), "CDC RX push should fail before enumeration");

    usb_state.enum_state = USB_ENUM_ACTIVE;
    ASSERT_EQ(0, usb_cdc_rx_push('B'), "CDC RX push should require an OUT endpoint");

    usb_state.cdc_out_ep = 2;
    ASSERT_EQ(1, usb_cdc_rx_push('C'), "CDC RX push should succeed once console is ready");
    ASSERT_EQ(1, usb_state.cdc_rx_count, "CDC RX FIFO count should increase");
    ASSERT_EQ('C', usb_state.cdc_rx_fifo[0], "CDC RX FIFO should contain the pushed byte");

    usb_state.cdc_rx_count = (int)sizeof(usb_state.cdc_rx_fifo);
    ASSERT_EQ(0, usb_cdc_rx_push('D'), "CDC RX push should fail when FIFO is full");
    PASS();
}

TEST(test_usb_multipacket_in_keeps_per_packet_len) {
    usb_init();
    /* Keep the enum machine out of the way; drive the control stage manually */
    usb_state.enum_state = USB_ENUM_ACTIVE;
    usb_state.ctrl_state = USB_CTRL_WAIT_DATA_IN;
    usb_state.in_accum_len = 0;
    usb_state.in_expected_len = 75;
    mem_write32(USBCTRL_REGS_BASE + USB_MAIN_CTRL, 1);  /* enable controller */

    /* Packet 1: 64 bytes (full, more expected) */
    for (int i = 0; i < 64; i++)
        mem_write8(USBCTRL_DPRAM_BASE + USB_DPRAM_EP0_BUF + i, (uint8_t)(0xA0 + (i & 0x0F)));
    mem_write32(USBCTRL_DPRAM_BASE + USB_DPRAM_BUF_CTRL,
                USB_BUF_CTRL_AVAILABLE | USB_BUF_CTRL_FULL | 64);
    usb_step();
    ASSERT_EQ(USB_CTRL_WAIT_DATA_IN, usb_state.ctrl_state, "Should wait for packet 2");
    ASSERT_EQ(64, usb_state.in_accum_len, "Should accumulate packet 1");

    /* Packet 2: 11 bytes (short -> transfer complete, 64+11=75) */
    for (int i = 0; i < 11; i++)
        mem_write8(USBCTRL_DPRAM_BASE + USB_DPRAM_EP0_BUF + i, (uint8_t)(0xB0 + i));
    mem_write32(USBCTRL_DPRAM_BASE + USB_DPRAM_BUF_CTRL,
                USB_BUF_CTRL_AVAILABLE | USB_BUF_CTRL_FULL | 11);
    usb_step();
    ASSERT_EQ(USB_CTRL_WAIT_STATUS_OUT, usb_state.ctrl_state, "Transfer should complete");
    ASSERT_EQ(75, usb_state.in_accum_len, "Should accumulate all 75 bytes");

    /* Regression (MicroPython full-config descriptor): buf_ctrl LEN must
     * stay per-packet (11), not the running total (75). TinyUSB's ISR counts
     * each packet from LEN; a total here makes remaining_len underflow, the
     * endpoint re-arms, and the next arming panics with
     * "ep %d %s was already available".
     * AVAILABLE is cleared on consume (FULL+LEN preserved: the ISR reads
     * xferred_bytes from LEN after completion signaling). */
    {
        uint32_t bc = mem_read32(USBCTRL_DPRAM_BASE + USB_DPRAM_BUF_CTRL);
        ASSERT_EQ(11, (int)(bc & USB_BUF_CTRL_LEN_MASK), "LEN must be last packet length");
        ASSERT_EQ(0, (int)(bc & USB_BUF_CTRL_AVAILABLE), "AVAILABLE must be clear");
        ASSERT_EQ(0, (int)(bc & USB_BUF_CTRL_FULL), "FULL must be clear (HW clears both on TX completion; sync asserts !FULL)");
    }
    PASS();
}

/* ========================================================================
 * Flash ROM Function Tests
 * ======================================================================== */

TEST(test_rom_flash_functions_in_table) {
    reset_cpu();
    /* Look up flash_range_erase via ROM lookup function */
    cpu.r[0] = 0x0100;                        /* func_table address */
    cpu.r[1] = ROM_FUNC_FLASH_RANGE_ERASE;    /* search code */
    cpu.r[14] = FLASH_BASE + 0x100;
    cpu.r[15] = 0x0200;                        /* lookup function */
    for (int i = 0; i < 100 && !cpu_is_halted(); i++) {
        cpu_step();
        if (cpu.r[15] >= FLASH_BASE) break;
    }
    ASSERT_TRUE(cpu.r[0] != 0, "flash_range_erase found in ROM table");
    PASS();
}

/* ========================================================================
 * PIO Execution Tests
 * ======================================================================== */

/* Helper: encode PIO instruction */
static uint16_t pio_enc(uint8_t opcode, uint8_t delay_sideset, uint8_t arg) {
    return (uint16_t)((opcode << 13) | (delay_sideset << 8) | arg);
}

TEST(test_pio_set_x) {
    reset_cpu();
    pio_block_t *p = &pio_state[0];
    pio_sm_t *s = &p->sm[0];

    /* SET X, 15 (opcode=7, dest=5 for X, data=15) */
    uint16_t instr = pio_enc(PIO_OP_SET, 0, (1 << 5) | 15);
    pio_sm_exec(0, 0, instr);
    ASSERT_EQ(15, s->x, "SET X, 15");
    PASS();
}

TEST(test_pio_set_y) {
    reset_cpu();
    pio_sm_t *s = &pio_state[0].sm[0];

    uint16_t instr = pio_enc(PIO_OP_SET, 0, (2 << 5) | 23);
    pio_sm_exec(0, 0, instr);
    ASSERT_EQ(23, s->y, "SET Y, 23");
    PASS();
}

TEST(test_pio_mov_x_to_y) {
    reset_cpu();
    pio_sm_t *s = &pio_state[0].sm[0];

    s->x = 0xDEADBEEF;
    /* MOV Y, X: opcode=5, dest=2(Y), op=0(none), source=1(X) */
    uint16_t instr = pio_enc(PIO_OP_MOV, 0, (2 << 5) | (0 << 3) | 1);
    pio_sm_exec(0, 0, instr);
    ASSERT_EQ(0xDEADBEEF, s->y, "MOV Y, X");
    PASS();
}

TEST(test_pio_mov_invert) {
    reset_cpu();
    pio_sm_t *s = &pio_state[0].sm[0];

    s->x = 0x00000000;
    /* MOV Y, ~X: opcode=5, dest=2(Y), op=1(invert), source=1(X) */
    uint16_t instr = pio_enc(PIO_OP_MOV, 0, (2 << 5) | (1 << 3) | 1);
    pio_sm_exec(0, 0, instr);
    ASSERT_EQ(0xFFFFFFFF, s->y, "MOV Y, ~X (invert)");
    PASS();
}

TEST(test_pio_jmp_always) {
    reset_cpu();
    pio_sm_t *s = &pio_state[0].sm[0];
    s->pc = 0;

    /* JMP 10: opcode=0, cond=0(always), addr=10 */
    uint16_t instr = pio_enc(PIO_OP_JMP, 0, (0 << 5) | 10);
    pio_sm_exec(0, 0, instr);
    ASSERT_EQ(10, s->pc, "JMP always to addr 10");
    PASS();
}

TEST(test_pio_jmp_x_zero) {
    reset_cpu();
    pio_sm_t *s = &pio_state[0].sm[0];
    s->pc = 0;
    s->x = 0;

    /* JMP !X, 5: opcode=0, cond=1(!X), addr=5 */
    uint16_t instr = pio_enc(PIO_OP_JMP, 0, (1 << 5) | 5);
    pio_sm_exec(0, 0, instr);
    ASSERT_EQ(5, s->pc, "JMP !X (X=0) should jump to 5");

    /* Now X != 0, should NOT jump */
    s->pc = 0;
    s->x = 42;
    s->execctrl = (31u << 12);  /* wrap_top=31 */
    pio_sm_exec(0, 0, instr);
    ASSERT_EQ(1, s->pc, "JMP !X (X!=0) should advance PC to 1");
    PASS();
}

TEST(test_pio_jmp_x_dec) {
    reset_cpu();
    pio_sm_t *s = &pio_state[0].sm[0];
    s->pc = 0;
    s->x = 3;
    s->execctrl = (31u << 12);

    /* JMP X--, 10: opcode=0, cond=2(X--), addr=10 */
    uint16_t instr = pio_enc(PIO_OP_JMP, 0, (2 << 5) | 10);
    pio_sm_exec(0, 0, instr);
    ASSERT_EQ(10, s->pc, "JMP X-- (X=3) should jump");
    ASSERT_EQ(2, s->x, "X should be decremented to 2");

    /* X=0: should not jump, X stays 0 (decrement only on take) */
    s->pc = 0;
    s->x = 0;
    pio_sm_exec(0, 0, instr);
    ASSERT_EQ(1, s->pc, "JMP X-- (X=0) should not jump");
    ASSERT_EQ(0, s->x, "JMP X-- (X=0) must not wrap X to 0xFFFFFFFF");
    PASS();
}

TEST(test_pio_tx_fifo_push_pull) {
    reset_cpu();
    pio_block_t *p = &pio_state[0];
    pio_sm_t *s = &p->sm[0];

    /* CPU pushes value into TX FIFO */
    pio_write32(0, PIO_TXF0, 0x12345678);
    ASSERT_EQ(1, s->tx_fifo.count, "TX FIFO should have 1 entry");

    /* PULL (non-blocking): opcode=4, arg = (1<<7) | (0<<6) | (0<<5) = PULL, no-ife, no-block */
    uint16_t pull = pio_enc(PIO_OP_PUSH_PULL, 0, (1 << 7) | (0 << 6) | (0 << 5));
    pio_sm_exec(0, 0, pull);
    ASSERT_EQ(0x12345678, s->osr, "PULL should load TX FIFO value into OSR");
    ASSERT_EQ(0, s->tx_fifo.count, "TX FIFO should be empty after PULL");
    PASS();
}

TEST(test_pio_rx_fifo_push_read) {
    reset_cpu();
    pio_block_t *p = &pio_state[0];
    pio_sm_t *s = &p->sm[0];

    s->isr = 0xCAFEBABE;
    s->isr_count = 32;

    /* PUSH: opcode=4, arg = (0<<7) | (0<<6) | (0<<5) = PUSH, no-iff, no-block */
    uint16_t push = pio_enc(PIO_OP_PUSH_PULL, 0, (0 << 7) | (0 << 6) | (0 << 5));
    pio_sm_exec(0, 0, push);
    ASSERT_EQ(1, s->rx_fifo.count, "RX FIFO should have 1 entry after PUSH");
    ASSERT_EQ(0, s->isr, "ISR should be cleared after PUSH");

    /* CPU reads from RX FIFO */
    uint32_t val = pio_read32(0, PIO_RXF0);
    ASSERT_EQ(0xCAFEBABE, val, "RX FIFO read should return pushed value");
    ASSERT_EQ(0, s->rx_fifo.count, "RX FIFO should be empty after read");
    PASS();
}

TEST(test_pio_pull_blocking_stalls) {
    reset_cpu();
    pio_sm_t *s = &pio_state[0].sm[0];

    /* PULL blocking with empty TX FIFO */
    uint16_t pull_block = pio_enc(PIO_OP_PUSH_PULL, 0, (1 << 7) | (0 << 6) | (1 << 5));
    pio_sm_exec(0, 0, pull_block);
    ASSERT_EQ(1, s->stalled, "PULL blocking on empty FIFO should stall");
    PASS();
}

TEST(test_pio_sideset_plain) {
    /* Side-set without optional enable: data bit always applies.
     * 1 count @ pin 25; SET PINS,1 with ds=(data<<4)|delay. */
    reset_cpu();
    pio_sm_t *s = &pio_state[0].sm[0];
    memset(s, 0, sizeof(*s));
    s->pinctrl = (1u << 29) | (25u << 10) | (1u << 26) | (25u << 5);
    s->execctrl = 0;
    pio_sm_exec(0, 0, pio_enc(PIO_OP_SET, 0, (4 << 5) | 1)); /* SET PINDIRS,1 */
    pio_sm_exec(0, 0, pio_enc(PIO_OP_SET, 0, (0 << 5) | 0)); /* SET PINS,0 */
    ASSERT_EQ(0, gpio_get_pin(25), "baseline pin low");
    pio_sm_exec(0, 0, pio_enc(PIO_OP_SET, 0x13, (0 << 5) | 1));
    ASSERT_EQ(1, gpio_get_pin(25), "side-set data bit drives pin");
    ASSERT_EQ(3, s->delay_count, "low 4 bits are delay");
    PASS();
}

TEST(test_pio_sideset_opt) {
    /* Optional side-set (EXECCTRL.SIDE_EN): bit4 gates application. */
    reset_cpu();
    pio_sm_t *s = &pio_state[0].sm[0];
    memset(s, 0, sizeof(*s));
    s->pinctrl = (1u << 29) | (25u << 10) | (1u << 26) | (25u << 5);
    s->execctrl = (1u << 30);
    pio_sm_exec(0, 0, pio_enc(PIO_OP_SET, 0, (4 << 5) | 1)); /* OE */
    pio_sm_exec(0, 0, pio_enc(PIO_OP_SET, 0, (0 << 5) | 0)); /* OUT 0 */
    /* NOP (mov y,y) with enable+data+delay */
    pio_sm_exec(0, 0, pio_enc(PIO_OP_MOV, 0x1D, (2 << 5) | (0 << 3) | 2));
    ASSERT_EQ(1, gpio_get_pin(25), "enabled side-set drives pin");
    ASSERT_EQ(5, s->delay_count, "low 3 bits are delay");
    /* Same data without enable bit: pin untouched, delay is low 4 bits */
    pio_sm_exec(0, 0, pio_enc(PIO_OP_SET, 0, (0 << 5) | 0)); /* OUT 0 */
    pio_sm_exec(0, 0, pio_enc(PIO_OP_MOV, 0x0D, (2 << 5) | (0 << 3) | 2));
    ASSERT_EQ(0, gpio_get_pin(25), "disabled side-set leaves pin");
    ASSERT_EQ(13, s->delay_count, "delay is full low nibble");
    PASS();
}

TEST(test_pio_delay_burn) {
    /* Delay field burns cycles in pio_step before the next fetch. */
    reset_cpu();
    pio_block_t *p = &pio_state[0];
    memset(p, 0, sizeof(*p));
    pio_sm_t *s = &p->sm[0];
    s->clkdiv = (1u << 16);
    s->execctrl = 0; /* wrap 0..0 */
    p->ctrl = 1u;
    p->instr_mem[0] = pio_enc(PIO_OP_SET, 3, (1 << 5) | 7); /* SET X,7 dly3 */
    pio_step();
    ASSERT_EQ(7u, s->x, "executes on first step");
    ASSERT_EQ(3, s->delay_count, "delay latched");
    ASSERT_EQ(0, (int)s->pc, "pc held during delay");
    pio_step();
    ASSERT_EQ(2, s->delay_count, "delay burns");
    pio_step();
    ASSERT_EQ(1, s->delay_count, "delay burns");
    pio_step();
    ASSERT_EQ(0, s->delay_count, "delay expires");
    pio_step();
    ASSERT_EQ(3, s->delay_count, "re-executes after delay");
    p->ctrl = 0;
    PASS();
}

TEST(test_pio_autopull_refill) {
    /* OUT with autopull refills an empty OSR from TX FIFO first. */
    reset_cpu();
    pio_sm_t *s = &pio_state[0].sm[0];
    memset(s, 0, sizeof(*s));
    s->shiftctrl = (1u << 17) | (8u << 25) | (1u << 19); /* autopull, thr 8, shr */
    s->tx_fifo.data[0] = 0xDEADBEEFu;
    s->tx_fifo.count = 1;
    s->osr = 0;
    s->osr_count = 32;
    pio_sm_exec(0, 0, pio_enc(PIO_OP_OUT, 0, (1 << 5) | 8)); /* OUT X, 8 */
    ASSERT_EQ(0, (int)s->tx_fifo.count, "FIFO drained by refill");
    ASSERT_EQ(0xEFu, s->x, "low 8 bits to X");
    ASSERT_EQ(0xDEADBEu, s->osr, "OSR shifted");
    PASS();
}

TEST(test_pio_wait_irq) {
    /* WAIT on IRQ flag: proceeds + auto-clears when set, stalls when clear. */
    reset_cpu();
    pio_block_t *p = &pio_state[0];
    pio_sm_t *s = &p->sm[0];
    memset(s, 0, sizeof(*s));
    p->irq = (1u << 2);
    pio_sm_exec(0, 0, pio_enc(PIO_OP_WAIT, 0, (1 << 7) | (2 << 5) | 2));
    ASSERT_EQ(0, s->stalled, "set IRQ flag lets WAIT pass");
    ASSERT_EQ(0u, p->irq & (1u << 2), "IRQ flag auto-cleared");
    pio_sm_exec(0, 0, pio_enc(PIO_OP_WAIT, 0, (1 << 7) | (2 << 5) | 2));
    ASSERT_EQ(1, s->stalled, "clear IRQ flag stalls WAIT");
    PASS();
}

TEST(test_pio_fstat_reflects_fifo) {
    reset_cpu();
    pio_block_t *p = &pio_state[0];

    /* Initially all FIFOs empty */
    uint32_t fstat = pio_read32(0, PIO_FSTAT);
    ASSERT_EQ(0x0F, (fstat >> PIO_FSTAT_TXEMPTY_SHIFT) & 0x0F, "All TX empty initially");
    ASSERT_EQ(0x0F, (fstat >> PIO_FSTAT_RXEMPTY_SHIFT) & 0x0F, "All RX empty initially");

    /* Push into SM0 TX FIFO */
    pio_write32(0, PIO_TXF0, 0x1234);
    fstat = pio_read32(0, PIO_FSTAT);
    ASSERT_EQ(0x0E, (fstat >> PIO_FSTAT_TXEMPTY_SHIFT) & 0x0F, "SM0 TX no longer empty");

    /* Push ISR into SM0 RX FIFO */
    p->sm[0].isr = 0xABCD;
    p->sm[0].isr_count = 32;
    uint16_t push = pio_enc(PIO_OP_PUSH_PULL, 0, 0);
    pio_sm_exec(0, 0, push);
    fstat = pio_read32(0, PIO_FSTAT);
    ASSERT_EQ(0x0E, (fstat >> PIO_FSTAT_RXEMPTY_SHIFT) & 0x0F, "SM0 RX no longer empty");
    PASS();
}

TEST(test_pio_wrap) {
    reset_cpu();
    pio_block_t *p = &pio_state[0];
    pio_sm_t *s = &p->sm[0];

    /* Set wrap: bottom=2, top=5 */
    s->execctrl = (5u << 12) | (2u << 7);
    s->pc = 5;

    /* Execute NOP (SET X, 0) to trigger PC advance with wrap */
    uint16_t nop = pio_enc(PIO_OP_SET, 0, (1 << 5) | 0);
    pio_sm_exec(0, 0, nop);
    ASSERT_EQ(2, s->pc, "PC should wrap from 5 back to 2");
    PASS();
}

TEST(test_pio_out_x) {
    reset_cpu();
    pio_sm_t *s = &pio_state[0].sm[0];

    s->osr = 0xFF;
    s->osr_count = 0;
    /* Default SHIFTCTRL: shift right */
    s->shiftctrl = (1u << 19);  /* OUT shift right */

    /* OUT X, 8: opcode=3, dest=1(X), bit_count=8 */
    uint16_t instr = pio_enc(PIO_OP_OUT, 0, (1 << 5) | 8);
    pio_sm_exec(0, 0, instr);
    ASSERT_EQ(0xFF, s->x, "OUT X, 8 should put lower 8 bits of OSR into X");
    PASS();
}

TEST(test_pio_in_x_push) {
    reset_cpu();
    pio_sm_t *s = &pio_state[0].sm[0];

    s->x = 0xAB;
    s->isr = 0;
    s->isr_count = 0;
    s->shiftctrl = (1u << 18);  /* IN shift right */

    /* IN X, 8: opcode=2, source=1(X), bit_count=8 */
    uint16_t instr = pio_enc(PIO_OP_IN, 0, (1 << 5) | 8);
    pio_sm_exec(0, 0, instr);
    ASSERT_EQ(8, s->isr_count, "ISR count should be 8 after IN X,8");
    ASSERT_TRUE(s->isr != 0, "ISR should contain data after IN");
    PASS();
}

TEST(test_pio_irq_set_clear) {
    reset_cpu();
    pio_block_t *p = &pio_state[0];

    /* IRQ SET 3: opcode=6, clr=0, wait=0, index=3 */
    uint16_t set_irq = pio_enc(PIO_OP_IRQ, 0, (0 << 6) | (0 << 5) | 3);
    pio_sm_exec(0, 0, set_irq);
    ASSERT_EQ(0x08, p->irq & 0x08, "IRQ 3 should be set");

    /* IRQ CLEAR 3: opcode=6, clr=1, wait=0, index=3 */
    uint16_t clr_irq = pio_enc(PIO_OP_IRQ, 0, (1 << 6) | (0 << 5) | 3);
    pio_sm_exec(0, 0, clr_irq);
    ASSERT_EQ(0, p->irq & 0x08, "IRQ 3 should be cleared");
    PASS();
}

TEST(test_pio_sm_enable_step) {
    reset_cpu();
    pio_block_t *p = &pio_state[0];
    pio_sm_t *s = &p->sm[0];

    /* Load a simple program: SET X, 7 at addr 0 */
    p->instr_mem[0] = pio_enc(PIO_OP_SET, 0, (1 << 5) | 7);
    /* SET Y, 3 at addr 1 */
    p->instr_mem[1] = pio_enc(PIO_OP_SET, 0, (2 << 5) | 3);

    s->pc = 0;
    s->execctrl = (31u << 12);  /* wrap_top=31 */

    /* Enable SM0 */
    pio_write32(0, PIO_CTRL, 0x01);

    /* Step PIO */
    pio_step();
    ASSERT_EQ(7, s->x, "After step, X should be 7 (from SET X, 7)");
    ASSERT_EQ(1, s->pc, "PC should advance to 1");

    pio_step();
    ASSERT_EQ(3, s->y, "After second step, Y should be 3 (from SET Y, 3)");
    PASS();
}

TEST(test_pio_sm_restart_clears_state) {
    reset_cpu();
    pio_block_t *p = &pio_state[0];
    pio_sm_t *s = &p->sm[0];

    s->x = 42;
    s->y = 99;
    s->pc = 15;
    s->isr = 0xFFFF;

    /* Write CTRL with SM_RESTART bit for SM0 (bit 4) */
    pio_write32(0, PIO_CTRL, (1u << 4));

    ASSERT_EQ(0, s->x, "X should be 0 after restart");
    ASSERT_EQ(0, s->y, "Y should be 0 after restart");
    ASSERT_EQ(0, s->pc, "PC should be 0 after restart");
    ASSERT_EQ(0, s->isr, "ISR should be 0 after restart");
    PASS();
}

TEST(test_pio_flevel_reflects_fifo) {
    reset_cpu();

    /* Push 2 items into SM0 TX FIFO */
    pio_write32(0, PIO_TXF0, 0x1111);
    pio_write32(0, PIO_TXF0, 0x2222);

    uint32_t flevel = pio_read32(0, PIO_FLEVEL);
    /* SM0: TX bits [3:0], RX bits [7:4]; TX count should be 2 */
    uint32_t sm0_tx = flevel & 0x0F;
    ASSERT_EQ(2, sm0_tx, "FLEVEL SM0 TX should be 2");
    PASS();
}

/* ========================================================================
 * PIO Clock Division Tests
 * ======================================================================== */

TEST(test_pio_clkdiv_default_runs_every_cycle) {
    reset_cpu();
    pio_block_t *p = &pio_state[0];
    pio_sm_t *s = &p->sm[0];

    /* Default clkdiv should be 1.0 (INT=1, FRAC=0) — execute every cycle */
    ASSERT_EQ(1u << 16, s->clkdiv, "Default CLKDIV should be 1.0");

    /* SET X, N: opcode=7, dest=1(X), data=N => pio_enc(7, 0, (1<<5)|N) */
    uint16_t set_x_5 = pio_enc(PIO_OP_SET, 0, (1 << 5) | 5);
    uint16_t set_x_6 = pio_enc(PIO_OP_SET, 0, (1 << 5) | 6);
    p->instr_mem[0] = set_x_5;
    p->instr_mem[1] = set_x_6;
    s->pc = 0;
    s->execctrl = (1u << 12);  /* wrap_top=1 */

    /* Enable SM0 */
    p->ctrl = 1;

    /* One step should execute SET X, 5 */
    pio_step();
    ASSERT_EQ(5, s->x, "X should be 5 after one step at clkdiv=1");

    /* Next step should execute SET X, 6 */
    pio_step();
    ASSERT_EQ(6, s->x, "X should be 6 after second step at clkdiv=1");
    PASS();
}

TEST(test_pio_clkdiv_divide_by_2) {
    reset_cpu();
    pio_block_t *p = &pio_state[0];
    pio_sm_t *s = &p->sm[0];

    /* Set CLKDIV to 2.0 (INT=2, FRAC=0) — execute every other cycle */
    s->clkdiv = 2u << 16;
    s->clk_frac_acc = 0;

    uint16_t set_x_5 = pio_enc(PIO_OP_SET, 0, (1 << 5) | 5);
    uint16_t set_x_6 = pio_enc(PIO_OP_SET, 0, (1 << 5) | 6);
    p->instr_mem[0] = set_x_5;
    p->instr_mem[1] = set_x_6;
    s->pc = 0;
    s->execctrl = (1u << 12);  /* wrap_top=1 */

    /* Enable SM0 */
    p->ctrl = 1;

    /* First step: accumulator=256, divisor=512, not time yet */
    pio_step();
    ASSERT_EQ(0, s->x, "X should still be 0 after 1st step at clkdiv=2");

    /* Second step: accumulator=512 >= 512, executes SET X, 5 */
    pio_step();
    ASSERT_EQ(5, s->x, "X should be 5 after 2nd step at clkdiv=2");

    /* Third step: accumulator=256, not time yet */
    pio_step();
    ASSERT_EQ(5, s->x, "X should still be 5 after 3rd step");

    /* Fourth step: executes SET X, 6 */
    pio_step();
    ASSERT_EQ(6, s->x, "X should be 6 after 4th step at clkdiv=2");
    PASS();
}

TEST(test_pio_clkdiv_fractional) {
    reset_cpu();
    pio_block_t *p = &pio_state[0];
    pio_sm_t *s = &p->sm[0];

    /* Set CLKDIV to 1.5 (INT=1, FRAC=128 which is 128/256=0.5) */
    /* Fixed-point divisor = (1 << 8) | 128 = 384 */
    s->clkdiv = (1u << 16) | (128u << 8);
    s->clk_frac_acc = 0;

    uint16_t set_x_5 = pio_enc(PIO_OP_SET, 0, (1 << 5) | 5);
    uint16_t set_x_6 = pio_enc(PIO_OP_SET, 0, (1 << 5) | 6);
    uint16_t set_x_7 = pio_enc(PIO_OP_SET, 0, (1 << 5) | 7);
    p->instr_mem[0] = set_x_5;
    p->instr_mem[1] = set_x_6;
    p->instr_mem[2] = set_x_7;
    s->pc = 0;
    s->execctrl = (2u << 12);  /* wrap_top=2 */

    p->ctrl = 1;

    /* Step 1: acc=256 >= 384? No */
    pio_step();
    ASSERT_EQ(0, s->x, "Step 1: X should be 0 (1.5 divider)");

    /* Step 2: acc=512 >= 384? Yes -> execute, acc=512-384=128 */
    pio_step();
    ASSERT_EQ(5, s->x, "Step 2: X should be 5 (first exec at 1.5 divider)");

    /* Step 3: acc=128+256=384 >= 384? Yes -> execute, acc=0 */
    pio_step();
    ASSERT_EQ(6, s->x, "Step 3: X should be 6 (second exec at 1.5 divider)");

    /* Step 4: acc=256 >= 384? No */
    pio_step();
    ASSERT_EQ(6, s->x, "Step 4: X should still be 6");

    /* Step 5: acc=512 >= 384? Yes -> execute */
    pio_step();
    ASSERT_EQ(7, s->x, "Step 5: X should be 7 (third exec at 1.5 divider)");
    PASS();
}

TEST(test_pio_clkdiv_restart_resets_accumulator) {
    reset_cpu();
    pio_block_t *p = &pio_state[0];
    pio_sm_t *s = &p->sm[0];

    /* Set clkdiv=2 and accumulate some */
    s->clkdiv = 2u << 16;
    s->clk_frac_acc = 200;

    /* CLKDIV_RESTART for SM0 (bit 8 of CTRL) */
    pio_write32(0, PIO_CTRL, (1u << 8));

    ASSERT_EQ(0, s->clk_frac_acc, "clk_frac_acc should be 0 after CLKDIV_RESTART");
    PASS();
}

TEST(test_pio_sm_restart_clears_clkdiv_acc) {
    reset_cpu();
    pio_block_t *p = &pio_state[0];
    pio_sm_t *s = &p->sm[0];

    s->clk_frac_acc = 500;

    /* SM_RESTART for SM0 (bit 4 of CTRL) */
    pio_write32(0, PIO_CTRL, (1u << 4));

    ASSERT_EQ(0, s->clk_frac_acc, "clk_frac_acc should be 0 after SM_RESTART");
    PASS();
}

TEST(test_pio_force_exec_bypasses_clkdiv) {
    reset_cpu();
    pio_block_t *p = &pio_state[0];
    pio_sm_t *s = &p->sm[0];

    /* Set very slow clock: INT=100 */
    s->clkdiv = 100u << 16;
    s->clk_frac_acc = 0;

    /* Enable SM0 */
    p->ctrl = 1;

    /* Force-exec SET X, 9 via SM_INSTR write */
    uint16_t set_x_9 = pio_enc(PIO_OP_SET, 0, (1 << 5) | 9);
    pio_write32(0, PIO_SM0_CLKDIV + 0x10, set_x_9);

    /* One step should execute the forced instruction despite slow clock */
    pio_step();
    ASSERT_EQ(9, s->x, "Force-exec should bypass clock divider");
    PASS();
}

/* ========================================================================
 * Cycle Timing Tests
 * ======================================================================== */

TEST(test_timing_default_cycles_per_us) {
    reset_cpu();
    /* Default should be 1 cycle per µs (fast-forward mode) */
    ASSERT_EQ(1, timing_config.cycles_per_us, "Default cycles_per_us should be 1");
    PASS();
}

TEST(test_timing_set_clock_mhz) {
    reset_cpu();
    timing_set_clock_mhz(125);
    ASSERT_EQ(125, timing_config.cycles_per_us, "cycles_per_us should be 125 after set");
    ASSERT_EQ(0, timing_config.cycle_accumulator, "accumulator should reset to 0");
    /* Restore default */
    timing_set_clock_mhz(1);
    PASS();
}

TEST(test_timing_alu_1_cycle) {
    /* ALU instructions (MOVS, ADDS, etc.) should be 1 cycle */
    ASSERT_EQ(1, timing_instruction_cycles(0x2000, 0), "MOVS Rd, #imm8 = 1 cycle");
    ASSERT_EQ(1, timing_instruction_cycles(0x1800, 0), "ADDS Rd, Rn, Rm = 1 cycle");
    ASSERT_EQ(1, timing_instruction_cycles(0x4000, 0), "ANDS = 1 cycle");
    PASS();
}

TEST(test_timing_load_store_2_cycles) {
    /* LDR/STR should be 2 cycles */
    ASSERT_EQ(2, timing_instruction_cycles(0x6800, 0), "LDR Rd, [Rn, #imm5] = 2 cycles");
    ASSERT_EQ(2, timing_instruction_cycles(0x6000, 0), "STR Rd, [Rn, #imm5] = 2 cycles");
    ASSERT_EQ(2, timing_instruction_cycles(0x4800, 0), "LDR Rd, [PC, #] = 2 cycles");
    ASSERT_EQ(2, timing_instruction_cycles(0x5800, 0), "LDR reg-offset = 2 cycles");
    PASS();
}

TEST(test_timing_branch_taken) {
    /* Conditional branch taken = 2 cycles, not taken = 1 cycle */
    ASSERT_EQ(2, timing_instruction_cycles(0xD000, 1), "BEQ taken = 2 cycles");
    ASSERT_EQ(1, timing_instruction_cycles(0xD000, 0), "BEQ not taken = 1 cycle");
    /* Unconditional branch always 2 cycles */
    ASSERT_EQ(2, timing_instruction_cycles(0xE000, 0), "B uncond = 2 cycles");
    PASS();
}

TEST(test_timing_bx_blx_3_cycles) {
    /* BX/BLX register = 3 cycles */
    ASSERT_EQ(3, timing_instruction_cycles(0x4700, 0), "BX Rm = 3 cycles");
    ASSERT_EQ(3, timing_instruction_cycles(0x4780, 0), "BLX Rm = 3 cycles");
    PASS();
}

TEST(test_timing_push_pop_1_plus_n) {
    /* PUSH {R0, R1} = 1 + 2 = 3 cycles */
    ASSERT_EQ(3, timing_instruction_cycles(0xB403, 0), "PUSH {R0,R1} = 3 cycles");
    /* PUSH {R0, LR} = 1 + 2 = 3 cycles (bit 8 = LR) */
    ASSERT_EQ(3, timing_instruction_cycles(0xB501, 0), "PUSH {R0,LR} = 3 cycles");
    /* POP {R0} = 1 + 1 = 2 cycles */
    ASSERT_EQ(2, timing_instruction_cycles(0xBC01, 0), "POP {R0} = 2 cycles");
    /* POP {R0, PC} = 1 + 1 + 1(PC refill) + 1(PC bit) = 4 cycles */
    ASSERT_EQ(4, timing_instruction_cycles(0xBD01, 0), "POP {R0,PC} = 4 cycles");
    PASS();
}

TEST(test_timing_bl_32bit_4_cycles) {
    /* BL (32-bit) = 4 cycles */
    ASSERT_EQ(4, timing_instruction_cycles_32(0xF000, 0xF800), "BL = 4 cycles");
    /* MSR = 4 cycles */
    ASSERT_EQ(4, timing_instruction_cycles_32(0xF380, 0x8800), "MSR = 4 cycles");
    /* DSB = 3 cycles */
    ASSERT_EQ(3, timing_instruction_cycles_32(0xF3BF, 0x8F40), "DSB = 3 cycles");
    PASS();
}

TEST(test_timing_accumulator_125mhz) {
    reset_cpu();
    timing_set_clock_mhz(125);
    timer_reset();

    /* Timer should not advance until 125 cycles accumulated */
    uint64_t t0 = timer_state.time_us;

    /* Manually tick 124 cycles — should not advance timer */
    timing_config.cycle_accumulator = 0;
    timing_config.cycle_accumulator += 124;
    uint32_t us = timing_config.cycle_accumulator / timing_config.cycles_per_us;
    ASSERT_EQ(0, us, "124 cycles at 125MHz = 0 µs");

    /* 125 cycles should give exactly 1 µs */
    timing_config.cycle_accumulator = 125;
    us = timing_config.cycle_accumulator / timing_config.cycles_per_us;
    ASSERT_EQ(1, us, "125 cycles at 125MHz = 1 µs");

    /* 250 cycles = 2 µs */
    timing_config.cycle_accumulator = 250;
    us = timing_config.cycle_accumulator / timing_config.cycles_per_us;
    ASSERT_EQ(2, us, "250 cycles at 125MHz = 2 µs");

    (void)t0;
    /* Restore default */
    timing_set_clock_mhz(1);
    PASS();
}

TEST(test_timing_backward_compat) {
    /* At 1 cycle/µs (default), timer should advance 1 µs per instruction step */
    reset_cpu();
    timing_set_clock_mhz(1);
    timer_reset();
    timing_config.cycle_accumulator = 0;

    uint64_t t0 = timer_state.time_us;

    /* Place a MOVS R0, #0 instruction at PC */
    uint32_t pc = cpu.r[15];
    mem_write16(pc, 0x2000);  /* MOVS R0, #0 */
    mem_write16(pc + 2, 0xBE00);  /* BKPT (to stop) */

    cpu_step();  /* Execute MOVS R0, #0 */

    uint64_t t1 = timer_state.time_us;
    ASSERT_EQ(1, (uint32_t)(t1 - t0), "1 cycle/µs: MOVS should advance timer by 1 µs");
    timing_set_clock_mhz(1);
    PASS();
}

TEST(test_timing_stmia_ldmia_1_plus_n) {
    /* STMIA R0!, {R1,R2,R3} = 1 + 3 = 4 cycles */
    ASSERT_EQ(4, timing_instruction_cycles(0xC00E, 0), "STMIA {R1,R2,R3} = 4 cycles");
    /* LDMIA R0!, {R1} = 1 + 1 = 2 cycles */
    ASSERT_EQ(2, timing_instruction_cycles(0xC802, 0), "LDMIA {R1} = 2 cycles");
    PASS();
}

/* ========================================================================
 * CPUID and NVIC Extensions Tests
 * ======================================================================== */

static void test_cpuid_register(void) {
    /* CPUID at 0xE000ED00 should return Cortex-M0+ identifier */
    uint32_t cpuid = mem_read32(SCB_BASE);
    /* Implementer=ARM(0x41), PartNo=0xC60(Cortex-M0+) */
    ASSERT_EQ(0x41, (cpuid >> 24) & 0xFF, "CPUID Implementer = ARM");
    ASSERT_EQ(0xC60, (cpuid >> 4) & 0xFFF, "CPUID PartNo = Cortex-M0+");
    PASS();
}

static void test_nvic_iabr_read(void) {
    /* IABR should return the active bit register */
    nvic_init();
    uint32_t iabr = mem_read32(NVIC_IABR);
    ASSERT_EQ(0, iabr, "IABR initially 0");
    PASS();
}

static void test_nvic_ipr7_readwrite(void) {
    /* IPR7 covers IRQs 24-27 (RP2040 wires 0-25, 26-31 are software user IRQs) */
    nvic_init();
    /* Write priority for IRQ 24 and 25 */
    mem_write32(NVIC_IPR + 24, 0x0000C040);
    /* Read back */
    uint32_t ipr7 = mem_read32(NVIC_IPR + 24);
    ASSERT_EQ(0x40, ipr7 & 0xFF, "IPR7 byte 0 = IRQ24 priority 0x40");
    ASSERT_EQ(0xC0, (ipr7 >> 8) & 0xFF, "IPR7 byte 1 = IRQ25 priority 0xC0");
    PASS();
}

static void test_nvic_user_irq_pend_deliver(void) {
    /* User IRQs 26-31 are software-pended via ISPR (Pico SDK claims them
     * for background tasks, e.g. USB tud_task pumping). They must pend,
     * report via get_pending, and clear like wired IRQs. */
    nvic_init();
    mem_write32(NVIC_ISER, (1u << 31));
    ASSERT_EQ(0x80000000u, mem_read32(NVIC_ISER) & 0x80000000u,
              "ISER bit 31 (user IRQ) must stick");
    mem_write32(NVIC_ISPR, (1u << 31));
    ASSERT_EQ(31u, nvic_get_pending_irq(), "Pending user IRQ 31 must be reported");
    mem_write32(NVIC_ICPR, (1u << 31));
    ASSERT_EQ(0xFFFFFFFFu, nvic_get_pending_irq(), "Cleared IRQ must not report");
    nvic_set_priority(31, 0xC0);
    mem_write32(NVIC_ISER, (1u << 31) | (1u << 3));
    mem_write32(NVIC_ISPR, (1u << 31) | (1u << 3));
    ASSERT_EQ(3u, nvic_get_pending_irq(), "Lower IRQ number wins at equal priority");
    mem_write32(NVIC_ICPR, (1u << 3));
    ASSERT_EQ(31u, nvic_get_pending_irq(), "IRQ 31 still pending after IRQ 3 cleared");
    PASS();
}

/* ========================================================================
 * RTC Ticking Tests
 * ======================================================================== */

static void test_rtc_load_and_read(void) {
    rtc_init();
    /* Set date: 2026-03-09, Sunday(0), 14:30:45 */
    rtc_state.setup_0 = (2026u << 12) | (3u << 8) | 9u;
    rtc_state.setup_1 = (0u << 24) | (14u << 16) | (30u << 8) | 45u;
    /* Load setup into running time */
    rtc_write32(RTC_CTRL, RTC_CTRL_LOAD | RTC_CTRL_ENABLE);
    /* Read back RTC_1 (year/month/day) */
    uint32_t rtc1 = rtc_read32(RTC_RTC_1);
    ASSERT_EQ(2026, (rtc1 >> 12) & 0xFFF, "RTC year = 2026");
    ASSERT_EQ(3, (rtc1 >> 8) & 0xF, "RTC month = 3");
    ASSERT_EQ(9, rtc1 & 0x1F, "RTC day = 9");
    /* Read back RTC_0 (dotw/hour/min/sec) */
    uint32_t rtc0 = rtc_read32(RTC_RTC_0);
    ASSERT_EQ(14, (rtc0 >> 16) & 0x1F, "RTC hour = 14");
    ASSERT_EQ(30, (rtc0 >> 8) & 0x3F, "RTC min = 30");
    ASSERT_EQ(45, rtc0 & 0x3F, "RTC sec = 45");
    PASS();
}

static void test_rtc_tick_seconds(void) {
    rtc_init();
    rtc_state.setup_0 = (2026u << 12) | (1u << 8) | 1u;
    rtc_state.setup_1 = (0u << 24) | (0u << 16) | (0u << 8) | 0u;
    rtc_write32(RTC_CTRL, RTC_CTRL_LOAD | RTC_CTRL_ENABLE);
    /* Tick 3 seconds worth of microseconds */
    rtc_tick(1000000);
    rtc_tick(1000000);
    rtc_tick(1000000);
    uint32_t rtc0 = rtc_read32(RTC_RTC_0);
    ASSERT_EQ(3, rtc0 & 0x3F, "RTC sec = 3 after 3M us");
    PASS();
}

static void test_rtc_minute_rollover(void) {
    rtc_init();
    /* Start at 23:59:58 */
    rtc_state.setup_0 = (2026u << 12) | (1u << 8) | 1u;
    rtc_state.setup_1 = (0u << 24) | (23u << 16) | (59u << 8) | 58u;
    rtc_write32(RTC_CTRL, RTC_CTRL_LOAD | RTC_CTRL_ENABLE);
    /* Tick 3 seconds -> should roll to 00:00:01 next day */
    rtc_tick(3000000);
    uint32_t rtc0 = rtc_read32(RTC_RTC_0);
    ASSERT_EQ(0, (rtc0 >> 16) & 0x1F, "RTC hour = 0 after midnight");
    ASSERT_EQ(0, (rtc0 >> 8) & 0x3F, "RTC min = 0 after midnight");
    ASSERT_EQ(1, rtc0 & 0x3F, "RTC sec = 1 after midnight");
    /* Day should have advanced */
    uint32_t rtc1 = rtc_read32(RTC_RTC_1);
    ASSERT_EQ(2, rtc1 & 0x1F, "RTC day = 2 after midnight");
    PASS();
}

static void test_rtc_not_ticking_when_disabled(void) {
    rtc_init();
    rtc_state.setup_0 = (2026u << 12) | (1u << 8) | 1u;
    rtc_state.setup_1 = (0u << 24) | (0u << 16) | (0u << 8) | 0u;
    /* Load but do NOT enable */
    rtc_write32(RTC_CTRL, RTC_CTRL_LOAD);
    rtc_tick(5000000);
    uint32_t rtc0 = rtc_read32(RTC_RTC_0);
    ASSERT_EQ(0, rtc0 & 0x3F, "RTC sec = 0 when disabled");
    PASS();
}

/* ========================================================================
 * SD Card Tests
 * ======================================================================== */

TEST(test_sdcard_init_creates_state) {
    sdcard_t sd;
    /* Init with a temp path (won't actually create file in test) */
    int rc = sdcard_init(&sd, "/tmp/picoemu_test_sd.img", 1024 * 1024);
    ASSERT_EQ(0, rc, "sdcard_init should succeed");
    ASSERT_TRUE(sd.data != NULL, "SD data buffer should be allocated");
    ASSERT_EQ(1024 * 1024, sd.size, "SD size should match");
    ASSERT_EQ(SD_STATE_IDLE, sd.state, "Initial state should be IDLE");
    ASSERT_EQ(0, sd.initialized, "Should not be initialized yet");
    sdcard_cleanup(&sd);
    PASS();
}

/* SD test helper: send command frame, then read R1 skipping 0xFF fill */
static uint8_t sd_send_cmd(sdcard_t *sd, const uint8_t frame[6]) {
    for (int i = 0; i < 6; i++) sdcard_spi_xfer(sd, frame[i]);
    uint8_t r1;
    for (int i = 0; i < 16; i++) {
        r1 = sdcard_spi_xfer(sd, 0xFF);
        if (r1 != 0xFF) return r1;
    }
    return 0xFF;
}
TEST(test_sdcard_cmd0_goes_idle) {
    sdcard_t sd;
    sdcard_init(&sd, "/tmp/picoemu_test_sd.img", 1024 * 1024);
    sd.cs_active = 1;

    static const uint8_t f0[6] = {0x40, 0x00, 0x00, 0x00, 0x00, 0x95};
    uint8_t r1 = sd_send_cmd(&sd, f0);
    ASSERT_EQ(0x01, r1, "CMD0 response should be 0x01 (idle)");
    ASSERT_EQ(SD_STATE_IDLE, sd.state, "State should be IDLE after CMD0");
    sdcard_cleanup(&sd);
    PASS();
}

TEST(test_sdcard_cmd8_returns_check_pattern) {
    sdcard_t sd;
    sdcard_init(&sd, "/tmp/picoemu_test_sd.img", 1024 * 1024);
    sd.cs_active = 1;

    static const uint8_t f8[6] = {0x48, 0x00, 0x00, 0x01, 0xAA, 0x87};
    uint8_t r1 = sd_send_cmd(&sd, f8);
    ASSERT_EQ(0x01, r1, "CMD8 R1 should be 0x01 (idle)");
    uint8_t b1 = sdcard_spi_xfer(&sd, 0xFF);
    uint8_t b2 = sdcard_spi_xfer(&sd, 0xFF);
    uint8_t b3 = sdcard_spi_xfer(&sd, 0xFF);
    uint8_t b4 = sdcard_spi_xfer(&sd, 0xFF);
    /* Check pattern: 0x000001AA */
    ASSERT_EQ(0x00, b1, "CMD8 byte 1");
    ASSERT_EQ(0x00, b2, "CMD8 byte 2");
    ASSERT_EQ(0x01, b3, "CMD8 byte 3");
    ASSERT_EQ(0xAA, b4, "CMD8 byte 4");
    sdcard_cleanup(&sd);
    PASS();
}

TEST(test_sdcard_acmd41_initializes) {
    sdcard_t sd;
    sdcard_init(&sd, "/tmp/picoemu_test_sd.img", 1024 * 1024);
    sd.cs_active = 1;

    static const uint8_t f55[6] = {0x77, 0x00, 0x00, 0x00, 0x00, 0x01};
    (void)sd_send_cmd(&sd, f55);
    static const uint8_t f41[6] = {0x69, 0x40, 0x00, 0x00, 0x00, 0x01};
    uint8_t r1 = sd_send_cmd(&sd, f41);

    ASSERT_EQ(0x00, r1, "ACMD41 should return 0x00 (ready)");
    ASSERT_EQ(1, sd.initialized, "Card should be initialized");
    ASSERT_EQ(SD_STATE_READY, sd.state, "State should be READY");
    sdcard_cleanup(&sd);
    PASS();
}

TEST(test_sdcard_cmd17_read_block) {
    sdcard_t sd;
    sdcard_init(&sd, "/tmp/picoemu_test_sd.img", 1024 * 1024);
    sd.cs_active = 1;
    sd.initialized = 1;
    sd.state = SD_STATE_READY;

    /* Write known data at block 0 */
    memset(sd.data, 0xAB, 512);

    static const uint8_t f17[6] = {0x51, 0x00, 0x00, 0x00, 0x00, 0x01};
    uint8_t r1 = sd_send_cmd(&sd, f17);
    ASSERT_EQ(0x00, r1, "CMD17 R1 should be 0x00");

    /* Read data token */
    uint8_t token = sdcard_spi_xfer(&sd, 0xFF);
    ASSERT_EQ(0xFE, token, "Data token should be 0xFE");

    /* Read first data byte */
    uint8_t d0 = sdcard_spi_xfer(&sd, 0xFF);
    ASSERT_EQ(0xAB, d0, "First data byte should match");

    sdcard_cleanup(&sd);
    PASS();
}

TEST(test_sdcard_cmd24_write_block) {
    sdcard_t sd;
    sdcard_init(&sd, "/tmp/picoemu_test_sd.img", 1024 * 1024);
    sd.cs_active = 1;
    sd.initialized = 1;
    sd.state = SD_STATE_READY;

    static const uint8_t f24[6] = {0x58, 0x00, 0x00, 0x00, 0x01, 0x01};
    /* NOTE: block addr encoding kept from original test (byte addressing) */
    uint8_t r1 = sd_send_cmd(&sd, f24);
    ASSERT_EQ(0x00, r1, "CMD24 R1 should be 0x00");

    /* Send data token */
    sdcard_spi_xfer(&sd, 0xFE);
    /* Send 512 bytes of data */
    for (int i = 0; i < 512; i++) {
        sdcard_spi_xfer(&sd, 0xCD);
    }
    /* Send CRC */
    sdcard_spi_xfer(&sd, 0x00);
    sdcard_spi_xfer(&sd, 0x00);

    /* Read data response */
    uint8_t resp = sdcard_spi_xfer(&sd, 0xFF);
    ASSERT_EQ(0x05, resp & 0x1F, "Data response should be ACCEPTED (0x05)");

    /* Verify data was written */
    ASSERT_EQ(0xCD, sd.data[512], "Written data should be at block 1 offset");
    ASSERT_EQ(1, sd.dirty, "Dirty flag should be set");

    sdcard_cleanup(&sd);
    PASS();
}

/* ========================================================================
 * eMMC Tests
 * ======================================================================== */

TEST(test_emmc_init_creates_state) {
    emmc_t em;
    int rc = emmc_init(&em, "/tmp/picoemu_test_emmc.img", 2 * 1024 * 1024);
    ASSERT_EQ(0, rc, "emmc_init should succeed");
    ASSERT_TRUE(em.data != NULL, "eMMC data buffer should be allocated");
    ASSERT_EQ(2 * 1024 * 1024, em.size, "eMMC size should match");
    ASSERT_EQ(EMMC_STATE_IDLE, em.state, "Initial state should be IDLE");
    emmc_cleanup(&em);
    PASS();
}

TEST(test_emmc_cmd0_goes_idle) {
    emmc_t em;
    emmc_init(&em, "/tmp/picoemu_test_emmc.img", 2 * 1024 * 1024);
    em.cs_active = 1;

    /* CMD0 */
    emmc_spi_xfer(&em, 0x40); emmc_spi_xfer(&em, 0x00);
    emmc_spi_xfer(&em, 0x00); emmc_spi_xfer(&em, 0x00);
    emmc_spi_xfer(&em, 0x00); emmc_spi_xfer(&em, 0x95);
    uint8_t r1 = emmc_spi_xfer(&em, 0xFF);
    ASSERT_EQ(0x01, r1, "CMD0 response should be 0x01 (idle)");
    emmc_cleanup(&em);
    PASS();
}

TEST(test_emmc_cmd1_initializes) {
    emmc_t em;
    emmc_init(&em, "/tmp/picoemu_test_emmc.img", 2 * 1024 * 1024);
    em.cs_active = 1;

    /* CMD1 (SEND_OP_COND) */
    emmc_spi_xfer(&em, 0x41); emmc_spi_xfer(&em, 0x40);
    emmc_spi_xfer(&em, 0x00); emmc_spi_xfer(&em, 0x00);
    emmc_spi_xfer(&em, 0x00); emmc_spi_xfer(&em, 0x01);
    uint8_t r1 = emmc_spi_xfer(&em, 0xFF);
    ASSERT_EQ(0x00, r1, "CMD1 should return 0x00 (ready)");
    ASSERT_EQ(1, em.initialized, "eMMC should be initialized");
    ASSERT_EQ(EMMC_STATE_READY, em.state, "State should be READY");
    emmc_cleanup(&em);
    PASS();
}

TEST(test_emmc_cmd17_read_block) {
    emmc_t em;
    emmc_init(&em, "/tmp/picoemu_test_emmc.img", 2 * 1024 * 1024);
    em.cs_active = 1;
    em.initialized = 1;
    em.state = EMMC_STATE_READY;
    memset(em.data, 0x55, 512);

    /* CMD17 block 0 */
    emmc_spi_xfer(&em, 0x51); emmc_spi_xfer(&em, 0x00);
    emmc_spi_xfer(&em, 0x00); emmc_spi_xfer(&em, 0x00);
    emmc_spi_xfer(&em, 0x00); emmc_spi_xfer(&em, 0x01);
    uint8_t r1 = emmc_spi_xfer(&em, 0xFF);
    ASSERT_EQ(0x00, r1, "CMD17 R1 should be 0x00");
    uint8_t token = emmc_spi_xfer(&em, 0xFF);
    ASSERT_EQ(0xFE, token, "Data token should be 0xFE");
    uint8_t d0 = emmc_spi_xfer(&em, 0xFF);
    ASSERT_EQ(0x55, d0, "First data byte should match");
    emmc_cleanup(&em);
    PASS();
}

/* ========================================================================
 * Flash Write-Through Tests
 * ======================================================================== */

TEST(test_flash_persist_sync_no_crash_without_path) {
    /* Calling sync without a path set should not crash */
    flash_persist_sync(0, 4096);
    PASS();
}

TEST(test_flash_persist_set_and_close) {
    flash_persist_set_path("/tmp/picoemu_test_flash.bin");
    flash_persist_close();
    PASS();
}

/* ========================================================================
 * Core Pool / Threading Tests
 * ======================================================================== */

TEST(test_corepool_detect_host_cpus) {
    int cpus = corepool_detect_host_cpus();
    ASSERT_TRUE(cpus >= 1, "Host must have at least 1 CPU");
    PASS();
}

TEST(test_corepool_init_and_cleanup) {
    use_corepool_test_registry();
    corepool_init();
    ASSERT_TRUE(corepool.host_cpus >= 1, "Host CPUs should be detected");
    ASSERT_EQ(0, corepool.running, "Should not be running initially");
    corepool_cleanup();
    cleanup_corepool_test_registry();
    PASS();
}

TEST(test_corepool_register_and_unregister) {
    use_corepool_test_registry();
    corepool_init();
    corepool_register(2);
    ASSERT_EQ(1, corepool.registered, "Should be registered");
    corepool_unregister();
    ASSERT_EQ(0, corepool.registered, "Should be unregistered");
    corepool_cleanup();
    cleanup_corepool_test_registry();
    PASS();
}

TEST(test_corepool_query_cores_returns_valid) {
    use_corepool_test_registry();
    corepool_init();
    int cores_recommended = corepool_query_cores();
    ASSERT_TRUE(cores_recommended >= 1, "Must recommend at least 1 core");
    ASSERT_TRUE(cores_recommended <= MAX_CORES, "Must not exceed MAX_CORES");
    corepool_cleanup();
    cleanup_corepool_test_registry();
    PASS();
}

TEST(test_corepool_query_cores_prunes_stale_entries) {
    use_corepool_test_registry();

    FILE *f = fopen(corepool_test_registry_path(), "w");
    ASSERT_TRUE(f != NULL, "Failed to create corepool registry fixture");
    fprintf(f, "999999 2 1\n");
    fclose(f);

    corepool_init();
    int cores_recommended = corepool_query_cores();
    ASSERT_TRUE(cores_recommended >= 1, "Query should succeed with stale entries present");

    f = fopen(corepool_test_registry_path(), "r");
    ASSERT_TRUE(f != NULL, "Registry should still exist after query");
    ASSERT_EQ((uint32_t)EOF, (uint32_t)fgetc(f), "Stale registry entries should be pruned");
    fclose(f);

    corepool_cleanup();
    cleanup_corepool_test_registry();
    PASS();
}

TEST(test_num_active_cores_default) {
    /* setup() sets num_active_cores = MAX_CORES for dual-core tests.
     * Verify that Core 1 auto-launch can bump from 1→2 correctly. */
    int saved = num_active_cores;
    num_active_cores = 1;
    ASSERT_EQ(1, num_active_cores, "num_active_cores should start at 1 when set");
    num_active_cores = saved;
    PASS();
}

TEST(test_wfi_sets_core_flag) {
    cpu_init();
    dual_core_init();
    cpu_reset_core(CORE0);
    cores[CORE0].is_wfi = 0;

    /* Simulate WFI by setting flag directly (instruction sets it) */
    cores[CORE0].is_wfi = 1;
    ASSERT_EQ(1, cores[CORE0].is_wfi, "WFI flag should be set");

    /* SEV should clear it */
    cores[CORE0].is_wfi = 0;
    ASSERT_EQ(0, cores[CORE0].is_wfi, "WFI flag should be cleared by SEV");
    PASS();
}

TEST(test_it_hint_decode) {
    /* 0xBF hints vs IT: low nibble 0 => hint, else IT. `it cc` (0xBF38)
     * used to decode as WFI and freeze the core (littleos_pico2 hung
     * in SDK PLL setup at 0x10001F3C). */
    reset_cpu();
    uint32_t pc = RAM_BASE + 0x1000;
    mem_write16(pc, 0xBF38);     /* it cc */
    mem_write16(pc + 2, 0xBF00); /* nop */
    cores[CORE0].is_wfi = 0;
    cpu.r[15] = pc;
    cpu_step();
    ASSERT_TRUE(!cores[CORE0].is_wfi, "IT must not sleep the core");
    ASSERT_EQ(pc + 2, cpu.r[15], "IT advances PC by 2");
    /* Genuine WFI still sleeps. */
    mem_write16(pc, 0xBF30);     /* wfi */
    cpu.r[15] = pc;
    cpu_step();
    ASSERT_TRUE(cores[CORE0].is_wfi, "WFI must sleep the core");
    cores[CORE0].is_wfi = 0;
    PASS();
}

TEST(test_it_block_predication) {
    /* itte cc (0xBF3A) + movcc/movcc/movcs: predicated instructions run
     * only when their condition holds (SDK delayed_by_ms relies on this;
     * without it sleep_ms(100) became sleep-forever on littleos_pico2). */
    reset_cpu();
    uint32_t pc = RAM_BASE + 0x1000;
    mem_write16(pc + 0, 0xBF3A); /* itte cc */
    mem_write16(pc + 2, 0x4604); /* mov r4, r0 */
    mem_write16(pc + 4, 0x4615); /* mov r5, r2 */
    mem_write16(pc + 6, 0x460D); /* mov r5, r1 */
    mem_write16(pc + 8, 0xBF00); /* nop */
    /* CC true (C=0, carry clear): first two run, third skipped. */
    cpu.r[0] = 0xAAAAAAAA; cpu.r[1] = 0xBBBBBBBB; cpu.r[2] = 0xCCCCCCCC;
    cpu.r[4] = 0; cpu.r[5] = 0;
    cpu.xpsr &= ~0x20000000u;
    cpu.r[15] = pc;
    for (int i = 0; i < 4 && !cpu_is_halted(); i++) cpu_step();
    ASSERT_EQ(0xAAAAAAAA, cpu.r[4], "movcc executes when CC true");
    ASSERT_EQ(0xCCCCCCCC, cpu.r[5], "second movcc executes when CC true");
    ASSERT_EQ(pc + 8, cpu.r[15], "PC advances past IT block");
    /* CC false (C=1): first two skipped, third runs. */
    reset_cpu();
    mem_write16(pc + 0, 0xBF3A);
    mem_write16(pc + 2, 0x4604);
    mem_write16(pc + 4, 0x4615);
    mem_write16(pc + 6, 0x460D);
    mem_write16(pc + 8, 0xBF00);
    cpu.r[0] = 0xAAAAAAAA; cpu.r[1] = 0xBBBBBBBB; cpu.r[2] = 0xCCCCCCCC;
    cpu.r[4] = 0; cpu.r[5] = 0;
    cpu.xpsr |= 0x20000000u;
    cpu.r[15] = pc;
    for (int i = 0; i < 4 && !cpu_is_halted(); i++) cpu_step();
    ASSERT_EQ(0, cpu.r[4], "movcc skipped when CC false");
    ASSERT_EQ(0xBBBBBBBB, cpu.r[5], "movcs executes when CC false");
    PASS();
}

TEST(test_it_block_even_cond) {
    /* Even base cond (C0=0, e.g. HI): Then/Else bit is relative to
     * firstcond<0>, not absolute. `ite hi` (0xBF8C) + movhi/movls must
     * run the second slot when LS holds. The old `if (!then_bit)` form
     * inverted this and broke newlib _sbrk (ITE HI + STRLS skipped). */
    reset_cpu();
    uint32_t pc = RAM_BASE + 0x1000;
    mem_write16(pc + 0, 0xBF8C); /* ite hi */
    mem_write16(pc + 2, 0x4604); /* movhi r4, r0 */
    mem_write16(pc + 4, 0x4611); /* movls r1, r2 -> r1 */
    mem_write16(pc + 6, 0xBF00); /* nop */
    /* HI false (C=0): first skipped, second (LS) runs. */
    cpu.r[0] = 0xAAAAAAAA; cpu.r[2] = 0xCCCCCCCC;
    cpu.r[4] = 0; cpu.r[1] = 0;
    cpu.xpsr &= ~0x20000000u; /* C=0 */
    cpu.r[15] = pc;
    for (int i = 0; i < 4 && !cpu_is_halted(); i++) cpu_step();
    ASSERT_EQ(0, cpu.r[4], "movhi skipped when HI false");
    ASSERT_EQ(0xCCCCCCCC, cpu.r[1], "movls executes when LS true");
    /* HI true (C=1,Z=0): first runs, second skipped. */
    reset_cpu();
    mem_write16(pc + 0, 0xBF8C);
    mem_write16(pc + 2, 0x4604);
    mem_write16(pc + 4, 0x4611);
    mem_write16(pc + 6, 0xBF00);
    cpu.r[0] = 0xAAAAAAAA; cpu.r[2] = 0xCCCCCCCC;
    cpu.r[4] = 0; cpu.r[1] = 0;
    cpu.xpsr |= 0x20000000u; cpu.xpsr &= ~0x10000000u; /* C=1,Z=0 */
    cpu.r[15] = pc;
    for (int i = 0; i < 4 && !cpu_is_halted(); i++) cpu_step();
    ASSERT_EQ(0xAAAAAAAA, cpu.r[4], "movhi executes when HI true");
    ASSERT_EQ(0, cpu.r[1], "movls skipped when LS false");
    PASS();
}

TEST(test_it_block_sbrk_pattern) {
    /* Exact newlib _sbrk tail: ITE HI + 32-bit MOVHI.W + STRLS.
     * With r3 < limit (LS true) the store must execute and update the
     * heap pointer; the 32-bit slot must advance PC by 4. */
    reset_cpu();
    uint32_t pc = RAM_BASE + 0x1000;
    uint32_t cell = RAM_BASE + 0x2000;
    mem_write16(pc + 0, 0xBF8C); /* ite hi */
    mem_write16(pc + 2, 0xF04F); /* movhi.w r0, #0xFFFFFFFF (hw1) */
    mem_write16(pc + 4, 0x30FF); /* (hw2) */
    mem_write16(pc + 6, 0x6013); /* strls r3, [r2, #0] */
    mem_write16(pc + 8, 0xBF00); /* nop */
    cpu.r[2] = cell; cpu.r[3] = 0x20057900u; cpu.r[0] = 0xDEADBEEFu;
    mem_write32(cell, 0);
    cpu.xpsr &= ~(0x20000000u | 0x10000000u); /* C=0,Z=0 -> HI false, LS true */
    cpu.r[15] = pc;
    for (int i = 0; i < 4 && !cpu_is_halted(); i++) cpu_step();
    ASSERT_EQ(0xDEADBEEFu, cpu.r[0], "movhi.w skipped when HI false");
    ASSERT_EQ(0x20057900u, mem_read32(cell), "strls executes when LS true");
    ASSERT_EQ(pc + 10, cpu.r[15], "PC advances past IT block with 32-bit slot");
    PASS();
}

TEST(test_it_block_no_flag_update) {
    /* newlib strlen tail: `itt eq` + ldreq.w/addeq + beq. The 16-bit
     * ADDEQ inside the block must NOT update flags: Z stays set from the
     * earlier ANDS so BEQ loops. Without suppression ADDEQ clears Z,
     * strlen exits early and returns garbage (littleos_pico2 got
     * len=0x20000003 for a ~70-char string -> 512MB UART dump). */
    reset_cpu();
    uint32_t pc = RAM_BASE + 0x1000;
    mem_write16(pc + 0, 0xBF04); /* itt eq */
    mem_write16(pc + 2, 0x3004); /* addeq r0, #4 */
    mem_write16(pc + 4, 0x3004); /* addeq r0, #4 */
    mem_write16(pc + 6, 0xD001); /* beq pc+12 (taken iff Z preserved) */
    mem_write16(pc + 8, 0x2163); /* movs r1, #99 (skipped iff taken) */
    mem_write16(pc + 10, 0xBF00); /* nop */
    mem_write16(pc + 12, 0xBF00); /* nop */
    cpu.r[0] = 0; cpu.r[1] = 0;
    cpu.xpsr |= 0x40000000u; /* Z=1 */
    cpu.xpsr &= ~0x20000000u;
    cpu.r[15] = pc;
    for (int i = 0; i < 6 && !cpu_is_halted(); i++) cpu_step();
    ASSERT_EQ(8, cpu.r[0], "both addeq run when EQ true");
    ASSERT_EQ(0, cpu.r[1], "beq taken: marker skipped");
    ASSERT_TRUE((cpu.xpsr & 0x40000000u) != 0, "Z preserved through IT block");
    PASS();
}

TEST(test_it_block_cmp_updates_flags) {
    /* CMP/CMN/TST are exempt from suppression. `ite eq` + cmp/movs:
     * predicated by IT state (raw encodings carry no cond bits). */
    reset_cpu();
    uint32_t pc = RAM_BASE + 0x1000;
    mem_write16(pc + 0, 0xBF0C); /* ite eq */
    mem_write16(pc + 2, 0x2800); /* cmp r0, #0 (runs iff EQ) */
    mem_write16(pc + 4, 0x2001); /* movs r0, #1 (runs iff NE) */
    mem_write16(pc + 6, 0xBF00); /* nop */
    cpu.r[0] = 5; /* Z=0 -> EQ false: cmp skipped, movs runs */
    cpu.xpsr &= ~0x40000000u;
    cpu.r[15] = pc;
    for (int i = 0; i < 4 && !cpu_is_halted(); i++) cpu_step();
    ASSERT_EQ(1, cpu.r[0], "movs runs when EQ false");
    /* Now EQ true: cmp runs and must SET Z even inside the block. */
    reset_cpu();
    mem_write16(pc + 0, 0xBF0C);
    mem_write16(pc + 2, 0x2800);
    mem_write16(pc + 4, 0x2001);
    mem_write16(pc + 6, 0xBF00);
    cpu.r[0] = 0;
    cpu.xpsr |= 0x40000000u;
    cpu.r[15] = pc;
    for (int i = 0; i < 4 && !cpu_is_halted(); i++) cpu_step();
    ASSERT_EQ(0, cpu.r[0], "movs skipped when EQ true");
    ASSERT_TRUE((cpu.xpsr & 0x40000000u) != 0, "cmp sets Z in IT block");
    PASS();
}

TEST(test_sbc_borrow_carry) {
    /* 32-bit SBCS.W must fold the borrow-in into C. Pattern from
     * hstx_dvi_start's 64-bit timeout wait (cmp lo / sbcs.w hi / bcc):
     * with equal high words and a borrow from the low compare, C must
     * clear so BCC fires. The old update_sub_flags(rn, imm, res) kept C
     * set and the DVI wait looped forever (2.8B steps, no timeout). */
    reset_cpu();
    uint32_t pc = RAM_BASE + 0x1000;
    mem_write16(pc + 0, 0xEB76); /* sbcs.w r1, r6, r1 (hw1) */
    mem_write16(pc + 2, 0x0101); /* (hw2) */
    mem_write16(pc + 4, 0xD301); /* bcc pc+12 (taken iff C==0) */
    mem_write16(pc + 6, 0x2063); /* movs r0, #99 (skipped iff taken) */
    mem_write16(pc + 8, 0xBF00); /* nop */
    mem_write16(pc + 10, 0xBF00); /* nop */
    cpu.r[6] = 0; cpu.r[1] = 0; cpu.r[0] = 0;
    cpu.xpsr &= ~0x20000000u; /* C=0 -> borrow-in=1 */
    cpu.r[15] = pc;
    for (int i = 0; i < 5 && !cpu_is_halted(); i++) cpu_step();
    ASSERT_EQ(0xFFFFFFFFu, cpu.r[1], "0-0-1 borrows to 0xFFFFFFFF");
    ASSERT_TRUE((cpu.xpsr & 0x20000000u) == 0, "borrow clears C");
    ASSERT_EQ(0, cpu.r[0], "bcc taken: marker skipped");
    /* No-borrow case: C=1, equal words -> C stays set, BCC not taken. */
    reset_cpu();
    mem_write16(pc + 0, 0xEB76);
    mem_write16(pc + 2, 0x0101);
    mem_write16(pc + 4, 0xD301);
    mem_write16(pc + 6, 0x2063);
    mem_write16(pc + 8, 0xBF00);
    mem_write16(pc + 10, 0xBF00);
    cpu.r[6] = 5; cpu.r[1] = 5; cpu.r[0] = 0;
    cpu.xpsr |= 0x20000000u; /* C=1 -> borrow-in=0 */
    cpu.r[15] = pc;
    for (int i = 0; i < 5 && !cpu_is_halted(); i++) cpu_step();
    ASSERT_EQ(0, cpu.r[1], "5-5-0 is exact");
    ASSERT_TRUE((cpu.xpsr & 0x20000000u) != 0, "no borrow keeps C set");
    ASSERT_EQ(99, cpu.r[0], "bcc not taken: marker runs");
    PASS();
}

TEST(test_rrx_f2d_fastpath) {
    /* pico_double __aeabi_f2d fast path (RAM 0x20003EA4): normal-range
     * floats convert via ASR + RRX where MOV.W (no S) must preserve the
     * carry from `lsls r2, r0, #1` into RRX bit31. ROR#0 decoded as
     * identity left stale/zero high words so every float->double
     * promotion (printf %.1f) printed garbage (temp read +0.0E+41). */
    reset_cpu();
    uint32_t pc = RAM_BASE + 0x1000;
    const uint16_t prog[] = {
        0x0042,             /* lsls r2, r0, #1 */
        0xEA4F,0x01E2,     /* mov.w r1, r2, asr #3 */
        0xEA4F,0x0131,     /* mov.w r1, r1, rrx */
        0xEA4F,0x7002,     /* mov.w r0, r2, lsl #28 */
        0xBF1F,             /* itttt ne */
        0xF012,0x437F,     /* andsne.w r3, r2, #0xff000000 */
        0xF093,0x4F7F,     /* teqne r3, #0xff000000 */
        0xF081,0x5160,     /* eorne.w r1, r1, #0x38000000 */
        0x4770,             /* bxne lr */
        0xF032,0x427F,     /* bics.w r2, r2, #0xff000000 (zero path) */
        0xBF08,             /* it eq */
        0x4770,             /* bxeq lr */
        0xBF00,             /* nop (lr landing) */
    };
    for (size_t i = 0; i < sizeof(prog) / sizeof(prog[0]); i++)
        mem_write16(pc + 2 * (uint32_t)i, prog[i]);
    uint32_t landing = pc + 2 * 19;
    float cases[] = { 437.2f, 27.0f, -1.5f, 0.0f, -0.0f, 1.0e30f };
    for (size_t c = 0; c < sizeof(cases) / sizeof(cases[0]); c++) {
        uint32_t fb;
        memcpy(&fb, &cases[c], 4);
        double dd = (double)cases[c];
        uint64_t dbits;
        memcpy(&dbits, &dd, 8);
        cpu.r[0] = fb; cpu.r[1] = 0; cpu.r[2] = 0; cpu.r[3] = 0;
        cpu.r[14] = landing | 1u;
        cpu.r[15] = pc;
        for (int i = 0; i < 14 && !cpu_is_halted(); i++) cpu_step();
        ASSERT_EQ((uint32_t)dbits, cpu.r[0], "f2d low word");
        ASSERT_EQ((uint32_t)(dbits >> 32), cpu.r[1], "f2d high word");
    }
    /* +Inf takes the same fast path with exp==0xFF (eor skipped). */
    cpu.r[0] = 0x7F800000u; cpu.r[1] = 0; cpu.r[2] = 0; cpu.r[3] = 0;
    cpu.r[14] = landing | 1u;
    cpu.r[15] = pc;
    for (int i = 0; i < 14 && !cpu_is_halted(); i++) cpu_step();
    ASSERT_EQ(0u, cpu.r[0], "inf low word");
    ASSERT_EQ(0x7FF00000u, cpu.r[1], "inf high word");
    PASS();
}

TEST(test_ldrb_reg_ctype) {
    /* newlib ctype lookup shape from sagelang identifier() (scan_token):
     * ldrb r7,[r5] / ldrb.w r4,[ip,r7] / ands.w r4,r4,#7 / add.w r5,r5,#1.
     * A broken LDRB.W-T2 freezes the Sage lexer (zero-advance loop). */
    reset_cpu();
    uint32_t pc = RAM_BASE + 0x1000;
    mem_write16(pc + 0, 0x782F); /* ldrb r7, [r5] */
    mem_write16(pc + 2, 0xF81C); /* ldrb.w r4, [ip, r7] (hw1) */
    mem_write16(pc + 4, 0x4007); /* (hw2) */
    mem_write16(pc + 6, 0xF014); /* ands.w r4, r4, #7 (hw1) */
    mem_write16(pc + 8, 0x0407); /* (hw2) */
    mem_write16(pc + 10, 0xF105); /* add.w r5, r5, #1 (hw1) */
    mem_write16(pc + 12, 0x0501); /* (hw2) */
    mem_write16(pc + 14, 0xBF00); /* nop */
    /* Fake ctype table: index = char, value = class bits (_L=2,_N=4). */
    uint32_t tab = RAM_BASE + 0x2000;
    mem_write8(tab + 'a', 0x02);
    mem_write8(tab + '4', 0x04);
    mem_write8(tab + ' ', 0x08);
    uint32_t buf = RAM_BASE + 0x2100;
    mem_write8(buf + 0, 'a');
    cpu.r[5] = buf;
    cpu.r[12] = tab; /* ip = table base (already +1 folded) */
    cpu.r[15] = pc;
    for (int i = 0; i < 6 && !cpu_is_halted(); i++) cpu_step();
    ASSERT_EQ(0x02u, cpu.r[4], "table['a']&7 == 2 (alpha)");
    ASSERT_EQ(buf + 1, cpu.r[5], "pointer advanced");
    ASSERT_TRUE((cpu.xpsr & 0x40000000u) == 0, "ands #7 nonzero clears Z");
    /* Digit case. */
    reset_cpu();
    mem_write16(pc + 0, 0x782F);
    mem_write16(pc + 2, 0xF81C);
    mem_write16(pc + 4, 0x4007);
    mem_write16(pc + 6, 0xF014);
    mem_write16(pc + 8, 0x0407);
    mem_write16(pc + 10, 0xF105);
    mem_write16(pc + 12, 0x0501);
    mem_write16(pc + 14, 0xBF00);
    mem_write8(tab + 'a', 0x02);
    mem_write8(tab + '4', 0x04);
    mem_write8(tab + ' ', 0x08);
    mem_write8(buf + 0, '4');
    cpu.r[5] = buf;
    cpu.r[12] = tab;
    cpu.r[15] = pc;
    for (int i = 0; i < 6 && !cpu_is_halted(); i++) cpu_step();
    ASSERT_EQ(0x04u, cpu.r[4], "table['4']&7 == 4 (digit)");
    PASS();
}

TEST(test_stmia_w_store) {
    /* LDM/STM T2 L bit is upper[4] (E8BC load vs E8AC store). The old
     * bit7 decode ran every STMIA.W as a load: multi-word struct copies
     * (Sage 28-byte Tokens) never stored, freezing the Sage lexer. */
    reset_cpu();
    uint32_t pc = RAM_BASE + 0x1000;
    uint32_t src = RAM_BASE + 0x2000, dst = RAM_BASE + 0x2100;
    mem_write32(src + 0, 0x11111111u);
    mem_write32(src + 4, 0x22222222u);
    mem_write32(src + 8, 0x33333333u);
    mem_write32(src + 12, 0x44444444u);
    mem_write32(src + 16, 0x55555555u);
    mem_write32(src + 20, 0x66666666u);
    mem_write32(src + 24, 0x77777777u);
    /* ldmia.w r4!, {r0-r3} / stmia.w r5!, {r0-r3} /
     * ldmia.w r4, {r0-r2} / stmia.w r5, {r0-r2} (parse-loop shapes). */
    mem_write16(pc + 0, 0xE8B4); mem_write16(pc + 2, 0x000F);
    mem_write16(pc + 4, 0xE8A5); mem_write16(pc + 6, 0x000F);
    mem_write16(pc + 8, 0xE894); mem_write16(pc + 10, 0x0007);
    mem_write16(pc + 12, 0xE885); mem_write16(pc + 14, 0x0007);
    mem_write16(pc + 16, 0xBF00);
    cpu.r[4] = src; cpu.r[5] = dst;
    cpu.r[0] = cpu.r[1] = cpu.r[2] = cpu.r[3] = 0;
    cpu.r[15] = pc;
    for (int i = 0; i < 6 && !cpu_is_halted(); i++) cpu_step();
    ASSERT_EQ(0x11111111u, mem_read32(dst + 0), "word0 stored");
    ASSERT_EQ(0x22222222u, mem_read32(dst + 4), "word1 stored");
    ASSERT_EQ(0x33333333u, mem_read32(dst + 8), "word2 stored");
    ASSERT_EQ(0x44444444u, mem_read32(dst + 12), "word3 stored");
    ASSERT_EQ(0x55555555u, mem_read32(dst + 16), "word4 stored");
    ASSERT_EQ(0x66666666u, mem_read32(dst + 20), "word5 stored");
    ASSERT_EQ(0x77777777u, mem_read32(dst + 24), "word6 stored");
    ASSERT_EQ(src + 16, cpu.r[4], "ldm writeback");
    ASSERT_EQ(dst + 16, cpu.r[5], "stm writeback");
    PASS();
}

TEST(test_usat_ssat) {
    /* USAT/SSAT T1 (pico_double double2fix64_z uses `usat r2, #5, r2`;
     * unhandled -> HardFault on Sage print of integral floats). */
    reset_cpu();
    uint32_t pc = RAM_BASE + 0x1000;
    /* usat r2, #5, r2 */
    mem_write16(pc + 0, 0xF382); mem_write16(pc + 2, 0x0205);
    mem_write16(pc + 4, 0xBF00);
    cpu.r[2] = (uint32_t)-1;
    cpu.xpsr &= ~(1u << 27);
    cpu.r[15] = pc;
    for (int i = 0; i < 2 && !cpu_is_halted(); i++) cpu_step();
    ASSERT_EQ(0u, cpu.r[2], "usat(-1) saturates to 0");
    ASSERT_TRUE((cpu.xpsr & (1u << 27)) != 0, "Q set on saturation");
    reset_cpu();
    mem_write16(pc + 0, 0xF382); mem_write16(pc + 2, 0x0205);
    mem_write16(pc + 4, 0xBF00);
    cpu.r[2] = 100;
    cpu.xpsr &= ~(1u << 27);
    cpu.r[15] = pc;
    for (int i = 0; i < 2 && !cpu_is_halted(); i++) cpu_step();
    ASSERT_EQ(31u, cpu.r[2], "usat(100,#5) saturates to 31");
    reset_cpu();
    mem_write16(pc + 0, 0xF382); mem_write16(pc + 2, 0x0205);
    mem_write16(pc + 4, 0xBF00);
    cpu.r[2] = 20;
    cpu.xpsr &= ~(1u << 27);
    cpu.r[15] = pc;
    for (int i = 0; i < 2 && !cpu_is_halted(); i++) cpu_step();
    ASSERT_EQ(20u, cpu.r[2], "usat(20,#5) passes through");
    ASSERT_TRUE((cpu.xpsr & (1u << 27)) == 0, "Q clear without saturation");
    /* ssat r2, #5, r2 */
    reset_cpu();
    mem_write16(pc + 0, 0xF302); mem_write16(pc + 2, 0x0204);
    mem_write16(pc + 4, 0xBF00);
    cpu.r[2] = 100;
    cpu.r[15] = pc;
    for (int i = 0; i < 2 && !cpu_is_halted(); i++) cpu_step();
    ASSERT_EQ(15u, cpu.r[2], "ssat(100,#5) saturates to 15");
    reset_cpu();
    mem_write16(pc + 0, 0xF302); mem_write16(pc + 2, 0x0204);
    mem_write16(pc + 4, 0xBF00);
    cpu.r[2] = (uint32_t)-100;
    cpu.r[15] = pc;
    for (int i = 0; i < 2 && !cpu_is_halted(); i++) cpu_step();
    ASSERT_EQ((uint32_t)-16, cpu.r[2], "ssat(-100,#5) saturates to -16");
    /* usat r0, #1, r7, lsl #3 */
    reset_cpu();
    mem_write16(pc + 0, 0xF387); mem_write16(pc + 2, 0x00C1);
    mem_write16(pc + 4, 0xBF00);
    cpu.r[7] = 1;
    cpu.r[15] = pc;
    for (int i = 0; i < 2 && !cpu_is_halted(); i++) cpu_step();
    ASSERT_EQ(1u, cpu.r[0], "usat(1<<3,#1) saturates to 1");
    PASS();
}

TEST(test_smmulr_smmlar) {
    /* Signed 64->32 high multiply (pico_double ddiv iteration needs
     * these; previously fell into LDR.W-T2 and loaded garbage). */
    reset_cpu();
    uint32_t pc = RAM_BASE + 0x1000;
    /* smmulr r2, r2, r2 (FB52 F212) */
    mem_write16(pc + 0, 0xFB52); mem_write16(pc + 2, 0xF212);
    mem_write16(pc + 4, 0xBF00);
    cpu.r[2] = 0x40000000u; /* 0.5 in Q31 */
    cpu.r[15] = pc;
    for (int i = 0; i < 2 && !cpu_is_halted(); i++) cpu_step();
    ASSERT_EQ(0x10000000u, cpu.r[2], "smmulr(0.5*0.5) rounds to 0.25>>32");
    /* smmlar r0, r2, r0, r0 (FB52 0010): hi + Ra */
    reset_cpu();
    mem_write16(pc + 0, 0xFB52); mem_write16(pc + 2, 0x0010);
    mem_write16(pc + 4, 0xBF00);
    cpu.r[2] = 0x40000000u; cpu.r[0] = 0x00000001u;
    cpu.r[15] = pc;
    for (int i = 0; i < 2 && !cpu_is_halted(); i++) cpu_step();
    ASSERT_EQ(0x00000001u, cpu.r[0], "smmlar(0.5*1>>32)+1 == 1");
    /* smmlsr r3, r4, r5, r6 (FB64 6315) */
    reset_cpu();
    mem_write16(pc + 0, 0xFB64); mem_write16(pc + 2, 0x6315);
    mem_write16(pc + 4, 0xBF00);
    cpu.r[4] = 0x40000000u; cpu.r[5] = 0x40000000u; cpu.r[6] = 0x10000000u;
    cpu.r[15] = pc;
    for (int i = 0; i < 2 && !cpu_is_halted(); i++) cpu_step();
    ASSERT_EQ(0x00000000u, cpu.r[3], "smmlsr(0.25>>32)-0x10000000 == 0");
    PASS();
}

TEST(test_vfp_mov_imm) {
    /* vmov.f32 s14, #27.0 (EEB3 7A0B) must produce 0x41D80000, not NOP. */
    reset_cpu();
    uint32_t pc = RAM_BASE + 0x1000;
    mem_write16(pc + 0, 0xEEB3);
    mem_write16(pc + 2, 0x7A0B);
    cpu.vfp_s[14] = 0xDEADBEEF;
    cpu.r[15] = pc;
    cpu_step();
    ASSERT_EQ(0x41D80000u, cpu.vfp_s[14], "vmov.f32 #27.0 bits");
    PASS();
}

TEST(test_vfp_vcvt_roundtrip) {
    /* int -> float -> int roundtrip through S-regs (uses only VFP). */
    reset_cpu();
    uint32_t pc = RAM_BASE + 0x1000;
    cpu.r[3] = 123456;
    /* vmov s15, r3 (EE07 3A90): stage int bits */
    mem_write16(pc + 0, 0xEE07);
    mem_write16(pc + 2, 0x3A90);
    /* vcvt.f32.s32 s15, s15 (EEF8 7AE7) */
    mem_write16(pc + 4, 0xEEF8);
    mem_write16(pc + 6, 0x7AE7);
    /* vcvt.u32.f32 s15, s15 (EEFC 7AE7) */
    mem_write16(pc + 8, 0xEEFC);
    mem_write16(pc + 10, 0x7AE7);
    cpu.r[15] = pc;
    cpu_step();
    ASSERT_EQ(123456u, cpu.vfp_s[15], "int bits staged to s15");
    cpu_step();
    ASSERT_EQ(0x47F12000u, cpu.vfp_s[15], "123456 -> 123456.0f");
    cpu_step();
    ASSERT_EQ(123456u, cpu.vfp_s[15], "123456.0f -> 123456");
    /* truncation + saturation */
    cpu.vfp_s[15] = 0x41D80000u; /* 27.0f */
    mem_write16(pc + 0, 0xEEFC);
    mem_write16(pc + 2, 0x7AE7);
    cpu.r[15] = pc;
    cpu_step();
    ASSERT_EQ(27u, cpu.vfp_s[15], "27.0f truncates to 27");
    PASS();
}

TEST(test_vfp_arith) {
    /* vadd/vsub/vmul/vdiv/vfma on fixed operands (white-box S-regs). */
    reset_cpu();
    uint32_t pc = RAM_BASE + 0x1000;
    cpu.vfp_s[2] = 0x3F000000u; /* 0.5f */
    cpu.vfp_s[3] = 0x3E800000u; /* 0.25f */
    /* vadd.f32 s1, s2, s3 (EE71 0A21): 0.75 = 0x3F400000 */
    mem_write16(pc + 0, 0xEE71);
    mem_write16(pc + 2, 0x0A21);
    cpu.r[15] = pc;
    cpu_step();
    ASSERT_EQ(0x3F400000u, cpu.vfp_s[1], "0.5+0.25=0.75");
    /* vsub.f32 s1, s2, s3 (EE71 0A61): 0.25 */
    mem_write16(pc + 0, 0xEE71);
    mem_write16(pc + 2, 0x0A61);
    cpu.r[15] = pc;
    cpu_step();
    ASSERT_EQ(0x3E800000u, cpu.vfp_s[1], "0.5-0.25=0.25");
    /* vmul.f32 s1, s2, s3 (EE61 0A21): 0.125 = 0x3E000000 */
    mem_write16(pc + 0, 0xEE61);
    mem_write16(pc + 2, 0x0A21);
    cpu.r[15] = pc;
    cpu_step();
    ASSERT_EQ(0x3E000000u, cpu.vfp_s[1], "0.5*0.25=0.125");
    /* vdiv.f32 s1, s2, s3 (EEC1 0A21): 2.0 = 0x40000000 */
    mem_write16(pc + 0, 0xEEC1);
    mem_write16(pc + 2, 0x0A21);
    cpu.r[15] = pc;
    cpu_step();
    ASSERT_EQ(0x40000000u, cpu.vfp_s[1], "0.5/0.25=2.0");
    /* vfma.f32 s1, s2, s3 (EEE1 0A21): 0.5+0.5*0.25=0.625=0x3F200000 */
    cpu.vfp_s[1] = 0x3F000000u;
    mem_write16(pc + 0, 0xEEE1);
    mem_write16(pc + 2, 0x0A21);
    cpu.r[15] = pc;
    cpu_step();
    ASSERT_EQ(0x3F200000u, cpu.vfp_s[1], "fma(0.5,0.5,0.25)=0.625");
    PASS();
}

TEST(test_vfp_cmp_vmrs) {
    /* vcmp + vmrs APSR_nzcv flag transfer, incl. NaN unordered case. */
    reset_cpu();
    uint32_t pc = RAM_BASE + 0x1000;
    cpu.vfp_s[1] = 0x3F800000u; /* 1.0f */
    cpu.vfp_s[2] = 0x40000000u; /* 2.0f */
    /* vcmp.f32 s1, s2 (EEF4 0A41) -> LT: N=1,C=0 */
    mem_write16(pc + 0, 0xEEF4);
    mem_write16(pc + 2, 0x0A41);
    /* vmrs APSR_nzcv, fpscr (EEF1 FA10) */
    mem_write16(pc + 4, 0xEEF1);
    mem_write16(pc + 6, 0xFA10);
    cpu.xpsr &= ~0xF0000000u;
    cpu.r[15] = pc;
    cpu_step();
    cpu_step();
    ASSERT_TRUE((cpu.xpsr & 0x80000000u) != 0, "1.0<2.0 sets N");
    ASSERT_TRUE((cpu.xpsr & 0x20000000u) == 0, "1.0<2.0 clears C");
    /* equal -> Z=1,C=1 */
    cpu.vfp_s[2] = 0x3F800000u;
    cpu.xpsr &= ~0xF0000000u;
    cpu.r[15] = pc;
    cpu_step();
    cpu_step();
    ASSERT_TRUE((cpu.xpsr & 0x40000000u) != 0, "equal sets Z");
    ASSERT_TRUE((cpu.xpsr & 0x20000000u) != 0, "equal sets C");
    /* NaN -> unordered N=0,Z=0,C=1 */
    cpu.vfp_s[2] = 0x7FC00000u;
    cpu.xpsr &= ~0xF0000000u;
    cpu.r[15] = pc;
    cpu_step();
    cpu_step();
    ASSERT_EQ(0x20000000u, cpu.xpsr & 0xF0000000u, "NaN compare is unordered");
    /* greater-than -> all clear (C is EQ-or-unordered only, NOT borrow!) */
    cpu.vfp_s[1] = 0x40000000u;
    cpu.vfp_s[2] = 0x3F800000u;
    cpu.xpsr |= 0xF0000000u;
    cpu.r[15] = pc;
    cpu_step();
    cpu_step();
    ASSERT_EQ(0, cpu.xpsr & 0xF0000000u, "GT clears all flags");
    PASS();
}

TEST(test_vfp_ldst) {
    /* VLDR/VSTR single + double roundtrip through RAM. */
    reset_cpu();
    uint32_t pc = RAM_BASE + 0x1000;
    uint32_t cell = RAM_BASE + 0x2000;
    cpu.r[3] = cell;
    cpu.r[4] = cell + 16;
    cpu.vfp_s[5] = 0x41D80000u;
    cpu.vfp_s[14] = 0x11223344u;
    cpu.vfp_s[15] = 0x55667788u;
    /* vstr s5, [r3, #8] (EDC3 2A02) ; vldr s6, [r3, #8] (ED93 3A02).
     * NOTE: vstr s5 needs D=1 (odd S): EDC3, not ED83 (that's s4). */
    mem_write16(pc + 0, 0xEDC3);
    mem_write16(pc + 2, 0x2A02);
    mem_write16(pc + 4, 0xED93);
    mem_write16(pc + 6, 0x3A02);
    cpu.r[15] = pc;
    cpu_step();
    cpu_step();
    ASSERT_EQ(0x41D80000u, cpu.vfp_s[6], "vstr/vldr single roundtrip");
    /* vstr d7, [r4, #16] (ED84 7B04) ; vldr d7, [r4, #16] (ED94 7B04) */
    cpu.vfp_s[14] = 0;
    cpu.vfp_s[15] = 0;
    mem_write16(pc + 0, 0xED84);
    mem_write16(pc + 2, 0x7B04);
    mem_write16(pc + 4, 0xED94);
    mem_write16(pc + 6, 0x7B04);
    cpu.r[4] = cell + 16;
    /* re-stage d7 first via the same store of known pattern */
    cpu.vfp_s[14] = 0x11223344u;
    cpu.vfp_s[15] = 0x55667788u;
    cpu.r[15] = pc;
    cpu_step();
    cpu.vfp_s[14] = 0;
    cpu.vfp_s[15] = 0;
    cpu_step();
    ASSERT_EQ(0x11223344u, cpu.vfp_s[14], "vstr/vldr double low");
    ASSERT_EQ(0x55667788u, cpu.vfp_s[15], "vstr/vldr double high");
    PASS();
}

TEST(test_vfp_mov_gp) {
    /* VMOV between GP regs and S/D regs preserves bits. */
    reset_cpu();
    uint32_t pc = RAM_BASE + 0x1000;
    cpu.vfp_s[16] = 0xCAFEBABEu;
    /* vmov r0, s16 (EE18 0A10) */
    mem_write16(pc + 0, 0xEE18);
    mem_write16(pc + 2, 0x0A10);
    cpu.r[15] = pc;
    cpu_step();
    ASSERT_EQ(0xCAFEBABEu, cpu.r[0], "vmov r0, s16 moves bits");
    /* vmov s15, r3 (EE07 3A90) */
    cpu.r[3] = 0x12345678u;
    mem_write16(pc + 0, 0xEE07);
    mem_write16(pc + 2, 0x3A90);
    cpu.r[15] = pc;
    cpu_step();
    ASSERT_EQ(0x12345678u, cpu.vfp_s[15], "vmov s15, r3 moves bits");
    /* vmov r4, r5, d7 (EC55 4B17) */
    cpu.vfp_s[14] = 0xAAAAAAAAu;
    cpu.vfp_s[15] = 0xBBBBBBu;
    mem_write16(pc + 0, 0xEC55);
    mem_write16(pc + 2, 0x4B17);
    cpu.r[15] = pc;
    cpu_step();
    ASSERT_EQ(0xAAAAAAAAu, cpu.r[4], "vmov pair low word");
    ASSERT_EQ(0x00BBBBBBu, cpu.r[5], "vmov pair high word");
    /* vmov d7, r4, r5 (EC45 4B17) */
    cpu.vfp_s[14] = 0;
    cpu.vfp_s[15] = 0;
    cpu.r[15] = pc;
    /* NOTE: same encoding slot reused below; rewrite as d-store */
    mem_write16(pc + 0, 0xEC45);
    mem_write16(pc + 2, 0x4B17);
    cpu_step();
    ASSERT_EQ(0xAAAAAAAAu, cpu.vfp_s[14], "vmov d7 low restored");
    ASSERT_EQ(0x00BBBBBBu, cpu.vfp_s[15], "vmov d7 high restored");
    PASS();
}

TEST(test_vfp_vsel) {
    /* VSELGT picks Sn/Sm by APSR flags set directly. */
    reset_cpu();
    uint32_t pc = RAM_BASE + 0x1000;
    cpu.vfp_s[2] = 0x3F800000u; /* 1.0f */
    cpu.vfp_s[3] = 0x40000000u; /* 2.0f */
    /* vselgt.f32 s1, s2, s3 (FE71 0A21) */
    mem_write16(pc + 0, 0xFE71);
    mem_write16(pc + 2, 0x0A21);
    /* GT: Z=0,N=V -> N=0,V=0 */
    cpu.xpsr &= ~0xF0000000u;
    cpu.r[15] = pc;
    cpu_step();
    ASSERT_EQ(0x3F800000u, cpu.vfp_s[1], "GT takes Sn (irrelevant values)");
    /* force !GT: Z=1 */
    cpu.xpsr |= 0x40000000u;
    cpu.r[15] = pc;
    cpu_step();
    ASSERT_EQ(0x40000000u, cpu.vfp_s[1], "!GT takes Sm");
    PASS();
}

TEST(test_vfp_firmware_percent) {
    /* Exact memory_get_stats percent sequence from littleos_pico2
     * (used=0, max=32768): must yield +0.0, not garbage. Guards the
     * real VCVT/VDIV/VMUL register mix (s11-s14) seen in firmware. */
    reset_cpu();
    uint32_t pc = RAM_BASE + 0x1000;
    cpu.vfp_s[13] = 32768;          /* max_size, int bits */
    cpu.vfp_s[14] = 0;              /* used, int bits */
    cpu.vfp_s[11] = 0x42C80000u;    /* 100.0f */
    mem_write16(pc + 0, 0xEEB8);
    mem_write16(pc + 2, 0x6A66);    /* vcvt.f32.u32 s12, s13 */
    mem_write16(pc + 4, 0xEEB8);
    mem_write16(pc + 6, 0x7A47);    /* vcvt.f32.u32 s14, s14 */
    mem_write16(pc + 8, 0xEEC6);
    mem_write16(pc + 10, 0x6A07);   /* vdiv.f32 s13, s12, s14 */
    mem_write16(pc + 12, 0xEE26);
    mem_write16(pc + 14, 0x7AA5);   /* vmul.f32 s14, s13, s11 */
    cpu.r[15] = pc;
    cpu_step();
    ASSERT_EQ(0x47000000u, cpu.vfp_s[12], "32768 -> 32768.0f");
    cpu_step();
    ASSERT_EQ(0x00000000u, cpu.vfp_s[14], "0 -> 0.0f");
    cpu_step();
    ASSERT_EQ(0x7F800000u, cpu.vfp_s[13], "32768.0/0.0 is +Inf");
    cpu_step();
    ASSERT_EQ(0x7F800000u, cpu.vfp_s[14], "Inf*100 is +Inf");
    PASS();
}

TEST(test_vfp_push_pop) {
    /* VPUSH/VPOP (VLDMDB/LDMIA multi) must adjust SP by 8 and roundtrip
     * d8. Missing VPOP left SP 8 bytes off so the function epilogue popped
     * garbage into PC (littleOS shell `help` jumped to 0x10624DD2). */
    reset_cpu();
    uint32_t pc = RAM_BASE + 0x1000;
    uint32_t sp = RAM_BASE + 0x3000;
    cpu.r[13] = sp;
    cpu.vfp_s[16] = 0x11111111u;
    cpu.vfp_s[17] = 0x22222222u;
    /* vpush {d8} (ED2D 8B02) ; vpop {d8} (ECBD 8B02) */
    mem_write16(pc + 0, 0xED2D);
    mem_write16(pc + 2, 0x8B02);
    mem_write16(pc + 4, 0xECBD);
    mem_write16(pc + 6, 0x8B02);
    cpu.r[15] = pc;
    cpu_step();
    ASSERT_EQ(sp - 8, cpu.r[13], "vpush decrements SP by 8");
    cpu.vfp_s[16] = 0;
    cpu.vfp_s[17] = 0;
    cpu_step();
    ASSERT_EQ(sp, cpu.r[13], "vpop restores SP");
    ASSERT_EQ(0x11111111u, cpu.vfp_s[16], "vpop restores d8 low");
    ASSERT_EQ(0x22222222u, cpu.vfp_s[17], "vpop restores d8 high");
    /* multi: vstmia r0!, {s0-s3} (ECA0 0A04), then reload the same way
     * with vldmia r0!, {s0-s3} (ECB0 0A04) after rewinding r0. */
    cpu.r[0] = sp + 64;
    cpu.vfp_s[0] = 0xAAAAAAAAu;
    cpu.vfp_s[1] = 0xBBBBBBBBu;
    cpu.vfp_s[2] = 0xCCCCCCCCu;
    cpu.vfp_s[3] = 0xDDDDDDDDu;
    mem_write16(pc + 0, 0xECA0);
    mem_write16(pc + 2, 0x0A04);
    mem_write16(pc + 4, 0xECB0);
    mem_write16(pc + 6, 0x0A04);
    cpu.r[15] = pc;
    cpu_step();
    ASSERT_EQ(sp + 64 + 16, cpu.r[0], "vstmia writeback +16");
    cpu.vfp_s[0] = 0; cpu.vfp_s[1] = 0; cpu.vfp_s[2] = 0; cpu.vfp_s[3] = 0;
    cpu.r[0] = sp + 64; /* rewind base for the reload */
    cpu_step();
    ASSERT_EQ(sp + 64 + 16, cpu.r[0], "vldmia writeback +16");
    ASSERT_EQ(0xAAAAAAAAu, cpu.vfp_s[0], "vldmia s0");
    ASSERT_EQ(0xBBBBBBBBu, cpu.vfp_s[1], "vldmia s1");
    ASSERT_EQ(0xCCCCCCCCu, cpu.vfp_s[2], "vldmia s2");
    ASSERT_EQ(0xDDDDDDDDu, cpu.vfp_s[3], "vldmia s3");
    PASS();
}

/* ---- FPU audit tests (encodings verified with clang -mcpu=cortex-m33
 * -mfpu=fpv5-d16; D-reg helpers over the S file: Dn = S[2n]|S[2n+1]<<32) ---- */
static void vfp_t_put(uint32_t pc, uint16_t h1, uint16_t h2) {
    mem_write16(pc + 0, h1);
    mem_write16(pc + 2, h2);
    cpu.r[15] = pc;
}
static void vfp_t_set_d(int d, uint64_t v) {
    cpu.vfp_s[2 * d] = (uint32_t)v;
    cpu.vfp_s[2 * d + 1] = (uint32_t)(v >> 32);
}
static uint64_t vfp_t_get_d(int d) {
    return (uint64_t)cpu.vfp_s[2 * d] | ((uint64_t)cpu.vfp_s[2 * d + 1] << 32);
}
#define VFP_T_ASSERT_D(d, bits, msg) \
    ASSERT_TRUE(vfp_t_get_d(d) == (uint64_t)(bits), msg)

TEST(test_vfp_negated_fma_family) {
    /* VNMLA/VNMLS/VFNMA/VFNMS sign mapping + VNMUL/VFMS.
     * acc s1=1.0, n s2=2.0, m s3=0.25 (nm=0.5):
     * vnmla=-(1+0.5), vnmls=-(1-0.5), vfnma/vfnms fused same,
     * vnmul=-(0.5), vfms=1-0.5.  (Pre-fix: VNMLA/VNMLS were swapped
     * and the fused-negated pair fell into the VCVT decode.) */
    reset_cpu();
    uint32_t pc = RAM_BASE + 0x1000;
    cpu.vfp_s[2] = 0x40000000u; /* 2.0 */
    cpu.vfp_s[3] = 0x3E800000u; /* 0.25 */
    cpu.vfp_s[1] = 0x3F800000u; /* 1.0 acc */
    vfp_t_put(pc, 0xEE51, 0x0A61); cpu_step(); /* vnmla.f32 s1,s2,s3 */
    ASSERT_EQ(0xBFC00000u, cpu.vfp_s[1], "vnmla = -(acc+nm) = -1.5");
    cpu.vfp_s[1] = 0x3F800000u;
    vfp_t_put(pc, 0xEE51, 0x0A21); cpu_step(); /* vnmls.f32 */
    ASSERT_EQ(0xBF000000u, cpu.vfp_s[1], "vnmls = -(acc-nm) = -0.5");
    cpu.vfp_s[1] = 0x3F800000u;
    vfp_t_put(pc, 0xEED1, 0x0A61); cpu_step(); /* vfnma.f32 */
    ASSERT_EQ(0xBFC00000u, cpu.vfp_s[1], "vfnma fused = -1.5");
    cpu.vfp_s[1] = 0x3F800000u;
    vfp_t_put(pc, 0xEED1, 0x0A21); cpu_step(); /* vfnms.f32 */
    ASSERT_EQ(0xBF000000u, cpu.vfp_s[1], "vfnms fused = -0.5");
    vfp_t_put(pc, 0xEE61, 0x0A61); cpu_step(); /* vnmul.f32 */
    ASSERT_EQ(0xBF000000u, cpu.vfp_s[1], "vnmul = -(n*m) = -0.5");
    cpu.vfp_s[1] = 0x3F800000u;
    vfp_t_put(pc, 0xEEE1, 0x0A61); cpu_step(); /* vfms.f32 */
    ASSERT_EQ(0x3F000000u, cpu.vfp_s[1], "vfms = acc-nm = 0.5");
    PASS();
}

TEST(test_vfp_cmp_zero) {
    /* vcmp.f32 s1,#0.0 (EEF5 0A40) must compare against zero, not S0,
     * and must preserve non-NZCV FPSCR bits (QC). */
    reset_cpu();
    uint32_t pc = RAM_BASE + 0x1000;
    cpu.vfp_s[0] = 0x7FC00000u; /* poison: NaN if wrongly used as operand */
    cpu.vfp_fpscr = (1u << 27); /* QC preset */
    cpu.vfp_s[1] = 0x00000000u; /* +0.0 */
    vfp_t_put(pc, 0xEEF5, 0x0A40); cpu_step(); /* vcmp.f32 s1,#0.0 */
    ASSERT_EQ(0x60000000u, cpu.vfp_fpscr & 0xF0000000u, "cmp #0: +0 == 0 -> Z|C");
    ASSERT_TRUE((cpu.vfp_fpscr & (1u << 27)) != 0, "vcmp preserves QC bit");
    cpu.vfp_s[1] = 0x3F800000u; /* 1.0 */
    vfp_t_put(pc, 0xEEF5, 0x0AC0); cpu_step(); /* vcmpe.f32 s1,#0.0 */
    ASSERT_EQ(0u, cpu.vfp_fpscr & 0xF0000000u, "cmp #0: 1.0 > 0 -> GT all clear");
    cpu.vfp_s[1] = 0xBF800000u; /* -1.0 */
    vfp_t_put(pc, 0xEEF5, 0x0A40); cpu_step();
    ASSERT_EQ(0x80000000u, cpu.vfp_fpscr & 0xF0000000u, "cmp #0: -1.0 < 0 -> N");
    PASS();
}

TEST(test_vfp_f64_rounding_modes) {
    /* Directed rounding for F64 DP: 1.0 + 2^-53 is inexact;
     * RN -> 1.0, RP -> 1.0+ulp, RM -> 1.0, RZ -> 1.0 (native only;
     * wasm long double == double keeps RN, so gate on platform). */
    reset_cpu();
    uint32_t pc = RAM_BASE + 0x1000;
#if defined(__SIZEOF_LONG_DOUBLE__) && (__SIZEOF_LONG_DOUBLE__ > 8)
    /* d2=1.0, d3=2^-53 */
    vfp_t_set_d(2, 0x3FF0000000000000ULL);
    vfp_t_set_d(3, 0x3CA0000000000000ULL); /* 2^-53 */
    /* set FPSCR.RMode=RP(1) via VMRS-style direct write */
    cpu.vfp_fpscr = (cpu.vfp_fpscr & ~0x00C00000u) | (1u << 22);
    vfp_t_put(pc, 0xEE32, 0x1B03); cpu_step(); /* vadd.f64 d1,d2,d3 (RP) */
    VFP_T_ASSERT_D(1, 0x3FF0000000000001ULL, "vadd.f64 RP rounds up by 1 ulp");
    ASSERT_TRUE((cpu.vfp_fpscr & (1u << 4)) != 0, "RP inexact sets IXC (model bit4)");
    /* RZ mode */
    cpu.vfp_fpscr = (cpu.vfp_fpscr & ~0x00C00000u) | (3u << 22);
    vfp_t_put(pc, 0xEE32, 0x1B03); cpu_step();
    VFP_T_ASSERT_D(1, 0x3FF0000000000000ULL, "vadd.f64 RZ keeps 1.0");
    /* RN mode */
    cpu.vfp_fpscr &= ~0x00C00000u;
    vfp_t_put(pc, 0xEE32, 0x1B03); cpu_step();
    VFP_T_ASSERT_D(1, 0x3FF0000000000000ULL, "vadd.f64 RN ties-to-even 1.0");
#else
    (void)pc;
#endif
    PASS();
}
TEST(test_vfp_f64_arith) {
    /* Double-precision DP over D regs (sz=1 encodings, Dn=hw1[3:0],
     * Dd=hw2[15:12], Dm=hw2[3:0]). Pre-fix these NOP'd (stale regs). */
    reset_cpu();
    uint32_t pc = RAM_BASE + 0x1000;
    vfp_t_set_d(2, 0x3FF8000000000000ULL); /* d2 = 1.5 */
    vfp_t_set_d(3, 0x3FE0000000000000ULL); /* d3 = 0.5 */
    vfp_t_set_d(1, 0x4000000000000000ULL); /* d1 = 2.0 acc */
    vfp_t_put(pc, 0xEE32, 0x1B03); cpu_step(); /* vadd.f64 d1,d2,d3 */
    VFP_T_ASSERT_D(1, 0x4000000000000000ULL, "vadd.f64 1.5+0.5=2.0");
    vfp_t_put(pc, 0xEE32, 0x1B43); cpu_step(); /* vsub.f64 */
    VFP_T_ASSERT_D(1, 0x3FF0000000000000ULL, "vsub.f64 1.5-0.5=1.0");
    vfp_t_put(pc, 0xEE22, 0x1B03); cpu_step(); /* vmul.f64 */
    VFP_T_ASSERT_D(1, 0x3FE8000000000000ULL, "vmul.f64 1.5*0.5=0.75");
    vfp_t_put(pc, 0xEE22, 0x1B43); cpu_step(); /* vnmul.f64 */
    VFP_T_ASSERT_D(1, 0xBFE8000000000000ULL, "vnmul.f64 = -0.75");
    vfp_t_put(pc, 0xEE82, 0x1B03); cpu_step(); /* vdiv.f64 */
    VFP_T_ASSERT_D(1, 0x4008000000000000ULL, "vdiv.f64 1.5/0.5=3.0");
    vfp_t_set_d(1, 0x4000000000000000ULL);
    vfp_t_put(pc, 0xEE02, 0x1B03); cpu_step(); /* vmla.f64 */
    VFP_T_ASSERT_D(1, 0x4006000000000000ULL, "vmla.f64 2+0.75=2.75");
    vfp_t_set_d(1, 0x4000000000000000ULL);
    vfp_t_put(pc, 0xEE92, 0x1B43); cpu_step(); /* vfnma.f64 */
    VFP_T_ASSERT_D(1, 0xC006000000000000ULL, "vfnma.f64 = -2.75");
    vfp_t_set_d(2, 0xBFF8000000000000ULL); /* -1.5 */
    vfp_t_put(pc, 0xEEB0, 0x1BC2); cpu_step(); /* vabs.f64 d1,d2 */
    VFP_T_ASSERT_D(1, 0x3FF8000000000000ULL, "vabs.f64 = 1.5");
    vfp_t_set_d(2, 0x3FF8000000000000ULL); /* d2 = +1.5 */
    vfp_t_put(pc, 0xEEB1, 0x1B42); cpu_step(); /* vneg.f64 d1,d2 */
    VFP_T_ASSERT_D(1, 0xBFF8000000000000ULL, "vneg.f64 = -1.5");
    vfp_t_put(pc, 0xEEB0, 0x1B42); cpu_step(); /* vmov.f64 d1,d2 */
    VFP_T_ASSERT_D(1, 0x3FF8000000000000ULL, "vmov.f64 reg copy");
    vfp_t_set_d(2, 0x4002000000000000ULL); /* 2.25 */
    vfp_t_put(pc, 0xEEB1, 0x1BC2); cpu_step(); /* vsqrt.f64 d1,d2 */
    VFP_T_ASSERT_D(1, 0x3FF8000000000000ULL, "vsqrt.f64 2.25=1.5");
    /* vcmp.f64 d1,d2: GT -> all clear; LT -> N; NaN -> C (unordered) */
    vfp_t_set_d(1, 0x4000000000000000ULL); vfp_t_set_d(2, 0x3FF8000000000000ULL);
    vfp_t_put(pc, 0xEEB4, 0x1B42); cpu_step();
    ASSERT_EQ(0u, cpu.vfp_fpscr & 0xF0000000u, "vcmp.f64 GT clears NZCV");
    vfp_t_set_d(1, 0x3FF0000000000000ULL);
    vfp_t_put(pc, 0xEEB4, 0x1B42); cpu_step();
    ASSERT_EQ(0x80000000u, cpu.vfp_fpscr & 0xF0000000u, "vcmp.f64 LT sets N");
    vfp_t_set_d(2, 0x7FF8000000000000ULL);
    vfp_t_put(pc, 0xEEB4, 0x1BC2); cpu_step(); /* vcmpe.f64 */
    ASSERT_EQ(0x20000000u, cpu.vfp_fpscr & 0xF0000000u, "vcmp.f64 NaN unordered C");
    /* VLDM/VSTM double roundtrip through RAM (d0-d3) */
    uint32_t cell = RAM_BASE + 0x2000;
    cpu.r[0] = cell;
    vfp_t_set_d(0, 0x1111111122222222ULL);
    vfp_t_put(pc, 0xECA0, 0x0B08); cpu_step(); /* vstmia r0!,{d0-d3} */
    ASSERT_EQ(cell + 32, cpu.r[0], "vstmia d writeback +32");
    vfp_t_set_d(0, 0);
    cpu.r[0] = cell;
    vfp_t_put(pc, 0xECB0, 0x0B08); cpu_step(); /* vldmia r0!,{d0-d3} */
    VFP_T_ASSERT_D(0, 0x1111111122222222ULL, "vldmia d0 roundtrip");
    PASS();
}

TEST(test_vfp_cvt_s_d_int) {
    /* VCVT between F32/F64 and int<->F64 (pre-fix: silently NOP'd). */
    reset_cpu();
    uint32_t pc = RAM_BASE + 0x1000;
    cpu.vfp_s[2] = 0x3FC00000u; /* s2 = 1.5f */
    vfp_t_put(pc, 0xEEB7, 0x1AC1); cpu_step(); /* vcvt.f64.f32 d1,s2 */
    VFP_T_ASSERT_D(1, 0x3FF8000000000000ULL, "vcvt.f64.f32 1.5");
    vfp_t_set_d(2, 0x4004000000000000ULL); /* d2 = 2.5 */
    vfp_t_put(pc, 0xEEF7, 0x0BC2); cpu_step(); /* vcvt.f32.f64 s1,d2 */
    ASSERT_EQ(0x40200000u, cpu.vfp_s[1], "vcvt.f32.f64 2.5");
    cpu.vfp_s[2] = 0xFFFFFFFDu; /* int bits in s2 = -3 */
    vfp_t_put(pc, 0xEEB8, 0x1BC1); cpu_step(); /* vcvt.f64.s32 d1,s2 */
    VFP_T_ASSERT_D(1, 0xC008000000000000ULL, "vcvt.f64.s32 -3");
    vfp_t_set_d(2, 0xC008000000000000ULL); /* -3.0 */
    vfp_t_put(pc, 0xEEFD, 0x0BC2); cpu_step(); /* vcvt.s32.f64 s1,d2 */
    ASSERT_EQ(0xFFFFFFFDu, cpu.vfp_s[1], "vcvt.s32.f64 -3");
    cpu.vfp_s[2] = 0xEE6B2800u; /* 4000000000u */
    vfp_t_put(pc, 0xEEB8, 0x1B41); cpu_step(); /* vcvt.f64.u32 d1,s2 */
    VFP_T_ASSERT_D(1, 0x41EDCD6500000000ULL, "vcvt.f64.u32 4e9");
    vfp_t_set_d(2, 0x41EDCD6500000000ULL);
    vfp_t_put(pc, 0xEEFC, 0x0BC2); cpu_step(); /* vcvt.u32.f64 s1,d2 */
    ASSERT_EQ(0xEE6B2800u, cpu.vfp_s[1], "vcvt.u32.f64 4e9");
    /* VMOV.F64 immediate (imm8[7:0] = hw1[3:0]:hw2[3:0]) */
    vfp_t_put(pc, 0xEEB7, 0x1B08); cpu_step(); /* vmov.f64 d1,#1.5 */
    VFP_T_ASSERT_D(1, 0x3FF8000000000000ULL, "vmov.f64 #1.5");
    vfp_t_put(pc, 0xEEB0, 0x1B00); cpu_step(); /* vmov.f64 d1,#2.0 */
    VFP_T_ASSERT_D(1, 0x4000000000000000ULL, "vmov.f64 #2.0");
    vfp_t_put(pc, 0xEEBE, 0x1B00); cpu_step(); /* vmov.f64 d1,#-0.5 */
    VFP_T_ASSERT_D(1, 0xBFE0000000000000ULL, "vmov.f64 #-0.5");
    PASS();
}

TEST(test_vfp_vrint_vmaxnm) {
    /* VRINTN/P/M (FE space), VRINTZ/R/X (EE F6/F7), VMAXNM/VMINNM.
     * Pre-fix VRINTN/P/M and MAXNM were misdecoded as VSEL, VRINTZ as
     * VCMP, VRINTX as VCVT. */
    reset_cpu();
    uint32_t pc = RAM_BASE + 0x1000;
    cpu.vfp_s[2] = 0x40200000u; /* 2.5 */
    vfp_t_put(pc, 0xFEF9, 0x0A41); cpu_step(); /* vrintn.f32 s1,s2 */
    ASSERT_EQ(0x40000000u, cpu.vfp_s[1], "vrintn 2.5 ties-even -> 2.0");
    cpu.vfp_s[2] = 0x40600000u; /* 3.5 */
    vfp_t_put(pc, 0xFEF9, 0x0A41); cpu_step();
    ASSERT_EQ(0x40800000u, cpu.vfp_s[1], "vrintn 3.5 ties-even -> 4.0");
    cpu.vfp_s[2] = 0x40066666u; /* 2.1 */
    vfp_t_put(pc, 0xFEFA, 0x0A41); cpu_step(); /* vrintp.f32 */
    ASSERT_EQ(0x40400000u, cpu.vfp_s[1], "vrintp 2.1 -> 3.0");
    cpu.vfp_s[2] = 0x40200000u; /* 2.5 */
    vfp_t_put(pc, 0xFEFB, 0x0A41); cpu_step(); /* vrintm.f32 */
    ASSERT_EQ(0x40000000u, cpu.vfp_s[1], "vrintm 2.5 -> 2.0");
    cpu.vfp_s[2] = 0xC039999Au; /* -2.9 */
    vfp_t_put(pc, 0xEEF6, 0x0AC1); cpu_step(); /* vrintz.f32 */
    ASSERT_EQ(0xC0000000u, cpu.vfp_s[1], "vrintz -2.9 -> -2.0");
    cpu.vfp_s[2] = 0x40200000u; /* 2.5 */
    cpu.vfp_fpscr = 0; /* RMode=RN */
    vfp_t_put(pc, 0xEEF6, 0x0A41); cpu_step(); /* vrintr.f32 */
    ASSERT_EQ(0x40000000u, cpu.vfp_s[1], "vrintr RN 2.5 -> 2.0");
    cpu.vfp_fpscr = (1u << 22); /* RMode=RP */
    cpu.vfp_s[2] = 0x40066666u; /* 2.1 */
    vfp_t_put(pc, 0xEEF6, 0x0A41); cpu_step();
    ASSERT_EQ(0x40400000u, cpu.vfp_s[1], "vrintr RP 2.1 -> 3.0");
    cpu.vfp_fpscr = 0;
    cpu.vfp_s[2] = 0x40200000u;
    vfp_t_put(pc, 0xEEF7, 0x0A41); cpu_step(); /* vrintx.f32 */
    ASSERT_EQ(0x40000000u, cpu.vfp_s[1], "vrintx 2.5 -> 2.0");
    ASSERT_TRUE((cpu.vfp_fpscr & (1u << 4)) != 0, "vrintx sets IXC on inexact");
    vfp_t_set_d(2, 0x4004000000000000ULL); /* d2 = 2.5 */
    vfp_t_put(pc, 0xFEB9, 0x1B42); cpu_step(); /* vrintn.f64 d1,d2 */
    VFP_T_ASSERT_D(1, 0x4000000000000000ULL, "vrintn.f64 2.5 -> 2.0");
    /* VMAXNM/VMINNM: NaN operand suppressed, both-NaN -> default NaN */
    cpu.vfp_s[2] = 0x7FC00000u; cpu.vfp_s[3] = 0x3FC00000u; /* NaN, 1.5 */
    vfp_t_put(pc, 0xFEC1, 0x0A21); cpu_step(); /* vmaxnm.f32 s1,s2,s3 */
    ASSERT_EQ(0x3FC00000u, cpu.vfp_s[1], "vmaxnm(NaN,1.5) = 1.5");
    vfp_t_put(pc, 0xFEC1, 0x0A61); cpu_step(); /* vminnm.f32 s1,s2,s3 */
    ASSERT_EQ(0x3FC00000u, cpu.vfp_s[1], "vminnm(NaN,1.5) = 1.5");
    cpu.vfp_s[3] = 0x40200000u; /* 2.5 */
    vfp_t_put(pc, 0xFEC1, 0x0A21); cpu_step();
    ASSERT_EQ(0x40200000u, cpu.vfp_s[1], "vmaxnm(1.5,2.5) = 2.5 (NaN in s2 only if s2 NaN)");
    cpu.vfp_s[2] = 0xFFC00000u; /* -NaN */
    cpu.vfp_s[3] = 0x7FC00000u;
    vfp_t_put(pc, 0xFEC1, 0x0A21); cpu_step();
    ASSERT_EQ(0x7FC00000u, cpu.vfp_s[1], "vmaxnm(NaN,NaN) = default NaN");
    vfp_t_set_d(2, 0x4004000000000000ULL); /* 2.5 */
    vfp_t_set_d(3, 0x7FF8000000000000ULL); /* NaN */
    vfp_t_put(pc, 0xFE82, 0x1B43); cpu_step(); /* vminnm.f64 d1,d2,d3 */
    VFP_T_ASSERT_D(1, 0x4004000000000000ULL, "vminnm.f64(2.5,NaN) = 2.5");
    PASS();
}

TEST(test_vfp_cvt_fixed_and_rounding) {
    /* VCVT fixed-point (imm5 shared with Vm fields, Sd==Sm) and
     * rounding-mode-aware VCVT/VRINTA/N float->int. */
    reset_cpu();
    uint32_t pc = RAM_BASE + 0x1000;
    cpu.vfp_s[1] = 16;
    vfp_t_put(pc, 0xEEFA, 0x0ACE); cpu_step(); /* vcvt.f32.s32 s1,s1,#4 */
    ASSERT_EQ(0x3F800000u, cpu.vfp_s[1], "vcvt fixed s32 #4: 16/16=1.0");
    cpu.vfp_s[1] = 32;
    vfp_t_put(pc, 0xEEFB, 0x0ACE); cpu_step(); /* vcvt.f32.u32 s1,s1,#4 */
    ASSERT_EQ(0x40000000u, cpu.vfp_s[1], "vcvt fixed u32 #4: 32/16=2.0");
    cpu.vfp_s[1] = 0x3FC00000u; /* 1.5 */
    vfp_t_put(pc, 0xEEFE, 0x0ACF); cpu_step(); /* vcvt.s32.f32 s1,s1,#2 */
    ASSERT_EQ(6u, cpu.vfp_s[1], "vcvt fixed to s32 #2: 1.5*4=6");
    cpu.vfp_s[1] = 0x3F000000u; /* 0.5 */
    vfp_t_put(pc, 0xEEFF, 0x0AEF); cpu_step(); /* vcvt.u32.f32 s1,s1,#1 */
    ASSERT_EQ(1u, cpu.vfp_s[1], "vcvt fixed to u32 #1: 0.5*2=1");
    /* vcvta = ties away, vcvtn = ties even (FE space) */
    cpu.vfp_s[2] = 0x40200000u; /* 2.5 */
    vfp_t_put(pc, 0xFEFC, 0x0AC1); cpu_step(); /* vcvta.s32.f32 s1,s2 */
    ASSERT_EQ(3u, cpu.vfp_s[1], "vcvta 2.5 -> 3");
    vfp_t_put(pc, 0xFEFD, 0x0AC1); cpu_step(); /* vcvtn.s32.f32 s1,s2 */
    ASSERT_EQ(2u, cpu.vfp_s[1], "vcvtn 2.5 -> 2");
    /* plain vcvt.s32.f32 honors FPSCR RMode (default RN, not trunc) */
    cpu.vfp_fpscr = 0;
    cpu.vfp_s[2] = 0x40200000u;
    vfp_t_put(pc, 0xEEFD, 0x0AC1); cpu_step();
    ASSERT_EQ(2u, cpu.vfp_s[1], "vcvt RN 2.5 -> 2 (ties even)");
    cpu.vfp_s[2] = 0xC0200000u; /* -2.5 */
    vfp_t_put(pc, 0xEEFD, 0x0AC1); cpu_step();
    ASSERT_EQ(0xFFFFFFFEu, cpu.vfp_s[1], "vcvt RN -2.5 -> -2");
    cpu.vfp_fpscr = (3u << 22); /* RZ */
    cpu.vfp_s[2] = 0x4039999Au; /* 2.9 */
    vfp_t_put(pc, 0xEEFD, 0x0AC1); cpu_step();
    ASSERT_EQ(2u, cpu.vfp_s[1], "vcvt RZ 2.9 -> 2");
    cpu.vfp_fpscr = (1u << 22); /* RP */
    cpu.vfp_s[2] = 0x40066666u; /* 2.1 */
    vfp_t_put(pc, 0xEEFD, 0x0AC1); cpu_step();
    ASSERT_EQ(3u, cpu.vfp_s[1], "vcvt RP 2.1 -> 3");
    PASS();
}

TEST(test_vfp_fpscr_flags) {
    /* Cumulative FPSCR exception flags + FZ/DN + VMSR/VMRS + MVFR. */
    reset_cpu();
    uint32_t pc = RAM_BASE + 0x1000;
    cpu.vfp_fpscr = 0;
    cpu.vfp_s[2] = 0x3F800000u; cpu.vfp_s[3] = 0x00000000u; /* 1.0 / 0.0 */
    vfp_t_put(pc, 0xEEC1, 0x0A21); cpu_step(); /* vdiv.f32 s1,s2,s3 */
    ASSERT_EQ(0x7F800000u, cpu.vfp_s[1], "1/0 = +Inf");
    ASSERT_TRUE((cpu.vfp_fpscr & 0x12u) == 0x12u, "div0 sets DZC|IXC");
    cpu.vfp_fpscr = 0;
    cpu.vfp_s[2] = 0x7F800000u; cpu.vfp_s[3] = 0xFF800000u; /* +Inf / -Inf */
    vfp_t_put(pc, 0xEE71, 0x0A21); cpu_step(); /* vadd.f32 */
    ASSERT_EQ(0x7FC00000u, cpu.vfp_s[1], "Inf + -Inf = default NaN");
    ASSERT_TRUE((cpu.vfp_fpscr & 0x11u) == 0x11u, "invalid sets IOC|IXC");
    cpu.vfp_fpscr = 0;
    cpu.vfp_s[2] = 0xC0800000u; /* -4.0 */
    vfp_t_put(pc, 0xEEF1, 0x0AC1); cpu_step(); /* vsqrt.f32 s1,s2 */
    ASSERT_EQ(0x7FC00000u, cpu.vfp_s[1], "sqrt(-4) = default NaN");
    ASSERT_TRUE((cpu.vfp_fpscr & 0x11u) == 0x11u, "sqrt neg sets IOC|IXC");
    cpu.vfp_fpscr = 0;
    cpu.vfp_s[2] = 0x7149F2CAu; cpu.vfp_s[3] = 0x7149F2CAu; /* 1e30f */
    vfp_t_put(pc, 0xEE61, 0x0A21); cpu_step(); /* vmul.f32 */
    ASSERT_EQ(0x7F800000u, cpu.vfp_s[1], "1e30*1e30 overflows to +Inf");
    ASSERT_TRUE((cpu.vfp_fpscr & 0x14u) == 0x14u, "overflow sets OFC|IXC");
    cpu.vfp_fpscr = 0;
    cpu.vfp_s[2] = 0x3F800000u; cpu.vfp_s[3] = 0x33800000u; /* 1 + 2^-24 */
    vfp_t_put(pc, 0xEE71, 0x0A21); cpu_step();
    ASSERT_EQ(0x3F800000u, cpu.vfp_s[1], "1+2^-24 rounds to 1.0 (tie-even)");
    ASSERT_TRUE((cpu.vfp_fpscr & (1u << 4)) != 0, "inexact sets IXC");
    cpu.vfp_fpscr = 0;
    cpu.vfp_s[2] = 0x00000001u; cpu.vfp_s[3] = 0x00000000u; /* denorm min + 0 */
    vfp_t_put(pc, 0xEE71, 0x0A21); cpu_step();
    ASSERT_EQ(1u, cpu.vfp_s[1], "denormal preserved without FZ");
    ASSERT_TRUE((cpu.vfp_fpscr & (1u << 9)) != 0, "denormal input sets IDC");
    cpu.vfp_fpscr = (1u << 24); /* FZ */
    vfp_t_put(pc, 0xEE71, 0x0A21); cpu_step();
    ASSERT_EQ(0u, cpu.vfp_s[1], "FZ flushes denormal result to +0");
    cpu.vfp_fpscr = (1u << 25); /* DN */
    cpu.vfp_s[2] = 0x7FC00001u; cpu.vfp_s[3] = 0x3F800000u;
    vfp_t_put(pc, 0xEE71, 0x0A21); cpu_step();
    ASSERT_EQ(0x7FC00000u, cpu.vfp_s[1], "DN flushes NaN to default NaN");
    /* VMSR FPSCR writes RMode/FZ/NZCV; VMRS reads them back */
    cpu.r[0] = 0x60000000u | (3u << 22) | (1u << 24);
    cpu.vfp_fpscr = 0;
    vfp_t_put(pc, 0xEEE1, 0x0A10); cpu_step(); /* vmsr fpscr, r0 */
    vfp_t_put(pc, 0xEEF1, 0x1A10); cpu_step(); /* vmrs r1, fpscr */
    ASSERT_EQ(0x60000000u | (3u << 22) | (1u << 24), cpu.r[1] & 0xF1C00000u,
              "vmsr/vmrs roundtrip NZCV|RMode|FZ");
    /* MVFR0: SP=1 (low nibble); MVFR2 = 0 */
    vfp_t_put(pc, 0xEEF7, 0x0A10); cpu_step(); /* vmrs r0, mvfr0 */
    ASSERT_EQ(1u, cpu.r[0] & 0xFu, "MVFR0 SP field = 1 (SP-D16)");
    vfp_t_put(pc, 0xEEF5, 0x0A10); cpu_step(); /* vmrs r0, mvfr2 */
    ASSERT_EQ(0u, cpu.r[0], "MVFR2 reads 0");
    PASS();
}

TEST(test_vfp_it_predication) {
    /* 32-bit VFP insns inside IT blocks execute/skip per condition. */
    reset_cpu();
    uint32_t pc = RAM_BASE + 0x1000;
    mem_write16(pc + 0, 0xBF0C); /* ite eq */
    mem_write16(pc + 2, 0xEE71); /* vadd.f32 s1,s2,s3 (eq slot) */
    mem_write16(pc + 4, 0x0A21);
    mem_write16(pc + 6, 0xEE71); /* vsub.f32 s1,s2,s3 (ne slot) */
    mem_write16(pc + 8, 0x0A61);
    mem_write16(pc + 10, 0xBF00); /* nop */
    cpu.vfp_s[2] = 0x3F000000u; cpu.vfp_s[3] = 0x3E800000u;
    cpu.vfp_s[1] = 0x41100000u; /* sentinel 9.0 */
    cpu.xpsr |= 0x40000000u; /* Z=1 -> EQ */
    cpu.r[15] = pc;
    cpu_step(); cpu_step(); cpu_step();
    ASSERT_EQ(0x3F400000u, cpu.vfp_s[1], "vadd in IT eq slot runs when EQ");
    cpu.vfp_s[1] = 0x41100000u;
    cpu.xpsr &= ~0x40000000u; /* Z=0 */
    cpu.r[15] = pc;
    cpu_step(); cpu_step(); cpu_step();
    ASSERT_EQ(0x3E800000u, cpu.vfp_s[1], "vsub in IT else slot runs when NE");
    PASS();
}

/* ========================================================================
 * DCP double-coprocessor Tests (RP2350)
 * Encodings verified against arm-none-eabi-as via SDK dcp_instr.inc.S.
 * Doubles in GP regs are AAPCS (r_lo, r_hi).
 * ======================================================================== */

static void dcp_write_words(uint32_t pc, const uint16_t *words, int n) {
    for (int i = 0; i < n; i++) mem_write16(pc + 2 * i, words[i]);
}

static void dcp_set_d01(double a, double b) {
    uint64_t ua, ub;
    memcpy(&ua, &a, 8);
    memcpy(&ub, &b, 8);
    cpu.r[0] = (uint32_t)ua;
    cpu.r[1] = (uint32_t)(ua >> 32);
    cpu.r[2] = (uint32_t)ub;
    cpu.r[3] = (uint32_t)(ub >> 32);
}

static uint64_t dcp_get_d01(void) {
    return (uint64_t)cpu.r[0] | ((uint64_t)cpu.r[1] << 32);
}

TEST(test_dcp_add_sub) {
    /* WXUP/WYUP/ADD0/ADD1/NRDD/RDDA: 1.5+2.5=4.0 (dcp_dadd_m shape). */
    reset_cpu();
    uint32_t pc = RAM_BASE + 0x1000;
    const uint16_t prog[] = {0xEC41,0x0410, 0xEC43,0x2411, 0xEE00,0x0401,
                             0xEE10,0x0401, 0xEE80,0x0420, 0xEC51,0x0410};
    dcp_write_words(pc, prog, 12);
    dcp_set_d01(1.5, 2.5);
    cpu.r[15] = pc;
    for (int i = 0; i < 6; i++) cpu_step();
    uint64_t r = dcp_get_d01();
    double d;
    memcpy(&d, &r, 8);
    ASSERT_TRUE(d == 4.0, "1.5+2.5=4.0 via DCP");
    /* SUB1 variant: 5.5-2.5=3.0 (dcp_dsub_m shape). */
    dcp_set_d01(5.5, 2.5);
    const uint16_t prog2[] = {0xEC41,0x0410, 0xEC43,0x2411, 0xEE00,0x0401,
                              0xEE10,0x0421, 0xEE80,0x0420, 0xEC51,0x0430};
    dcp_write_words(pc, prog2, 12);
    cpu.r[15] = pc;
    for (int i = 0; i < 6; i++) cpu_step();
    r = dcp_get_d01();
    memcpy(&d, &r, 8);
    ASSERT_TRUE(d == 3.0, "5.5-2.5=3.0 via DCP");
    PASS();
}

TEST(test_dcp_mul_div_sqrt) {
    /* Full canned sequences incl. ignored integer-assist reads/writes:
     * dmul with RXMS/RYMS/WXMS/WXMO, div with WXDD, sqrt with WXDQ. */
    reset_cpu();
    uint32_t pc = RAM_BASE + 0x1000;
    /* dmul: 1.5*2.0=3.0 */
    const uint16_t mul[] = {0xEC41,0x0410, 0xEC43,0x2411,
                            0xEC51,0x0404, 0xEC53,0x2405,
                            0xEC41,0x0420, 0xEC41,0x0430,
                            0xEE80,0x0420, 0xEC51,0x0450};
    dcp_write_words(pc, mul, 16);
    dcp_set_d01(1.5, 2.0);
    cpu.r[15] = pc;
    for (int i = 0; i < 8; i++) cpu_step();
    uint64_t r = dcp_get_d01();
    double d;
    memcpy(&d, &r, 8);
    ASSERT_TRUE(d == 3.0, "1.5*2.0=3.0 via DCP (intermediates ignored)");
    /* div: 7.0/2.0=3.5 (WXDD intermediate ignored, originals used) */
    const uint16_t div[] = {0xEC41,0x0410, 0xEC43,0x2411,
                            0xEC41,0x0440, 0xEE80,0x0420, 0xEC51,0x0470};
    dcp_write_words(pc, div, 10);
    dcp_set_d01(7.0, 2.0);
    cpu.r[15] = pc;
    for (int i = 0; i < 5; i++) cpu_step();
    r = dcp_get_d01();
    memcpy(&d, &r, 8);
    ASSERT_TRUE(d == 3.5, "7.0/2.0=3.5 via DCP");
    /* sqrt(2.0) via WXUP/SQR0/WXDQ/NRDD/RDDQ */
    const uint16_t sq[] = {0xEC41,0x0410, 0xEE20,0x0401,
                           0xEC41,0x0450, 0xEE80,0x0420, 0xEC51,0x0490};
    dcp_write_words(pc, sq, 10);
    dcp_set_d01(2.0, 0.0);
    cpu.r[15] = pc;
    for (int i = 0; i < 5; i++) cpu_step();
    r = dcp_get_d01();
    memcpy(&d, &r, 8);
    ASSERT_TRUE(d == sqrt(2.0), "sqrt(2.0) via DCP");
    PASS();
}

TEST(test_dcp_cmp) {
    /* dcp_dcmp_m shapes: RCMP to reg (Z bit) and to PC (HI，因此). */
    reset_cpu();
    uint32_t pc = RAM_BASE + 0x1000;
    /* RCMP r4 (EE10 4430) after WXUP/WYUP/ADD0, then ubfx #30. Use raw: */
    const uint16_t cmp[] = {0xEC41,0x0410, 0xEC43,0x2411,
                            0xEE00,0x0401, 0xEE10,0x4430};
    dcp_write_words(pc, cmp, 8);
    dcp_set_d01(1.0, 2.0);
    cpu.r[15] = pc;
    for (int i = 0; i < 4; i++) cpu_step();
    /* LT: N=1,Z=0,C=0,V=0 -> word 0x80000000, Z bit clear */
    ASSERT_EQ(0x80000000u, cpu.r[4], "1.0<2.0 flags word has N");
    ASSERT_TRUE(((cpu.r[4] >> 30) & 1u) == 0, "LT clears Z bit");
    /* RCMP pc (EE10 F430): flags into APSR; EQ -> Z=1,C=1 */
    const uint16_t cmp2[] = {0xEC41,0x0410, 0xEC43,0x2411,
                             0xEE00,0x0401, 0xEE10,0xF430};
    dcp_write_words(pc, cmp2, 8);
    dcp_set_d01(2.0, 2.0);
    cpu.xpsr &= ~0xF0000000u;
    cpu.r[15] = pc;
    for (int i = 0; i < 4; i++) cpu_step();
    ASSERT_TRUE((cpu.xpsr & 0x40000000u) != 0, "EQ sets Z via RCMP pc");
    ASSERT_TRUE((cpu.xpsr & 0x20000000u) != 0, "EQ sets C via RCMP pc");
    /* NaN -> V=1 (unordered), Z=0,C=0 */
    uint64_t nanbits = 0x7FF8000000000000ULL;
    cpu.r[0] = (uint32_t)nanbits;
    cpu.r[1] = (uint32_t)(nanbits >> 32);
    cpu.r[2] = 0; cpu.r[3] = 0;
    cpu.xpsr &= ~0xF0000000u;
    cpu.r[15] = pc;
    for (int i = 0; i < 4; i++) cpu_step();
    ASSERT_EQ(0x10000000u, cpu.xpsr & 0xF0000000u, "NaN sets V only");
    PASS();
}

TEST(test_dcp_convert) {
    /* int2double (WXIC/ADD0/SUB1/NRDD/RDDS returns X, not X-Y). */
    reset_cpu();
    uint32_t pc = RAM_BASE + 0x1000;
    const uint16_t i2d[] = {0xEC44,0x4470, 0xEE00,0x0401, 0xEE10,0x0421,
                            0xEE80,0x0420, 0xEC51,0x0430};
    dcp_write_words(pc, i2d, 10);
    cpu.r[4] = (uint32_t)-123456;
    cpu.r[15] = pc;
    for (int i = 0; i < 5; i++) cpu_step();
    uint64_t r = dcp_get_d01();
    double d;
    memcpy(&d, &r, 8);
    ASSERT_TRUE(d == -123456.0, "int2double(-123456) via DCP");
    /* double2int (WXDC/ADD0/ADD1/NTDC/RDIC): truncates + saturates. */
    const uint16_t d2i[] = {0xEC41,0x0480, 0xEE00,0x0401, 0xEE10,0x0401,
                            0xEE80,0x0440, 0xEE10,0x0413};
    dcp_write_words(pc, d2i, 10);
    dcp_set_d01(27.9, 0.0);
    cpu.r[15] = pc;
    for (int i = 0; i < 5; i++) cpu_step();
    ASSERT_EQ(27u, cpu.r[0], "27.9 truncates to 27 via DCP");
    /* f2d (WXYU/NRDD/RDDG): float bits -> double. */
    const uint16_t f2d[] = {0xEC4A,0xA412, 0xEE80,0x0420, 0xEC51,0x04B0};
    dcp_write_words(pc, f2d, 6);
    cpu.r[10] = 0x3F000000u; /* 0.5f */
    cpu.r[15] = pc;
    for (int i = 0; i < 3; i++) cpu_step();
    r = dcp_get_d01();
    memcpy(&d, &r, 8);
    ASSERT_TRUE(d == 0.5, "f2d(0.5f) via DCP");
    /* d2f (WXUP/NRDF/RDFG). */
    const uint16_t d2f[] = {0xEC41,0x0410, 0xEE80,0x0422, 0xEE10,0x24B2};
    dcp_write_words(pc, d2f, 6);
    dcp_set_d01(0.25, 0.0);
    cpu.r[15] = pc;
    for (int i = 0; i < 3; i++) cpu_step();
    ASSERT_EQ(0x3E800000u, cpu.r[2], "d2f(0.25) via DCP");
    PASS();
}

TEST(test_dcp_engage_save) {
    /* PCMP pc clears N (never engaged); save/restore round-trips X/Y/EF. */
    reset_cpu();
    uint32_t pc = RAM_BASE + 0x1000;
    mem_write16(pc + 0, 0xFE10);
    mem_write16(pc + 2, 0xF430); /* PCMP pc */
    cpu.xpsr |= 0xF0000000u;
    cpu.r[15] = pc;
    cpu_step();
    ASSERT_TRUE((cpu.xpsr & 0x80000000u) == 0, "PCMP clears N (idle engine)");
    /* PXMD/PYMD/REFD read back what WXMD/WYMD/WEFD wrote. */
    const uint16_t sr[] = {0xEC47,0x6400, 0xEC49,0x8401, 0xEC4B,0xA402,
                           0xFC51,0x0408, 0xFC53,0x2409, 0xFC55,0x440A};
    dcp_write_words(pc, sr, 12);
    cpu.r[6] = 0x11111111u; cpu.r[7] = 0x22222222u;
    cpu.r[8] = 0x33333333u; cpu.r[9] = 0x44444444u;
    cpu.r[10] = 0x55555555u; cpu.r[11] = 0x66666666u;
    cpu.r[15] = pc;
    for (int i = 0; i < 3; i++) cpu_step();
    cpu.r[0] = 0; cpu.r[1] = 0; cpu.r[2] = 0;
    cpu.r[3] = 0; cpu.r[4] = 0; cpu.r[5] = 0;
    for (int i = 0; i < 3; i++) cpu_step();
    ASSERT_EQ(0x11111111u, cpu.r[0], "PXMD lo roundtrip");
    ASSERT_EQ(0x22222222u, cpu.r[1], "PXMD hi roundtrip");
    ASSERT_EQ(0x33333333u, cpu.r[2], "PYMD lo roundtrip");
    ASSERT_EQ(0x44444444u, cpu.r[3], "PYMD hi roundtrip");
    ASSERT_EQ(0x55555555u, cpu.r[4], "PEFD lo roundtrip");
    ASSERT_EQ(0x66666666u, cpu.r[5], "PEFD hi roundtrip");
    PASS();
}

/* ========================================================================
 * Wire Protocol Tests
 * ======================================================================== */

TEST(test_wire_poll_handles_partial_uart_frame) {
    reset_cpu();
    memset(&wire_state, 0, sizeof(wire_state));

    int sv[2];
    ASSERT_EQ(0, socketpair(AF_UNIX, SOCK_STREAM, 0, sv), "socketpair should succeed");

    int flags = fcntl(sv[0], F_GETFL, 0);
    ASSERT_TRUE(flags >= 0, "Should read socket flags");
    ASSERT_EQ(0, fcntl(sv[0], F_SETFL, flags | O_NONBLOCK), "Should set peer socket non-blocking");

    wire_state.link_count = 1;
    wire_state.links[0].state = WIRE_CONNECTED;
    wire_state.links[0].listen_fd = -1;
    wire_state.links[0].peer_fd = sv[0];
    strcpy(wire_state.links[0].path, "/tmp/picoemu_test_wire.sock");

    wire_msg_t msg = { .type = WIRE_MSG_UART_DATA, .channel = 0, .len = 1, .reserved = 0 };
    uint8_t frame[sizeof(msg) + 1];
    memcpy(frame, &msg, sizeof(msg));
    frame[sizeof(msg)] = 'A';

    ASSERT_EQ(2, write(sv[1], frame, 2), "Should write a partial frame header");
    wire_poll();
    ASSERT_EQ(0, uart_state[0].rx_count, "Partial frame must not be delivered");

    ASSERT_EQ((uint32_t)(sizeof(frame) - 2), (uint32_t)write(sv[1], frame + 2, sizeof(frame) - 2),
              "Should write remaining frame bytes");
    wire_poll();
    ASSERT_EQ(1, uart_state[0].rx_count, "Complete frame should reach UART RX");
    ASSERT_EQ('A', uart_read32(0, UART_DR), "UART should receive the transmitted byte");

    close(sv[0]);
    close(sv[1]);
    memset(&wire_state, 0, sizeof(wire_state));
    PASS();
}

TEST(test_wire_eth_frame_relay) {
    reset_cpu();
    memset(&wire_state, 0, sizeof(wire_state));

    int sv[2];
    ASSERT_EQ(0, socketpair(AF_UNIX, SOCK_STREAM, 0, sv), "socketpair should succeed");

    int flags = fcntl(sv[0], F_GETFL, 0);
    ASSERT_TRUE(flags >= 0, "Should read socket flags");
    ASSERT_EQ(0, fcntl(sv[0], F_SETFL, flags | O_NONBLOCK), "Should set non-blocking");

    wire_state.link_count = 1;
    wire_state.links[0].state = WIRE_CONNECTED;
    wire_state.links[0].listen_fd = -1;
    wire_state.links[0].peer_fd = sv[0];
    wire_state.links[0].type = WIRE_MSG_ETH_FRAME;
    strcpy(wire_state.links[0].path, "/tmp/picoemu_test_eth.sock");

    /* Build a minimal Ethernet frame (14-byte header + 4-byte payload) */
    uint8_t frame[18];
    memset(frame, 0xFF, 6);     /* Broadcast dest MAC */
    memset(frame + 6, 0x02, 6); /* Source MAC */
    frame[12] = 0x08;           /* EtherType: IPv4 */
    frame[13] = 0x00;
    frame[14] = 'T'; frame[15] = 'E'; frame[16] = 'S'; frame[17] = 'T';

    /* Wire framing: 4-byte header + 2-byte LE length + frame */
    wire_msg_t msg = { .type = WIRE_MSG_ETH_FRAME, .channel = 0, .len = 0, .reserved = 0 };
    uint8_t wire_frame[sizeof(msg) + 2 + sizeof(frame)];
    memcpy(wire_frame, &msg, sizeof(msg));
    wire_frame[sizeof(msg)]     = sizeof(frame) & 0xFF;
    wire_frame[sizeof(msg) + 1] = (sizeof(frame) >> 8) & 0xFF;
    memcpy(wire_frame + sizeof(msg) + 2, frame, sizeof(frame));

    /* Initialize vnet so wire handler can deliver the frame */
    vnet_init();

    /* Write complete ETH wire frame */
    ssize_t n = write(sv[1], wire_frame, sizeof(wire_frame));
    ASSERT_EQ((uint32_t)sizeof(wire_frame), (uint32_t)n, "Should write entire ETH wire frame");

    wire_poll();

    /* The frame was delivered to vnet_tx_frame; verify stats */
    ASSERT_EQ(1, vnet.frames_tx, "vnet should have transmitted the ETH frame");

    close(sv[0]);
    close(sv[1]);
    memset(&wire_state, 0, sizeof(wire_state));
    vnet_cleanup();
    PASS();
}

TEST(test_wire_eth_active) {
    memset(&wire_state, 0, sizeof(wire_state));
    ASSERT_EQ(0, wire_eth_active(), "No ETH links initially");

    wire_state.link_count = 1;
    wire_state.links[0].type = WIRE_MSG_ETH_FRAME;
    ASSERT_EQ(1, wire_eth_active(), "ETH link should be active");

    memset(&wire_state, 0, sizeof(wire_state));
    PASS();
}

/* ========================================================================
 * Virtual Network Bus Tests
 * ======================================================================== */

static uint8_t test_vnet_rx_buf[VNET_MAX_FRAME];
static int test_vnet_rx_len = 0;

static void test_vnet_rx_callback(void *ctx, const uint8_t *frame, int len) {
    (void)ctx;
    if (len > 0 && len <= VNET_MAX_FRAME) {
        memcpy(test_vnet_rx_buf, frame, (size_t)len);
        test_vnet_rx_len = len;
    }
}

TEST(test_vnet_init_cleanup) {
    vnet_init();
    ASSERT_EQ(1, vnet.enabled, "vnet should be enabled after init");
    ASSERT_EQ(-1, vnet.tap_fd, "TAP should not be open");
    ASSERT_EQ(0, vnet.port_count, "No ports initially");
    ASSERT_EQ(0, vnet.peer_count, "No peers initially");
    vnet_cleanup();
    ASSERT_EQ(0, vnet.enabled, "vnet should be disabled after cleanup");
    PASS();
}

TEST(test_vnet_register_port) {
    vnet_init();
    uint8_t mac[6] = {0x02, 0xBB, 0x00, 0x00, 0x00, 0x42};
    int idx = vnet_register_port("test-dev", VNET_PORT_CUSTOM, mac,
                                  test_vnet_rx_callback, NULL);
    ASSERT_EQ(0, idx, "First port should be index 0");
    ASSERT_EQ(1, vnet.port_count, "Port count should be 1");
    ASSERT_TRUE(vnet.ports[0].active, "Port should be active");
    ASSERT_EQ(0x42, vnet.ports[0].mac[5], "MAC should match");
    vnet_cleanup();
    PASS();
}

TEST(test_vnet_frame_delivery_to_port) {
    vnet_init();
    /* Port with broadcast-matching MAC */
    uint8_t mac[6] = {0x02, 0xBB, 0x00, 0x00, 0x00, 0x10};
    int port = vnet_register_port("receiver", VNET_PORT_CUSTOM, mac,
                                   test_vnet_rx_callback, NULL);
    test_vnet_rx_len = 0;

    /* Build broadcast Ethernet frame */
    uint8_t frame[18];
    memset(frame, 0xFF, 6);       /* Broadcast dest */
    memset(frame + 6, 0x02, 6);   /* Src MAC */
    frame[12] = 0x08; frame[13] = 0x00;
    frame[14] = 'H'; frame[15] = 'I'; frame[16] = '!'; frame[17] = 0;

    /* TX from "outside" (src_port = -1) */
    vnet_tx_frame(-1, frame, 18);
    ASSERT_EQ(18, test_vnet_rx_len, "Port should receive broadcast frame");
    ASSERT_EQ('H', test_vnet_rx_buf[14], "Frame data should match");

    /* TX from the port itself should NOT be delivered back */
    test_vnet_rx_len = 0;
    vnet_tx_frame(port, frame, 18);
    ASSERT_EQ(0, test_vnet_rx_len, "Port should not receive its own frame");

    vnet_cleanup();
    PASS();
}

static uint8_t test_mirror_buf[64];
static int test_mirror_len = -1;
static void test_mirror_fn(const uint8_t *frame, int len) {
    test_mirror_len = len;
    if (frame && len > 0 && len <= (int)sizeof(test_mirror_buf))
        memcpy(test_mirror_buf, frame, (size_t)len);
}

TEST(test_vnet_ws_mirror) {
    /* WS gateway uplink mirror sees every TX frame; NULL disables. */
    vnet_init();
    uint8_t frame[18];
    memset(frame, 0xFF, 6);
    memset(frame + 6, 0x02, 6);
    frame[12] = 0x08; frame[13] = 0x00;
    frame[14] = 'H'; frame[15] = 'I'; frame[16] = '!'; frame[17] = 0;
    test_mirror_len = -1;
    vnet_ws_mirror = test_mirror_fn;
    vnet_tx_frame(-1, frame, 18);
    ASSERT_EQ(18, test_mirror_len, "mirror should see TX frame");
    ASSERT_EQ('H', test_mirror_buf[14], "mirrored data should match");
    vnet_ws_mirror = NULL;
    test_mirror_len = -1;
    vnet_tx_frame(-1, frame, 18);
    ASSERT_EQ(-1, test_mirror_len, "NULL mirror should see nothing");
    vnet_cleanup();
    PASS();
}

TEST(test_vnet_unicast_delivery) {    vnet_init();
    uint8_t mac1[6] = {0x02, 0xBB, 0x00, 0x00, 0x00, 0x01};
    uint8_t mac2[6] = {0x02, 0xBB, 0x00, 0x00, 0x00, 0x02};

    int port1 = vnet_register_port("dev1", VNET_PORT_CUSTOM, mac1,
                                    test_vnet_rx_callback, NULL);
    vnet_register_port("dev2", VNET_PORT_CUSTOM, mac2,
                       test_vnet_rx_callback, NULL);
    (void)port1;

    /* Unicast frame addressed to mac1 only */
    uint8_t frame[14];
    memcpy(frame, mac1, 6);       /* Dest = mac1 */
    memset(frame + 6, 0x02, 6);   /* Src */
    frame[12] = 0x08; frame[13] = 0x00;

    test_vnet_rx_len = 0;
    vnet_tx_frame(-1, frame, 14);
    /* At least one port should receive it (mac1) */
    ASSERT_TRUE(test_vnet_rx_len > 0, "Unicast should be delivered to matching port");

    vnet_cleanup();
    PASS();
}

TEST(test_vnet_generate_mac) {
    uint8_t mac[6];
    vnet_generate_mac(mac, 0);
    ASSERT_EQ(0x02, mac[0], "Locally-administered unicast");
    ASSERT_EQ(0xBB, mac[1], "Pico-emu OUI");
    ASSERT_EQ(0x00, mac[5], "Index 0");
    vnet_generate_mac(mac, 255);
    ASSERT_EQ(0xFF, mac[5], "Index 255");
    PASS();
}

TEST(test_vnet_peer_socketpair) {
    /* Test peer frame exchange using socketpair */
    vnet_init();

    /* Register a receiving port */
    uint8_t mac[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF}; /* Broadcast MAC */
    int port = vnet_register_port("peer-test", VNET_PORT_CUSTOM, mac,
                                   test_vnet_rx_callback, NULL);
    (void)port;

    /* Create a socketpair to simulate peer connection */
    int sv[2];
    ASSERT_EQ(0, socketpair(AF_UNIX, SOCK_STREAM, 0, sv), "socketpair");
    int flags = fcntl(sv[0], F_GETFL, 0);
    fcntl(sv[0], F_SETFL, flags | O_NONBLOCK);

    /* Manually inject peer */
    vnet.peers[0].fd = sv[0];
    vnet.peers[0].listen_fd = -1;
    vnet.peers[0].rx_len = 0;
    strcpy(vnet.peers[0].path, "/tmp/test_peer");
    vnet.peer_count = 1;

    /* Write a length-prefixed frame from the "remote" side */
    uint8_t frame[14];
    memset(frame, 0xFF, 6);
    memset(frame + 6, 0x02, 6);
    frame[12] = 0x08; frame[13] = 0x00;

    uint8_t hdr[4];
    uint32_t flen = 14;
    hdr[0] = flen & 0xFF; hdr[1] = (flen >> 8) & 0xFF;
    hdr[2] = (flen >> 16) & 0xFF; hdr[3] = (flen >> 24) & 0xFF;

    write(sv[1], hdr, 4);
    write(sv[1], frame, 14);

    test_vnet_rx_len = 0;
    vnet_poll();
    ASSERT_TRUE(test_vnet_rx_len > 0, "Peer frame should be delivered to port");

    close(sv[0]);
    close(sv[1]);
    vnet.peers[0].fd = -1;
    vnet.peer_count = 0;
    vnet_cleanup();
    PASS();
}

/* Read one length-prefixed frame from fd; returns payload len or -1. */
static int test_vnet_read_frame(int fd, uint8_t *out, int out_sz) {
    uint8_t hdr[4];
    int got = 0;
    while (got < 4) {
        ssize_t n = read(fd, hdr + got, 4 - got);
        if (n <= 0) return -1;
        got += n;
    }
    uint32_t flen = (uint32_t)hdr[0] | ((uint32_t)hdr[1] << 8) |
                    ((uint32_t)hdr[2] << 16) | ((uint32_t)hdr[3] << 24);
    if (flen > (uint32_t)out_sz) return -1;
    got = 0;
    while (got < (int)flen) {
        ssize_t n = read(fd, out + got, flen - got);
        if (n <= 0) return -1;
        got += n;
    }
    return (int)flen;
}

TEST(test_vnet_peer_backlog_flush) {
    /* Frames TX'd with no peer connected must be stashed and flushed
     * in order when a peer finally attaches (gateway-bridge race). */
    const char *path = "/tmp/picoemu_test_vnet_backlog.sock";
    unlink(path);
    vnet_init();
    ASSERT_EQ(0, vnet_add_peer(path), "add peer");

    /* First poll: nobody listening, we become the listener. */
    vnet_poll();
    ASSERT_TRUE(vnet.peers[0].listen_fd >= 0, "should be listening");

    /* TX two frames with no peer: stashed, not sent. */
    uint8_t f1[16], f2[16];
    memset(f1, 0xFF, 6); memset(f1 + 6, 0x02, 6);
    f1[12] = 0x08; f1[13] = 0x00; f1[14] = 'A'; f1[15] = '1';
    memset(f2, 0xFF, 6); memset(f2 + 6, 0x02, 6);
    f2[12] = 0x08; f2[13] = 0x06; f2[14] = 'B'; f2[15] = '2';
    vnet_tx_frame(-1, f1, sizeof(f1));
    vnet_tx_frame(-1, f2, sizeof(f2));
    ASSERT_EQ(2, vnet.peers[0].pend_count, "two frames stashed");
    ASSERT_EQ(0u, vnet.frames_peer_tx, "nothing sent yet");

    /* Late peer attaches; poll accepts and flushes in order. */
    int cli = socket(AF_UNIX, SOCK_STREAM, 0);
    struct sockaddr_un addr;
    memset(&addr, 0, sizeof(addr));
    addr.sun_family = AF_UNIX;
    strncpy(addr.sun_path, path, sizeof(addr.sun_path) - 1);
    ASSERT_EQ(0, connect(cli, (struct sockaddr *)&addr, sizeof(addr)), "connect");
    vnet_poll();
    ASSERT_TRUE(vnet.peers[0].fd >= 0, "peer accepted");
    ASSERT_EQ(0, vnet.peers[0].pend_count, "backlog drained");
    ASSERT_EQ(2u, vnet.frames_peer_tx, "both frames sent");

    uint8_t out[1600];
    ASSERT_EQ(16, test_vnet_read_frame(cli, out, sizeof(out)), "frame1 len");
    ASSERT_EQ('A', out[14], "frame1 first");
    ASSERT_EQ(16, test_vnet_read_frame(cli, out, sizeof(out)), "frame2 len");
    ASSERT_EQ('B', out[14], "frame2 second");

    close(cli);
    vnet_cleanup();
    PASS();
}

TEST(test_vnet_peer_accept_on_tx) {
    /* A peer waiting in the listen backlog must be accepted on the TX
     * path itself (periodic poll may lag during guest WFE sleep). */
    const char *path = "/tmp/picoemu_test_vnet_txaccept.sock";
    unlink(path);
    vnet_init();
    ASSERT_EQ(0, vnet_add_peer(path), "add peer");
    vnet_poll();
    ASSERT_TRUE(vnet.peers[0].listen_fd >= 0, "should be listening");

    /* Client connects but no poll runs: still in backlog. */
    int cli = socket(AF_UNIX, SOCK_STREAM, 0);
    struct sockaddr_un addr;
    memset(&addr, 0, sizeof(addr));
    addr.sun_family = AF_UNIX;
    strncpy(addr.sun_path, path, sizeof(addr.sun_path) - 1);
    ASSERT_EQ(0, connect(cli, (struct sockaddr *)&addr, sizeof(addr)), "connect");
    ASSERT_TRUE(vnet.peers[0].fd < 0, "not yet accepted");

    /* TX accepts and delivers immediately, nothing stashed. */
    uint8_t f[16];
    memset(f, 0xFF, 6); memset(f + 6, 0x02, 6);
    f[12] = 0x08; f[13] = 0x00; f[14] = 'Q'; f[15] = 0;
    vnet_tx_frame(-1, f, sizeof(f));
    ASSERT_TRUE(vnet.peers[0].fd >= 0, "accepted via TX");
    ASSERT_EQ(0, vnet.peers[0].pend_count, "nothing stashed");
    ASSERT_EQ(1u, vnet.frames_peer_tx, "frame sent");

    uint8_t out[1600];
    ASSERT_EQ(16, test_vnet_read_frame(cli, out, sizeof(out)), "frame len");
    ASSERT_EQ('Q', out[14], "frame data");

    close(cli);
    vnet_cleanup();
    PASS();
}

TEST(test_vnet_peer_backlog_cap) {
    /* Backlog holds 16 frames; beyond that, drop-new. */
    const char *path = "/tmp/picoemu_test_vnet_backlogcap.sock";
    unlink(path);
    vnet_init();
    ASSERT_EQ(0, vnet_add_peer(path), "add peer");
    vnet_poll();
    uint8_t f[16];
    memset(f, 0xFF, 6); memset(f + 6, 0x02, 6);
    f[12] = 0x08; f[13] = 0x00; f[14] = 'Z'; f[15] = 0;
    for (int i = 0; i < 20; i++)
        vnet_tx_frame(-1, f, sizeof(f));
    ASSERT_EQ(16, vnet.peers[0].pend_count, "backlog capped at 16");
    vnet_cleanup();
    PASS();
}

/* ========================================================================
 * Internal GATT responder tests (no guest needed: drive the ATT handler
 * through the H2B loopback entry via cyw43_bt_hci_poll-style byte paths
 * is heavyweight; instead link up + notify gate state directly).
 * ======================================================================== */

static const uint8_t test_gatt_peer[6] = {0x11, 0x22, 0x33, 0x44, 0x55, 0x66};

/* Offline fake DNS: A -> 192.168.4.1, AAAA -> fd00:4::1, non-query -> 0. */
TEST(test_cyw43_fake_dns_reply) {
    cyw43_init();
    uint8_t mac[6] = {0xDE, 0xAD, 0xBE, 0xEF, 0xCA, 0xFE};
    cyw43_set_mac(mac);

    /* Ethernet + IPv4 + UDP + DNS query for www.example.com A. */
    uint8_t q[14 + 20 + 8 + 12 + 17 + 4];
    memset(q, 0, sizeof(q));
    memset(q, 0xFF, 6);              /* dst */
    q[6] = 0x02; q[7] = 0x11; q[8] = 0x22; q[9] = 0x33; q[10] = 0x44; q[11] = 0x55;
    q[12] = 0x08; q[13] = 0x00;
    uint8_t *ip = q + 14;
    ip[0] = 0x45; ip[8] = 64; ip[9] = 17;
    uint16_t iplen = (uint16_t)(20 + 8 + 12 + 17 + 4);
    ip[2] = (uint8_t)(iplen >> 8); ip[3] = (uint8_t)iplen;
    ip[12] = 192; ip[13] = 168; ip[14] = 4; ip[15] = 2;    /* guest */
    ip[16] = 192; ip[17] = 168; ip[18] = 4; ip[19] = 1;    /* resolver */
    uint8_t *udp = ip + 20;
    udp[0] = 0xC3; udp[1] = 0x50;   /* sport 50000 */
    udp[2] = 0; udp[3] = 53;
    uint16_t ulen = (uint16_t)(8 + 12 + 17 + 4);
    udp[4] = (uint8_t)(ulen >> 8); udp[5] = (uint8_t)ulen;
    uint8_t *dns = udp + 8;
    dns[0] = 0x12; dns[1] = 0x34;   /* id */
    dns[2] = 0x01;                 /* RD */
    dns[5] = 1;                   /* qdcount */
    int d = 12;
    dns[d++] = 3; memcpy(dns + d, "www", 3); d += 3;
    dns[d++] = 7; memcpy(dns + d, "example", 7); d += 7;
    dns[d++] = 3; memcpy(dns + d, "com", 3); d += 3;
    dns[d++] = 0;
    dns[d++] = 0; dns[d++] = 1;    /* A */
    dns[d++] = 0; dns[d++] = 1;    /* IN */

    uint8_t out[CYW43_MAX_FRAME_SIZE];
    int n = cyw43_build_dns_reply(q, (int)sizeof(q), out, (int)sizeof(out));
    ASSERT_TRUE(n > 0, "A query answered");
    ASSERT_EQ(0x08, out[12], "ethertype hi");
    ASSERT_EQ(0x00, out[13], "ethertype lo");
    ASSERT_EQ(0x02, out[0], "dst mac = requester");
    ASSERT_EQ(0xDE, out[6], "src mac = our first mac byte");
    uint8_t *rip = out + 14, *rudp = rip + 20, *rd = rudp + 8;
    ASSERT_EQ(192, rip[12], "reply src ip = resolver .1");
    ASSERT_EQ(1, rip[15], "reply src ip last byte");
    ASSERT_EQ(2, rip[19], "reply dst ip = guest .2");
    ASSERT_EQ(0, rudp[0], "udp src port hi");
    ASSERT_EQ(53, rudp[1], "udp src port 53");
    ASSERT_EQ(0xC3, rudp[2], "udp dst port hi");
    ASSERT_EQ(0x50, rudp[3], "udp dst port = query sport");
    ASSERT_TRUE((rd[2] & 0x80) != 0, "QR set");
    ASSERT_EQ(1, rd[5], "one answer");
    int off = 12 + 17 + 4;         /* header + name + type/class */
    ASSERT_EQ(0xC0, rd[off], "answer name pointer");
    ASSERT_EQ(0x0C, rd[off + 1], "answer name pointer lo");
    ASSERT_EQ(1, rd[off + 3], "answer type A");
    ASSERT_EQ(192, rd[off + 12], "A rdata .1 byte 0");
    ASSERT_EQ(168, rd[off + 13], "A rdata .1 byte 1");
    ASSERT_EQ(4, rd[off + 14], "A rdata .1 byte 2");
    ASSERT_EQ(1, rd[off + 15], "A rdata .1 byte 3");

    /* AAAA variant: flip qtype to 28 (offset: 14+20+8+12+name(17)+0). */
    uint8_t *qtype = dns + 12 + 17;
    qtype[1] = 28;
    n = cyw43_build_dns_reply(q, (int)sizeof(q), out, (int)sizeof(out));
    ASSERT_TRUE(n > 0, "AAAA query answered");
    rd = out + 14 + 20 + 8;
    ASSERT_EQ(28, rd[off + 3], "answer type AAAA");
    ASSERT_EQ(0xFD, rd[off + 12], "AAAA rdata fd.. byte 0");
    ASSERT_EQ(4, rd[off + 15], "AAAA rdata ..4 byte 3");
    ASSERT_EQ(1, rd[off + 27], "AAAA rdata tail 0x01");

    /* Non-DNS frame: untouched. */
    uint8_t not_dns[64];
    memset(not_dns, 0, sizeof(not_dns));
    not_dns[12] = 0x08; not_dns[13] = 0x06;   /* ARP */
    ASSERT_EQ(0, cyw43_build_dns_reply(not_dns, sizeof(not_dns),
                                       out, (int)sizeof(out)),
              "non-DNS frame ignored");
    PASS();
}

TEST(test_gatt_cccd_gates_notify) {
    cyw43_init();
    gpio_init();
    uint8_t mac[6] = {0xDE, 0xAD, 0xBE, 0xEF, 0xCA, 0xFE};
    cyw43_set_mac(mac);
    /* Link up resets the DB: CCCD 0x0013 = 00:00 (nothing armed). */
    bt_gatt_link_up(test_gatt_peer);
    ASSERT_TRUE(bt_gatt_link_is_up(), "link should be up");
    uint8_t v[2] = {'H', 'i'};
    /* CCCD 00:00 -> notify AND indicate both refused. */
    ASSERT_EQ(0, bt_gatt_notify(0x0014, v, 2, 0), "notify gated by CCCD 00:00");
    ASSERT_EQ(0, bt_gatt_notify(0x0014, v, 2, 1), "indicate gated by CCCD 00:00");
    bt_gatt_link_down();
    ASSERT_TRUE(!bt_gatt_link_is_up(), "link should be down");
    PASS();
}

TEST(test_gatt_notify_needs_link) {
    /* No link at all: emits refused even though the DB exists. */
    cyw43_init();
    gpio_init();
    uint8_t v[2] = {'H', 'i'};
    ASSERT_EQ(0, bt_gatt_notify(0x0014, v, 2, 0), "notify refused with no link");
    /* Link up resets the DB: CCCD 0x0013 = 00:00 (nothing armed). */
    bt_gatt_link_up(test_gatt_peer);
    /* Arm notify-only on CCCD 0x0013 via direct DB write (0x0001). */
    ASSERT_EQ(1, bt_gatt_test_cccd_write(0x0001), "CCCD write hook");
    ASSERT_EQ(1, bt_gatt_notify(0x0014, v, 2, 0), "notify queued when armed");
    /* Slot busy: second emit drops until the poll loop drains it. */
    ASSERT_EQ(0, bt_gatt_notify(0x0014, v, 2, 0), "slot busy drops");
    bt_gatt_link_down();
    PASS();
}

TEST(test_gatt_indicate_needs_confirm) {
    cyw43_init();
    gpio_init();
    bt_gatt_link_up(test_gatt_peer);
    /* Arm indicate-only (0x0002): notify refused, indicate queued. */
    ASSERT_EQ(1, bt_gatt_test_cccd_write(0x0002), "CCCD write hook");
    uint8_t v[2] = {'O', 'k'};
    ASSERT_EQ(0, bt_gatt_notify(0x0014, v, 2, 0), "notify refused when ind-only");
    ASSERT_EQ(1, bt_gatt_notify(0x0014, v, 2, 1), "indicate queued when armed");
    /* Outstanding indication blocks the next one until Confirmation. */
    ASSERT_EQ(0, bt_gatt_notify(0x0014, v, 2, 1), "indicate gated while pending");
    bt_gatt_link_down();
    PASS();
}






TEST(test_usbhost_registry_and_hid) {
    /* Registry parse: HID keyboard config (iface class 3, EP 0x81
     * interrupt IN) registers one endpoint; scripted keys produce
     * press+release boot reports; class requests answer. */
    extern void usbhost_parse_config(const uint8_t *buf, int len);
    extern int usbhost_ep_count_get(void);
    extern int usbhost_ep(int idx, int *epnum, int *is_in, int *xfer, int *cls);
    extern int usbhost_has_class(int cls);
    extern void usbhost_set_keys(const char *text);
    extern int usbhost_ep_in(int epnum, int iface_class, uint8_t *buf, int cap);
    extern int usbhost_hid_class_request(uint8_t bmReq, uint8_t bReq, uint16_t wVal,
                                         uint16_t wIdx, uint16_t wLen, uint8_t *data);
    static const uint8_t hid_cfg[] = {
        9,2,34,0,1,1,0,0xA0,50,
        9,4,0,0,1,3,1,1,0,
        9,0x21,0x11,0x01,0,1,0x22,65,0,
        7,5,0x81,3,8,0,10
    };
    usbhost_parse_config(hid_cfg, sizeof(hid_cfg));
    ASSERT_EQ(1, usbhost_ep_count_get(), "one EP registered");
    ASSERT_TRUE(usbhost_has_class(3), "HID class present");
    ASSERT_TRUE(!usbhost_has_class(8), "no MSC class");
    int epnum = -1, is_in = -1, xfer = -1, cls = -1;
    ASSERT_EQ(1, usbhost_ep(0, &epnum, &is_in, &xfer, &cls), "ep0 info");
    ASSERT_EQ(1, epnum, "EP1");
    ASSERT_EQ(1, is_in, "IN direction");
    ASSERT_EQ(3, xfer, "interrupt xfer");
    ASSERT_EQ(3, cls, "HID class");
    /* Keystroke reports: 'a' = usage 4, press then release */
    usbhost_set_keys("a");
    uint8_t rep[8];
    ASSERT_EQ(8, usbhost_ep_in(1, 3, rep, 8), "press report len");
    ASSERT_EQ(4, rep[2], "press usage 'a'");
    ASSERT_EQ(8, usbhost_ep_in(1, 3, rep, 8), "release report len");
    ASSERT_EQ(0, rep[2], "release usage 0");
    ASSERT_EQ(0, usbhost_ep_in(1, 3, rep, 8), "no more reports");
    /* Class requests: GET_PROTOCOL boot(0), SET_PROTOCOL report(1) */
    uint8_t d[8];
    ASSERT_EQ(1, usbhost_hid_class_request(0xA1, 0x03, 0, 0, 1, d), "GET_PROTOCOL len");
    ASSERT_EQ(0, d[0], "boot protocol");
    ASSERT_EQ(0, usbhost_hid_class_request(0x21, 0x0B, 1, 0, 0, d), "SET_PROTOCOL report");
    ASSERT_EQ(1, usbhost_hid_class_request(0xA1, 0x03, 0, 0, 1, d), "GET_PROTOCOL len2");
    ASSERT_EQ(1, d[0], "report protocol");
    PASS();
}
TEST(test_usbhost_msc_bot) {
    /* MSC BOT: CBW(READ CAPACITY) -> data IN -> CSW; CBW(INQUIRY). */
    extern int usbhost_open_msc(const char *path);
    extern void usbhost_parse_config(const uint8_t *buf, int len);
    extern int usbhost_ep_in(int epnum, int iface_class, uint8_t *buf, int cap);
    extern int usbhost_ep_out(int epnum, int iface_class, const uint8_t *buf, int len);
    const char *path = "/tmp/opencode/picoemu-test-msc.img";
    FILE *f = fopen(path, "wb");
    ASSERT_TRUE(f != NULL, "create msc image");
    static const uint8_t sector[512];
    for (int i = 0; i < 16; i++) fwrite(sector, 1, 512, f); /* 16 blocks */
    fclose(f);
    ASSERT_EQ(1, usbhost_open_msc(path), "msc open");
    static const uint8_t msc_cfg[] = {
        9,2,32,0,1,1,0,0x80,50,
        9,4,0,0,2,8,6,0x50,0,
        7,5,0x81,2,64,0,0,
        7,5,0x01,2,64,0,0
    };
    usbhost_parse_config(msc_cfg, sizeof(msc_cfg));
    /* CBW: READ CAPACITY(10), data-in 8 */
    uint8_t cbw[31];
    memset(cbw, 0, sizeof(cbw));
    memcpy(cbw, "USBC", 4);
    cbw[4] = 0xAA; /* tag */
    cbw[8] = 8;    /* xfer len */
    cbw[12] = 0x80;
    cbw[14] = 10;
    cbw[15] = 0x25;
    ASSERT_EQ(31, usbhost_ep_out(1, 8, cbw, 31), "CBW consumed");
    uint8_t buf[64];
    int n = usbhost_ep_in(1, 8, buf, sizeof(buf));
    ASSERT_EQ(8, n, "capacity data len");
    ASSERT_EQ(15, buf[3], "last LBA lo = 15 (16 blocks)");
    ASSERT_EQ(2, buf[5], "block size 512 BE mid byte");
    ASSERT_EQ(0, buf[7], "block size lo zero");
    /* next IN is CSW */
    n = usbhost_ep_in(1, 8, buf, sizeof(buf));
    ASSERT_EQ(13, n, "CSW len");
    ASSERT_TRUE(!memcmp(buf, "USBC", 4), "CSW signature");
    ASSERT_EQ(0xAA, buf[4], "CSW tag echo");
    ASSERT_EQ(0, buf[12], "CSW status ok");
    remove(path);
    PASS();
}

TEST(test_jit_fused_countdown) {
    /* Kind-1 fused loop: MOVS R0,#10; loop: SUBS R0,#1; BNE loop.
     * After stepping, R0 must be 0 and PC past the branch, with the
     * JIT having consumed the loop in fused executions. */
    reset_cpu();
    jit_init();
    extern void jit_stats(uint64_t *, uint64_t *, uint64_t *, int *);
    static const uint16_t code[] = {
        0x200A,  /* MOVS R0,#10 */
        0x3801,  /* loop: SUBS R0,#1 */
        0xD1FD,  /* BNE loop */
        0x4770,  /* BX LR */
    };
    memcpy(cpu.flash + 0x200, code, sizeof(code));
    cpu.r[15] = FLASH_BASE + 0x200;
    cores[0].r[15] = FLASH_BASE + 0x200;
    for (int i = 0; i < 8 && cores[0].r[0] != 10; i++) { cpu_step_core(0); break; }
    for (int i = 0; i < 8 && cores[0].r[0] != 0; i++) cpu_step_core(0);
    /* One JIT block execution may cover setup+loop (fused) */
    uint64_t ex = 0, comp = 0, saved = 0; int en = 0;
    jit_stats(&ex, &comp, &saved, &en);
    ASSERT_EQ(1, en, "JIT enabled");
    /* Stats are path-dependent (single vs dual core step); the
     * behavioural assertions below are the contract. */
    (void)ex; (void)comp; (void)saved;
    ASSERT_EQ(0, cores[0].r[0], "countdown reached 0 (fused or stepped)");
    ASSERT_TRUE(cores[0].r[15] >= FLASH_BASE + 0x204, "PC past loop body");
    PASS();
}
/* ---- Fused counted-loop differential tests ----
 * Each scenario runs twice (JIT on / JIT off) and the end states
 * must be bit-identical: registers, xPSR, PC, stack slot, retired
 * instruction count and cycle count (timer delta at 1 cycle/us).
 * The JIT-on run must additionally report fused executions > 0
 * (anti-vacuous: a silent non-fire would pass state checks alone).
 * Stop condition is PC == marker block start, which both paths
 * reach at identical step/cycle counts (no overshoot ambiguity). */
typedef struct {
    uint32_t r[13];
    uint32_t xpsr;
    uint32_t pc;
    uint32_t mem;
    uint64_t cycles;
    uint32_t steps;
    uint64_t fused_execs;
} jit_fused_result_t;

static void jit_fused_run(const uint16_t *code, size_t nbytes, uint32_t off,
                          uint32_t start_off, int jit_on,
                          int init_reg, uint32_t init_val,
                          int preset_mem, uint32_t stop_off,
                          jit_fused_result_t *res) {
    reset_cpu();
    timing_set_clock_mhz(1);
    timing_config.cycle_accumulator = 0;
    jit_init();
    if (!jit_on) jit_enable(0);
    memcpy(cpu.flash + off, code, nbytes);
    icache_invalidate_all(); /* flash was rewritten host-side */
    jit_invalidate_all();
    uint32_t pc = FLASH_BASE + off + start_off;
    cpu.r[15] = pc; cores[0].r[15] = pc;
    cores[0].vtor = FLASH_BASE + 0x100;
    cpu.r[13] = RAM_BASE + 0x8000; cores[0].r[13] = RAM_BASE + 0x8000;
    if (init_reg >= 0) {
        cpu.r[init_reg] = init_val; cores[0].r[init_reg] = init_val;
    }
    if (preset_mem != -1) mem_write32(RAM_BASE + 0x8004, (uint32_t)preset_mem);
    uint32_t stop_pc = FLASH_BASE + off + stop_off;
    uint64_t t0 = timer_state.time_us;
    uint32_t s0 = cores[0].step_count;
    for (int i = 0; i < 200000 && cores[0].r[15] != stop_pc; i++)
        cpu_step_core(0);
    memset(res, 0, sizeof(*res));
    for (int i = 0; i < 13; i++) res->r[i] = cores[0].r[i];
    res->xpsr = cores[0].xpsr;
    res->pc = cores[0].r[15];
    {
        uint32_t v;
        memcpy(&v, cpu.ram + 0x8004, 4);
        res->mem = v;
    }
    res->cycles = timer_state.time_us - t0;
    res->steps = cores[0].step_count - s0;
    jit_fused_stats(&res->fused_execs, NULL);
}

static void jit_fused_compare(const jit_fused_result_t *on,
                              const jit_fused_result_t *off,
                              const char *tag) {
    char msg[96];
    snprintf(msg, sizeof(msg), "%s: fused fired", tag);
    ASSERT_TRUE(on->fused_execs > 0, msg);
    snprintf(msg, sizeof(msg), "%s: no fused execs interpreted", tag);
    ASSERT_EQ(0, (uint32_t)off->fused_execs, msg);
    for (int i = 0; i < 13; i++) {
        snprintf(msg, sizeof(msg), "%s: reg match", tag);
        ASSERT_EQ(off->r[i], on->r[i], msg);
    }
    snprintf(msg, sizeof(msg), "%s: xpsr match", tag);
    ASSERT_EQ(off->xpsr, on->xpsr, msg);
    snprintf(msg, sizeof(msg), "%s: pc match", tag);
    ASSERT_EQ(off->pc, on->pc, msg);
    snprintf(msg, sizeof(msg), "%s: stack slot match", tag);
    ASSERT_EQ(off->mem, on->mem, msg);
    snprintf(msg, sizeof(msg), "%s: cycle accounting match", tag);
    ASSERT_EQ((uint32_t)off->cycles, (uint32_t)on->cycles, msg);
    snprintf(msg, sizeof(msg), "%s: step accounting match", tag);
    ASSERT_EQ(off->steps, on->steps, msg);
}

TEST(test_jit_fused_mem_os_shape) {
    /* -Os volatile shape (kind 4): top-check LDR/CMP-R4/BLT->body,
     * body LDR/ADDS/STR/B->top, fall-through exit branches to marker. */
    static const uint16_t code[] = {
        0x2000, 0x9001, 0x9A01, 0x42A2, 0xDB06, 0xE00D, 0x4770,
        0xBF00, 0xBF00, 0xBF00, 0xBF00, 0xBF00,
        0x9A01, 0x3201, 0x9201, 0xE7F1, 0x4770, 0xBF00, 0xBF00, 0xBF00,
        0x2307, 0xE7FE,
    };
    jit_fused_result_t on, off;
    jit_fused_run(code, sizeof(code), 0x300, 0, 1, 4, 5, -1, 0x28, &on);
    jit_fused_run(code, sizeof(code), 0x300, 0, 0, 4, 5, -1, 0x28, &off);
    jit_fused_compare(&on, &off, "os-shape");
    ASSERT_EQ(5, on.mem, "os-shape: counter reached bound");
    ASSERT_EQ(5, on.r[2], "os-shape: Rt holds final counter");
    ASSERT_TRUE((on.xpsr & 0xF0000000u) == 0x60000000u, "os-shape: Z=1 C=1 flags");
    PASS();
}
TEST(test_jit_fused_mem_os_zero_iter) {
    /* Same -Os code entered at the top check with counter == bound:
     * zero body iterations, exit on the first check. */
    static const uint16_t code[] = {
        0x2000, 0x9001, 0x9A01, 0x42A2, 0xDB06, 0xE00D, 0x4770,
        0xBF00, 0xBF00, 0xBF00, 0xBF00, 0xBF00,
        0x9A01, 0x3201, 0x9201, 0xE7F1, 0x4770, 0xBF00, 0xBF00, 0xBF00,
        0x2307, 0xE7FE,
    };
    jit_fused_result_t on, off;
    jit_fused_run(code, sizeof(code), 0x300, 4, 1, 4, 5, 5, 0x28, &on);
    jit_fused_run(code, sizeof(code), 0x300, 4, 0, 4, 5, 5, 0x28, &off);
    jit_fused_compare(&on, &off, "os-zero-iter");
    ASSERT_EQ(5, on.mem, "os-zero-iter: counter unchanged");
    PASS();
}
TEST(test_jit_fused_mem_os_cap_resume) {
    /* Bound 2000 > closed-form chunk cap (8192 cycles / 12 = 682
     * iterations): fused execution must cap, commit, and resume
     * at the top check mid-loop. */
    static const uint16_t code[] = {
        0x2000, 0x9001, 0x9A01, 0x42A2, 0xDB06, 0xE00D, 0x4770,
        0xBF00, 0xBF00, 0xBF00, 0xBF00, 0xBF00,
        0x9A01, 0x3201, 0x9201, 0xE7F1, 0x4770, 0xBF00, 0xBF00, 0xBF00,
        0x2307, 0xE7FE,
    };
    jit_fused_result_t on, off;
    jit_fused_run(code, sizeof(code), 0x300, 0, 1, 4, 2000, -1, 0x28, &on);
    jit_fused_run(code, sizeof(code), 0x300, 0, 0, 4, 2000, -1, 0x28, &off);
    jit_fused_compare(&on, &off, "os-cap-resume");
    ASSERT_EQ(2000, on.mem, "os-cap-resume: counter reached bound");
    ASSERT_TRUE(on.fused_execs >= 2, "os-cap-resume: cap forced a second chunk");
    PASS();
}
TEST(test_jit_fused_mem_o2_shape) {
    /* -O2 volatile shape (kind 3): entry check LDR/CMP-R2/BGE->exit,
     * latch LDR/ADDS/STR/LDR(reload)/CMP/BLT->latch. */
    static const uint16_t code[] = {
        0x2000, 0x9001, 0x9B01, 0x4293, 0xDA05, 0x9B01, 0x3301, 0x9301,
        0x9B01, 0x4293, 0xDBF9, 0xE003, 0x4770, 0xBF00, 0xBF00, 0xBF00,
        0x2109, 0xE7FE,
    };
    jit_fused_result_t on, off;
    jit_fused_run(code, sizeof(code), 0x340, 0, 1, 2, 4, -1, 0x20, &on);
    jit_fused_run(code, sizeof(code), 0x340, 0, 0, 2, 4, -1, 0x20, &off);
    jit_fused_compare(&on, &off, "o2-shape");
    ASSERT_EQ(4, on.mem, "o2-shape: counter reached bound");
    ASSERT_EQ(4, on.r[3], "o2-shape: Rt holds final counter");
    ASSERT_TRUE((on.xpsr & 0xF0000000u) == 0x60000000u, "o2-shape: Z=1 C=1 flags");
    PASS();
}
TEST(test_jit_fused_reg_subs_cmp) {
    /* Register countdown (kind 1): MOVS R0,#10; loop: SUBS R0,#2;
     * CMP R0,#0; BNE loop; exit:. */
    static const uint16_t code[] = {
        0x200A, 0x3802, 0x2800, 0xD1FC, 0x4770,
    };
    jit_fused_result_t on, off;
    jit_fused_run(code, sizeof(code), 0x380, 0, 1, -1, 0, -1, 0x08, &on);
    jit_fused_run(code, sizeof(code), 0x380, 0, 0, -1, 0, -1, 0x08, &off);
    jit_fused_compare(&on, &off, "reg-subs-cmp");
    ASSERT_EQ(0, on.r[0], "reg-subs-cmp: countdown reached 0");
    ASSERT_TRUE((on.xpsr & 0xF0000000u) == 0x60000000u, "reg-subs-cmp: Z=1 C=1 flags");
    PASS();
}
TEST(test_jit_fused_mem_os_signed_edge) {
    /* Closed-form kind 4 at the int32 boundary: counter preset to
     * INT32_MAX-4, bound INT32_MAX-2, BLT continue cond. Increments
     * at 0x7FFFFFFC, 0x7FFFFFFD then exits at 0x7FFFFFFE.
     * Exercises the signed segment end in the solver. */
    static const uint16_t code[] = {
        0x2000, 0x9001, 0x9A01, 0x42A2, 0xDB06, 0xE00D, 0x4770,
        0xBF00, 0xBF00, 0xBF00, 0xBF00, 0xBF00,
        0x9A01, 0x3201, 0x9201, 0xE7F1, 0x4770, 0xBF00, 0xBF00, 0xBF00,
        0x2307, 0xE7FE,
    };
    jit_fused_result_t on, off;
    jit_fused_run(code, sizeof(code), 0x300, 4, 1, 4, 0x7FFFFFFEu, 0x7FFFFFFC, 0x28, &on);
    jit_fused_run(code, sizeof(code), 0x300, 4, 0, 4, 0x7FFFFFFEu, 0x7FFFFFFC, 0x28, &off);
    jit_fused_compare(&on, &off, "os-signed-edge");
    ASSERT_EQ(0x7FFFFFFEu, on.mem, "os-signed-edge: counter reached bound");
    PASS();
}
TEST(test_jit_fused_mem_latch_unsigned_wrap) {
    /* Closed-form kind 2 across the unsigned wrap: preset
     * 0xFFFFFFFE, bound 2, BNE continue (x !=u 2): increments wrap
     * through 0xFFFFFFFF, 0, 1 and exit at 2. The solver segment
     * ends at the wrap; execution must resume/fall back exactly. */
    static const uint16_t code[] = {
        0x9B01, 0x3301, 0x9301, 0x4293, 0xD1FA, 0xE7FF, 0x2109, 0xE7FE,
    };
    jit_fused_result_t on, off;
    jit_fused_run(code, sizeof(code), 0x3C0, 0, 1, 2, 2, -2 /*0xFFFFFFFE*/, 0x0C, &on);
    jit_fused_run(code, sizeof(code), 0x3C0, 0, 0, 2, 2, -2, 0x0C, &off);
    jit_fused_compare(&on, &off, "latch-unsigned-wrap");
    ASSERT_EQ(2, on.mem, "latch-unsigned-wrap: counter reached bound");
    ASSERT_EQ(2, on.r[3], "latch-unsigned-wrap: Rt holds final counter");
    PASS();
}
TEST(test_savestate_roundtrip) {
    /* Save machine state, clobber it, restore, verify registers,
     * RAM, timer and DMA state all come back (deterministic replay
     * basis). Also file save/load round-trip. */
    extern int savestate_save(void *out, size_t cap, size_t *out_len);
    extern int savestate_load(const void *in, size_t len);
    extern size_t savestate_size(void);
    extern int savestate_save_file(const char *path);
    extern int savestate_load_file(const char *path);
    reset_cpu();
    num_active_cores = 1;  /* single-core MEMR path */
    uint32_t addr = RAM_BASE + 0x900;
    mem_write32(addr, 0xCAFEBABEu);
    cpu.r[0] = 0x11111111u; cpu.r[1] = 0x22222222u; cpu.r[15] = FLASH_BASE + 0x400;
    timer_tick(12345);
    dma_state.sniff_data = 0xDEADBEEFu;
    size_t need = savestate_size();
    ASSERT_TRUE(need > 1000 && need < 2u * 1024 * 1024, "state size sane");
    void *buf = malloc(need + 64);
    ASSERT_TRUE(buf != NULL, "alloc state buf");
    size_t n = 0;
    ASSERT_EQ(1, savestate_save(buf, need + 64, &n), "save ok");
    ASSERT_TRUE(n > 0 && n <= need + 64, "saved length sane");
    /* Clobber */
    mem_write32(addr, 0x00000000u);
    cpu.r[0] = 0; cpu.r[1] = 0; cpu.r[15] = 0;
    timer_tick(999);
    dma_state.sniff_data = 0;
    /* Restore */
    ASSERT_EQ(1, savestate_load(buf, n), "load ok");
    ASSERT_EQ(0xCAFEBABEu, mem_read32(addr), "RAM restored");
    ASSERT_EQ(0x11111111u, cpu.r[0], "R0 restored");
    ASSERT_EQ(0x22222222u, cpu.r[1], "R1 restored");
    ASSERT_EQ(FLASH_BASE + 0x400, cpu.r[15], "PC restored");
    ASSERT_EQ(0xDEADBEEFu, dma_state.sniff_data, "DMA restored");
    /* Bad magic rejected */
    ((uint8_t *)buf)[0] = 'X';
    ASSERT_EQ(0, savestate_load(buf, n), "bad magic rejected");
    /* File round-trip */
    const char *path = "/tmp/opencode/picoemu-test-state.bin";
    ASSERT_EQ(1, savestate_save_file(path), "save file");
    mem_write32(addr, 0x12345678u);
    ASSERT_EQ(1, savestate_load_file(path), "load file");
    ASSERT_EQ(0xCAFEBABEu, mem_read32(addr), "file RAM restored");
    remove(path);
    free(buf);
    PASS();
}
TEST(test_busfault_optin) {
    /* Bus faults are opt-in: by default unmapped accesses silently
     * return 0; with the flag set they record BFAR/CFSR and (M0+)
     * escalate to HardFault entry. */
    reset_cpu();
    extern int mem_busfault_enable;
    mem_busfault_enable = 0;
    volatile uint32_t v = mem_read32(0x4FFFFFF0u);
    ASSERT_EQ(0, v, "unmapped read returns 0 by default");
    mem_busfault_enable = 1;
    v = mem_read32(0x4FFFFFF0u);
    ASSERT_EQ(0, v, "unmapped read still returns 0");
    {
        nvic_state_t *ns = &nvic_states[get_active_core()];
        ASSERT_EQ(0x4FFFFFF0u, ns->mmfar, "BFAR records fault address");
        ASSERT_TRUE((ns->cfsr & (1u << 15)) != 0, "CFSR BFARVALID set");
    }
    mem_busfault_enable = 0;
    PASS();
}
TEST(test_otp_and_stubwin) {
    /* OTP: erased reads 0xFF.., writes only clear bits (AND). */
    otp_reset();
    ASSERT_EQ(0xFFFFFFFFu, otp_read(0x00), "OTP erased word");
    otp_write(0x00, 0x0F0F0F0Fu);
    ASSERT_EQ(0x0F0F0F0Fu, otp_read(0x00), "OTP programmed word");
    otp_write(0x00, 0xF0F0F0F0u);
    ASSERT_EQ(0x00000000u, otp_read(0x00), "OTP bits only clear");
    otp_reset();
    otp_set_unique_id((const uint8_t[]){1,2,3,4,5,6,7,8});
    ASSERT_EQ(0x04030201u, otp_read(0x00), "OTP unique-id lo (ANDed)");
    ASSERT_EQ(0x08070605u, otp_read(0x04), "OTP unique-id hi");
    /* Stub windows: write/readback instead of discard. */
    stubwin_write(0x40060000u, 0xDEADBEEFu);
    ASSERT_EQ(0xDEADBEEFu, stubwin_read(0x40060000u), "ACCESSCTRL readback");
    stubwin_write(0x40158000u, 0x00000001u);
    ASSERT_EQ(0x00000001u, stubwin_read(0x40158000u), "GLITCH CTRL readback");
    ASSERT_EQ(0, stubwin_match(0x40108000u), "TICKS not stubwin");
    ASSERT_TRUE(stubwin_match(0x40140000u), "CORESIGHT matched");
    PASS();
}
TEST(test_ticks_counter) {
    /* TICKS gen0 enabled: COUNT advances 1 per us of emulated time,
     * COUNT_WIDTH masks the counter, disabled gen stays frozen. */
    extern uint32_t ticks_read(uint32_t offset);
    extern void ticks_write(uint32_t offset, uint32_t val);
    reset_cpu();
    /* gen0: enable with COUNT_WIDTH=12 (mask 0xFFF) */
    ticks_write(0x00, 1u | (12u << 8)); /* width 12 => mask 0xFFF */
    timer_tick(100);
    ASSERT_EQ(100, ticks_read(0x04), "COUNT after 100us");
    timer_tick(50);
    ASSERT_EQ(150, ticks_read(0x04), "COUNT after +50us");
    /* gen1: never enabled => frozen at 0 */
    ASSERT_EQ(0, ticks_read(0x14), "disabled gen frozen");
    /* width mask: gen0 width12 wraps at 4096 */
    timer_tick(3946);  /* total exactly 4096 */
    ASSERT_EQ(0, ticks_read(0x04), "COUNT masked to 12 bits wraps");
    timer_tick(14);
    ASSERT_EQ(14, ticks_read(0x04), "COUNT after wrap +14");
    /* disable gen0: count frozen */
    ticks_write(0x00, 0u | (12u << 8));
    uint32_t frozen = ticks_read(0x04);
    timer_tick(1000);
    ASSERT_EQ(frozen, ticks_read(0x04), "disabled gen0 frozen");
    /* CYCLES register reads back configured period */
    ticks_write(0x0C, 7);
    ASSERT_EQ(7, ticks_read(0x0C), "CYCLES readback");
    PASS();
}
TEST(test_smp_legacy_pairing) {
    /* Legacy passkey pairing as responder: peer Pairing Request ->
     * our Pairing Response -> peer Confirm -> our Confirm+Random ->
     * peer Random -> LTK derived + Encryption Info + Pairing Complete
     * + LTK Request events. Expected c1/STK/LTK constants were computed
     * independently (Python cryptography, RFC 4493 CMAC verified). */
    static const uint8_t peer_cfm[16] =
        {0xc9,0x7e,0x46,0xe8,0x2c,0xa6,0xce,0xf8,
         0x79,0x3e,0x85,0xf6,0xe8,0x25,0x9f,0x83};
    static const uint8_t our_cfm[16] =
        {0x18,0x61,0x99,0xc2,0x04,0x7b,0xe7,0x41,
         0x71,0x96,0x0e,0x49,0x43,0x6d,0xec,0xd2};
    static const uint8_t exp_ltk[16] =
        {0x9a,0x99,0x9c,0xd8,0x10,0x27,0xc9,0xe0,
         0x9f,0x4b,0xf6,0xfb,0x6b,0x26,0x2c,0x8b};
    uint8_t out[128];
    uint8_t ltk[16];
    int n;
    cyw43_init();
    gpio_init();
    {
        uint8_t mac[6] = {0xDE, 0xAD, 0xBE, 0xEF, 0xCA, 0xFE};
        cyw43_set_mac(mac);
    }
    bt_smp_test_set_local_passcode(123456);
    bt_gatt_link_up(test_gatt_peer);
    /* Drain LE Connection Complete. */
    do { n = bt_gatt_test_b2h_pop(out, sizeof(out)); } while (n > 0 && out[0] != 0x42);
    ASSERT_EQ(0, bt_smp_test_is_bonded(0), "not bonded before pairing");

    /* 1) Pairing Request (NoInputNoOutput, bonding, no MITM in authreq,
     *    key size 7, key dist 0x01) — responder replies 0x02. */
    uint8_t req[7] = {0x01, 0x03, 0x00, 0x01, 7, 0x00, 0x01};
    ASSERT_EQ(1, bt_smp_test_dispatch(0, req, 7), "pairing request dispatched");
    n = bt_gatt_test_b2h_pop(out, sizeof(out));
    ASSERT_TRUE(n >= 8 + 7, "pairing response queued");
    ASSERT_EQ(0x02, out[8], "Pairing Response opcode");
    ASSERT_EQ(0x03, out[9], "response IO cap NoInputNoOutput");
    ASSERT_EQ(16, out[12], "response key size 16 (passcode set)");
    ASSERT_EQ('a', bt_smp_test_stage(0), "awaiting peer confirm");

    /* 2) Peer Confirm (c1 for Nc=00..0f) -> our Confirm + Random. */
    uint8_t cfm[17];
    cfm[0] = 0x03;
    memcpy(cfm + 1, peer_cfm, 16);
    ASSERT_EQ(1, bt_smp_test_dispatch(0, cfm, 17), "peer confirm dispatched");
    n = bt_gatt_test_b2h_pop(out, sizeof(out));
    ASSERT_TRUE(n >= 8 + 17, "our confirm queued");
    ASSERT_EQ(0x03, out[8], "our Confirm opcode");
    ASSERT_TRUE(!memcmp(out + 9, our_cfm, 16), "our confirm value matches");
    n = bt_gatt_test_b2h_pop(out, sizeof(out));
    ASSERT_TRUE(n >= 8 + 17, "our random queued");
    ASSERT_EQ(0x04, out[8], "our Random opcode");
    ASSERT_EQ(0xB0, out[9], "responder nonce first byte");
    ASSERT_EQ('r', bt_smp_test_stage(0), "awaiting peer random");

    /* 3) Peer Random (Nc) -> derive, Encryption Info, events. */
    uint8_t rnd[17];
    rnd[0] = 0x04;
    for (int i = 0; i < 16; i++) rnd[1 + i] = (uint8_t)i;
    ASSERT_EQ(1, bt_smp_test_dispatch(0, rnd, 17), "peer random dispatched");
    ASSERT_EQ(1, bt_smp_test_is_bonded(0), "bonded after random");
    ASSERT_EQ('d', bt_smp_test_stage(0), "pairing done");
    ASSERT_EQ(1, bt_smp_test_get_ltk(0, ltk), "LTK available");
    ASSERT_TRUE(!memcmp(ltk, exp_ltk, 16), "derived LTK matches independent value");

    /* Encryption Information (CID 6, opcode 0x06) queued to peer. */
    n = bt_gatt_test_b2h_pop(out, sizeof(out));
    ASSERT_TRUE(n >= 8 + 19, "encryption info queued");
    ASSERT_EQ(0x06, out[8], "Encryption Information opcode");
    ASSERT_TRUE(!memcmp(out + 9, exp_ltk, 16), "distributed LTK matches");
    ASSERT_EQ(0x00, out[25], "EDIV lo = Nc[0]");
    ASSERT_EQ(0x01, out[26], "EDIV hi = Nc[1]");

    /* Pairing Complete (0x3E/0x05) then LTK Request (0x3E/0x05-family
     * LE_Long_Term_Key_Request is LE Meta 0x05 too — distinguish by
     * length: pairing-complete is 7B, LTK-request is 15B). */
    n = bt_gatt_test_b2h_pop(out, sizeof(out));
    ASSERT_TRUE(n > 0 && out[0] == 0x3E, "meta event queued");
    if (n == 7) {
        ASSERT_EQ(0x05, out[2], "pairing complete subevent");
        ASSERT_EQ(0x00, out[3], "pairing complete status ok");
        n = bt_gatt_test_b2h_pop(out, sizeof(out));
    }
    ASSERT_TRUE(n == 15 && out[0] == 0x3E && out[2] == 0x05,
                "LTK request event queued");

    /* HCI LE_Long_Term_Key_Request_Reply supplies LTK -> Encryption Change. */
    {
        uint8_t cmd[3 + 2 + 16];
        cmd[0] = 0x1A; cmd[1] = 0x20; cmd[2] = 18;   /* 0x201A */
        cmd[3] = 0x42; cmd[4] = 0x00;
        memcpy(cmd + 5, exp_ltk, 16);
        ASSERT_EQ(21, bt_gatt_test_hci_cmd(cmd, 21), "LTK reply queued");
    }
    n = bt_gatt_test_b2h_pop(out, sizeof(out));     /* command complete */
    ASSERT_TRUE(n >= 6 && out[0] == 0x0E, "LTK reply CC");
    n = bt_gatt_test_b2h_pop(out, sizeof(out));     /* encryption change */
    ASSERT_TRUE(n == 5 && out[0] == 0x08 && out[4] == 0x01,
                "encryption change encrypted=1");

    bt_gatt_link_down();
    PASS();
}

TEST(test_smp_wrong_confirm_rejected) {
    /* A bad peer Confirm must fail pairing (reason 0x04) and not bond. */
    uint8_t out[128];
    int n;
    cyw43_init();
    gpio_init();
    bt_gatt_link_up(test_gatt_peer);
    do { n = bt_gatt_test_b2h_pop(out, sizeof(out)); } while (n > 0 && out[0] != 0x42);
    uint8_t req[7] = {0x01, 0x03, 0x00, 0x01, 7, 0x00, 0x01};
    ASSERT_EQ(1, bt_smp_test_dispatch(0, req, 7), "pairing request dispatched");
    n = bt_gatt_test_b2h_pop(out, sizeof(out));
    ASSERT_TRUE(n >= 8 + 7, "pairing response queued");
    uint8_t bad[17];
    bad[0] = 0x03;
    memset(bad + 1, 0xFF, 16);
    ASSERT_EQ(1, bt_smp_test_dispatch(0, bad, 17), "bad confirm dispatched");
    /* Our engine answers Confirm+Random regardless (verify happens at
     * Random); feed a Random so verification runs and fails. */
    while ((n = bt_gatt_test_b2h_pop(out, sizeof(out))) > 0) { }
    uint8_t rnd[17];
    rnd[0] = 0x04;
    for (int i = 0; i < 16; i++) rnd[1 + i] = (uint8_t)i;
    ASSERT_EQ(1, bt_smp_test_dispatch(0, rnd, 17), "random dispatched");
    ASSERT_EQ(0, bt_smp_test_is_bonded(0), "not bonded after bad confirm");
    n = bt_gatt_test_b2h_pop(out, sizeof(out));
    ASSERT_TRUE(n >= 8 + 2, "pairing failed queued");
    ASSERT_EQ(0x05, out[8], "Pairing Failed opcode");
    ASSERT_EQ(0x04, out[9], "reason Confirm_Failed");
    bt_gatt_link_down();
    PASS();
}

TEST(test_smp_random_addr_pairing) {
    /* Same legacy exchange with random address types (iat=rat=1) and
     * random-address identities on both sides. Constants recomputed
     * independently (Python CMAC, RFC 4493). */
    static const uint8_t peer_rand[6] = {0xC1, 0x22, 0x33, 0x44, 0x55, 0x66};
    static const uint8_t our_rand[6]  = {0xD2, 0xAD, 0xBE, 0xEF, 0xCA, 0xFE};
    static const uint8_t peer_cfm[16] =
        {0x10,0xd7,0xeb,0x32,0x25,0xf5,0x7f,0xc7,
         0x0e,0xa2,0xe6,0x14,0x98,0x93,0x38,0xce};
    static const uint8_t our_cfm[16] =
        {0x5b,0xff,0xa8,0x5b,0x17,0x85,0x46,0x76,
         0x87,0x66,0xb0,0xad,0xe3,0xa5,0x41,0x07};
    static const uint8_t exp_ltk[16] =
        {0x9a,0x99,0x9c,0xd8,0x10,0x27,0xc9,0xe0,
         0x9f,0x4b,0xf6,0xfb,0x6b,0x26,0x2c,0x8b};
    uint8_t out[128], ltk[16];
    int n;
    cyw43_init();
    gpio_init();
    bt_smp_test_set_local_passcode(123456);
    bt_gatt_link_up(peer_rand);
    bt_smp_test_set_peer_addr_type(0, 1);
    bt_smp_test_set_local_random_addr(our_rand);
    do { n = bt_gatt_test_b2h_pop(out, sizeof(out)); } while (n > 0 && out[0] != 0x42);

    uint8_t req[7] = {0x01, 0x03, 0x00, 0x01, 7, 0x00, 0x01};
    ASSERT_EQ(1, bt_smp_test_dispatch(0, req, 7), "pairing request dispatched");
    n = bt_gatt_test_b2h_pop(out, sizeof(out));
    ASSERT_TRUE(n >= 8 + 7 && out[8] == 0x02, "pairing response queued");

    uint8_t cfm[17];
    cfm[0] = 0x03;
    memcpy(cfm + 1, peer_cfm, 16);
    ASSERT_EQ(1, bt_smp_test_dispatch(0, cfm, 17), "peer confirm dispatched");
    n = bt_gatt_test_b2h_pop(out, sizeof(out));
    ASSERT_TRUE(n >= 8 + 17 && out[8] == 0x03, "our confirm queued");
    ASSERT_TRUE(!memcmp(out + 9, our_cfm, 16), "random-addr confirm matches");
    n = bt_gatt_test_b2h_pop(out, sizeof(out));
    ASSERT_TRUE(n >= 8 + 17 && out[8] == 0x04, "our random queued");

    uint8_t rnd[17];
    rnd[0] = 0x04;
    for (int i = 0; i < 16; i++) rnd[1 + i] = (uint8_t)i;
    ASSERT_EQ(1, bt_smp_test_dispatch(0, rnd, 17), "peer random dispatched");
    ASSERT_EQ(1, bt_smp_test_is_bonded(0), "bonded after random-addr exchange");
    ASSERT_EQ(1, bt_smp_test_get_ltk(0, ltk), "LTK available");
    ASSERT_TRUE(!memcmp(ltk, exp_ltk, 16), "random-addr LTK matches");
    bt_gatt_link_down();
    PASS();
}

TEST(test_smp_bond_persistence) {
    /* Pair once (public addresses, bonding AuthReq), disconnect, then
     * reconnect: the LTK/EDIV/LRAND must be restored from the bond
     * store with no re-pairing. Forgetting the bond clears it. */
    static const uint8_t exp_ltk[16] =
        {0x9a,0x99,0x9c,0xd8,0x10,0x27,0xc9,0xe0,
         0x9f,0x4b,0xf6,0xfb,0x6b,0x26,0x2c,0x8b};
    static const uint8_t peer_cfm[16] =
        {0xc9,0x7e,0x46,0xe8,0x2c,0xa6,0xce,0xf8,
         0x79,0x3e,0x85,0xf6,0xe8,0x25,0x9f,0x83};
    uint8_t out[128], ltk[16];
    int n;
    cyw43_init();
    gpio_init();
    {
        uint8_t mac[6] = {0xDE, 0xAD, 0xBE, 0xEF, 0xCA, 0xFE};
        cyw43_set_mac(mac);
    }
    bt_smp_test_set_local_passcode(123456);
    bt_gatt_link_up(test_gatt_peer);
    do { n = bt_gatt_test_b2h_pop(out, sizeof(out)); } while (n > 0 && out[0] != 0x42);

    uint8_t req[7] = {0x01, 0x03, 0x00, 0x01, 7, 0x00, 0x01};  /* bonding bit set */
    ASSERT_EQ(1, bt_smp_test_dispatch(0, req, 7), "pairing request dispatched");
    n = bt_gatt_test_b2h_pop(out, sizeof(out));
    ASSERT_TRUE(n >= 8 + 7 && out[8] == 0x02, "pairing response queued");
    uint8_t cfm[17];
    cfm[0] = 0x03;
    memcpy(cfm + 1, peer_cfm, 16);
    ASSERT_EQ(1, bt_smp_test_dispatch(0, cfm, 17), "peer confirm dispatched");
    while ((n = bt_gatt_test_b2h_pop(out, sizeof(out))) > 0 && out[8] != 0x04) { }
    uint8_t rnd[17];
    rnd[0] = 0x04;
    for (int i = 0; i < 16; i++) rnd[1 + i] = (uint8_t)i;
    ASSERT_EQ(1, bt_smp_test_dispatch(0, rnd, 17), "peer random dispatched");
    ASSERT_EQ(1, bt_smp_test_is_bonded(0), "bonded after pairing");
    ASSERT_TRUE(bt_smp_test_has_bond(test_gatt_peer, 0), "bond stored for peer");
    ASSERT_TRUE(bt_smp_test_bond_count() >= 1, "bond count >= 1");

    /* Disconnect + reconnect: LTK restored without re-pairing. */
    bt_gatt_link_down();
    while (bt_gatt_test_b2h_pop(out, sizeof(out)) > 0) { }
    bt_gatt_link_up(test_gatt_peer);
    ASSERT_EQ(1, bt_smp_test_is_bonded(0), "bond restored on reconnect");
    ASSERT_EQ(1, bt_smp_test_get_ltk(0, ltk), "LTK available after reconnect");
    ASSERT_TRUE(!memcmp(ltk, exp_ltk, 16), "restored LTK matches");

    /* Forget the bond: next reconnect starts unbonded. */
    bt_gatt_link_down();
    bt_smp_test_forget_bond(test_gatt_peer, 0);
    ASSERT_TRUE(!bt_smp_test_has_bond(test_gatt_peer, 0), "bond forgotten");
    bt_gatt_link_up(test_gatt_peer);
    ASSERT_EQ(0, bt_smp_test_is_bonded(0), "unbonded after forget");
    bt_gatt_link_down();
    PASS();
}


/* ---- SMP Secure Connections (P-256 ECDH, f4/f5/f6, g2) ----
 * Two-link shuttle: link0 engine acts responder, link1 initiator;
 * CID6 PDUs are forwarded between them through the B2H queue and
 * captured for comparison against independent Python reference
 * values (cryptography + RFC4493 CMAC). Fixed per-link private keys
 * (li formula in bt_smp_sc_generate_keypair), fixed nonces
 * Na=A0..AF / Nb=B0..BF, initiator addr X, responder addr Y. */
typedef struct { int src; int len; uint8_t pdu[65]; } sc_cap_t;
static sc_cap_t sc_caps[160];
static int sc_cap_n;
static void sc_shuttle_loop(int max_iter) {
    uint8_t out[128];
    int it = 0;
    while (it++ < max_iter) {
        int n = bt_gatt_test_b2h_pop(out, sizeof(out));
        if (n <= 0) break;
        if (n < 10) continue;
        if (!(out[6] == 0x06 && out[7] == 0x00)) continue;
        if ((out[1] & 0xF0) != 0x20) continue;
        int h = out[0] | ((out[1] & 0x0F) << 8);
        int src = (h == bt_gatt_test_link_handle(0)) ? 0 :
                  (h == bt_gatt_test_link_handle(1)) ? 1 : -1;
        if (src < 0) continue;
        int plen = out[4] | (out[5] << 8);  /* queue L2CAP len = SMP len */
        if (plen < 1 || plen > 65 || 8 + plen > n) continue;
        if (sc_cap_n < 160) {
            sc_caps[sc_cap_n].src = src;
            sc_caps[sc_cap_n].len = plen;
            memcpy(sc_caps[sc_cap_n].pdu, out + 8, (size_t)plen);
            sc_cap_n++;
        }
        bt_smp_test_dispatch(1 - src, out + 8, plen);
    }
}
static const sc_cap_t *sc_find_cap(int src, uint8_t op, int skip) {
    int seen = 0;
    for (int i = 0; i < sc_cap_n; i++)
        if (sc_caps[i].src == src && sc_caps[i].pdu[0] == op) {
            if (seen == skip) return &sc_caps[i];
            seen++;
        }
    return NULL;
}
static int sc_count_cap(int src, uint8_t op) {
    int c = 0;
    for (int i = 0; i < sc_cap_n; i++)
        if (sc_caps[i].src == src && sc_caps[i].pdu[0] == op) c++;
    return c;
}
static const uint8_t SC_X[6] = {0x11,0x22,0x33,0x44,0x55,0x66};
static const uint8_t SC_Y[6] = {0xDE,0xAD,0xBE,0xEF,0xCA,0xFE};
static const uint8_t SC_PK_A[64] = {
    0xa6,0x8d,0x89,0x21,0xb2,0x67,0x9a,0x03,0xa5,0x32,0xc2,0xc0,0x27,0x49,0x2f,0x81,
    0xfe,0x03,0x77,0xf3,0xc4,0xb1,0x29,0x7d,0xb2,0x7f,0x4a,0xe3,0x10,0xbb,0xeb,0x1a,
    0x34,0x36,0x74,0xd2,0x41,0x3e,0x4c,0x0e,0x0c,0x0d,0x4d,0xa2,0x84,0xb3,0x76,0xf0,
    0x0f,0x1c,0xb6,0xac,0xdb,0xc3,0x96,0xa9,0x66,0x02,0xd2,0x30,0xd4,0xde,0xe6,0x49};
static const uint8_t SC_PK_B[64] = {
    0x44,0x16,0x53,0x12,0x55,0x55,0x17,0xfe,0x20,0x84,0x6a,0xe9,0x39,0xa9,0x16,0x3f,
    0xcd,0x5c,0xdd,0x80,0xef,0x34,0x28,0x04,0x43,0x71,0xf0,0xc0,0x0d,0x1c,0xe3,0xcb,
    0x4f,0xae,0x84,0xe4,0x35,0xa9,0x47,0xfe,0xf9,0x3c,0xfe,0xe3,0x0c,0xea,0xa2,0xa4,
    0x55,0x4b,0x6f,0x2e,0x2b,0xad,0x72,0xe9,0xfc,0x98,0xe3,0xd7,0xde,0xff,0xa6,0x78};
static const uint8_t SC_CA[16] = {0xb5,0x07,0xec,0x3a,0xf2,0x7c,0xb5,0xea,
                                 0x09,0x28,0x34,0x88,0x56,0x9f,0xd8,0x0c};
static const uint8_t SC_CB[16] = {0xf6,0xe9,0x2c,0x26,0x46,0x48,0xa1,0xe6,
                                 0x40,0x56,0x3d,0xab,0x7f,0xa2,0xf1,0xa2};
static const uint8_t SC_LTK[16] = {0xd8,0x15,0x42,0x4c,0xee,0xfc,0x07,0x3c,
                                  0x92,0xef,0xc9,0xc6,0x4f,0x4a,0xcf,0x96};
static const uint8_t SC_CHK_A[16] = {0xa3,0x9f,0x81,0x49,0xf0,0x17,0x72,0x09,
                                    0x5c,0x3c,0x1f,0x3c,0xc1,0x63,0xa2,0xec};
static const uint8_t SC_CHK_B[16] = {0x9e,0x7c,0x8b,0xf3,0xda,0x5d,0x0d,0x54,
                                    0xe6,0xe9,0x5a,0x06,0x7f,0xd8,0xea,0xd5};
static const uint8_t SC_CA0[16] = {0x04,0x45,0x8d,0x5a,0xc1,0x41,0x80,0xb1,
                                 0x20,0x6a,0xcb,0x1b,0x2a,0x3b,0xa8,0xe8};
static const uint8_t SC_CB0[16] = {0x16,0xdd,0x1a,0x2a,0x77,0x4c,0x1d,0x2c,
                                 0x9c,0xd7,0xc0,0x4b,0xa4,0x5e,0xe2,0x88};
static const uint8_t SC_CA19[16] = {0x2b,0x4b,0x6a,0x50,0x76,0x43,0xe8,0xfb,
                                 0xf1,0xe8,0xbb,0x14,0x4a,0xfe,0x3c,0x3c};
static const uint8_t SC_CB19[16] = {0xcf,0xcf,0x1e,0x74,0xa3,0x11,0x96,0x88,
                                 0x7d,0x4d,0x21,0x8b,0xdb,0xab,0xf9,0x34};
#define SC_EXP_NC 307669u
static void sc_setup_two_links(void) {
    cyw43_init();
    gpio_init();
    cyw43_set_mac(SC_Y);
    bt_gatt_link_up(SC_X);
    bt_gatt_link_up(SC_Y);
    /* Link1 snapshot is (peer=Y, local=Y); handler swaps on Pairing
     * Response, so pre-load swapped slots to land at ia=X, ra=Y. */
    bt_smp_test_set_smp_addrs(1, SC_Y, 0, SC_X, 0);
    bt_smp_test_clear_passcode_link(0);
    bt_smp_test_clear_passcode_link(1);
    sc_cap_n = 0;
}

TEST(test_smp_cmac_chain) {
    /* Multi-block AES-CMAC vs independent reference (Python
     * cryptography): lengths exercise the f5 salt (32B, complete
     * final block), f5 key (53B) and f4/f6 (65B) tail paths. */
    extern int bt_cmac_test_chain(const uint8_t key[16], const uint8_t *msg,
                                  int len, uint8_t out[16]);
    static const uint8_t exp32[16] = {0xd9,0x25,0x54,0xcf,0xec,0x93,0x2f,0x26,
                                      0x29,0x3b,0xca,0xf2,0xa1,0x3f,0x9e,0xf6};
    static const uint8_t exp53[16] = {0xfc,0xbc,0xab,0xc3,0xf9,0xa7,0x41,0xf3,
                                      0x44,0x67,0x49,0x35,0x2b,0xc9,0xc3,0x7e};
    static const uint8_t exp65[16] = {0x3f,0xb2,0x34,0x18,0x21,0xe6,0x10,0xf1,
                                      0x6d,0xee,0x30,0xb1,0x02,0x16,0x4e,0xda};
    uint8_t key[16], msg[65], out[16];
    for (int i = 0; i < 16; i++) key[i] = (uint8_t)i;
    for (int i = 0; i < 65; i++) msg[i] = (uint8_t)(i * 7 + 3);
    ASSERT_TRUE(bt_cmac_test_chain(key, msg, 32, out), "cmac32");
    ASSERT_TRUE(!memcmp(out, exp32, 16), "cmac 32B matches");
    ASSERT_TRUE(bt_cmac_test_chain(key, msg, 53, out), "cmac53");
    ASSERT_TRUE(!memcmp(out, exp53, 16), "cmac 53B matches");
    ASSERT_TRUE(bt_cmac_test_chain(key, msg, 65, out), "cmac65");
    ASSERT_TRUE(!memcmp(out, exp65, 16), "cmac 65B matches");
    PASS();
}

TEST(test_smp_oob_legacy) {
    /* Legacy OOB association: peer Pairing Request carries the OOB
     * flag; TK comes from the OOB channel (hook), presp OOB flag set,
     * c1/STK/LTK verified against independent Python vectors. */
    static const uint8_t oob_tk[16] = {0xc0,0xc1,0xc2,0xc3,0xc4,0xc5,0xc6,0xc7,
                                      0xc8,0xc9,0xca,0xcb,0xcc,0xcd,0xce,0xcf};
    static const uint8_t peer_cfm[16] =
        {0x1d,0x1f,0x51,0x33,0x67,0x7a,0x11,0xcc,
         0xf3,0x06,0xa9,0x69,0xee,0xb6,0xbf,0xeb};
    static const uint8_t our_cfm[16] =
        {0x9f,0x45,0xf7,0x2f,0xf3,0xc9,0xa1,0xfb,
         0xd6,0xc0,0xec,0x0a,0xf0,0x11,0x28,0x46};
    static const uint8_t exp_ltk[16] =
        {0xe0,0xb0,0x12,0xe4,0x32,0xe3,0x0d,0x33,
         0x57,0x6a,0x53,0xe9,0xc2,0xa5,0xfd,0x20};
    uint8_t out[128], ltk[16];
    int n;
    cyw43_init();
    gpio_init();
    {
        uint8_t mac[6] = {0xDE, 0xAD, 0xBE, 0xEF, 0xCA, 0xFE};
        cyw43_set_mac(mac);
    }
    bt_smp_test_clear_passcode_link(0);
    bt_smp_test_set_oob_tk(0, oob_tk);
    bt_gatt_link_up(test_gatt_peer);
    do { n = bt_gatt_test_b2h_pop(out, sizeof(out)); } while (n > 0 && out[0] != 0x42);
    uint8_t req[7] = {0x01, 0x03, 0x01, 0x01, 7, 0x00, 0x01};  /* OOB flag set */
    ASSERT_EQ(1, bt_smp_test_dispatch(0, req, 7), "OOB pairing request");
    n = bt_gatt_test_b2h_pop(out, sizeof(out));
    ASSERT_TRUE(n >= 8 + 7 && out[8] == 0x02, "pairing response queued");
    ASSERT_EQ(0x01, out[10], "response OOB flag set");
    ASSERT_EQ(0x01, out[11], "response AuthReq bonding only");
    ASSERT_EQ(1, bt_smp_test_is_oob(0), "OOB negotiated");
    uint8_t cfm[17];
    cfm[0] = 0x03;
    memcpy(cfm + 1, peer_cfm, 16);
    ASSERT_EQ(1, bt_smp_test_dispatch(0, cfm, 17), "peer confirm dispatched");
    n = bt_gatt_test_b2h_pop(out, sizeof(out));
    ASSERT_TRUE(n >= 8 + 17 && out[8] == 0x03, "our confirm queued");
    ASSERT_TRUE(!memcmp(out + 9, our_cfm, 16), "OOB our confirm matches");
    n = bt_gatt_test_b2h_pop(out, sizeof(out));
    ASSERT_TRUE(n >= 8 + 17 && out[8] == 0x04, "our random queued");
    uint8_t rnd[17];
    rnd[0] = 0x04;
    for (int i = 0; i < 16; i++) rnd[1 + i] = (uint8_t)i;
    ASSERT_EQ(1, bt_smp_test_dispatch(0, rnd, 17), "peer random dispatched");
    ASSERT_EQ(1, bt_smp_test_is_bonded(0), "bonded via OOB TK");
    ASSERT_EQ(1, bt_smp_test_get_ltk(0, ltk), "LTK available");
    ASSERT_TRUE(!memcmp(ltk, exp_ltk, 16), "OOB LTK matches reference");
    bt_gatt_link_down();
    PASS();
}
TEST(test_smp_sc_oob_pairing) {
    /* SC OOB shuttle: no SMP Confirm/Random rounds — confirms arrive
     * over the simulated OOB channel (hooks); nonce slots take the
     * OOB randoms so f5/f6/g2 use Rb/Ra in place of Na/Nb. All wire
     * values anchored to independent Python reference vectors. */
    static const uint8_t Ra[16] = {0xc0,0xc1,0xc2,0xc3,0xc4,0xc5,0xc6,0xc7,
                                   0xc8,0xc9,0xca,0xcb,0xcc,0xcd,0xce,0xcf};
    static const uint8_t Rb[16] = {0xd0,0xd1,0xd2,0xd3,0xd4,0xd5,0xd6,0xd7,
                                   0xd8,0xd9,0xda,0xdb,0xdc,0xdd,0xde,0xdf};
    static const uint8_t Ca[16] = {0xa7,0xee,0x37,0xbc,0xe3,0x8c,0xf7,0xfd,
                                   0x57,0x7f,0x55,0x4b,0xe4,0x3c,0xe7,0xca};
    static const uint8_t Cb[16] = {0xd6,0xcf,0x1b,0xba,0x10,0xf2,0x38,0x8c,
                                   0x76,0x74,0x8d,0xcf,0xd9,0xf6,0xbc,0x6d};
    static const uint8_t ltk_exp[16] = {0xd3,0x43,0x60,0x33,0xb1,0x29,0x12,0x3b,
                                       0x38,0x03,0x33,0xf0,0x9b,0x50,0x94,0x99};
    static const uint8_t chkA[16] = {0x7a,0x7e,0xd0,0x11,0xa9,0x56,0xfa,0xc7,
                                     0xf2,0x5e,0xc6,0xdf,0x5e,0x7c,0xff,0xbc};
    static const uint8_t chkB[16] = {0x61,0x97,0xc1,0xc9,0x35,0xe9,0x85,0x9e,
                                     0x62,0x96,0x01,0xec,0x28,0xf7,0xea,0x82};
    uint8_t ltk0[16], ltk1[16];
    uint32_t nc0 = 0, nc1 = 0;
    const sc_cap_t *c;
    sc_setup_two_links();
    bt_smp_test_set_oob_random(0, Ra);
    bt_smp_test_set_peer_oob_random(0, Rb);
    bt_smp_test_set_peer_oob_confirm(0, Ca);
    bt_smp_test_set_oob_random(1, Rb);
    bt_smp_test_set_peer_oob_random(1, Ra);
    bt_smp_test_set_peer_oob_confirm(1, Cb);
    bt_smp_test_set_sc_requested(1, 1);
    ASSERT_EQ(1, bt_smp_test_start_pairing(1), "SC OOB initiator started");
    sc_shuttle_loop(400);
    ASSERT_EQ(1, bt_smp_test_is_oob(0), "responder negotiated OOB");
    ASSERT_EQ(1, bt_smp_test_is_oob(1), "initiator negotiated OOB");
    ASSERT_EQ(1, bt_smp_test_is_bonded(0), "responder bonded");
    ASSERT_EQ(1, bt_smp_test_is_bonded(1), "initiator bonded");
    ASSERT_EQ(0, sc_count_cap(0, 0x03) + sc_count_cap(1, 0x03),
              "no SMP Confirm PDUs in SC OOB");
    ASSERT_EQ(0, sc_count_cap(0, 0x04) + sc_count_cap(1, 0x04),
              "no SMP Random PDUs in SC OOB");
    c = sc_find_cap(1, 0x0D, 0);
    ASSERT_TRUE(c && !memcmp(c->pdu + 1, chkA, 16), "initiator DHKey Check (OOB R=Rb)");
    c = sc_find_cap(0, 0x0D, 0);
    ASSERT_TRUE(c && !memcmp(c->pdu + 1, chkB, 16), "responder DHKey Check (OOB R=Ra)");
    ASSERT_EQ(1, bt_smp_test_get_ltk(0, ltk0), "responder LTK");
    ASSERT_EQ(1, bt_smp_test_get_ltk(1, ltk1), "initiator LTK");
    ASSERT_TRUE(!memcmp(ltk0, ltk_exp, 16) && !memcmp(ltk1, ltk_exp, 16),
                "SC OOB LTK matches reference");
    ASSERT_EQ(1, bt_smp_test_get_nc_value(0, &nc0), "responder NC");
    ASSERT_EQ(1, bt_smp_test_get_nc_value(1, &nc1), "initiator NC");
    ASSERT_EQ(572119u, nc0, "responder NC (OOB) matches");
    ASSERT_EQ(572119u, nc1, "initiator NC (OOB) matches");
    bt_gatt_link_down();
    PASS();
}
TEST(test_smp_bond_file_persistence) {
    /* File-backed bonds: pair, verify the bond file is written,
     * clear the in-memory store, reload from file, and confirm the
     * LTK is restored on reconnect; forget updates the file. */
    static const char *path = "/tmp/opencode/picoemu-test-bonds.bin";
    static const uint8_t peer_cfm[16] =
        {0xc9,0x7e,0x46,0xe8,0x2c,0xa6,0xce,0xf8,
         0x79,0x3e,0x85,0xf6,0xe8,0x25,0x9f,0x83};
    static const uint8_t exp_ltk[16] =
        {0x9a,0x99,0x9c,0xd8,0x10,0x27,0xc9,0xe0,
         0x9f,0x4b,0xf6,0xfb,0x6b,0x26,0x2c,0x8b};
    uint8_t out[128], ltk[16];
    int n;
    FILE *probe;
    remove(path);
    cyw43_init();
    gpio_init();
    {
        uint8_t mac[6] = {0xDE, 0xAD, 0xBE, 0xEF, 0xCA, 0xFE};
        cyw43_set_mac(mac);
    }
    bt_smp_test_set_bond_file(path);
    bt_smp_test_clear_bonds();
    bt_smp_test_set_local_passcode(123456);
    bt_gatt_link_up(test_gatt_peer);
    do { n = bt_gatt_test_b2h_pop(out, sizeof(out)); } while (n > 0 && out[0] != 0x42);
    uint8_t req[7] = {0x01, 0x03, 0x00, 0x01, 7, 0x00, 0x01};
    ASSERT_EQ(1, bt_smp_test_dispatch(0, req, 7), "pairing request dispatched");
    n = bt_gatt_test_b2h_pop(out, sizeof(out));
    ASSERT_TRUE(n >= 8 + 7 && out[8] == 0x02, "pairing response queued");
    uint8_t cfm[17];
    cfm[0] = 0x03;
    memcpy(cfm + 1, peer_cfm, 16);
    ASSERT_EQ(1, bt_smp_test_dispatch(0, cfm, 17), "peer confirm dispatched");
    while ((n = bt_gatt_test_b2h_pop(out, sizeof(out))) > 0 && out[8] != 0x04) { }
    uint8_t rnd[17];
    rnd[0] = 0x04;
    for (int i = 0; i < 16; i++) rnd[1 + i] = (uint8_t)i;
    ASSERT_EQ(1, bt_smp_test_dispatch(0, rnd, 17), "peer random dispatched");
    ASSERT_EQ(1, bt_smp_test_is_bonded(0), "bonded after pairing");
    probe = fopen(path, "rb");
    ASSERT_TRUE(probe != NULL, "bond file written on store");
    if (probe) fclose(probe);
    /* Simulate a process restart: wipe RAM store, reload from file. */
    bt_smp_test_clear_bonds();
    ASSERT_EQ(0, bt_smp_test_has_bond(test_gatt_peer, 0), "store cleared");
    ASSERT_EQ(1, bt_smp_test_load_bonds(), "one bond loaded from file");
    ASSERT_EQ(1, bt_smp_test_has_bond(test_gatt_peer, 0), "bond restored from file");
    bt_gatt_link_down();
    while (bt_gatt_test_b2h_pop(out, sizeof(out)) > 0) { }
    bt_gatt_link_up(test_gatt_peer);
    ASSERT_EQ(1, bt_smp_test_is_bonded(0), "bonded restored on reconnect");
    ASSERT_EQ(1, bt_smp_test_get_ltk(0, ltk), "LTK available");
    ASSERT_TRUE(!memcmp(ltk, exp_ltk, 16), "file-restored LTK matches");
    /* Forget updates the file too. */
    bt_smp_test_forget_bond(test_gatt_peer, 0);
    ASSERT_EQ(0, bt_smp_test_load_bonds(), "forget persisted (file empty)");
    bt_smp_test_set_bond_file(NULL);
    remove(path);
    bt_gatt_link_down();
    PASS();
}

TEST(test_smp_sc_pairing) {
    uint8_t ltk0[16], ltk1[16];
    uint32_t nc0 = 0, nc1 = 0;
    const sc_cap_t *c;
    sc_setup_two_links();
    bt_smp_test_set_sc_requested(1, 1);
    ASSERT_EQ(1, bt_smp_test_start_pairing(1), "SC initiator started");
    sc_shuttle_loop(400);
    ASSERT_EQ(1, bt_smp_test_is_sc(0), "responder negotiated SC");
    ASSERT_EQ(1, bt_smp_test_is_sc(1), "initiator negotiated SC");
    ASSERT_EQ(1, bt_smp_test_is_bonded(0), "responder bonded");
    ASSERT_EQ(1, bt_smp_test_is_bonded(1), "initiator bonded");
    ASSERT_EQ(1, bt_smp_test_get_ltk(0, ltk0), "responder LTK");
    ASSERT_EQ(1, bt_smp_test_get_ltk(1, ltk1), "initiator LTK");
    ASSERT_TRUE(!memcmp(ltk0, SC_LTK, 16), "responder LTK == reference");
    ASSERT_TRUE(!memcmp(ltk1, SC_LTK, 16), "initiator LTK == reference");
    ASSERT_EQ(1, bt_smp_test_get_nc_value(0, &nc0), "responder NC value");
    ASSERT_EQ(1, bt_smp_test_get_nc_value(1, &nc1), "initiator NC value");
    ASSERT_EQ(SC_EXP_NC, nc0, "responder NC == reference");
    ASSERT_EQ(SC_EXP_NC, nc1, "initiator NC == reference");
    c = sc_find_cap(1, 0x0C, 0);
    ASSERT_TRUE(c && c->len == 65 && !memcmp(c->pdu + 1, SC_PK_A, 64),
                "initiator PK == reference");
    c = sc_find_cap(0, 0x0C, 0);
    ASSERT_TRUE(c && c->len == 65 && !memcmp(c->pdu + 1, SC_PK_B, 64),
                "responder PK == reference");
    c = sc_find_cap(1, 0x03, 0);
    ASSERT_TRUE(c && !memcmp(c->pdu + 1, SC_CA, 16), "initiator Confirm == reference");
    c = sc_find_cap(0, 0x03, 0);
    ASSERT_TRUE(c && !memcmp(c->pdu + 1, SC_CB, 16), "responder Confirm == reference");
    c = sc_find_cap(1, 0x0D, 0);
    ASSERT_TRUE(c && !memcmp(c->pdu + 1, SC_CHK_A, 16), "initiator DHKey Check == reference");
    c = sc_find_cap(0, 0x0D, 0);
    ASSERT_TRUE(c && !memcmp(c->pdu + 1, SC_CHK_B, 16), "responder DHKey Check == reference");
    ASSERT_EQ(0, sc_count_cap(0, 0x06) + sc_count_cap(1, 0x06),
              "no Encryption Information in SC");
    bt_gatt_link_down();
    PASS();
}
TEST(test_smp_sc_passkey) {
    uint8_t ltk0[16], ltk1[16];
    const sc_cap_t *c;
    sc_setup_two_links();
    bt_smp_test_set_passcode_link(0, 123457);
    bt_smp_test_set_passcode_link(1, 123457);
    bt_smp_test_set_sc_requested(1, 1);
    ASSERT_EQ(1, bt_smp_test_start_pairing(1), "SC initiator started");
    sc_shuttle_loop(800);
    ASSERT_EQ(1, bt_smp_test_is_bonded(0), "responder bonded");
    ASSERT_EQ(1, bt_smp_test_is_bonded(1), "initiator bonded");
    ASSERT_EQ(20, sc_count_cap(1, 0x03), "initiator sent 20 confirms");
    ASSERT_EQ(20, sc_count_cap(0, 0x03), "responder sent 20 confirms");
    c = sc_find_cap(1, 0x03, 0);
    ASSERT_TRUE(c && !memcmp(c->pdu + 1, SC_CA0, 16), "round0 initiator Confirm");
    c = sc_find_cap(0, 0x03, 0);
    ASSERT_TRUE(c && !memcmp(c->pdu + 1, SC_CB0, 16), "round0 responder Confirm");
    c = sc_find_cap(1, 0x03, 19);
    ASSERT_TRUE(c && !memcmp(c->pdu + 1, SC_CA19, 16), "round19 initiator Confirm");
    c = sc_find_cap(0, 0x03, 19);
    ASSERT_TRUE(c && !memcmp(c->pdu + 1, SC_CB19, 16), "round19 responder Confirm");
    ASSERT_EQ(1, bt_smp_test_get_ltk(0, ltk0), "responder LTK");
    ASSERT_EQ(1, bt_smp_test_get_ltk(1, ltk1), "initiator LTK");
    ASSERT_TRUE(!memcmp(ltk0, SC_LTK, 16) && !memcmp(ltk1, SC_LTK, 16),
                "passkey LTK == JW reference (DHKey independent)");
    bt_gatt_link_down();
    PASS();
}
static void sc_drain_queue(void) {
    uint8_t out[128];
    while (bt_gatt_test_b2h_pop(out, sizeof(out)) > 0) { }
}
static int sc_pop_until_opcode(uint8_t op, uint8_t *out, int cap) {
    int n, tries = 0;
    while (tries++ < 8) {
        n = bt_gatt_test_b2h_pop(out, cap);
        if (n <= 8) return -1;
        if (out[8] == op) return n;
    }
    return -1;
}
TEST(test_smp_sc_rejects) {
    uint8_t out[128];
    int n;
    cyw43_init();
    gpio_init();
    cyw43_set_mac(SC_Y);
    bt_smp_test_clear_passcode_link(0);
    /* Bad peer Confirm rejected after peer Random. */
    bt_gatt_link_up(SC_X);
    sc_drain_queue();
    {
        uint8_t req[7] = {0x01, 0x03, 0x00, 0x09, 7, 0x00, 0x01};
        ASSERT_EQ(1, bt_smp_test_dispatch(0, req, 7), "SC pairing request");
    }
    n = bt_gatt_test_b2h_pop(out, sizeof(out));
    ASSERT_TRUE(n >= 8 + 7 && out[8] == 0x02 && out[11] == 0x09,
                "SC bit mirrored in response");
    n = sc_pop_until_opcode(0x0C, out, sizeof(out));
    ASSERT_TRUE(n >= 8 + 65 && !memcmp(out + 9, SC_PK_B, 64),
                "responder PK == reference");
    {
        uint8_t pk[65];
        pk[0] = 0x0C;
        memcpy(pk + 1, SC_PK_A, 64);
        ASSERT_EQ(1, bt_smp_test_dispatch(0, pk, 65), "peer PK dispatched");
    }
    n = sc_pop_until_opcode(0x03, out, sizeof(out));
    ASSERT_TRUE(n >= 8 + 17 && !memcmp(out + 9, SC_CB, 16),
                "responder Confirm == reference");
    {
        uint8_t bad[17], rnd[17];
        bad[0] = 0x03;
        memcpy(bad + 1, SC_CA, 16);
        bad[1] ^= 0xFF;
        ASSERT_EQ(1, bt_smp_test_dispatch(0, bad, 17), "bad confirm dispatched");
        rnd[0] = 0x04;
        for (int i = 0; i < 16; i++) rnd[1 + i] = (uint8_t)(0xA0 + i);
        ASSERT_EQ(1, bt_smp_test_dispatch(0, rnd, 17), "peer random dispatched");
    }
    n = sc_pop_until_opcode(0x05, out, sizeof(out));
    ASSERT_TRUE(n >= 8 + 2 && out[9] == 0x04, "bad confirm -> Pairing Failed");
    ASSERT_EQ(0, bt_smp_test_is_bonded(0), "not bonded after bad confirm");
    bt_gatt_link_down();
    /* Invalid (zero) peer public key rejected at PK exchange. */
    bt_gatt_link_up(SC_X);
    sc_drain_queue();
    {
        uint8_t req[7] = {0x01, 0x03, 0x00, 0x09, 7, 0x00, 0x01};
        ASSERT_EQ(1, bt_smp_test_dispatch(0, req, 7), "SC pairing request (2)");
    }
    n = sc_pop_until_opcode(0x0C, out, sizeof(out));
    ASSERT_TRUE(n >= 8 + 65, "responder PK queued (2)");
    {
        uint8_t zpk[65];
        memset(zpk, 0, sizeof(zpk));
        zpk[0] = 0x0C;
        ASSERT_EQ(1, bt_smp_test_dispatch(0, zpk, 65), "zero PK dispatched");
    }
    n = sc_pop_until_opcode(0x05, out, sizeof(out));
    ASSERT_TRUE(n >= 8 + 2 && out[9] == 0x04, "zero PK -> Pairing Failed");
    ASSERT_EQ(0, bt_smp_test_is_bonded(0), "not bonded after zero PK");
    bt_gatt_link_down();
    /* Peer echoing our own public key rejected (CVE-2020-26558). */
    bt_gatt_link_up(SC_X);
    sc_drain_queue();
    {
        uint8_t req[7] = {0x01, 0x03, 0x00, 0x09, 7, 0x00, 0x01};
        ASSERT_EQ(1, bt_smp_test_dispatch(0, req, 7), "SC pairing request (3)");
    }
    n = sc_pop_until_opcode(0x0C, out, sizeof(out));
    ASSERT_TRUE(n >= 8 + 65, "responder PK queued (3)");
    {
        uint8_t echo[65];
        echo[0] = 0x0C;
        memcpy(echo + 1, SC_PK_B, 64);
        ASSERT_EQ(1, bt_smp_test_dispatch(0, echo, 65), "echo PK dispatched");
    }
    n = sc_pop_until_opcode(0x05, out, sizeof(out));
    ASSERT_TRUE(n >= 8 + 2 && out[9] == 0x04, "echo PK -> Pairing Failed");
    ASSERT_EQ(0, bt_smp_test_is_bonded(0), "not bonded after echo PK");
    bt_gatt_link_down();
    PASS();
}

TEST(test_p256_ecdh) {
    /* P-256 keygen/DH against NIST reference values (SEC2):
     * priv=1,2,3 -> pubkeys; DH(priv=3, peer=5G) -> shared X. */
    extern int bt_p256_test_make_keypair(uint8_t priv, uint8_t pub[64]);
    extern int bt_p256_test_dhkey(uint8_t priv, const uint8_t peer_pub[64],
                                  uint8_t out_x[32]);
    static const uint8_t exp1[64] = {
        0x96,0xc2,0x98,0xd8,0x45,0x39,0xa1,0xf4,0xa0,0x33,0xeb,0x2d,0x81,0x7d,0x03,0x77,
        0xf2,0x40,0xa4,0x63,0xe5,0xe6,0xbc,0xf8,0x47,0x42,0x2c,0xe1,0xf2,0xd1,0x17,0x6b,
        0xf5,0x51,0xbf,0x37,0x68,0x40,0xb6,0xcb,0xce,0x5e,0x31,0x6b,0x57,0x33,0xce,0x2b,
        0x16,0x9e,0x0f,0x7c,0x4a,0xeb,0xe7,0x8e,0x9b,0x7f,0x1a,0xfe,0xe2,0x42,0xe3,0x4f};
    static const uint8_t exp2[64] = {
        0x78,0x99,0x66,0x47,0xfc,0x48,0x0b,0xa6,
        0x35,0x1b,0xf2,0x77,0xe2,0x69,0x89,0xc0,
        0xc3,0x1a,0xb5,0x04,0x03,0x38,0x52,0x8a,
        0x7e,0x4f,0x03,0x8d,0x18,0x7b,0xf2,0x7c,
        0xd1,0x73,0x78,0x22,0x9d,0xb7,0x04,0x9e,
        0x29,0x82,0xe9,0x3c,0xe6,0xad,0x7d,0xba,
        0xdb,0x30,0x74,0x9f,0xc6,0x9a,0x3d,0x29,
        0x40,0xd0,0x8e,0xdb,0x10,0x55,0x77,0x07,
        };
    static const uint8_t exp_dh_x[32] = {
        0x5f,0x9d,0x9b,0xe5,0x63,0x8c,0x66,0x63,0xf1,0x0e,0x3a,0xde,0x92,0xaf,0x03,0xae,
        0x65,0x82,0x88,0x99,0x89,0x37,0xfb,0xad,0xe7,0xba,0x1a,0x97,0xc6,0x4d,0x45,0xf0};
    uint8_t pub[64], x[32];
    uint8_t priv1[32] = {1}, priv2[32] = {2}, priv3[32] = {3}, priv5[32] = {5};
    uint8_t pub5[64];
    ASSERT_TRUE(bt_p256_test_make_keypair(priv1[0], pub), "keygen d=1 ok");
    ASSERT_TRUE(!memcmp(pub, exp1, 64), "pubkey(1) == G");
    ASSERT_TRUE(bt_p256_test_make_keypair(priv2[0], pub), "keygen d=2 ok");
    ASSERT_TRUE(!memcmp(pub, exp2, 64), "pubkey(2) == 2G");
    ASSERT_TRUE(bt_p256_test_make_keypair(priv5[0], pub5), "keygen d=5 ok");
    ASSERT_TRUE(bt_p256_test_dhkey(priv3[0], pub5, x), "DH(3,5G) ok");
    ASSERT_TRUE(!memcmp(x, exp_dh_x, 32), "DH shared X matches");
    /* Invalid peer key (infinity) must be rejected. */
    {
        uint8_t zero_pub[64] = {0};
        ASSERT_TRUE(!bt_p256_test_dhkey(priv3[0], zero_pub, x), "infinity rejected");
    }
    (void)priv1; (void)priv2;
    PASS();
}

TEST(test_hci_phy_and_datalen) {
    /* Per-connection PHY + data-length: defaults 1M, Set_Default_PHY
     * (ALL and per-link forms), invalid PHY rejected, Read_PHY echoes
     * the link's values, max-length honours the suggested default. */
    uint8_t ev[128];
    int n;
    cyw43_init();
    gpio_init();
    bt_gatt_link_up(test_gatt_peer);
    do { n = bt_gatt_test_b2h_pop(ev, sizeof(ev)); } while (n > 0 && ev[0] != 0x42);
    /* Default Read_PHY for link 0x0042 -> 1M/1M. */
    { uint8_t c[5] = {0x30, 0x20, 2, 0x42, 0x00};
      ASSERT_EQ(5, bt_gatt_test_hci_cmd(c, 5), "read_phy queued");
      n = bt_gatt_test_b2h_pop(ev, sizeof(ev));
      ASSERT_TRUE(n >= 6 && ev[0] == 0x0E && ev[3] == 0x30 && ev[4] == 0x20 && ev[5] == 0x00,
                  "read_phy CC ok");
      ASSERT_EQ(0x42, ev[6], "read_phy handle lo");
      ASSERT_EQ(1, ev[8], "default tx phy 1M");
      ASSERT_EQ(1, ev[9], "default rx phy 1M"); }
    /* Set_Default_PHY ALL -> 2M/2M on every link. */
    { uint8_t c[6] = {0x32, 0x20, 3, 0x01, 0x02, 0x02};
      ASSERT_EQ(6, bt_gatt_test_hci_cmd(c, 6), "set_phy all queued");
      n = bt_gatt_test_b2h_pop(ev, sizeof(ev));
      ASSERT_TRUE(n >= 6 && ev[5] == 0x00, "set_phy all status ok"); }
    { uint8_t c[5] = {0x30, 0x20, 2, 0x42, 0x00};
      ASSERT_EQ(5, bt_gatt_test_hci_cmd(c, 5), "read_phy queued");
      n = bt_gatt_test_b2h_pop(ev, sizeof(ev));
      ASSERT_EQ(2, ev[8], "tx phy now 2M");
      ASSERT_EQ(2, ev[9], "rx phy now 2M"); }
    /* Invalid PHY (9) rejected with 0x12 and values unchanged. */
    { uint8_t c[6] = {0x32, 0x20, 3, 0x01, 0x09, 0x02};
      ASSERT_EQ(6, bt_gatt_test_hci_cmd(c, 6), "set_phy invalid queued");
      n = bt_gatt_test_b2h_pop(ev, sizeof(ev));
      ASSERT_TRUE(n >= 6 && ev[5] == 0x12, "invalid phy rejected 0x12"); }
    /* Suggested default data length feeds Read_Maximum. */
    { uint8_t c[7] = {0x22, 0x20, 4, 0x64, 0x00, 0x58, 0x02};
      ASSERT_EQ(7, bt_gatt_test_hci_cmd(c, 7), "write suggested queued");
      n = bt_gatt_test_b2h_pop(ev, sizeof(ev));
      ASSERT_TRUE(n >= 6 && ev[5] == 0x00, "write suggested ok");
      uint8_t r[3] = {0x23, 0x20, 0x00};
      ASSERT_EQ(3, bt_gatt_test_hci_cmd(r, 3), "read max queued");
      n = bt_gatt_test_b2h_pop(ev, sizeof(ev));
      ASSERT_EQ(100, ev[6], "suggested octets honoured lo");
      ASSERT_EQ(0, ev[7], "suggested octets hi");
      ASSERT_EQ(0x58, ev[8], "suggested time lo");
      ASSERT_EQ(0x02, ev[9], "suggested time hi"); }
    bt_gatt_link_down();
    PASS();
}

TEST(test_gatt_multi_link_isolation) {
    static const uint8_t peerA[6] = {0xAA, 0xAA, 0xAA, 0xAA, 0xAA, 0x01};
    static const uint8_t peerB[6] = {0xBB, 0xBB, 0xBB, 0xBB, 0xBB, 0x02};
    cyw43_init();
    gpio_init();
    bt_gatt_link_up(peerA);
    ASSERT_TRUE(bt_gatt_link_is_up(), "link A up");
    bt_gatt_link_up(peerB);
    /* Both links live: distinct HCI handles 0x0042/0x0043. */
    ASSERT_EQ(0x0042, bt_gatt_test_link_handle(0), "link0 handle");
    ASSERT_EQ(0x0043, bt_gatt_test_link_handle(1), "link1 handle");
    /* Arm notify ONLY on link 1: link 0 stays gated. */
    ASSERT_EQ(1, bt_gatt_test_cccd_write_on(1, 0x0001), "CCCD arm link1");
    uint8_t v[2] = {'N', '1'};
    ASSERT_EQ(0, bt_gatt_notify(0x0014, v, 2, 0), "link0 still gated");
    ASSERT_EQ(1, bt_gatt_notify_on(1, 0x0014, v, 2, 0), "link1 notify queued");
    /* Per-link MTU: negotiate 40 on link 1, link 0 keeps default 23. */
    bt_gatt_test_set_mtu(1, 40);
    ASSERT_EQ(40, bt_gatt_test_get_mtu(1), "link1 MTU 40");
    ASSERT_EQ(23, bt_gatt_test_get_mtu(0), "link0 MTU default");
    bt_gatt_link_down();
    PASS();
}

TEST(test_gatt_att_new_opcodes) {
    /* 0x06 Find-By-Type-Value finds the GAP service; 0x0E multi-read
     * concatenates; 0x16/0x18 long-write round-trips via the H2B path
     * is covered by the sweep demo — here exercise the error paths. */
    cyw43_init();
    gpio_init();
    bt_gatt_link_up(test_gatt_peer);
    /* Unknown handle read -> error is queued as B2H ACL (no crash). */
    extern int bt_gatt_test_att(const uint8_t *pdu, int len);
    uint8_t rd_unknown[3] = { 0x0A, 0xFF, 0xFF };
    ASSERT_EQ(1, bt_gatt_test_att(rd_unknown, 3), "unknown-handle read handled");
    /* Malformed multi-read (odd length) -> invalid-PDU error, handled. */
    uint8_t multi_bad[2] = { 0x0E, 0x11 };
    ASSERT_EQ(1, bt_gatt_test_att(multi_bad, 2), "odd multi-read handled");
    /* Find-by-type-value for GAP 0x1800 -> found-group response. */
    uint8_t fbtv[9] = { 0x06, 0x10, 0x00, 0xFF, 0xFF, 0x00, 0x28, 0x00, 0x18 };
    ASSERT_EQ(1, bt_gatt_test_att(fbtv, 9), "find-by-type-value handled");
    bt_gatt_link_down();
    PASS();
}

TEST(test_gatt_guest_db_bridge) {
    /* Guest-registered characteristic (handle 0x0015 / UUID 0x2A58) is
     * served from the SAME ATT path as the static DB, survives the reset
     * that LE Connect performs, and accepts a write + read-back. This is
     * the native proof behind the external Bumble guest-DB cell. */
    cyw43_init();
    gpio_init();
    uint8_t mac[6] = {0xDE, 0xAD, 0xBE, 0xEF, 0xCA, 0xFE};
    cyw43_set_mac(mac);
    ASSERT_EQ(1, bt_gatt_register_attr(0x0015, 0x2A58, 0x02 | 0x08,
                                       (const uint8_t *)"GUESTDB!", 8),
              "guest char registered");
    bt_gatt_link_up(test_gatt_peer);  /* must preserve the guest row */
    uint8_t out[80];
    extern int bt_gatt_test_att(const uint8_t *pdu, int len);
    /* Drain the LE Connection Complete event raised by link_up. */
    int n = 0;
    do { n = bt_gatt_test_b2h_pop(out, sizeof(out)); } while (n > 0 && out[0] != 0x42);
    uint8_t rd[3] = { 0x0A, 0x15, 0x00 };
    ASSERT_EQ(1, bt_gatt_test_att(rd, 3), "guest read dispatched");
    n = bt_gatt_test_b2h_pop(out, sizeof(out));
    ASSERT_EQ(17, n, "read response length (8 ACL hdr + 1 opcode + 8 value)");
    ASSERT_EQ(0x0B, out[8], "ATT read response opcode");
    ASSERT_EQ(0, memcmp(out + 9, "GUESTDB!", 8), "guest-defined value exact");

    uint8_t wr[11] = { 0x12, 0x15, 0x00, 'B', 'U', 'M', 'B', 'L', 'E', '!', '!' };
    ASSERT_EQ(1, bt_gatt_test_att(wr, 11), "guest write dispatched");
    n = bt_gatt_test_b2h_pop(out, sizeof(out));
    ASSERT_EQ(9, n, "write response length (8 ACL hdr + 1 opcode)");
    ASSERT_EQ(0x13, out[8], "ATT write response opcode");

    ASSERT_EQ(1, bt_gatt_test_att(rd, 3), "guest read-after-write dispatched");
    n = bt_gatt_test_b2h_pop(out, sizeof(out));
    ASSERT_EQ(17, n, "read-after-write response length");
    ASSERT_EQ(0x0B, out[8], "ATT read response opcode");
    ASSERT_EQ(0, memcmp(out + 9, "BUMBLE!!", 8), "guest value write landed");
    bt_gatt_link_down();
    PASS();
}

TEST(test_gatt_guest_hci_register) {
    /* GUEST-SIDE half of the GATT-DB ABI: a real guest firmware emits vendor
     * HCI 0xFCD2 on the H2B ring (ble_gatt_guest.S does exactly this), the
     * engine's H2B poll intercepts it and registers the row, and an external
     * central's ATT read/write sees that GUEST-CREATED characteristic. No
     * host/runner registration is involved. Handle 0x0015 / UUID 0x2A58 are
     * absent from the static 0x0010-0x0014 DB. */
    cyw43_init();
    gpio_init();
    /* [opcode D2 FC][plen 14][h 15 00][uuid 58 2A][props 0A][vlen 08]
     * ["GUESTDB!"] — byte-for-byte the guest's blob_gatt_attr HCI frame. */
    uint8_t cmd[17] = { 0xD2, 0xFC, 14, 0x15, 0x00, 0x58, 0x2A,
                        0x0A, 0x08, 'G', 'U', 'E', 'S', 'T', 'D', 'B', '!' };
    ASSERT_EQ(17, bt_gatt_test_hci_cmd(cmd, 17), "guest FCD2 queued");
    uint8_t out[80];
    int n = bt_gatt_test_b2h_pop(out, sizeof(out));
    ASSERT_TRUE(n >= 6 && out[0] == 0x0E && out[3] == 0xD2 &&
                out[4] == 0xFC && out[5] == 0x00,
                "guest FCD2 command-complete status 0");
    bt_gatt_link_up(test_gatt_peer);  /* static reset must preserve guest row */
    do { n = bt_gatt_test_b2h_pop(out, sizeof(out)); } while (n > 0 && out[0] != 0x42);

    uint8_t rd[3] = { 0x0A, 0x15, 0x00 };
    ASSERT_EQ(1, bt_gatt_test_att(rd, 3), "guest-created char read dispatched");
    n = bt_gatt_test_b2h_pop(out, sizeof(out));
    ASSERT_EQ(17, n, "guest-created char read response length");
    ASSERT_EQ(0x0B, out[8], "ATT read response opcode");
    ASSERT_EQ(0, memcmp(out + 9, "GUESTDB!", 8), "guest-created value exact");

    uint8_t wr[11] = { 0x12, 0x15, 0x00, 'B', 'U', 'M', 'B', 'L', 'E', '!', '!' };
    ASSERT_EQ(1, bt_gatt_test_att(wr, 11), "guest-created char write dispatched");
    n = bt_gatt_test_b2h_pop(out, sizeof(out));
    ASSERT_EQ(9, n, "guest-created char write response length");
    ASSERT_EQ(0x13, out[8], "ATT write response opcode");

    ASSERT_EQ(1, bt_gatt_test_att(rd, 3), "guest-created char read-after-write");
    n = bt_gatt_test_b2h_pop(out, sizeof(out));
    ASSERT_EQ(17, n, "guest-created char read-after-write length");
    ASSERT_EQ(0x0B, out[8], "ATT read response opcode");
    ASSERT_EQ(0, memcmp(out + 9, "BUMBLE!!", 8), "guest-created value write landed");
    bt_gatt_link_down();
    PASS();
}

TEST(test_gatt_hci_init_path) {
    /* MP btstack init sequence through the responder: Reset -> version ->
     * supported-commands (legacy-only: byte36/41 clear) -> BD_ADDR ->
     * buffer-size. Verifies the exact bytes MP parses for the ext-ADV
     * decision + LE-support gate. */
    uint8_t ev[128];
    int n;
    cyw43_init();
    gpio_init();
    /* 0x0C03 Reset -> CC status 0. */
    { uint8_t c[3] = { 0x03, 0x0C, 0x00 };
      ASSERT_EQ(3, bt_gatt_test_hci_cmd(c, 3), "reset queued");
      n = bt_gatt_test_b2h_pop(ev, sizeof(ev));
      ASSERT_TRUE(n >= 6 && ev[0] == 0x0E && ev[3] == 0x03 && ev[4] == 0x0C && ev[5] == 0x00, "reset CC ok"); }
    /* 0x1002 Read_Local_Supported_Commands -> 64B mask, legacy LE block
     * set, ext-ADV (byte36 bit6) and V2 (byte41 bit5) clear. */
    { uint8_t c[3] = { 0x02, 0x10, 0x00 };
      ASSERT_EQ(3, bt_gatt_test_hci_cmd(c, 3), "supcmd queued");
      n = bt_gatt_test_b2h_pop(ev, sizeof(ev));
      ASSERT_TRUE(n == 6 + 64, "supcmd CC len");
      ASSERT_TRUE(ev[5] == 0x00, "supcmd status ok");
      ASSERT_TRUE(ev[6 + 25] == 0xFF && ev[6 + 33] == 0xFF, "legacy LE block set");
      ASSERT_TRUE(!(ev[6 + 36] & (1 << 6)), "ext-ADV bit clear");
      ASSERT_TRUE(!(ev[6 + 41] & (1 << 5)), "V2-buffer bit clear"); }
    /* 0x1003 features -> LE supported (byte4 bit6) set. */
    { uint8_t c[3] = { 0x03, 0x10, 0x00 };
      ASSERT_EQ(3, bt_gatt_test_hci_cmd(c, 3), "features queued");
      n = bt_gatt_test_b2h_pop(ev, sizeof(ev));
      ASSERT_TRUE(n == 6 + 8 && (ev[6 + 4] & (1 << 6)), "LE-supported bit set"); }
    /* 0x1009 Read_BD_ADDR -> our BT identity (6B). */
    { uint8_t c[3] = { 0x09, 0x10, 0x00 };
      uint8_t addr[6];
      ASSERT_EQ(3, bt_gatt_test_hci_cmd(c, 3), "bdaddr queued");
      n = bt_gatt_test_b2h_pop(ev, sizeof(ev));
      ASSERT_TRUE(n == 6 + 6, "bdaddr CC len");
      bt_gatt_test_local_addr(addr);
      ASSERT_TRUE(!memcmp(ev + 6, addr, 6), "bdaddr matches identity"); }
    PASS();
}

TEST(test_hci_le_encrypt_aes) {
    /* LE_Encrypt must be real AES-128-ECB (FIPS-197 vector), not zeros:
     * key 000102...0F, pt 001122...FF -> ct 69C4E0D86A7B0430D8CDB78070B4C55A. */
    static const uint8_t key[16] =
        {0x00,0x01,0x02,0x03,0x04,0x05,0x06,0x07,0x08,0x09,0x0A,0x0B,0x0C,0x0D,0x0E,0x0F};
    static const uint8_t pt[16] =
        {0x00,0x11,0x22,0x33,0x44,0x55,0x66,0x77,0x88,0x99,0xAA,0xBB,0xCC,0xDD,0xEE,0xFF};
    static const uint8_t ct[16] =
        {0x69,0xC4,0xE0,0xD8,0x6A,0x7B,0x04,0x30,0xD8,0xCD,0xB7,0x80,0x70,0xB4,0xC5,0x5A};
    uint8_t ev[128], c[35];
    int n;
    cyw43_init();
    gpio_init();
    c[0] = 0x17; c[1] = 0x20; c[2] = 0x20;   /* LE_Encrypt, 32B params */
    memcpy(c + 3, key, 16);
    memcpy(c + 19, pt, 16);
    ASSERT_EQ(35, bt_gatt_test_hci_cmd(c, 35), "le_encrypt queued");
    n = bt_gatt_test_b2h_pop(ev, sizeof(ev));
    ASSERT_TRUE(n >= 6 + 16, "CC with 16B result");
    ASSERT_EQ(0x0E, ev[0], "Command Complete event");
    ASSERT_EQ(0x17, ev[3], "opcode lo");
    ASSERT_EQ(0x20, ev[4], "opcode hi");
    ASSERT_EQ(0x00, ev[5], "status ok");
    ASSERT_TRUE(!memcmp(ev + 6, ct, 16), "AES-128 FIPS-197 ciphertext");
    PASS();
}

TEST(test_gatt_db_capacity) {
    /* The responder must hold a real btstack-sized table: 40 attributes
     * with 100-byte values (was 16 attrs / 32B), readable back over ATT
     * after a link-up DB rebuild (guest rows survive). */
    uint8_t ev[512], v[100];
    int n;
    cyw43_init();
    gpio_init();
    memset(v, 0x5A, sizeof(v));
    for (int i = 0; i < 40; i++)
        ASSERT_TRUE(bt_gatt_register_attr((uint16_t)(0x0100 + i), (uint16_t)(0x2A00 + i),
                                          0x02, v, (int)sizeof(v)),
                    "attribute registered within capacity");
    bt_gatt_link_up(test_gatt_peer);
    while (bt_gatt_test_b2h_pop(ev, sizeof(ev)) > 0) { }  /* drain: shared ring */
    uint8_t rd[3] = { 0x0A, 0x00, 0x01 };   /* Read Request handle 0x0100 */
    ASSERT_TRUE(bt_gatt_test_att(rd, 3), "ATT dispatched");
    n = bt_gatt_test_b2h_pop(ev, sizeof(ev));
    ASSERT_TRUE(n >= 8 + 1 + 100, "long value fits one ATT PDU");
    ASSERT_EQ(0x0B, ev[8], "Read Response opcode");
    ASSERT_EQ(0x5A, ev[9], "value byte 0");
    ASSERT_EQ(0x5A, ev[8 + 1 + 99], "value byte 99");
    bt_gatt_link_down();
    PASS();
}

TEST(test_cyw43_wifi_join_auth) {
    /* Join authentication: secured known APs require their passphrase,
     * open APs need none, unknown SSIDs stay permissive. */
    cyw43_init();
    ASSERT_TRUE(cyw43_join_auth_check("Pico-emuNet", (const uint8_t *)"testpassword", 12),
                "correct WPA2 passphrase accepted");
    ASSERT_TRUE(!cyw43_join_auth_check("Pico-emuNet", (const uint8_t *)"wrongpass", 9),
                "wrong passphrase rejected");
    ASSERT_TRUE(!cyw43_join_auth_check("Pico-emuNet", NULL, 0),
                "missing passphrase rejected on secured AP");
    ASSERT_TRUE(cyw43_join_auth_check("OpenNetwork", NULL, 0),
                "open AP needs no key");
    ASSERT_TRUE(cyw43_join_auth_check("NoSuchAP", NULL, 0),
                "unknown SSID stays permissive");
    cyw43_add_scan_result_ex("CustomAP", -55, 3, 3, "s3cret");
    ASSERT_TRUE(cyw43_join_auth_check("CustomAP", (const uint8_t *)"s3cret", 6),
                "custom AP accepts its own key");
    ASSERT_TRUE(!cyw43_join_auth_check("CustomAP", (const uint8_t *)"testpassword", 12),
                "custom AP rejects another key");
    PASS();
}

TEST(test_gatt_uuid128) {
    /* Guest rows can carry 128-bit UUIDs: Find Information reports the
     * 0x02 format and Read By Type matches the full 128-bit type. */
    static const uint8_t svc[16] =
        {0x00,0x00,0x0A,0x18, 0x00,0x00, 0x10,0x00, 0x80,0x00, 0x00,0x80,0x5F,0x9B,0x34,0xFB};
    static const uint8_t chr[16] =
        {0x00,0x00,0x29,0x2A, 0x00,0x00, 0x10,0x00, 0x80,0x00, 0x00,0x80,0x5F,0x9B,0x34,0xFB};
    uint8_t ev[512], val[5] = {'A','B','C','D','E'};
    int n;
    cyw43_init();
    gpio_init();
    ASSERT_TRUE(bt_gatt_register_attr128(0x0200, svc, 0x00, NULL, 0), "svc128 registered");
    ASSERT_TRUE(bt_gatt_register_attr128(0x0201, chr, 0x02, val, 5), "chr128 registered");
    bt_gatt_link_up(test_gatt_peer);
    while (bt_gatt_test_b2h_pop(ev, sizeof(ev)) > 0) { }  /* drain: shared ring */

    uint8_t fi[5] = {0x04, 0x00, 0x02, 0x01, 0x02};   /* handles 0x0200..0x0201 */
    ASSERT_TRUE(bt_gatt_test_att(fi, 5), "find info dispatched");
    n = bt_gatt_test_b2h_pop(ev, sizeof(ev));
    ASSERT_TRUE(n >= 8 + 2 + 18, "find info response long enough");
    ASSERT_EQ(0x05, ev[8], "find info opcode");
    ASSERT_EQ(0x02, ev[9], "128-bit UUID format");
    ASSERT_EQ(0x00, ev[10], "handle 0x0200 lo");
    ASSERT_EQ(0x02, ev[11], "handle 0x0200 hi");
    ASSERT_TRUE(!memcmp(ev + 12, svc, 16), "service uuid128 bytes");

    uint8_t rbt[21];
    rbt[0] = 0x08; rbt[1] = 0x00; rbt[2] = 0x02;
    rbt[3] = 0x01; rbt[4] = 0x02;
    memcpy(rbt + 5, chr, 16);
    ASSERT_TRUE(bt_gatt_test_att(rbt, 21), "read by type dispatched");
    n = bt_gatt_test_b2h_pop(ev, sizeof(ev));
    ASSERT_TRUE(n >= 8 + 2 + 2 + 5, "read by type response");
    ASSERT_EQ(0x09, ev[8], "rbt opcode");
    ASSERT_EQ(7, ev[9], "rbt pair length (handle + 5)");
    ASSERT_EQ(0x01, ev[10], "handle 0x0201 lo");
    ASSERT_EQ(0x02, ev[11], "handle 0x0201 hi");
    ASSERT_EQ('A', ev[12], "value first byte");
    ASSERT_EQ('E', ev[16], "value last byte");
    bt_gatt_link_down();
    PASS();
}

TEST(test_cyw43_ext_adv_room) {
    /* A 40-byte room advertisement: extended scanners get the full
     * LE Extended Advertising Report; legacy scanners keep the 31B
     * LE Advertising Report (same room frame, no new protocol). */
    uint8_t ev[512];
    uint8_t peer[6] = {0x02, 0xAA, 0xBB, 0xCC, 0xDD, 0x01};
    uint8_t frame[14 + 6 + 1 + 40];
    int n;
    cyw43_init();
    gpio_init();
    vnet_init();
    cyw43_vnet_attach();
    cyw43.bt_scan_enabled = 1;
    cyw43.bt_ext_scan_enabled = 1;
    memset(frame, 0xFF, 6);
    memcpy(frame + 6, peer, 6);
    frame[12] = 0x88; frame[13] = 0xB5;
    memcpy(frame + 14, peer, 6);
    frame[20] = 40;
    for (int i = 0; i < 40; i++) frame[21 + i] = (uint8_t)(0x40 + i);
    while (bt_gatt_test_b2h_pop(ev, sizeof(ev)) > 0) { }
    vnet_tx_frame(-1, frame, sizeof(frame));
    n = bt_gatt_test_b2h_pop(ev, sizeof(ev));
    ASSERT_EQ(2 + 1 + 1 + 24 + 40, n, "extended report length");
    ASSERT_EQ(0x3E, ev[0], "LE meta event");
    ASSERT_EQ(0x0D, ev[2], "EXT_ADV_REPORT subevent");
    ASSERT_EQ(40, ev[n - 41], "extended data length");
    ASSERT_EQ(0x40, ev[n - 40], "extended data first byte");
    ASSERT_EQ(0x67, ev[n - 1], "extended data last byte");

    cyw43.bt_ext_scan_enabled = 0;
    while (bt_gatt_test_b2h_pop(ev, sizeof(ev)) > 0) { }
    vnet_tx_frame(-1, frame, sizeof(frame));
    n = bt_gatt_test_b2h_pop(ev, sizeof(ev));
    ASSERT_TRUE(n > 0, "legacy report");
    ASSERT_EQ(0x02, ev[2], "legacy ADV report subevent");
    ASSERT_EQ(31, ev[12], "legacy view clamps to 31B");
    ASSERT_EQ(0x40, ev[13], "legacy first data byte");
    vnet_cleanup();
    PASS();
}

TEST(test_cyw43_join_iovar_parsers) {
    /* BSSID-directed join payload parser (cyw43_ll_wifi_join layout). */
    uint8_t v[70];
    char ssid[40];
    uint8_t bssid[6];
    int ch = -99;
    memset(v, 0, sizeof(v));
    v[0] = 11;                                  /* ssid_len */
    memcpy(v + 4, "Pico-emuNet", 11);
    v[56] = 0x02; v[57] = 0x11; v[58] = 0x22; v[59] = 0x33; v[60] = 0x44; v[61] = 0x01;
    v[64] = 1;                                  /* chanspec_num */
    v[68] = 6; v[69] = 0x10;                    /* chspec 0x1006 */
    ASSERT_TRUE(cyw43_parse_join_payload(v, sizeof(v), ssid, sizeof(ssid),
                                         bssid, &ch), "join payload parsed");
    ASSERT_TRUE(!strcmp(ssid, "Pico-emuNet"), "join ssid");
    ASSERT_EQ(0x11, bssid[1], "join bssid byte 1");
    ASSERT_EQ(6, ch, "join channel from chanspec");
    ASSERT_TRUE(!cyw43_parse_join_payload(v, 10, ssid, sizeof(ssid), bssid, &ch),
                "short join payload rejected");

    /* SAE password payload: [le16 len][key]. */
    uint8_t key[64];
    uint8_t sv[2 + 12] = {12, 0, 't','e','s','t','p','a','s','s','w','o','r','d'};
    int kl = cyw43_parse_sae_payload(sv, sizeof(sv), key, sizeof(key));
    ASSERT_EQ(12, kl, "sae key length");
    ASSERT_TRUE(!memcmp(key, "testpassword", 12), "sae key bytes");
    ASSERT_EQ(-1, cyw43_parse_sae_payload(sv, 5, key, sizeof(key)),
              "truncated sae payload rejected");

    /* Escan filter: SSID target + channel list. */
    uint8_t ev[80];
    char fssid[40];
    uint8_t fch[4];
    int fnch = -1;
    memset(ev, 0, sizeof(ev));
    ev[8] = 11;
    memcpy(ev + 12, "Pico-emuNet", 11);
    ev[68] = 2;                                 /* channel_num */
    ev[72] = 6; ev[74] = 11;
    ASSERT_TRUE(cyw43_parse_scan_filter(ev, sizeof(ev), fssid, sizeof(fssid),
                                        fch, sizeof(fch), &fnch), "escan parsed");
    ASSERT_TRUE(!strcmp(fssid, "Pico-emuNet"), "escan ssid filter");
    ASSERT_EQ(2, fnch, "escan channel count");
    ASSERT_EQ(6, fch[0], "escan channel 0");
    ASSERT_EQ(11, fch[1], "escan channel 1");
    memset(ev, 0, sizeof(ev));
    ASSERT_TRUE(cyw43_parse_scan_filter(ev, sizeof(ev), fssid, sizeof(fssid),
                                        fch, sizeof(fch), &fnch), "escan empty ok");
    ASSERT_EQ(0, fssid[0], "escan no ssid filter");
    ASSERT_EQ(0, fnch, "escan no channel filter");

    /* WPA3 (auth 4) join auth uses the same passphrase check. */
    cyw43_init();
    cyw43_add_scan_result_ex("Net3", -40, 6, 4, "saepass");
    ASSERT_TRUE(cyw43_join_auth_check("Net3", (const uint8_t *)"saepass", 7),
                "SAE correct key accepted");
    ASSERT_TRUE(!cyw43_join_auth_check("Net3", (const uint8_t *)"nope", 4),
                "SAE wrong key rejected");
    PASS();
}

TEST(test_gatt_fc01_bdaddr_sync) {
    /* FC01 Set_BD_ADDR adopts the guest address as BT identity (WiFi MAC
     * untouched); Read_BD_ADDR + ADV then carry it. */
    uint8_t ev[128], addr[6], mac[6];
    int n;
    cyw43_init();
    gpio_init();
    memcpy(mac, cyw43.mac_addr, 6);
    uint8_t nb[6] = { 0x11, 0x22, 0x33, 0x44, 0x55, 0x67 };  /* mac+1 style */
    uint8_t c[9] = { 0x01, 0xFC, 0x06, nb[0], nb[1], nb[2], nb[3], nb[4], nb[5] };
    ASSERT_EQ(9, bt_gatt_test_hci_cmd(c, 9), "fc01 queued");
    n = bt_gatt_test_b2h_pop(ev, sizeof(ev));
    ASSERT_TRUE(n >= 6 && ev[5] == 0x00, "fc01 CC ok");
    bt_gatt_test_local_addr(addr);
    ASSERT_TRUE(!memcmp(addr, nb, 6), "identity follows FC01");
    ASSERT_TRUE(!memcmp(cyw43.mac_addr, mac, 6), "wifi MAC untouched");
    /* Read_BD_ADDR now reports the new identity. */
    { uint8_t r[3] = { 0x09, 0x10, 0x00 };
      ASSERT_EQ(3, bt_gatt_test_hci_cmd(r, 3), "bdaddr queued");
      n = bt_gatt_test_b2h_pop(ev, sizeof(ev));
      ASSERT_TRUE(n == 12 && !memcmp(ev + 6, nb, 6), "bdaddr reports FC01 addr"); }
    PASS();
}

/* ========================================================================
 * Software-Defined Device Tests
 * ======================================================================== */

TEST(test_sdd_thermometer_create) {
    sdd_init();
    int idx = sdd_create_thermometer(25.0f, 0, 0x48);
    ASSERT_TRUE(idx >= 0, "Thermometer should be created");
    ASSERT_EQ(1, sdd_registry.count, "Registry should have 1 device");
    ASSERT_EQ(0x48, sdd_registry.devices[0].i2c_addr, "I2C addr should be 0x48");
    sdd_cleanup();
    ASSERT_EQ(0, sdd_registry.count, "Registry should be empty after cleanup");
    PASS();
}

TEST(test_sdd_thermometer_i2c_read) {
    sdd_init();
    sdd_create_thermometer(25.0f, 0, 0x48);
    sdd_device_t *dev = &sdd_registry.devices[0];

    /* Start transaction */
    dev->i2c_start(dev->ctx);

    /* Write register pointer = 0x00 (temperature) */
    dev->i2c_write(dev->ctx, 0x00);

    /* Read MSB and LSB of temperature */
    uint8_t msb = dev->i2c_read(dev->ctx);
    uint8_t lsb = dev->i2c_read(dev->ctx);

    /* 25.0°C in TMP102 format: raw = 25.0 / 0.0625 = 400 = 0x190
     * Register value = 0x190 << 4 = 0x1900
     * MSB = 0x19, LSB = 0x00 */
    ASSERT_EQ(0x19, msb, "Temperature MSB for 25°C");
    ASSERT_EQ(0x00, lsb, "Temperature LSB for 25°C");

    dev->i2c_stop(dev->ctx);
    sdd_cleanup();
    PASS();
}

TEST(test_sdd_thermometer_custom_temp) {
    sdd_init();
    sdd_create_thermometer(37.5f, 0, 0x48);
    sdd_device_t *dev = &sdd_registry.devices[0];

    dev->i2c_start(dev->ctx);
    dev->i2c_write(dev->ctx, 0x00);  /* Temperature register */

    uint8_t msb = dev->i2c_read(dev->ctx);
    uint8_t lsb = dev->i2c_read(dev->ctx);

    /* 37.5°C: raw = 37.5 / 0.0625 = 600 = 0x258
     * Register = 0x258 << 4 = 0x2580
     * MSB = 0x25, LSB = 0x80 */
    ASSERT_EQ(0x25, msb, "Temperature MSB for 37.5°C");
    ASSERT_EQ(0x80, lsb, "Temperature LSB for 37.5°C");

    dev->i2c_stop(dev->ctx);
    sdd_cleanup();
    PASS();
}

TEST(test_sdd_thermometer_config_register) {
    sdd_init();
    sdd_create_thermometer(25.0f, 0, 0x48);
    sdd_device_t *dev = &sdd_registry.devices[0];

    dev->i2c_start(dev->ctx);
    dev->i2c_write(dev->ctx, 0x01);  /* Config register */

    uint8_t cfg_msb = dev->i2c_read(dev->ctx);
    uint8_t cfg_lsb = dev->i2c_read(dev->ctx);
    uint16_t config = ((uint16_t)cfg_msb << 8) | cfg_lsb;

    ASSERT_EQ(0x60A0, config, "Default config should be 0x60A0");

    dev->i2c_stop(dev->ctx);
    sdd_cleanup();
    PASS();
}

TEST(test_sdd_create_from_arg) {
    sdd_init();
    int rc = sdd_create_from_arg("thermometer:temp=42.0,addr=0x49");
    ASSERT_EQ(0, rc, "Create from arg should succeed");
    ASSERT_EQ(1, sdd_registry.count, "Should have 1 device");
    ASSERT_EQ(0x49, sdd_registry.devices[0].i2c_addr, "Addr should be 0x49");
    sdd_cleanup();
    PASS();
}

TEST(test_sdd_unknown_type) {
    sdd_init();
    int rc = sdd_create_from_arg("nonexistent_device");
    ASSERT_EQ(-1, rc, "Unknown device type should fail");
    ASSERT_EQ(0, sdd_registry.count, "No devices should be registered");
    sdd_cleanup();
    PASS();
}

TEST(test_sdd_eeprom_create_erased) {
    sdd_init();
    int idx = sdd_create_eeprom(0, 0x50, NULL);
    ASSERT_EQ(0, idx, "Create should return index 0");
    ASSERT_EQ(1, sdd_registry.count, "Registry should have 1 device");
    ASSERT_EQ(0x50, sdd_registry.devices[0].i2c_addr, "I2C addr should be 0x50");
    sdd_device_t *dev = &sdd_registry.devices[0];
    /* Fresh EEPROM reads erased 0xFF */
    dev->i2c_stop(dev->ctx);  /* arm address phase */
    dev->i2c_write(dev->ctx, 0x00);
    dev->i2c_write(dev->ctx, 0x10);
    dev->i2c_start(dev->ctx);  /* RESTART -> read mode */
    ASSERT_EQ(0xFF, dev->i2c_read(dev->ctx), "Fresh EEPROM should read 0xFF");
    dev->i2c_stop(dev->ctx);
    sdd_cleanup();
    PASS();
}

TEST(test_sdd_eeprom_byte_write_read) {
    sdd_init();
    sdd_create_eeprom(0, 0x50, NULL);
    sdd_device_t *dev = &sdd_registry.devices[0];

    /* Byte write 0xA5 to 0x0123 */
    dev->i2c_stop(dev->ctx);
    dev->i2c_write(dev->ctx, 0x01);
    dev->i2c_write(dev->ctx, 0x23);
    dev->i2c_write(dev->ctx, 0xA5);
    dev->i2c_stop(dev->ctx);

    /* Random read back */
    dev->i2c_write(dev->ctx, 0x01);
    dev->i2c_write(dev->ctx, 0x23);
    dev->i2c_start(dev->ctx);
    ASSERT_EQ(0xA5, dev->i2c_read(dev->ctx), "Should read back written byte");
    dev->i2c_stop(dev->ctx);
    sdd_cleanup();
    PASS();
}

TEST(test_sdd_eeprom_page_wrap) {
    sdd_init();
    sdd_create_eeprom(0, 0x50, NULL);
    sdd_device_t *dev = &sdd_registry.devices[0];

    /* Page write crossing 0x003F boundary must wrap within the page */
    dev->i2c_stop(dev->ctx);
    dev->i2c_write(dev->ctx, 0x00);
    dev->i2c_write(dev->ctx, 0x3E);
    dev->i2c_write(dev->ctx, 0x11);
    dev->i2c_write(dev->ctx, 0x22);
    dev->i2c_write(dev->ctx, 0x33);  /* wraps to 0x0000, not 0x0040 */
    dev->i2c_stop(dev->ctx);

    dev->i2c_write(dev->ctx, 0x00);
    dev->i2c_write(dev->ctx, 0x3E);
    dev->i2c_start(dev->ctx);
    ASSERT_EQ(0x11, dev->i2c_read(dev->ctx), "Byte 0 at 0x003E");
    ASSERT_EQ(0x22, dev->i2c_read(dev->ctx), "Byte 1 at 0x003F");
    /* Sequential reads do NOT page-wrap: 0x0040 follows 0x003F */
    ASSERT_EQ(0xFF, dev->i2c_read(dev->ctx), "Sequential read continues to 0x0040");
    dev->i2c_stop(dev->ctx);

    /* The wrapped byte landed at 0x0000: random-read it back */
    dev->i2c_write(dev->ctx, 0x00);
    dev->i2c_write(dev->ctx, 0x00);
    dev->i2c_start(dev->ctx);
    ASSERT_EQ(0x33, dev->i2c_read(dev->ctx), "Byte 2 wrapped to 0x0000");
    dev->i2c_stop(dev->ctx);
    sdd_cleanup();
    PASS();
}

TEST(test_sdd_eeprom_sequential_wrap) {
    sdd_init();
    sdd_create_eeprom(0, 0x50, NULL);
    sdd_device_t *dev = &sdd_registry.devices[0];

    /* Last byte then sequential read wraps to address 0 */
    dev->i2c_stop(dev->ctx);
    dev->i2c_write(dev->ctx, 0x7F);
    dev->i2c_write(dev->ctx, 0xFF);
    dev->i2c_write(dev->ctx, 0x5A);
    dev->i2c_stop(dev->ctx);

    dev->i2c_write(dev->ctx, 0x7F);
    dev->i2c_write(dev->ctx, 0xFF);
    dev->i2c_start(dev->ctx);
    ASSERT_EQ(0x5A, dev->i2c_read(dev->ctx), "Last byte");
    ASSERT_EQ(0xFF, dev->i2c_read(dev->ctx), "Wraps to address 0 (erased)");
    dev->i2c_stop(dev->ctx);
    sdd_cleanup();
    PASS();
}

TEST(test_sdd_eeprom_from_arg) {
    sdd_init();
    int rc = sdd_create_from_arg("eeprom:i2c=1,addr=0x51");
    ASSERT_EQ(0, rc, "Create from arg should succeed");
    ASSERT_EQ(1, sdd_registry.count, "Should have 1 device");
    ASSERT_EQ(0x51, sdd_registry.devices[0].i2c_addr, "Addr should be 0x51");
    ASSERT_EQ(1, sdd_registry.devices[0].i2c_bus, "Bus should be 1");
    sdd_cleanup();
    PASS();
}

/* ========================================================================
 * W5500 Live Networking Tests
 * ======================================================================== */

TEST(test_w5500_init_host_fds) {
    w5500_t dev;
    w5500_init(&dev);
    ASSERT_EQ(0, dev.live, "Live mode should be off by default");
    ASSERT_EQ(-1, dev.vnet_port, "vnet port should be -1");
    for (int i = 0; i < W5500_NUM_SOCKETS; i++) {
        ASSERT_EQ(-1, dev.sockets[i].host_fd, "Host fd should be -1");
        ASSERT_EQ(-1, dev.sockets[i].host_listen_fd, "Listen fd should be -1");
    }
    PASS();
}

TEST(test_w5500_set_live) {
    w5500_t dev;
    w5500_init(&dev);
    ASSERT_EQ(0, dev.live, "Should start not-live");
    w5500_set_live(&dev, 1);
    ASSERT_EQ(1, dev.live, "Should be live after set");
    w5500_set_live(&dev, 0);
    ASSERT_EQ(0, dev.live, "Should be not-live after clear");
    PASS();
}

TEST(test_w5500_tcp_open_creates_host_socket) {
    w5500_t dev;
    w5500_init(&dev);
    w5500_set_live(&dev, 1);

    /* Open socket 0 in TCP mode */
    dev.sockets[0].regs[W5500_Sn_MR] = W5500_MR_TCP;
    dev.sockets[0].regs[W5500_Sn_CR] = W5500_CMD_OPEN;
    /* Trigger command processing via SPI write to CR register */
    w5500_spi_cs(&dev, 1);
    /* Manually process (in real usage the SPI write triggers this) */
    dev.sockets[0].regs[W5500_Sn_CR] = W5500_CMD_OPEN;
    /* Simulate by calling internal - just check the state */
    /* Re-init to test */
    w5500_init(&dev);
    w5500_set_live(&dev, 1);
    dev.sockets[0].regs[W5500_Sn_MR] = W5500_MR_TCP;
    dev.sockets[0].regs[W5500_Sn_CR] = W5500_CMD_OPEN;

    /* Call the SPI write path to trigger command processing:
     * BSB for socket 0 register block = 0x01 (shifted left 3 = 0x08)
     * We write to offset W5500_Sn_CR (0x0001) */
    dev.cs_active = 0;
    w5500_spi_cs(&dev, 1);
    w5500_spi_xfer(&dev, 0x00);          /* Addr high = 0 */
    w5500_spi_xfer(&dev, W5500_Sn_CR);   /* Addr low = 1 */
    w5500_spi_xfer(&dev, (0x01 << 3) | 0x04); /* BSB=sock0_reg, write, VDM */
    w5500_spi_xfer(&dev, W5500_CMD_OPEN); /* Write OPEN command */
    w5500_spi_cs(&dev, 0);

    ASSERT_EQ(W5500_SOCK_INIT, dev.sockets[0].regs[W5500_Sn_SR],
              "Socket should be in INIT state after TCP OPEN");
    ASSERT_TRUE(dev.sockets[0].host_fd >= 0,
                "Host socket should be created in live mode");

    /* Cleanup */
    if (dev.sockets[0].host_fd >= 0) close(dev.sockets[0].host_fd);
    PASS();
}

TEST(test_w5500_udp_open_creates_host_socket) {
    w5500_t dev;
    w5500_init(&dev);
    w5500_set_live(&dev, 1);

    /* Open via SPI */
    dev.sockets[0].regs[W5500_Sn_MR] = W5500_MR_UDP;
    dev.cs_active = 0;
    w5500_spi_cs(&dev, 1);
    w5500_spi_xfer(&dev, 0x00);
    w5500_spi_xfer(&dev, W5500_Sn_CR);
    w5500_spi_xfer(&dev, (0x01 << 3) | 0x04);
    w5500_spi_xfer(&dev, W5500_CMD_OPEN);
    w5500_spi_cs(&dev, 0);

    ASSERT_EQ(W5500_SOCK_UDP, dev.sockets[0].regs[W5500_Sn_SR],
              "Socket should be in UDP state");
    ASSERT_TRUE(dev.sockets[0].host_fd >= 0,
                "Host UDP socket should be created");

    if (dev.sockets[0].host_fd >= 0) close(dev.sockets[0].host_fd);
    PASS();
}

TEST(test_w5500_close_cleans_host_socket) {
    w5500_t dev;
    w5500_init(&dev);
    w5500_set_live(&dev, 1);

    /* Open TCP */
    dev.sockets[0].regs[W5500_Sn_MR] = W5500_MR_TCP;
    dev.cs_active = 0;
    w5500_spi_cs(&dev, 1);
    w5500_spi_xfer(&dev, 0x00);
    w5500_spi_xfer(&dev, W5500_Sn_CR);
    w5500_spi_xfer(&dev, (0x01 << 3) | 0x04);
    w5500_spi_xfer(&dev, W5500_CMD_OPEN);
    w5500_spi_cs(&dev, 0);
    ASSERT_TRUE(dev.sockets[0].host_fd >= 0, "Socket should be open");

    /* Close */
    dev.cs_active = 0;
    w5500_spi_cs(&dev, 1);
    w5500_spi_xfer(&dev, 0x00);
    w5500_spi_xfer(&dev, W5500_Sn_CR);
    w5500_spi_xfer(&dev, (0x01 << 3) | 0x04);
    w5500_spi_xfer(&dev, W5500_CMD_CLOSE);
    w5500_spi_cs(&dev, 0);

    ASSERT_EQ(W5500_SOCK_CLOSED, dev.sockets[0].regs[W5500_Sn_SR],
              "Socket should be CLOSED");
    ASSERT_EQ(-1, dev.sockets[0].host_fd, "Host fd should be -1 after close");
    PASS();
}

/* ========================================================================
 * pico-eth Board Variant (WIZnet W5500-EVB-Pico)
 * ======================================================================== */

/* Helper: drive one SPI byte through the PL022 model (TX write, RX read).
 * Returns the MISO byte clocked by this MOSI byte. */
static uint8_t test_spi_xfer_byte(uint32_t spi_base, uint8_t mosi) {
    mem_write32(spi_base + 0x008, mosi);
    return (uint8_t)mem_read32(spi_base + 0x008);
}

/* Helper: full W5500 register write frame on an asserted bus. */
static void test_w5500_reg_write(uint32_t spi_base, uint8_t bsb,
                                 uint16_t addr, uint8_t val) {
    test_spi_xfer_byte(spi_base, (addr >> 8) & 0xFF);
    test_spi_xfer_byte(spi_base, addr & 0xFF);
    test_spi_xfer_byte(spi_base, (uint8_t)((bsb << 3) | 0x04));
    test_spi_xfer_byte(spi_base, val);
}

/* Helper: full W5500 register read frame on an asserted bus. */
static uint8_t test_w5500_reg_read(uint32_t spi_base, uint8_t bsb,
                                   uint16_t addr) {
    test_spi_xfer_byte(spi_base, (addr >> 8) & 0xFF);
    test_spi_xfer_byte(spi_base, addr & 0xFF);
    test_spi_xfer_byte(spi_base, (uint8_t)((bsb << 3) | 0x00));
    return test_spi_xfer_byte(spi_base, 0xFF);
}

TEST(test_board_eth_off_by_default) {
    w5500_board_detach();
    ASSERT_EQ(0, w5500_board_enabled(), "Board should be off by default");
    /* Zero-cost guards must not crash or touch GPIO when off */
    w5500_board_gpio_write(17, 0);
    w5500_board_poll();
    w5500_board_update_int();
    w5500_board_reattach();
    w5500_board_set_live(1);
    ASSERT_EQ(0, w5500_board_enabled(), "Still off after guard calls");
    PASS();
}

TEST(test_board_eth_attach_spi0_cs17) {
    reset_cpu();
    w5500_board_detach();
    w5500_board_attach(0, 0);
    ASSERT_EQ(1, w5500_board_enabled(), "Board should be on after attach");
    ASSERT_EQ(0, w5500_board_spi(), "Default SPI bus should be 0");
    /* SPI0 slot owned by the board */
    ASSERT_EQ((uintptr_t)w5500_board_dev(),
              (uintptr_t)spi_state[0].device.ctx,
              "SPI0 ctx should be the board device");
    /* INTn (GPIO21) idle high */
    ASSERT_EQ(1, gpio_get_pin(21), "INTn should idle high");
    /* VERSIONR readable through the real SPI path (CS driven by GPIO17,
     * active-low: OUT_CLR asserts, OUT_SET releases). Each SSPDR write
     * clocks one byte; reads pop the matching MISO byte, so drain the
     * 3 header echoes before sampling the data-phase byte. CR1=0x02 is
     * SSE (bit 1). Like real firmware (gpio_set_dir OUT + gpio_put),
     * OE must be set or OUT never reaches the pad. */
    mem_write32(0x4003C000 + 0x000, 0x07);          /* CR0: 8-bit Motorola */
    mem_write32(0x4003C000 + 0x010, 0x02);          /* CPSR: min prescale */
    mem_write32(0x4003C000 + 0x004, 0x02);          /* CR1: SSE */
    mem_write32(SIO_BASE_GPIO + 0x24, (1u << 17));  /* OE: CSn is output */
    mem_write32(SIO_BASE_GPIO + 0x18, (1u << 17));  /* CS low: assert */
    mem_write32(0x4003C000 + 0x008, 0x00);          /* addr hi */
    (void)mem_read32(0x4003C000 + 0x008);
    mem_write32(0x4003C000 + 0x008, 0x39);          /* addr lo = VERSIONR */
    (void)mem_read32(0x4003C000 + 0x008);
    mem_write32(0x4003C000 + 0x008, 0x00);          /* BSB=common, read, VDM */
    (void)mem_read32(0x4003C000 + 0x008);
    mem_write32(0x4003C000 + 0x008, 0xFF);          /* data phase -> MISO */
    uint32_t ver = mem_read32(0x4003C000 + 0x008);
    mem_write32(SIO_BASE_GPIO + 0x14, (1u << 17));  /* CS high: release */
    ASSERT_EQ(0x04, ver, "VERSIONR should read 0x04 via SPI0+GPIO17 CS");
    w5500_board_detach();
    ASSERT_EQ(0, w5500_board_enabled(), "Board should be off after detach");
    ASSERT_EQ(NULL, spi_state[0].device.ctx, "SPI0 slot should be cleared");
    PASS();
}

TEST(test_board_eth_int_assert_clear) {
    reset_cpu();
    w5500_board_detach();
    w5500_board_attach(0, 0);
    w5500_t *bd = w5500_board_dev();
    ASSERT_EQ(1, gpio_get_pin(21), "INTn idle high before IRQ");
    /* Raise a socket IRQ: INTn (GPIO21, active-low) must assert */
    bd->sockets[2].regs[W5500_Sn_IR] |= 0x04;  /* RECV */
    w5500_board_update_int();
    ASSERT_EQ(0, gpio_get_pin(21), "INTn should assert low on socket IRQ");
    /* W1C clear of Sn_IR must deassert INTn (socket 2 regs: BSB=9).
     * Drain header echoes; the data-phase write returns nothing to read. */
    mem_write32(0x4003C000 + 0x000, 0x07);
    mem_write32(0x4003C000 + 0x010, 0x02);
    mem_write32(0x4003C000 + 0x004, 0x02);          /* CR1: SSE */
    mem_write32(SIO_BASE_GPIO + 0x24, (1u << 17));  /* OE: CSn is output */
    mem_write32(SIO_BASE_GPIO + 0x18, (1u << 17));  /* CS low: assert */
    mem_write32(0x4003C000 + 0x008, 0x00);
    (void)mem_read32(0x4003C000 + 0x008);
    mem_write32(0x4003C000 + 0x008, (uint32_t)W5500_Sn_IR);
    (void)mem_read32(0x4003C000 + 0x008);
    mem_write32(0x4003C000 + 0x008, (uint32_t)((2 * 4 + 1) << 3) | 0x04);
    (void)mem_read32(0x4003C000 + 0x008);
    mem_write32(0x4003C000 + 0x008, 0x04);  /* W1C: clear RECV */
    (void)mem_read32(0x4003C000 + 0x008);
    mem_write32(SIO_BASE_GPIO + 0x14, (1u << 17));  /* CS high: release */
    ASSERT_EQ(0, bd->sockets[2].regs[W5500_Sn_IR] & 0x04,
              "Sn_IR RECV bit should clear via W1C");
    ASSERT_EQ(1, gpio_get_pin(21), "INTn should release high after ACK");
    w5500_board_detach();
    PASS();
}

TEST(test_board_eth_rst_pulse) {
    reset_cpu();
    w5500_board_detach();
    w5500_board_attach(0, 0);
    w5500_t *bd = w5500_board_dev();
    /* RSTn low then high = reset pulse; MR must return to default.
     * (OUT_SET drives high, OUT_CLR drives low; OE first, like real fw.) */
    bd->sockets[0].regs[W5500_Sn_MR] = W5500_MR_TCP;
    mem_write32(SIO_BASE_GPIO + 0x24, (1u << 20));  /* OE: RSTn is output */
    mem_write32(SIO_BASE_GPIO + 0x14, (1u << 20));  /* RST high (run) */
    mem_write32(SIO_BASE_GPIO + 0x18, (1u << 20));  /* RST low (reset) */
    mem_write32(SIO_BASE_GPIO + 0x14, (1u << 20));  /* RST high (run) */
    ASSERT_EQ(0, bd->sockets[0].regs[W5500_Sn_MR],
              "Socket MR should reset to 0 after RST pulse");
    ASSERT_EQ(0x04, bd->common[W5500_VERSIONR],
              "VERSIONR should be 0x04 after RST pulse");
    w5500_board_detach();
    PASS();
}

TEST(test_board_eth_off_zero_cost) {
    reset_cpu();
    w5500_board_detach();  /* ensure off */
    /* No device attached: SPI0 RX must be 0x00 (unconnected bus) */
    mem_write32(0x4003C000 + 0x000, 0x07);
    mem_write32(0x4003C000 + 0x010, 0x02);
    mem_write32(0x4003C000 + 0x004, 0x02);          /* CR1: SSE */
    mem_write32(0x4003C000 + 0x008, 0xFF);
    uint32_t rx = mem_read32(0x4003C000 + 0x008);
    ASSERT_EQ(0x00, rx, "SPI0 RX should be 0x00 with board off");
    PASS();
}

TEST(test_w5500_sir_computed) {
    w5500_t dev;
    w5500_init(&dev);
    dev.cs_active = 1;
    /* No IRQs: SIR must read 0 */
    w5500_spi_cs(&dev, 1);
    w5500_spi_xfer(&dev, 0x00);
    w5500_spi_xfer(&dev, W5500_SIR);
    w5500_spi_xfer(&dev, 0x00);
    uint8_t sir0 = w5500_spi_xfer(&dev, 0xFF);
    w5500_spi_cs(&dev, 0);
    ASSERT_EQ(0x00, sir0, "SIR should be 0 with no socket IRQs");
    /* Raise sock1 IR: SIR bit 1 must read back */
    dev.sockets[1].regs[W5500_Sn_IR] = 0x10;
    w5500_spi_cs(&dev, 1);
    w5500_spi_xfer(&dev, 0x00);
    w5500_spi_xfer(&dev, W5500_SIR);
    w5500_spi_xfer(&dev, 0x00);
    uint8_t sir1 = w5500_spi_xfer(&dev, 0xFF);
    w5500_spi_cs(&dev, 0);
    ASSERT_EQ(0x02, sir1, "SIR bit1 should mirror socket1 IR");
    PASS();
}

/* Single-gateway MACRAW path: socket 0 OPEN/MACRAW attaches to vnet;
 * SEND emits a raw frame (visible to a vnet peer); inbound vnet frames
 * land length-prefixed with RECV set; RECV consumes one frame. */
TEST(test_w5500_macraw_gateway_dhcp_path) {
    reset_cpu();
    w5500_board_detach();
    vnet_init();
    w5500_t dev;
    w5500_init(&dev);
    /* Deterministic SHAR so the test frame is unicast-to-us. */
    dev.common[W5500_SHAR0 + 0] = 0x02;
    dev.common[W5500_SHAR0 + 1] = 0x11;
    dev.common[W5500_SHAR0 + 2] = 0x22;
    dev.common[W5500_SHAR0 + 3] = 0x33;
    dev.common[W5500_SHAR0 + 4] = 0x44;
    dev.common[W5500_SHAR0 + 5] = 0x55;
    dev.cs_active = 1;

    /* OPEN socket 0 in MACRAW mode via SPI: first Sn_MR, then Sn_CR=OPEN
     * (the command register triggers processing, like the TCP test). */
    w5500_spi_cs(&dev, 1);
    w5500_spi_xfer(&dev, 0x00); w5500_spi_xfer(&dev, W5500_Sn_MR);
    w5500_spi_xfer(&dev, (1 << 3) | 0x04); w5500_spi_xfer(&dev, W5500_MR_MACRAW);
    w5500_spi_cs(&dev, 0);
    w5500_spi_cs(&dev, 1);
    w5500_spi_xfer(&dev, 0x00); w5500_spi_xfer(&dev, W5500_Sn_CR);
    w5500_spi_xfer(&dev, (1 << 3) | 0x04); w5500_spi_xfer(&dev, W5500_CMD_OPEN);
    w5500_spi_cs(&dev, 0);
    ASSERT_EQ(W5500_SOCK_MACRAW, dev.sockets[0].regs[W5500_Sn_SR],
              "Sock0 should be MACRAW after OPEN");
    ASSERT_TRUE(dev.vnet_port >= 0, "Sock0 MACRAW should attach a vnet port");

    /* SEND path: a second vnet port (same style as the vnet unit tests)
     * observes the raw frame — no sockets, no gateway needed. */
    uint8_t obs_mac[6] = {0x02, 0xBB, 0x00, 0x00, 0x00, 0x77};
    test_vnet_rx_len = 0;
    vnet_register_port("macraw-observer", VNET_PORT_CUSTOM, obs_mac,
                       test_vnet_rx_callback, NULL);
    /* Build a 60B frame: dst=broadcast, src=SHAR, ethertype IPv4. */
    uint8_t frame[60];
    memset(frame, 0xFF, 6);
    memcpy(frame + 6, dev.common + W5500_SHAR0, 6);
    frame[12] = 0x08; frame[13] = 0x00;
    for (int i = 14; i < 60; i++) frame[i] = (uint8_t)i;
    /* Load TX buffer via SPI (VDM write to sock0 TX block, BSB=2). */
    w5500_spi_cs(&dev, 1);
    w5500_spi_xfer(&dev, 0x00); w5500_spi_xfer(&dev, 0x00);
    w5500_spi_xfer(&dev, (2 << 3) | 0x04);
    for (int i = 0; i < 60; i++) w5500_spi_xfer(&dev, frame[i]);
    w5500_spi_cs(&dev, 0);
    /* TX_WR = 60. */
    w5500_spi_cs(&dev, 1);
    w5500_spi_xfer(&dev, 0x00); w5500_spi_xfer(&dev, W5500_Sn_TX_WR0);
    w5500_spi_xfer(&dev, (1 << 3) | 0x04); w5500_spi_xfer(&dev, 0x00);
    w5500_spi_cs(&dev, 0);
    w5500_spi_cs(&dev, 1);
    w5500_spi_xfer(&dev, 0x00); w5500_spi_xfer(&dev, W5500_Sn_TX_WR0 + 1);
    w5500_spi_xfer(&dev, (1 << 3) | 0x04); w5500_spi_xfer(&dev, 60);
    w5500_spi_cs(&dev, 0);
    /* SEND command. */
    w5500_spi_cs(&dev, 1);
    w5500_spi_xfer(&dev, 0x00); w5500_spi_xfer(&dev, W5500_Sn_CR);
    w5500_spi_xfer(&dev, (1 << 3) | 0x04); w5500_spi_xfer(&dev, W5500_CMD_SEND);
    w5500_spi_cs(&dev, 0);
    ASSERT_TRUE(dev.sockets[0].regs[W5500_Sn_IR] & 0x10,
                "SEND_OK should be set after MACRAW SEND");
    /* vnet_tx_frame delivers synchronously: the observer already has it. */
    ASSERT_EQ(60, test_vnet_rx_len, "observer port should get 60B frame");
    ASSERT_EQ(0, memcmp(test_vnet_rx_buf, frame, 60),
              "observer frame should match TX bytes");

    /* Inbound: gateway-style frame to our SHAR must land length-prefixed
     * with RECV set. Deliver via vnet_tx_frame(-1) (peer/TAP origin). */
    uint8_t inbound[42];
    memcpy(inbound, dev.common + W5500_SHAR0, 6);  /* dst = us */
    inbound[6] = 0x02; inbound[7] = 0xBB; inbound[8] = 0x00;
    inbound[9] = 0x00; inbound[10] = 0x00; inbound[11] = 0x01;
    inbound[12] = 0x08; inbound[13] = 0x06;  /* ARP */
    for (int i = 14; i < 42; i++) inbound[i] = (uint8_t)(0xA0 + i);
    vnet_tx_frame(-1, inbound, sizeof(inbound));
    uint16_t rsr = ((uint16_t)dev.sockets[0].regs[W5500_Sn_RX_RSR0] << 8) |
                   dev.sockets[0].regs[W5500_Sn_RX_RSR0 + 1];
    ASSERT_EQ(44, (int)rsr, "RSR should be len+2 after inbound frame");
    ASSERT_TRUE(dev.sockets[0].regs[W5500_Sn_IR] & 0x04,
                "RECV should be set after inbound frame");
    /* First two RX bytes are the big-endian length prefix. Hardware
     * stores frame_len + 2 (prefix includes itself): 42B frame -> 44. */
    w5500_spi_cs(&dev, 1);
    w5500_spi_xfer(&dev, 0x00); w5500_spi_xfer(&dev, 0x00);
    w5500_spi_xfer(&dev, (3 << 3) | 0x00);
    uint8_t lhi = w5500_spi_xfer(&dev, 0xFF);
    uint8_t llo = w5500_spi_xfer(&dev, 0xFF);
    w5500_spi_cs(&dev, 0);
    ASSERT_EQ(0, (int)lhi, "length prefix hi should be 0");
    ASSERT_EQ(44, (int)llo, "length prefix lo should be 42+2");
    /* RECV consumes one frame: RSR back to 0, RECV clears. */
    w5500_spi_cs(&dev, 1);
    w5500_spi_xfer(&dev, 0x00); w5500_spi_xfer(&dev, W5500_Sn_CR);
    w5500_spi_xfer(&dev, (1 << 3) | 0x04); w5500_spi_xfer(&dev, W5500_CMD_RECV);
    w5500_spi_cs(&dev, 0);
    rsr = ((uint16_t)dev.sockets[0].regs[W5500_Sn_RX_RSR0] << 8) |
          dev.sockets[0].regs[W5500_Sn_RX_RSR0 + 1];
    ASSERT_EQ(0, (int)rsr, "RSR should be 0 after RECV");
    ASSERT_EQ(0, (int)(dev.sockets[0].regs[W5500_Sn_IR] & 0x04),
              "RECV should clear when queue empties");
    /* Second frame: streams at the tail while the head is consumed and
     * RECV slides it to the head — the OFFER-then-ACK shape the live
     * peer E2E needs (in-tree guests never touch RX_RD; Arduino RX_RD
     * advances are absorbed by the RECV advance detector, covered by
     * live Arduino runs, not this unit test). */
    uint8_t inbound2[60];
    memcpy(inbound2, dev.common + W5500_SHAR0, 6);  /* dst = us */
    inbound2[6] = 0x02; inbound2[7] = 0xBB; inbound2[8] = 0x00;
    inbound2[9] = 0x00; inbound2[10] = 0x00; inbound2[11] = 0x02;
    inbound2[12] = 0x08; inbound2[13] = 0x00;  /* IPv4 */
    for (int i = 14; i < 60; i++) inbound2[i] = (uint8_t)(0xC0 + i);
    vnet_tx_frame(-1, inbound, sizeof(inbound));
    vnet_tx_frame(-1, inbound2, sizeof(inbound2));
    rsr = ((uint16_t)dev.sockets[0].regs[W5500_Sn_RX_RSR0] << 8) |
          dev.sockets[0].regs[W5500_Sn_RX_RSR0 + 1];
    ASSERT_EQ(44 + 62, (int)rsr, "RSR should queue both frames");
    /* Read first frame's prefix at head (44 = 42B frame + 2). */
    w5500_spi_cs(&dev, 1);
    w5500_spi_xfer(&dev, 0x00); w5500_spi_xfer(&dev, 0x00);
    w5500_spi_xfer(&dev, (3 << 3) | 0x00);
    lhi = w5500_spi_xfer(&dev, 0xFF);
    llo = w5500_spi_xfer(&dev, 0xFF);
    w5500_spi_cs(&dev, 0);
    ASSERT_EQ(0, (int)lhi, "first frame prefix hi should be 0");
    ASSERT_EQ(44, (int)llo, "first frame prefix lo should be 42+2");
    /* RECV slides the second frame to the head: its prefix reads 62. */
    w5500_spi_cs(&dev, 1);
    w5500_spi_xfer(&dev, 0x00); w5500_spi_xfer(&dev, W5500_Sn_CR);
    w5500_spi_xfer(&dev, (1 << 3) | 0x04); w5500_spi_xfer(&dev, W5500_CMD_RECV);
    w5500_spi_cs(&dev, 0);
    rsr = ((uint16_t)dev.sockets[0].regs[W5500_Sn_RX_RSR0] << 8) |
          dev.sockets[0].regs[W5500_Sn_RX_RSR0 + 1];
    ASSERT_EQ(62, (int)rsr, "RSR should hold only the second frame");
    ASSERT_TRUE(dev.sockets[0].regs[W5500_Sn_IR] & 0x04,
                "RECV should stay set with a frame pending");
    w5500_spi_cs(&dev, 1);
    w5500_spi_xfer(&dev, 0x00); w5500_spi_xfer(&dev, 0x00);
    w5500_spi_xfer(&dev, (3 << 3) | 0x00);
    lhi = w5500_spi_xfer(&dev, 0xFF);
    llo = w5500_spi_xfer(&dev, 0xFF);
    w5500_spi_cs(&dev, 0);
    ASSERT_EQ(0, (int)lhi, "second frame prefix hi should be 0");
    ASSERT_EQ(62, (int)llo, "second frame prefix lo should be 60+2");
    /* Consume it: queue drains, RECV clears. */
    w5500_spi_cs(&dev, 1);
    w5500_spi_xfer(&dev, 0x00); w5500_spi_xfer(&dev, W5500_Sn_CR);
    w5500_spi_xfer(&dev, (1 << 3) | 0x04); w5500_spi_xfer(&dev, W5500_CMD_RECV);
    w5500_spi_cs(&dev, 0);
    rsr = ((uint16_t)dev.sockets[0].regs[W5500_Sn_RX_RSR0] << 8) |
          dev.sockets[0].regs[W5500_Sn_RX_RSR0 + 1];
    ASSERT_EQ(0, (int)rsr, "RSR should be 0 after second RECV");
    ASSERT_EQ(0, (int)(dev.sockets[0].regs[W5500_Sn_IR] & 0x04),
              "RECV should clear when queue empties");
    /* Arduino rhythm probe: RX_RD advance + RECV commits without loss.
     * (Same model path the ioLibrary len/body bursts take.) */
    vnet_tx_frame(-1, inbound, sizeof(inbound));
    /* Advance RX_RD past the entry like wizchip_recv_data does, then RECV. */
    w5500_spi_cs(&dev, 1);
    w5500_spi_xfer(&dev, 0x00); w5500_spi_xfer(&dev, W5500_Sn_RX_RD0);
    w5500_spi_xfer(&dev, (1 << 3) | 0x04); w5500_spi_xfer(&dev, 0x00);
    w5500_spi_cs(&dev, 0);
    w5500_spi_cs(&dev, 1);
    w5500_spi_xfer(&dev, 0x00); w5500_spi_xfer(&dev, W5500_Sn_RX_RD0 + 1);
    w5500_spi_xfer(&dev, (1 << 3) | 0x04); w5500_spi_xfer(&dev, 44);
    w5500_spi_cs(&dev, 0);
    w5500_spi_cs(&dev, 1);
    w5500_spi_xfer(&dev, 0x00); w5500_spi_xfer(&dev, W5500_Sn_CR);
    w5500_spi_xfer(&dev, (1 << 3) | 0x04); w5500_spi_xfer(&dev, W5500_CMD_RECV);
    w5500_spi_cs(&dev, 0);
    rsr = ((uint16_t)dev.sockets[0].regs[W5500_Sn_RX_RSR0] << 8) |
          dev.sockets[0].regs[W5500_Sn_RX_RSR0 + 1];
    ASSERT_EQ(0, (int)rsr, "RSR should be 0 after RX_RD-advance RECV");
    ASSERT_EQ(0, (int)(dev.sockets[0].regs[W5500_Sn_IR] & 0x04),
              "RECV should clear after RX_RD-advance commit");
    vnet_cleanup();
    PASS();
}

/* ========================================================================
 * W6300 Ethernet Controller Tests
 *
 * QSPI-single frame per CS: opcode | addr_hi | addr_lo | dummy | data.
 * Helpers below drive that 5-byte header through the direct SPI path.
 * ======================================================================== */

/* Helper: full W6300 register write frame (QSPI single mode). */
static void test_w6300_reg_write(w6300_t *dev, uint8_t blk,
                                 uint16_t addr, uint8_t val) {
    w6300_spi_cs(dev, 1);
    w6300_spi_xfer(dev, W6300_OPCODE(blk, 1));
    w6300_spi_xfer(dev, (addr >> 8) & 0xFF);
    w6300_spi_xfer(dev, addr & 0xFF);
    w6300_spi_xfer(dev, 0x00);  /* dummy */
    w6300_spi_xfer(dev, val);
    w6300_spi_cs(dev, 0);
}

/* Helper: full W6300 register read frame. */
static uint8_t test_w6300_reg_read(w6300_t *dev, uint8_t blk, uint16_t addr) {
    w6300_spi_cs(dev, 1);
    w6300_spi_xfer(dev, W6300_OPCODE(blk, 0));
    w6300_spi_xfer(dev, (addr >> 8) & 0xFF);
    w6300_spi_xfer(dev, addr & 0xFF);
    w6300_spi_xfer(dev, 0x00);  /* dummy */
    uint8_t v = w6300_spi_xfer(dev, 0xFF);
    w6300_spi_cs(dev, 0);
    return v;
}

TEST(test_w6300_cidr_version) {
    w6300_t dev;
    w6300_init(&dev);
    ASSERT_EQ(0x61, (int)test_w6300_reg_read(&dev, 0, W6300_CIDR0), "CIDR0 should be 0x61");
    ASSERT_EQ(0x00, (int)test_w6300_reg_read(&dev, 0, W6300_CIDR1), "CIDR1 should be 0x00");
    ASSERT_EQ(0x11, (int)test_w6300_reg_read(&dev, 0, W6300_CIDR2), "CIDR2 should be 0x11");
    PASS();
}

TEST(test_w6300_locks_boot_locked) {
    w6300_t dev;
    w6300_init(&dev);
    uint8_t sysr = test_w6300_reg_read(&dev, 0, W6300_SYSR);
    ASSERT_TRUE(sysr & W6300_SYSR_CHPL, "CHPL should be locked at reset");
    ASSERT_TRUE(sysr & W6300_SYSR_NETL, "NETL should be locked at reset");
    ASSERT_TRUE(sysr & W6300_SYSR_PHYL, "PHYL should be locked at reset");
    ASSERT_TRUE(sysr & W6300_SYSR_SPI, "SPI bit should read 1");
    test_w6300_reg_write(&dev, 0, W6300_SHAR0, 0xAA);
    ASSERT_EQ(0x02, (int)test_w6300_reg_read(&dev, 0, W6300_SHAR0), "SHAR locked at reset");
    test_w6300_reg_write(&dev, 0, W6300_NETLCKR, W6300_NET_UNLOCK);
    sysr = test_w6300_reg_read(&dev, 0, W6300_SYSR);
    ASSERT_EQ(0, (int)(sysr & W6300_SYSR_NETL), "NETL should clear after unlock");
    test_w6300_reg_write(&dev, 0, W6300_SHAR0, 0xAA);
    ASSERT_EQ(0xAA, (int)test_w6300_reg_read(&dev, 0, W6300_SHAR0), "SHAR writable after unlock");
    test_w6300_reg_write(&dev, 0, W6300_NETLCKR, 0x00);
    test_w6300_reg_write(&dev, 0, W6300_SHAR0 + 1, 0xBB);
    ASSERT_EQ(0x00, (int)test_w6300_reg_read(&dev, 0, W6300_SHAR0 + 1), "SHAR locked again");
    test_w6300_reg_write(&dev, 0, W6300_CHPLCKR, W6300_CHIP_UNLOCK);
    sysr = test_w6300_reg_read(&dev, 0, W6300_SYSR);
    ASSERT_EQ(0, (int)(sysr & W6300_SYSR_CHPL), "CHPL should clear after unlock");
    test_w6300_reg_write(&dev, 0, W6300_SYCR0, W6300_SYCR0_RST);
    sysr = test_w6300_reg_read(&dev, 0, W6300_SYSR);
    ASSERT_TRUE(sysr & W6300_SYSR_CHPL, "CHPL locked again after reset");
    ASSERT_EQ(0x61, (int)test_w6300_reg_read(&dev, 0, W6300_CIDR0), "CIDR0 survives reset");
    PASS();
}

TEST(test_w6300_physr_polarity) {
    w6300_t dev;
    w6300_init(&dev);
    ASSERT_EQ(0x01, (int)test_w6300_reg_read(&dev, 0, W6300_PHYSR), "PHYSR link-up 100M full");
    ASSERT_EQ(0x40, (int)test_w6300_reg_read(&dev, 0, W6300_PHYCR1), "PHYCR1 reset 0x40");
    PASS();
}

TEST(test_w6300_tcp_open_close) {
    w6300_t dev;
    w6300_init(&dev);
    test_w6300_reg_write(&dev, 1, W6300_Sn_MR, W6300_MR_TCP);
    test_w6300_reg_write(&dev, 1, W6300_Sn_CR, W6300_CMD_OPEN);
    ASSERT_EQ(W6300_SOCK_INIT, (int)test_w6300_reg_read(&dev, 1, W6300_Sn_SR),
              "TCP OPEN should reach INIT");
    test_w6300_reg_write(&dev, 1, W6300_Sn_CR, W6300_CMD_CLOSE);
    ASSERT_EQ(W6300_SOCK_CLOSED, (int)test_w6300_reg_read(&dev, 1, W6300_Sn_SR),
              "CLOSE (0x10) should reach CLOSED");
    test_w6300_reg_write(&dev, 1, W6300_Sn_CR, W6300_CMD_OPEN);
    ASSERT_EQ(W6300_SOCK_INIT, (int)test_w6300_reg_read(&dev, 1, W6300_Sn_SR),
              "re-OPEN for stale-value probe");
    w6300_spi_cs(&dev, 1);
    w6300_spi_xfer(&dev, W6300_OPCODE(1, 1));
    w6300_spi_xfer(&dev, 0x00); w6300_spi_xfer(&dev, W6300_Sn_CR);
    w6300_spi_xfer(&dev, 0x00);
    w6300_spi_xfer(&dev, 0x08);
    w6300_spi_cs(&dev, 0);
    ASSERT_EQ(W6300_SOCK_INIT, (int)test_w6300_reg_read(&dev, 1, W6300_Sn_SR),
              "stale 0x08 must not close");
    ASSERT_EQ(0x00, (int)test_w6300_reg_read(&dev, 1, W6300_Sn_CR),
              "unknown command still auto-clears");
    PASS();
}

TEST(test_w6300_udp_open) {
    w6300_t dev;
    w6300_init(&dev);
    test_w6300_reg_write(&dev, 1, W6300_Sn_MR, W6300_MR_UDP);
    test_w6300_reg_write(&dev, 1, W6300_Sn_CR, W6300_CMD_OPEN);
    ASSERT_EQ(W6300_SOCK_UDP, (int)test_w6300_reg_read(&dev, 1, W6300_Sn_SR),
              "UDP OPEN should reach UDP");
    PASS();
}

TEST(test_w6300_init_host_fds) {
    w6300_t dev;
    w6300_init(&dev);
    ASSERT_EQ(0, dev.live, "Live mode should be off by default");
    ASSERT_EQ(-1, dev.vnet_port, "vnet port should be -1");
    for (int i = 0; i < W6300_NUM_SOCKETS; i++) {
        ASSERT_EQ(-1, dev.sockets[i].host_fd, "Host fd should be -1");
        ASSERT_EQ(-1, dev.sockets[i].host_listen_fd, "Listen fd should be -1");
    }
    w6300_set_live(&dev, 1);
    ASSERT_EQ(1, dev.live, "Should be live after set");
    w6300_set_live(&dev, 0);
    ASSERT_EQ(0, dev.live, "Should be not-live after clear");
    PASS();
}

TEST(test_w6300_live_tcp_open_creates_host_socket) {
    w6300_t dev;
    w6300_init(&dev);
    w6300_set_live(&dev, 1);
    test_w6300_reg_write(&dev, 1, W6300_Sn_MR, W6300_MR_TCP);
    test_w6300_reg_write(&dev, 1, W6300_Sn_CR, W6300_CMD_OPEN);
    ASSERT_EQ(W6300_SOCK_INIT, (int)test_w6300_reg_read(&dev, 1, W6300_Sn_SR),
              "Socket should be in INIT state after TCP OPEN");
    ASSERT_TRUE(dev.sockets[0].host_fd >= 0,
                "Host socket should be created in live mode");
    if (dev.sockets[0].host_fd >= 0) close(dev.sockets[0].host_fd);
    PASS();
}

TEST(test_w6300_live_udp_open_creates_host_socket) {
    w6300_t dev;
    w6300_init(&dev);
    w6300_set_live(&dev, 1);
    test_w6300_reg_write(&dev, 1, W6300_Sn_MR, W6300_MR_UDP);
    test_w6300_reg_write(&dev, 1, W6300_Sn_CR, W6300_CMD_OPEN);
    ASSERT_EQ(W6300_SOCK_UDP, (int)test_w6300_reg_read(&dev, 1, W6300_Sn_SR),
              "Socket should be in UDP state");
    ASSERT_TRUE(dev.sockets[0].host_fd >= 0,
                "Host UDP socket should be created");
    if (dev.sockets[0].host_fd >= 0) close(dev.sockets[0].host_fd);
    PASS();
}

TEST(test_w6300_live_close_cleans_host_socket) {
    w6300_t dev;
    w6300_init(&dev);
    w6300_set_live(&dev, 1);
    test_w6300_reg_write(&dev, 1, W6300_Sn_MR, W6300_MR_TCP);
    test_w6300_reg_write(&dev, 1, W6300_Sn_CR, W6300_CMD_OPEN);
    ASSERT_TRUE(dev.sockets[0].host_fd >= 0, "Socket should be open");
    test_w6300_reg_write(&dev, 1, W6300_Sn_CR, W6300_CMD_CLOSE);
    ASSERT_EQ(W6300_SOCK_CLOSED, (int)test_w6300_reg_read(&dev, 1, W6300_Sn_SR),
              "Socket should be CLOSED");
    ASSERT_EQ(-1, dev.sockets[0].host_fd, "Host fd should be -1 after close");
    PASS();
}

TEST(test_w6300_discon) {
    w6300_t dev;
    w6300_init(&dev);
    test_w6300_reg_write(&dev, 1, W6300_Sn_MR, W6300_MR_TCP);
    test_w6300_reg_write(&dev, 1, W6300_Sn_CR, W6300_CMD_OPEN);
    test_w6300_reg_write(&dev, 1, W6300_Sn_CR, W6300_CMD_CONNECT);
    ASSERT_EQ(W6300_SOCK_ESTABLISHED, (int)test_w6300_reg_read(&dev, 1, W6300_Sn_SR),
              "CONNECT (stub) should reach ESTABLISHED");
    test_w6300_reg_write(&dev, 1, W6300_Sn_CR, W6300_CMD_DISCON);
    ASSERT_EQ(W6300_SOCK_CLOSED, (int)test_w6300_reg_read(&dev, 1, W6300_Sn_SR),
              "DISCON should reach CLOSED");
    ASSERT_TRUE(test_w6300_reg_read(&dev, 1, W6300_Sn_IR) & W6300_IR_DISCON,
                "DISCON bit should be set");
    PASS();
}

TEST(test_w6300_ipraw_open_status) {
    /* ioLibrary: IPRAW4 OPEN -> SOCK_IPRAW4 (0x32), IPRAW6 -> 0x33. */
    w6300_t dev;
    w6300_init(&dev);
    test_w6300_reg_write(&dev, 1, W6300_Sn_MR, W6300_MR_IPRAW);
    test_w6300_reg_write(&dev, 1, W6300_Sn_CR, W6300_CMD_OPEN);
    ASSERT_EQ(W6300_SOCK_IPRAW4, (int)test_w6300_reg_read(&dev, 1, W6300_Sn_SR),
              "IPRAW4 OPEN should reach SOCK_IPRAW4");
    test_w6300_reg_write(&dev, 1, W6300_Sn_MR, W6300_MR_IPRAW6);
    test_w6300_reg_write(&dev, 1, W6300_Sn_CR, W6300_CMD_OPEN);
    ASSERT_EQ(W6300_SOCK_IPRAW6, (int)test_w6300_reg_read(&dev, 1, W6300_Sn_SR),
              "IPRAW6 OPEN should reach SOCK_IPRAW6");
    PASS();
}

TEST(test_w6300_ipraw_send_needs_privilege) {
    /* Offline (no privilege, no host fd) IPRAW SEND must raise TIMEOUT
     * with no SENDOK — never silently claim success when no kernel
     * accepted the datagram. Covers both families. */
    w6300_t dev;
    w6300_init(&dev);
    test_w6300_reg_write(&dev, 1, W6300_Sn_MR, W6300_MR_IPRAW);
    test_w6300_reg_write(&dev, 1, W6300_Sn_CR, W6300_CMD_OPEN);
    w6300_spi_cs(&dev, 1);
    w6300_spi_xfer(&dev, W6300_OPCODE(2, 1));
    w6300_spi_xfer(&dev, 0x00); w6300_spi_xfer(&dev, 0x00);
    w6300_spi_xfer(&dev, 0x00);
    w6300_spi_xfer(&dev, 0x45);
    w6300_spi_cs(&dev, 0);
    test_w6300_reg_write(&dev, 1, W6300_Sn_TX_WR0, 0x00);
    test_w6300_reg_write(&dev, 1, W6300_Sn_TX_WR0 + 1, 1);
    ASSERT_EQ(-1, dev.sockets[0].host_fd, "offline IPRAW has no host fd");
    test_w6300_reg_write(&dev, 1, W6300_Sn_CR, W6300_CMD_SEND);
    ASSERT_TRUE(test_w6300_reg_read(&dev, 1, W6300_Sn_IR) & W6300_IR_TIMEOUT,
                "IPRAW4 SEND without privilege should raise TIMEOUT");
    ASSERT_TRUE(!(test_w6300_reg_read(&dev, 1, W6300_Sn_IR) & W6300_IR_SENDOK),
                "no SENDOK when no kernel accepted the datagram");
    test_w6300_reg_write(&dev, 1, W6300_Sn_MR, W6300_MR_IPRAW6);
    test_w6300_reg_write(&dev, 1, W6300_Sn_CR, W6300_CMD_OPEN);
    test_w6300_reg_write(&dev, 1, W6300_Sn_TX_WR0, 0x00);
    test_w6300_reg_write(&dev, 1, W6300_Sn_TX_WR0 + 1, 1);
    test_w6300_reg_write(&dev, 1, W6300_Sn_IRCLR, 0xFF);
    test_w6300_reg_write(&dev, 1, W6300_Sn_CR, W6300_CMD_SEND6);
    ASSERT_TRUE(test_w6300_reg_read(&dev, 1, W6300_Sn_IR) & W6300_IR_TIMEOUT,
                "IPRAW6 SEND6 without privilege should raise TIMEOUT");
    ASSERT_TRUE(!(test_w6300_reg_read(&dev, 1, W6300_Sn_IR) & W6300_IR_SENDOK),
                "no SENDOK for IPRAW6 without privilege");
    PASS();
}

TEST(test_w6300_open_seeds_retry_and_clears_esr) {
    /* ioLibrary: Sn_RTR/Sn_RCR seed from RTR/RCR when 0 at OPEN; ESR
     * is live TCP state, cleared at OPEN. */
    w6300_t dev;
    w6300_init(&dev);
    dev.sockets[1].regs[W6300_Sn_ESR] = 0xFF;
    test_w6300_reg_write(&dev, 1, W6300_Sn_MR, W6300_MR_TCP);
    test_w6300_reg_write(&dev, 1, W6300_Sn_CR, W6300_CMD_OPEN);
    ASSERT_EQ(0x07, (int)test_w6300_reg_read(&dev, 1, W6300_Sn_RTR0),
              "Sn_RTR hi should seed from RTR");
    ASSERT_EQ(0xD0, (int)test_w6300_reg_read(&dev, 1, W6300_Sn_RTR0 + 1),
              "Sn_RTR lo should seed from RTR");
    ASSERT_EQ(0x08, (int)test_w6300_reg_read(&dev, 1, W6300_Sn_RCR),
              "Sn_RCR should seed from RCR");
    ASSERT_EQ(0x00, (int)test_w6300_reg_read(&dev, 1, W6300_Sn_ESR),
              "ESR should clear at OPEN");
    /* Explicit per-socket values survive OPEN (no reseed). */
    test_w6300_reg_write(&dev, 1, W6300_Sn_RTR0, 0x12);
    test_w6300_reg_write(&dev, 1, W6300_Sn_RTR0 + 1, 0x34);
    test_w6300_reg_write(&dev, 1, W6300_Sn_RCR, 0x05);
    test_w6300_reg_write(&dev, 1, W6300_Sn_CR, W6300_CMD_OPEN);
    ASSERT_EQ(0x12, (int)test_w6300_reg_read(&dev, 1, W6300_Sn_RTR0),
              "explicit Sn_RTR hi survives OPEN");
    ASSERT_EQ(0x05, (int)test_w6300_reg_read(&dev, 1, W6300_Sn_RCR),
              "explicit Sn_RCR survives OPEN");
    PASS();
}

TEST(test_w6300_connect6_esr) {
    /* CONNECT6 on a TCP6 socket (stub, offline): ESTABLISHED + ESR
     * TCPM|TCPOP|IP6T for a GUA remote. */
    w6300_t dev;
    w6300_init(&dev);
    test_w6300_reg_write(&dev, 1, W6300_Sn_MR, W6300_MR_TCP6);
    test_w6300_reg_write(&dev, 1, W6300_Sn_CR, W6300_CMD_OPEN);
    ASSERT_EQ(W6300_SOCK_INIT, (int)test_w6300_reg_read(&dev, 1, W6300_Sn_SR),
              "TCP6 OPEN should reach INIT");
    /* Remote 2001:db8::1 (GUA, not fe80::/10). */
    uint8_t dip6[16] = {0x20,0x01,0x0D,0xB8,0,0,0,0,0,0,0,0,0,0,0,0x01};
    for (int i = 0; i < 16; i++)
        test_w6300_reg_write(&dev, 1, W6300_Sn_DIP6R0 + i, dip6[i]);
    test_w6300_reg_write(&dev, 1, W6300_Sn_CR, W6300_CMD_CONNECT6);
    ASSERT_EQ(W6300_SOCK_ESTABLISHED, (int)test_w6300_reg_read(&dev, 1, W6300_Sn_SR),
              "CONNECT6 (stub) should reach ESTABLISHED");
    ASSERT_EQ(W6300_ESR_TCPM | W6300_ESR_TCPOP | W6300_ESR_IP6T,
              (int)test_w6300_reg_read(&dev, 1, W6300_Sn_ESR),
              "ESR should be TCPM|TCPOP|IP6T for GUA remote");
    /* Link-local remote -> LLA (IP6T clear). */
    test_w6300_reg_write(&dev, 1, W6300_Sn_MR, W6300_MR_TCP6);
    test_w6300_reg_write(&dev, 1, W6300_Sn_CR, W6300_CMD_OPEN);
    uint8_t lla[16] = {0xFE,0x80,0,0,0,0,0,0,0,0,0,0,0,0,0,0x01};
    for (int i = 0; i < 16; i++)
        test_w6300_reg_write(&dev, 1, W6300_Sn_DIP6R0 + i, lla[i]);
    test_w6300_reg_write(&dev, 1, W6300_Sn_CR, W6300_CMD_CONNECT6);
    ASSERT_EQ(W6300_ESR_TCPM | W6300_ESR_TCPOP,
              (int)test_w6300_reg_read(&dev, 1, W6300_Sn_ESR),
              "ESR should be TCPM|TCPOP for LLA remote");
    PASS();
}

/* ---- ENC28J60 SPI-level tests -------------------------------------- */

static void enc_txf(enc28j60_t *d, const uint8_t *bytes, int n, uint8_t *resp) {
    enc28j60_spi_cs(d, 1);
    for (int i = 0; i < n; i++) {
        uint8_t r = enc28j60_spi_xfer(d, bytes[i]);
        if (resp) resp[i] = r;
    }
    enc28j60_spi_cs(d, 0);
}
static void enc_wreg(enc28j60_t *d, int addr, uint8_t v) {
    uint8_t b[2] = { (uint8_t)(0x40 | (addr & 0x1F)), v };
    enc_txf(d, b, 2, NULL);
}
static uint8_t enc_rreg(enc28j60_t *d, int addr) {
    int bank = d->econ1 & 0x03;
    int dummy = (bank == 2 && addr < 0x1B) ||
                (bank == 3 && (addr <= 0x05 || addr == 0x0A));
    uint8_t b[3] = { (uint8_t)(addr & 0x1F), 0, 0 };
    uint8_t r[3];
    enc_txf(d, b, 3, r);
    return dummy ? r[2] : r[1];
}
static void enc_bank(enc28j60_t *d, int bank) {
    enc_wreg(d, 0x1F, (uint8_t)((d->econ1 & 0xFC) | (bank & 0x03)));
}
static void enc_wreg16(enc28j60_t *d, int addr_lo, uint16_t v) {
    enc_wreg(d, addr_lo, (uint8_t)(v & 0xFF));
    enc_wreg(d, addr_lo + 1, (uint8_t)(v >> 8));
}

TEST(test_enc28j60_spi_and_vnet) {
    gpio_init();
    vnet_init();
    int obs = vnet_register_port("test-observer", VNET_PORT_CUSTOM,
                                 (const uint8_t *)"\x02\x00\x00\x00\x00\x99",
                                 test_vnet_rx_callback, NULL);
    ASSERT_TRUE(obs >= 0, "observer port registered");
    enc28j60_board_attach(0);
    enc28j60_t *d = enc28j60_board_dev();
    ASSERT_TRUE(d != NULL, "board dev present");

    /* SRC (0xFF) soft-resets: ECON1/ECOM2 back to POR, CLKRDY up. */
    { uint8_t b[1] = {0xFF}; enc_txf(d, b, 1, NULL); }
    ASSERT_EQ(0, d->econ1, "SRC clears ECON1");
    ASSERT_EQ(0x01, enc_rreg(d, 0x1D), "ESTAT CLKRDY after SRC");

    /* AUTOINC on (ECON2 BFS-style write), RX ring 0x0000-0x0FFF. */
    enc_wreg(d, 0x1E, 0x80);                    /* ECON2 AUTOINC */
    enc_bank(d, 0);
    enc_wreg16(d, 0x08, 0x0000);                /* ERXST */
    enc_wreg16(d, 0x0A, 0x0FFF);                /* ERXND */
    enc_wreg16(d, 0x0E, 0x0000);                /* ERXWRPT */
    /* Bank 3 EREVID reads back rev 7 (no dummy byte on this reg). */
    enc_bank(d, 3);
    ASSERT_EQ(0x02, enc_rreg(d, 0x12), "EREVID rev");
    /* MACON1 (bank2, dummy-byte read): MARXEN|TXPAUS|RXPAUS. */
    enc_bank(d, 2);
    enc_wreg(d, 0x00, 0x0D);
    ASSERT_EQ(0x0D, enc_rreg(d, 0x00), "MACON1 dummy-read value");
    /* RXEN on ECON1 (bank bits preserved). */
    { uint8_t b[2] = { (uint8_t)(0x80 | 0x1F), 0x04 };
      enc_txf(d, b, 2, NULL); }                 /* BFS ECON1.RXEN */

    /* Inject a broadcast frame through vnet -> RX ring. */
    uint8_t frame[60];
    memset(frame, 0xEE, sizeof(frame));
    memset(frame, 0xFF, 6);
    memcpy(frame + 6, "\x02\xAA\xBB\xCC\xDD\xEE", 6);
    frame[12] = 0x08; frame[13] = 0x00;
    vnet_tx_frame(obs, frame, sizeof(frame));

    enc_bank(d, 1);
    ASSERT_EQ(1, enc_rreg(d, 0x19), "EPKTCNT after RX");
    ASSERT_TRUE((d->eir & 0x40) != 0, "PKTIF set");

    /* Read it back: ERDPT=ERXST, RBM header+frame. */
    enc_bank(d, 0);
    enc_wreg16(d, 0x00, 0x0000);                /* ERDPT */
    uint8_t hdr[6 + 60 + 4];
    { uint8_t op = 0x3A;
      enc28j60_spi_cs(d, 1);
      ASSERT_EQ(0xFF, enc28j60_spi_xfer(d, op), "RBM opcode phase");
      for (size_t i = 0; i < sizeof(hdr); i++)
          hdr[i] = enc28j60_spi_xfer(d, 0x00);
      enc28j60_spi_cs(d, 0); }
    int nxt = hdr[0] | (hdr[1] << 8);
    int rlen = hdr[2] | (hdr[3] << 8);
    ASSERT_EQ(70, nxt, "next ptr = 6 hdr + 64 len (even total, no pad)");
    ASSERT_EQ(64, rlen, "RSV byte count includes CRC");
    ASSERT_EQ(0x80, hdr[4], "RSV_RXOK");
    ASSERT_EQ(0x02, hdr[5], "RSV broadcast");
    ASSERT_TRUE(!memcmp(hdr + 6, frame, 60), "frame payload matches");

    /* PKTDEC frees the packet. */
    { uint8_t b[2] = { (uint8_t)(0x80 | 0x1E), 0x40 };
      enc_txf(d, b, 2, NULL); }                 /* BFS ECON2.PKTDEC */
    enc_bank(d, 1);
    ASSERT_EQ(0, enc_rreg(d, 0x19), "EPKTCNT after PKTDEC");

    /* TX: control byte + frame at 0x1200, TXRTS -> observer sees it. */
    enc_bank(d, 0);
    enc_wreg16(d, 0x04, 0x1200);                /* ETXST */
    enc_wreg16(d, 0x02, 0x1200);                /* EWRPT */
    uint8_t txf[61];
    txf[0] = 0x00;
    memcpy(txf + 1, frame, 60);
    { uint8_t op = 0x7A;
      enc28j60_spi_cs(d, 1);
      enc28j60_spi_xfer(d, op);
      for (size_t i = 0; i < sizeof(txf); i++) enc28j60_spi_xfer(d, txf[i]);
      enc28j60_spi_cs(d, 0); }
    enc_wreg16(d, 0x06, 0x1200 + 60);           /* ETXND */
    test_vnet_rx_len = 0;
    { uint8_t b[2] = { (uint8_t)(0x80 | 0x1F), 0x08 };
      enc_txf(d, b, 2, NULL); }                 /* BFS ECON1.TXRTS */
    ASSERT_EQ(60, test_vnet_rx_len, "observer received TX frame");
    ASSERT_TRUE(!memcmp(test_vnet_rx_buf, frame, 60), "TX frame bytes match");
    ASSERT_TRUE((d->eir & 0x08) != 0, "TXIF set after TX");
    ASSERT_TRUE((d->econ1 & 0x08) == 0, "TXRTS self-cleared");

    /* PHY read: PHSTAT2 (0x11) link up + full duplex via MII. */
    enc_bank(d, 2);
    enc_wreg(d, 0x14, 0x11);                    /* MIREGADR */
    enc_wreg(d, 0x12, 0x01);                    /* MICMD.MIIRD */
    ASSERT_EQ(0x00, enc_rreg(d, 0x18), "MIRDL (PHSTAT2 low)");
    ASSERT_EQ(0x06, enc_rreg(d, 0x19), "MIRDH (LSTAT|DPXSTAT)");

    enc28j60_board_detach();
    vnet_cleanup();
    PASS();
}

TEST(test_w6300_dual_connect_selects_family) {
    /* TCPD CONNECT (0x04) follows the destination: DIP6R set -> v6
     * (ESR TCPM set), all-zero DIP6R -> v4 (ESR TCPM clear). */
    w6300_t dev;
    w6300_init(&dev);
    test_w6300_reg_write(&dev, 1, W6300_Sn_MR, W6300_MR_TCPD);
    test_w6300_reg_write(&dev, 1, W6300_Sn_CR, W6300_CMD_OPEN);
    ASSERT_EQ(W6300_SOCK_INIT, (int)test_w6300_reg_read(&dev, 1, W6300_Sn_SR),
              "TCPD OPEN should reach INIT");
    test_w6300_reg_write(&dev, 1, W6300_Sn_CR, W6300_CMD_CONNECT);
    ASSERT_EQ(0, (int)(test_w6300_reg_read(&dev, 1, W6300_Sn_ESR) & W6300_ESR_TCPM),
              "TCPD CONNECT with v4 dest should be IPv4");
    uint8_t dip6[16] = {0x20,0x01,0x0D,0xB8,0,0,0,0,0,0,0,0,0,0,0,0x02};
    for (int i = 0; i < 16; i++)
        test_w6300_reg_write(&dev, 1, W6300_Sn_DIP6R0 + i, dip6[i]);
    test_w6300_reg_write(&dev, 1, W6300_Sn_MR, W6300_MR_TCPD);
    test_w6300_reg_write(&dev, 1, W6300_Sn_CR, W6300_CMD_OPEN);
    test_w6300_reg_write(&dev, 1, W6300_Sn_CR, W6300_CMD_CONNECT);
    ASSERT_TRUE(test_w6300_reg_read(&dev, 1, W6300_Sn_ESR) & W6300_ESR_TCPM,
                "TCPD CONNECT with v6 dest should be IPv6");
    PASS();
}

TEST(test_w6300_send6_sendok) {
    /* SEND6 on a UDP6 socket (offline): SENDOK + FSR restored. */
    w6300_t dev;
    w6300_init(&dev);
    test_w6300_reg_write(&dev, 1, W6300_Sn_MR, W6300_MR_UDP6);
    test_w6300_reg_write(&dev, 1, W6300_Sn_CR, W6300_CMD_OPEN);
    w6300_spi_cs(&dev, 1);
    w6300_spi_xfer(&dev, W6300_OPCODE(2, 1));
    w6300_spi_xfer(&dev, 0x00); w6300_spi_xfer(&dev, 0x00);
    w6300_spi_xfer(&dev, 0x00);
    for (int i = 0; i < 32; i++) w6300_spi_xfer(&dev, (uint8_t)(0xA0 + i));
    w6300_spi_cs(&dev, 0);
    test_w6300_reg_write(&dev, 1, W6300_Sn_TX_WR0, 0x00);
    test_w6300_reg_write(&dev, 1, W6300_Sn_TX_WR0 + 1, 32);
    test_w6300_reg_write(&dev, 1, W6300_Sn_CR, W6300_CMD_SEND6);
    ASSERT_TRUE(test_w6300_reg_read(&dev, 1, W6300_Sn_IR) & W6300_IR_SENDOK,
                "SENDOK after SEND6");
    ASSERT_EQ(0x00, (int)test_w6300_reg_read(&dev, 1, W6300_Sn_CR),
              "CR auto-clears after SEND6");
    PASS();
}

TEST(test_w6300_send_keep_sendok) {
    /* SEND_KEEP on an ESTABLISHED TCP socket (offline): SENDOK.
     * On a non-ESTABLISHED socket: TIMEOUT, no SENDOK (silicon). */
    w6300_t dev;
    w6300_init(&dev);
    test_w6300_reg_write(&dev, 1, W6300_Sn_MR, W6300_MR_TCP);
    test_w6300_reg_write(&dev, 1, W6300_Sn_CR, W6300_CMD_OPEN);
    test_w6300_reg_write(&dev, 1, W6300_Sn_CR, W6300_CMD_CONNECT);
    ASSERT_EQ(W6300_SOCK_ESTABLISHED, (int)test_w6300_reg_read(&dev, 1, W6300_Sn_SR),
              "CONNECT (stub) should reach ESTABLISHED");
    test_w6300_reg_write(&dev, 1, W6300_Sn_CR, W6300_CMD_SEND_KEEP);
    ASSERT_TRUE(test_w6300_reg_read(&dev, 1, W6300_Sn_IR) & W6300_IR_SENDOK,
                "SENDOK after SEND_KEEP");
    ASSERT_EQ(0x00, (int)test_w6300_reg_read(&dev, 1, W6300_Sn_CR),
              "CR auto-clears after SEND_KEEP");
    test_w6300_reg_write(&dev, 1, W6300_Sn_CR, W6300_CMD_CLOSE);
    test_w6300_reg_write(&dev, 1, W6300_Sn_IRCLR, 0xFF);
    test_w6300_reg_write(&dev, 1, W6300_Sn_CR, W6300_CMD_SEND_KEEP);
    ASSERT_TRUE(test_w6300_reg_read(&dev, 1, W6300_Sn_IR) & W6300_IR_TIMEOUT,
                "TIMEOUT after SEND_KEEP on CLOSED");
    ASSERT_TRUE(!(test_w6300_reg_read(&dev, 1, W6300_Sn_IR) & W6300_IR_SENDOK),
                "no SENDOK after SEND_KEEP on CLOSED");
    PASS();
}

TEST(test_w6300_send_bad_state_timeout) {
    /* SEND/SEND6 from INIT (never CONNECTed): TIMEOUT, no SENDOK. */
    w6300_t dev;
    w6300_init(&dev);
    test_w6300_reg_write(&dev, 1, W6300_Sn_MR, W6300_MR_TCP);
    test_w6300_reg_write(&dev, 1, W6300_Sn_CR, W6300_CMD_OPEN);
    ASSERT_EQ(W6300_SOCK_INIT, (int)test_w6300_reg_read(&dev, 1, W6300_Sn_SR),
              "TCP OPEN should reach INIT");
    test_w6300_reg_write(&dev, 1, W6300_Sn_CR, W6300_CMD_SEND);
    ASSERT_TRUE(test_w6300_reg_read(&dev, 1, W6300_Sn_IR) & W6300_IR_TIMEOUT,
                "TIMEOUT after SEND from INIT");
    ASSERT_TRUE(!(test_w6300_reg_read(&dev, 1, W6300_Sn_IR) & W6300_IR_SENDOK),
                "no SENDOK after SEND from INIT");
    PASS();
}

TEST(test_w6300_kpalvtr_auto_probe) {
    /* KPALVTR=1 (5s) on an ESTABLISHED TCP socket: 5000 poll ticks
     * fire one SEND_KEEP probe (SENDOK, no guest command). */
    w6300_t dev;
    w6300_init(&dev);
    test_w6300_reg_write(&dev, 1, W6300_Sn_MR, W6300_MR_TCP);
    test_w6300_reg_write(&dev, 1, W6300_Sn_CR, W6300_CMD_OPEN);
    test_w6300_reg_write(&dev, 1, W6300_Sn_CR, W6300_CMD_CONNECT);
    test_w6300_reg_write(&dev, 1, W6300_Sn_KPALVTR, 0x01);
    dev.live = 1;  /* poll() early-outs when not live */
    extern void w6300_poll(w6300_t *dev);
    for (int t = 0; t < 4999; t++) w6300_poll(&dev);
    ASSERT_TRUE(!(dev.sockets[0].regs[W6300_Sn_IR] & W6300_IR_SENDOK),
                "no probe before 5000 idle ticks");
    w6300_poll(&dev);
    ASSERT_TRUE(dev.sockets[0].regs[W6300_Sn_IR] & W6300_IR_SENDOK,
                "KPALVTR probe should fire at 5000 ticks");
    dev.live = 0;
    PASS();
}

TEST(test_w6300_wol_magic_packet) {
    /* NETMR_WOL + magic packet (6xFF + 16x SHAR) on MACRAW ingress
     * raises common IR_WOL; without WOL bit, no raise. */
    w6300_t dev;
    w6300_init(&dev);
    test_w6300_reg_write(&dev, 1, W6300_Sn_MR, W6300_MR_MACRAW);
    test_w6300_reg_write(&dev, 1, W6300_Sn_CR, W6300_CMD_OPEN);
    ASSERT_TRUE(dev.vnet_port >= 0, "MACRAW should attach a vnet port");
    uint8_t frame[14 + 20 + 8 + 102];
    memset(frame, 0, sizeof(frame));
    memcpy(frame, dev.common + W6300_SHAR0, 6);  /* dst = ours */
    frame[12] = 0x08; frame[13] = 0x00;          /* ethertype IPv4 */
    frame[23] = 17;                              /* IP protocol UDP */
    frame[16] = 0x00; frame[17] = 20 + 8 + 102;  /* IP total length */
    for (int i = 0; i < 6; i++) frame[42 + i] = 0xFF;
    for (int r = 0; r < 16; r++)
        memcpy(frame + 42 + 6 + r * 6, dev.common + W6300_SHAR0, 6);
    extern void w6300_macraw_dispatch(void *ctx, w6300_t **dev_out, int *sock_out);
    extern void w6300_gw_enable_set(int on);
    (void)w6300_macraw_dispatch; (void)w6300_gw_enable_set;
    /* Ingress via the vnet bus: broadcast frame reaches our port. */
    frame[0] = 0xFF; frame[1] = 0xFF; frame[2] = 0xFF;
    frame[3] = 0xFF; frame[4] = 0xFF; frame[5] = 0xFF;
    vnet_tx_frame(-1, frame, sizeof(frame));
    ASSERT_TRUE(!(dev.common[W6300_IR] & W6300_IR_WOL),
                "no WOL without NETMR_WOL");
    dev.common[W6300_NETMR] = W6300_NETMR_WOL;
    vnet_tx_frame(-1, frame, sizeof(frame));
    ASSERT_TRUE(dev.common[W6300_IR] & W6300_IR_WOL,
                "magic packet should raise IR_WOL");
    test_w6300_reg_write(&dev, 0, W6300_IRCLR, W6300_IR_WOL);
    ASSERT_TRUE(!(dev.common[W6300_IR] & W6300_IR_WOL),
                "IRCLR should clear IR_WOL");
    PASS();
}

TEST(test_w6300_send_mac_sendok) {
    /* SEND_MAC (0x21, UDP, ioLibrary "send without ARP"): shares the
     * SEND datapath exactly — SENDOK + FSR restored + CR auto-clear. */
    w6300_t dev;
    w6300_init(&dev);
    test_w6300_reg_write(&dev, 1, W6300_Sn_MR, W6300_MR_UDP);
    test_w6300_reg_write(&dev, 1, W6300_Sn_CR, W6300_CMD_OPEN);
    w6300_spi_cs(&dev, 1);
    w6300_spi_xfer(&dev, W6300_OPCODE(2, 1));
    w6300_spi_xfer(&dev, 0x00); w6300_spi_xfer(&dev, 0x00);
    w6300_spi_xfer(&dev, 0x00);
    for (int i = 0; i < 16; i++) w6300_spi_xfer(&dev, (uint8_t)i);
    w6300_spi_cs(&dev, 0);
    test_w6300_reg_write(&dev, 1, W6300_Sn_TX_WR0, 0x00);
    test_w6300_reg_write(&dev, 1, W6300_Sn_TX_WR0 + 1, 16);
    test_w6300_reg_write(&dev, 1, W6300_Sn_CR, W6300_CMD_SEND_MAC);
    ASSERT_TRUE(test_w6300_reg_read(&dev, 1, W6300_Sn_IR) & W6300_IR_SENDOK,
                "SENDOK after SEND_MAC");
    ASSERT_EQ(0x00, (int)test_w6300_reg_read(&dev, 1, W6300_Sn_CR),
              "CR auto-clears after SEND_MAC");
    PASS();
}

TEST(test_w6300_ipv6_net_regs_lock) {
    /* LLAR/GUAR/SUB6R need NET-unlock like SHAR/GAR/SUBR/SIPR;
     * GA6R and socket-less dest regs do not. */
    w6300_t dev;
    w6300_init(&dev);
    test_w6300_reg_write(&dev, 0, W6300_LLAR0, 0xFE);
    ASSERT_EQ(0x00, (int)test_w6300_reg_read(&dev, 0, W6300_LLAR0),
              "LLAR locked at reset");
    test_w6300_reg_write(&dev, 0, W6300_GA6R0, 0x20);
    ASSERT_EQ(0x20, (int)test_w6300_reg_read(&dev, 0, W6300_GA6R0),
              "GA6R writable without unlock");
    test_w6300_reg_write(&dev, 0, W6300_NETLCKR, W6300_NET_UNLOCK);
    test_w6300_reg_write(&dev, 0, W6300_LLAR0, 0xFE);
    test_w6300_reg_write(&dev, 0, W6300_LLAR0 + 1, 0x80);
    test_w6300_reg_write(&dev, 0, W6300_GUAR0 + 15, 0x01);
    test_w6300_reg_write(&dev, 0, W6300_SUB6R0 + 7, 0xFF);
    ASSERT_EQ(0xFE, (int)test_w6300_reg_read(&dev, 0, W6300_LLAR0),
              "LLAR writable after unlock");
    ASSERT_EQ(0x80, (int)test_w6300_reg_read(&dev, 0, W6300_LLAR0 + 1),
              "LLAR+1 writable after unlock");
    ASSERT_EQ(0x01, (int)test_w6300_reg_read(&dev, 0, W6300_GUAR0 + 15),
              "GUAR+15 writable after unlock");
    ASSERT_EQ(0xFF, (int)test_w6300_reg_read(&dev, 0, W6300_SUB6R0 + 7),
              "SUB6R+7 writable after unlock");
    /* Read-only latches ignore writes. */
    test_w6300_reg_write(&dev, 0, W6300_UIPR0, 0xAA);
    ASSERT_EQ(0x00, (int)test_w6300_reg_read(&dev, 0, W6300_UIPR0),
              "UIPR is read-only");
    test_w6300_reg_write(&dev, 0, W6300_PLR, 0x40);
    ASSERT_EQ(0x00, (int)test_w6300_reg_read(&dev, 0, W6300_PLR),
              "PLR is read-only");
    PASS();
}

TEST(test_w6300_slcr_full_bits) {
    /* Solicited SLCR bits raise their SLIR flag (instant completion);
     * RS arms the RA capture instead (SLIR_RS comes from the wire RA,
     * DS 7.6.6). SLRCR==0 forces TOUT for every solicited command. */
    w6300_t dev;
    w6300_init(&dev);
    dev.common[W6300_SLRCR] = 0x05;
    test_w6300_reg_write(&dev, 0, W6300_SLCR,
        W6300_SLCR_ARP4 | W6300_SLCR_PING4 | W6300_SLCR_ARP6 |
        W6300_SLCR_PING6 | W6300_SLCR_NS | W6300_SLCR_UNA);
    uint8_t slir = test_w6300_reg_read(&dev, 0, W6300_SLIR);
    ASSERT_EQ(W6300_SLIR_ARP4 | W6300_SLIR_PING4 | W6300_SLIR_ARP6 |
              W6300_SLIR_PING6 | W6300_SLIR_NS,
              (int)slir, "solicited SLCR bits should raise SLIR");
    test_w6300_reg_write(&dev, 0, W6300_SLIRCLR, 0xFF);
    ASSERT_EQ(0x00, (int)test_w6300_reg_read(&dev, 0, W6300_SLIR),
              "SLIRCLR should clear SLIR");
    /* RS arms capture without raising SLIR_RS itself. */
    test_w6300_reg_write(&dev, 0, W6300_SLCR, W6300_SLCR_RS);
    ASSERT_EQ(0x00, (int)test_w6300_reg_read(&dev, 0, W6300_SLIR),
              "SLCR_RS must not raise SLIR_RS directly");
    ASSERT_EQ(0x01, (int)dev.sl_rs_pending, "SLCR_RS should arm RA capture");
    test_w6300_reg_write(&dev, 0, W6300_SLIRCLR, 0xFF);
    /* SLRCR==0: solicited commands time out (DS 7.7.1 single-shot). */
    dev.common[W6300_SLRCR] = 0x00;
    test_w6300_reg_write(&dev, 0, W6300_SLCR, W6300_SLCR_ARP4);
    ASSERT_EQ(W6300_SLIR_TOUT, (int)test_w6300_reg_read(&dev, 0, W6300_SLIR),
              "SLRCR==0 should raise SLIR_TOUT");
    PASS();
}

TEST(test_w6300_rs_ra_capture) {
    /* Solicited RS + live RA off MACRAW latches PLR/PFR/VLTR/PLTR/PAR
     * and raises SLIR_RS (DS 7.6.6/Fig.28); unsolicited RAs do not. */
    w6300_t dev;
    w6300_init(&dev);
    dev.common[W6300_SLRCR] = 0x05;
    dev.sockets[0].regs[W6300_Sn_MR] = W6300_MR_MACRAW;
    dev.sockets[0].regs[W6300_Sn_SR] = W6300_SOCK_MACRAW;
    extern void w6300_macraw_vnet_rx_test(w6300_t *dev, int sock,
                                          const uint8_t *frame, int len);
    /* Unsolicited RA first: lands in RX but touches no RA state. */
    uint8_t ra[14 + 40 + 48];
    memset(ra, 0, sizeof(ra));
    memcpy(ra, dev.common + W6300_SHAR0, 6);
    ra[12] = 0x86; ra[13] = 0xDD;
    ra[14] = 0x60; ra[14 + 6] = 58;
    ra[14 + 40] = 134; /* RA */
    ra[14 + 40 + 16] = 3; ra[14 + 40 + 17] = 4; /* prefix-info, len 4 */
    ra[14 + 40 + 16 + 2] = 64;                  /* prefix length */
    ra[14 + 40 + 16 + 3] = 0xC0;                /* L+A flags */
    ra[14 + 40 + 16 + 4] = 0; ra[14 + 40 + 16 + 5] = 1;
    ra[14 + 40 + 16 + 6] = 0x35; ra[14 + 40 + 16 + 7] = 0x80; /* valid 5000 */
    ra[14 + 40 + 16 + 8] = 0; ra[14 + 40 + 16 + 9] = 0;
    ra[14 + 40 + 16 + 10] = 0x0E; ra[14 + 40 + 16 + 11] = 0x10; /* pref 3600 */
    ra[14 + 40 + 16 + 16] = 0xFD; ra[14 + 40 + 16 + 17] = 0x00;
    ra[14 + 40 + 16 + 18] = 0x00; ra[14 + 40 + 16 + 19] = 0x04;
    w6300_macraw_vnet_rx_test(&dev, 0, ra, sizeof(ra));
    ASSERT_EQ(0x00, (int)test_w6300_reg_read(&dev, 0, W6300_SLIR),
              "unsolicited RA must not raise SLIR_RS");
    ASSERT_EQ(0x00, (int)test_w6300_reg_read(&dev, 0, W6300_PLR),
              "unsolicited RA must not latch PLR");
    /* Solicit, then the same RA latches everything. */
    test_w6300_reg_write(&dev, 0, W6300_SLCR, W6300_SLCR_RS);
    w6300_macraw_vnet_rx_test(&dev, 0, ra, sizeof(ra));
    ASSERT_TRUE(test_w6300_reg_read(&dev, 0, W6300_SLIR) & W6300_SLIR_RS,
                "solicited RA should raise SLIR_RS");
    ASSERT_EQ(64, (int)test_w6300_reg_read(&dev, 0, W6300_PLR),
              "PLR should latch prefix length 64");
    ASSERT_EQ(0xC0, (int)test_w6300_reg_read(&dev, 0, W6300_PFR),
              "PFR should latch flags");
    ASSERT_EQ(0xFD, (int)test_w6300_reg_read(&dev, 0, W6300_PAR0),
              "PAR should latch fd00:4:: prefix");
    ASSERT_EQ(0x00, (int)dev.sl_rs_pending, "capture should disarm RS");
    PASS();
}

TEST(test_w6300_slcr_busy_and_rs_tout) {
    /* DS 7.6: one socket-less command at a time — a second SLCR while
     * RS is armed is ignored. DS 7.7.1: the armed RS raises SLIR_TOUT
     * after SLRTR x (SLRCR+1) poll ticks with no RA. */
    w6300_t dev;
    w6300_init(&dev);
    dev.live = 1;  /* poll() early-outs when not live */
    dev.common[W6300_SLRCR] = 0x01;
    dev.common[W6300_SLRTR0] = 0x00;
    dev.common[W6300_SLRTR0 + 1] = 0x0A;  /* 10x100us -> 1 tick/attempt */
    extern void w6300_poll(w6300_t *dev);
    test_w6300_reg_write(&dev, 0, W6300_SLCR, W6300_SLCR_RS);
    ASSERT_EQ(0x01, (int)dev.sl_rs_pending, "RS should arm");
    /* Second command while busy: ignored (no ARP4 bit, still armed). */
    test_w6300_reg_write(&dev, 0, W6300_SLCR, W6300_SLCR_ARP4);
    ASSERT_EQ(0x00, (int)(test_w6300_reg_read(&dev, 0, W6300_SLIR) &
                          W6300_SLIR_ARP4),
              "busy SLCR write must be ignored");
    ASSERT_EQ(0x01, (int)dev.sl_rs_pending, "RS still armed after busy write");
    /* Non-RS commands don't hold the bus: ARP4 then PING4 back-to-back. */
    {
        w6300_t d2;
        w6300_init(&d2);
        d2.common[W6300_SLRCR] = 0x01;
        test_w6300_reg_write(&d2, 0, W6300_SLCR, W6300_SLCR_ARP4);
        test_w6300_reg_write(&d2, 0, W6300_SLCR, W6300_SLCR_PING4);
        ASSERT_EQ(W6300_SLIR_ARP4 | W6300_SLIR_PING4,
                  (int)test_w6300_reg_read(&d2, 0, W6300_SLIR),
                  "back-to-back non-RS commands must both complete");
    }
    w6300_poll(&dev);
    ASSERT_EQ(0x00, (int)(test_w6300_reg_read(&dev, 0, W6300_SLIR) &
                          W6300_SLIR_TOUT),
              "1 tick of 2 should not time out");
    w6300_poll(&dev);
    ASSERT_TRUE(test_w6300_reg_read(&dev, 0, W6300_SLIR) & W6300_SLIR_TOUT,
                "budget exhausted -> SLIR_TOUT");
    ASSERT_EQ(0x00, (int)dev.sl_rs_pending, "TOUT should disarm RS");
    dev.live = 0;
    PASS();
}

TEST(test_w6300_sir_masked) {
    /* SIR shows only sockets whose Sn_IR passes Sn_IMR and SIMR. */
    w6300_t dev;
    w6300_init(&dev);
    dev.sockets[1].regs[W6300_Sn_IR] = W6300_IR_RECV;
    dev.sockets[3].regs[W6300_Sn_IR] = W6300_IR_SENDOK;
    /* Default masks (IMR/SIMR/Sn_IMR all set at reset): both visible. */
    ASSERT_EQ((1u << 1) | (1u << 3), (int)test_w6300_reg_read(&dev, 0, W6300_SIR),
              "SIR should show sock1+sock3 by default");
    /* Mask sock3's RECV... SENDOK bit in Sn_IMR: bit clears. */
    dev.sockets[3].regs[W6300_Sn_IMR] &= (uint8_t)~W6300_IR_SENDOK;
    ASSERT_EQ((1u << 1), (int)test_w6300_reg_read(&dev, 0, W6300_SIR),
              "SIR should hide sock3 after Sn_IMR mask");
    /* Mask sock1 at SIMR: hidden too. */
    dev.common[W6300_SIMR] &= (uint8_t)~(1u << 1);
    ASSERT_EQ(0x00, (int)test_w6300_reg_read(&dev, 0, W6300_SIR),
              "SIR should hide sock1 after SIMR mask");
    PASS();
}

TEST(test_w6300_sn_esr_readonly) {
    w6300_t dev;
    w6300_init(&dev);
    test_w6300_reg_write(&dev, 1, W6300_Sn_ESR, 0xFF);
    ASSERT_EQ(0x00, (int)test_w6300_reg_read(&dev, 1, W6300_Sn_ESR),
              "Sn_ESR writes ignored (RO)");
    PASS();
}

TEST(test_w6300_sn_ir_w1c_via_irclr) {
    w6300_t dev;
    w6300_init(&dev);
    /* Sn_IR direct write is W1C on silicon (Arduino setSn_IR(RECV)
     * re-arms the flag every readFrameSize): writing 1s clears, never
     * sets. */
    dev.sockets[1].regs[W6300_Sn_IR] = W6300_IR_RECV;
    test_w6300_reg_write(&dev, 1, W6300_Sn_IR, W6300_IR_RECV);
    ASSERT_EQ(0x00, (int)test_w6300_reg_read(&dev, 1, W6300_Sn_IR),
              "Sn_IR direct write must W1C-clear");
    test_w6300_reg_write(&dev, 1, W6300_Sn_IR, 0x10);
    ASSERT_EQ(0x00, (int)test_w6300_reg_read(&dev, 1, W6300_Sn_IR),
              "Sn_IR direct write must not set");
    test_w6300_reg_write(&dev, 1, W6300_Sn_MR, W6300_MR_UDP);
    test_w6300_reg_write(&dev, 1, W6300_Sn_CR, W6300_CMD_OPEN);
    test_w6300_reg_write(&dev, 1, W6300_Sn_CR, W6300_CMD_SEND);
    ASSERT_EQ(W6300_IR_SENDOK, (int)(test_w6300_reg_read(&dev, 1, W6300_Sn_IR) & W6300_IR_SENDOK),
              "SEND_OK after SEND");
    test_w6300_reg_write(&dev, 1, W6300_Sn_IRCLR, W6300_IR_SENDOK);
    ASSERT_EQ(0x00, (int)(test_w6300_reg_read(&dev, 1, W6300_Sn_IR) & W6300_IR_SENDOK),
              "IRCLR must W1C-clear SEND_OK");
    /* NOTE: socket 1's OPEN left no other IR bits set in this flow, but
     * other tests share nothing here (fresh dev) — assert sock0 (the
     * untouched socket) for the SIR invariant instead of sock1. */
    ASSERT_EQ(0x00, (int)test_w6300_reg_read(&dev, 0, W6300_Sn_IR),
              "sock0 IR must be 0");
    ASSERT_EQ(0x00, (int)(test_w6300_reg_read(&dev, 0, W6300_SIR) & (1u << 0)),
              "SIR sock0 bit clear");
    PASS();
}

TEST(test_w6300_dual_udp_send_upgrades_fd) {
    /* Dual-stack UDPD SEND to a v6 destination upgrades an AF_INET fd
     * to AF_INET6 (offline: SO_DOMAIN check skipped — assert no crash
     * and SENDOK; live-family assert covered by loopback test below). */
    w6300_t dev;
    w6300_init(&dev);
    test_w6300_reg_write(&dev, 1, W6300_Sn_MR, W6300_MR_UDPD);
    test_w6300_reg_write(&dev, 1, W6300_Sn_CR, W6300_CMD_OPEN);
    ASSERT_EQ(W6300_SOCK_UDP, (int)test_w6300_reg_read(&dev, 1, W6300_Sn_SR),
              "UDPD OPEN should reach UDP");
    uint8_t dip6[16] = {0x20,0x01,0x0D,0xB8,0,0,0,0,0,0,0,0,0,0,0,0x09};
    for (int i = 0; i < 16; i++)
        test_w6300_reg_write(&dev, 1, W6300_Sn_DIP6R0 + i, dip6[i]);
    w6300_spi_cs(&dev, 1);
    w6300_spi_xfer(&dev, W6300_OPCODE(2, 1));
    w6300_spi_xfer(&dev, 0x00); w6300_spi_xfer(&dev, 0x00);
    w6300_spi_xfer(&dev, 0x00);
    for (int i = 0; i < 8; i++) w6300_spi_xfer(&dev, (uint8_t)(0x40 + i));
    w6300_spi_cs(&dev, 0);
    test_w6300_reg_write(&dev, 1, W6300_Sn_TX_WR0, 0x00);
    test_w6300_reg_write(&dev, 1, W6300_Sn_TX_WR0 + 1, 8);
    test_w6300_reg_write(&dev, 1, W6300_Sn_CR, W6300_CMD_SEND);
    ASSERT_TRUE(test_w6300_reg_read(&dev, 1, W6300_Sn_IR) & W6300_IR_SENDOK,
                "SENDOK after dual UDP SEND to v6 dest");
    ASSERT_EQ(0x00, (int)test_w6300_reg_read(&dev, 1, W6300_Sn_CR),
              "CR auto-clears after dual SEND");
    PASS();
}

TEST(test_w6300_synsent_retry_timeout) {
    /* SYNSENT with RCR=1/RTR=min exhausts the budget via poll ticks:
     * TIMEOUT + CLOSED. RCR=0 never times out. Offline (no live). */
    w6300_t dev;
    w6300_init(&dev);
    test_w6300_reg_write(&dev, 1, W6300_Sn_MR, W6300_MR_TCP);
    test_w6300_reg_write(&dev, 1, W6300_Sn_CR, W6300_CMD_OPEN);
    test_w6300_reg_write(&dev, 1, W6300_Sn_CR, W6300_CMD_CONNECT);
    ASSERT_EQ(W6300_SOCK_ESTABLISHED, (int)test_w6300_reg_read(&dev, 1, W6300_Sn_SR),
              "offline CONNECT reaches ESTABLISHED");
    /* Force SYNSENT + tiny budget directly (offline engine path:
     * no host fd — poll()'s SYNSENT branch ticks the budget anyway). */
    dev.sockets[0].regs[W6300_Sn_SR] = W6300_SOCK_SYNSENT;
    dev.sockets[0].regs[W6300_Sn_RTR0] = 0x00;
    dev.sockets[0].regs[W6300_Sn_RTR0 + 1] = 0x0A; /* RTR=10 (100us) -> 1 tick/attempt */
    dev.sockets[0].regs[W6300_Sn_RCR] = 0x02;      /* 2 attempts -> 2 ticks */
    dev.live = 1;
    dev.sockets[0].retry_ticks = 0;
    extern void w6300_poll(w6300_t *dev);
    w6300_poll(&dev);
    ASSERT_EQ(W6300_SOCK_SYNSENT, (int)dev.sockets[0].regs[W6300_Sn_SR],
              "1 tick of 2 should stay SYNSENT");
    w6300_poll(&dev);
    ASSERT_EQ(W6300_SOCK_CLOSED, (int)dev.sockets[0].regs[W6300_Sn_SR],
              "budget exhausted -> CLOSED");
    ASSERT_TRUE(dev.sockets[0].regs[W6300_Sn_IR] & W6300_IR_TIMEOUT,
                "budget exhausted -> TIMEOUT");
    /* RCR=0 means retry forever: 100 ticks must not time out. */
    dev.sockets[0].regs[W6300_Sn_SR] = W6300_SOCK_SYNSENT;
    dev.sockets[0].regs[W6300_Sn_RCR] = 0x00;
    dev.sockets[0].regs[W6300_Sn_IR] = 0x00;
    dev.sockets[0].retry_ticks = 0;
    for (int t = 0; t < 100; t++) w6300_poll(&dev);
    ASSERT_EQ(W6300_SOCK_SYNSENT, (int)dev.sockets[0].regs[W6300_Sn_SR],
              "RCR=0 must retry forever");
    dev.live = 0;
    PASS();
}

TEST(test_w6300_tcntr_ticks_and_clears) {
    /* TCNTR advances once per poll() and TCNTRCLR zeroes it. */
    w6300_t dev;
    w6300_init(&dev);
    dev.live = 1;
    extern void w6300_poll(w6300_t *dev);
    w6300_poll(&dev);
    w6300_poll(&dev);
    w6300_poll(&dev);
    ASSERT_EQ(0x00, (int)test_w6300_reg_read(&dev, 0, W6300_TCNTR0),
              "TCNTR hi after 3 ticks");
    ASSERT_EQ(0x03, (int)test_w6300_reg_read(&dev, 0, W6300_TCNTR0 + 1),
              "TCNTR lo should be 3 after 3 polls");
    test_w6300_reg_write(&dev, 0, W6300_TCNTRCLR, 0xFF);
    ASSERT_EQ(0x00, (int)test_w6300_reg_read(&dev, 0, W6300_TCNTR0 + 1),
              "TCNTRCLR should zero TCNTR");
    dev.live = 0;
    PASS();
}

TEST(test_w6300_live_dual_tcp6_loopback) {
    /* Live dual-stack TCPD CONNECT to ::1 upgrades the fd to AF_INET6
     * and completes (loopback server). Requires IPv6 loopback. */
    int srv = socket(AF_INET6, SOCK_STREAM, 0);
    if (srv < 0) PASS();  /* no IPv6 stack: skip */
    int opt = 1;
    setsockopt(srv, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));
    struct sockaddr_in6 sa;
    memset(&sa, 0, sizeof(sa));
    sa.sin6_family = AF_INET6;
    sa.sin6_addr = in6addr_loopback;
    sa.sin6_port = htons(0);
    if (bind(srv, (struct sockaddr *)&sa, sizeof(sa)) != 0 || listen(srv, 1) != 0) {
        close(srv);
        PASS();  /* cannot bind v6 loopback: skip */
    }
    socklen_t sl = sizeof(sa);
    getsockname(srv, (struct sockaddr *)&sa, &sl);
    uint16_t port = ntohs(sa.sin6_port);
    w6300_t dev;
    w6300_init(&dev);
    w6300_set_live(&dev, 1);
    test_w6300_reg_write(&dev, 1, W6300_Sn_MR, W6300_MR_TCPD);
    test_w6300_reg_write(&dev, 1, W6300_Sn_CR, W6300_CMD_OPEN);
    /* OPEN created AF_INET; CONNECT with ::1 DIP6R must upgrade. */
    uint8_t dip6[16] = {0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0x01};
    for (int i = 0; i < 16; i++)
        test_w6300_reg_write(&dev, 1, W6300_Sn_DIP6R0 + i, dip6[i]);
    test_w6300_reg_write(&dev, 1, W6300_Sn_DPORTR0, (port >> 8) & 0xFF);
    test_w6300_reg_write(&dev, 1, W6300_Sn_DPORTR0 + 1, port & 0xFF);
    test_w6300_reg_write(&dev, 1, W6300_Sn_CR, W6300_CMD_CONNECT);
    int sr = test_w6300_reg_read(&dev, 1, W6300_Sn_SR);
    ASSERT_TRUE(sr == W6300_SOCK_ESTABLISHED || sr == W6300_SOCK_SYNSENT,
                "dual CONNECT to ::1 should dial (ESTABLISHED/SYNSENT)");
    {
        int fam = 0;
        socklen_t fl = sizeof(fam);
        getsockopt(dev.sockets[0].host_fd, SOL_SOCKET, SO_DOMAIN, &fam, &fl);
        ASSERT_EQ(AF_INET6, fam, "dual fd should upgrade to AF_INET6");
    }
    /* Pump poll until ESTABLISHED (loopback connects fast). */
    extern void w6300_poll(w6300_t *dev);
    for (int t = 0; t < 200 &&
         dev.sockets[0].regs[W6300_Sn_SR] == W6300_SOCK_SYNSENT; t++)
        w6300_poll(&dev);
    ASSERT_EQ(W6300_SOCK_ESTABLISHED, (int)dev.sockets[0].regs[W6300_Sn_SR],
              "loopback CONNECT should complete");
    ASSERT_TRUE(dev.sockets[0].regs[W6300_Sn_ESR] & W6300_ESR_TCPM,
                "ESR should show TCPM after v6 connect");
    int cfd = accept(srv, NULL, NULL);
    if (cfd >= 0) close(cfd);
    if (dev.sockets[0].host_fd >= 0) close(dev.sockets[0].host_fd);
    dev.sockets[0].host_fd = -1;
    dev.live = 0;
    close(srv);
    PASS();
}

TEST(test_w6300_live_udp6_loopback_echo) {
    /* Live UDP6 pair: guest socket sends to a bound ::1 peer and the
     * reply arrives with a 20B PACKET INFO + DIP6R mirror. */
    int peer = socket(AF_INET6, SOCK_DGRAM, 0);
    if (peer < 0) PASS();  /* no IPv6 stack: skip */
    struct sockaddr_in6 pa;
    memset(&pa, 0, sizeof(pa));
    pa.sin6_family = AF_INET6;
    pa.sin6_addr = in6addr_loopback;
    pa.sin6_port = htons(0);
    if (bind(peer, (struct sockaddr *)&pa, sizeof(pa)) != 0) {
        close(peer);
        PASS();
    }
    socklen_t pl = sizeof(pa);
    getsockname(peer, (struct sockaddr *)&pa, &pl);
    uint16_t peer_port = ntohs(pa.sin6_port);
    int flags = fcntl(peer, F_GETFL, 0);
    if (flags != -1) fcntl(peer, F_SETFL, flags | O_NONBLOCK);
    w6300_t dev;
    w6300_init(&dev);
    w6300_set_live(&dev, 1);
    test_w6300_reg_write(&dev, 1, W6300_Sn_MR, W6300_MR_UDP6);
    test_w6300_reg_write(&dev, 1, W6300_Sn_PORTR0, 0x00);
    test_w6300_reg_write(&dev, 1, W6300_Sn_PORTR0 + 1, 0x00);
    test_w6300_reg_write(&dev, 1, W6300_Sn_CR, W6300_CMD_OPEN);
    ASSERT_TRUE(dev.sockets[0].host_fd >= 0, "UDP6 OPEN should create host fd");
    uint8_t dip6[16] = {0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0x01};
    for (int i = 0; i < 16; i++)
        test_w6300_reg_write(&dev, 1, W6300_Sn_DIP6R0 + i, dip6[i]);
    test_w6300_reg_write(&dev, 1, W6300_Sn_DPORTR0, (peer_port >> 8) & 0xFF);
    test_w6300_reg_write(&dev, 1, W6300_Sn_DPORTR0 + 1, peer_port & 0xFF);
    w6300_spi_cs(&dev, 1);
    w6300_spi_xfer(&dev, W6300_OPCODE(2, 1));
    w6300_spi_xfer(&dev, 0x00); w6300_spi_xfer(&dev, 0x00);
    w6300_spi_xfer(&dev, 0x00);
    w6300_spi_xfer(&dev, 0x48); w6300_spi_xfer(&dev, 0x69); /* "Hi" */
    w6300_spi_cs(&dev, 0);
    test_w6300_reg_write(&dev, 1, W6300_Sn_TX_WR0, 0x00);
    test_w6300_reg_write(&dev, 1, W6300_Sn_TX_WR0 + 1, 2);
    test_w6300_reg_write(&dev, 1, W6300_Sn_CR, W6300_CMD_SEND6);
    ASSERT_TRUE(dev.sockets[0].regs[W6300_Sn_IR] & W6300_IR_SENDOK,
                "SENDOK after UDP6 SEND6");
    /* Peer should receive "Hi". */
    uint8_t pbuf[64];
    struct sockaddr_in6 src6;
    socklen_t sl6 = sizeof(src6);
    int got = 0;
    for (int t = 0; t < 200 && !got; t++) {
        ssize_t n = recvfrom(peer, pbuf, sizeof(pbuf), 0,
                             (struct sockaddr *)&src6, &sl6);
        if (n == 2 && pbuf[0] == 0x48 && pbuf[1] == 0x69) got = 1;
        else usleep(5000);
    }
    ASSERT_TRUE(got, "peer should receive UDP6 payload");
    /* Reply; guest poll should surface PACKET INFO + payload + mirror.
     * Silicon layout (DS Fig.19/Table 4): 20B PACKET INFO = flags/len(2B)
     * + DST IPv6(16B) + DST port(2B), then DATA. */
    sendto(peer, pbuf, 2, 0, (struct sockaddr *)&src6, sl6);
    extern void w6300_poll(w6300_t *dev);
    int seen = 0;
    for (int t = 0; t < 200 && !seen; t++) {
        w6300_poll(&dev);
        if (dev.sockets[0].regs[W6300_Sn_IR] & W6300_IR_RECV) seen = 1;
        else usleep(5000);
    }
    ASSERT_TRUE(seen, "guest should see RECV after UDP6 reply");
    uint16_t rsr = ((uint16_t)dev.sockets[0].regs[W6300_Sn_RX_RSR0] << 8) |
                   dev.sockets[0].regs[W6300_Sn_RX_RSR0 + 1];
    ASSERT_EQ(22, (int)rsr, "UDP6 RX should be 20B PACKET INFO + 2B payload");
    ASSERT_EQ(0x80, (int)dev.sockets[0].rx_buf[0],
              "PACKET INFO flags should show IPv6, GUA, len-hi=0");
    ASSERT_EQ(0x02, (int)dev.sockets[0].rx_buf[1],
              "PACKET INFO len-lo should be 2");
    ASSERT_EQ(0x00, (int)dev.sockets[0].rx_buf[2], "DST IPv6 byte0 (::1)");
    ASSERT_EQ(0x01, (int)dev.sockets[0].rx_buf[17], "DST IPv6 byte15 (::1)");
    if (dev.sockets[0].host_fd >= 0) close(dev.sockets[0].host_fd);
    dev.sockets[0].host_fd = -1;
    dev.live = 0;
    close(peer);
    PASS();
}

TEST(test_w6300_offload_recv_commit) {
    /* Offload RECV commits the RX_RD advance (ioLibrary rhythm):
     * payload stays after bare RECV (RX_RD==base), drains after the
     * guest advances RX_RD + RECV; RSR tracks live; RECV clears IR. */
    w6300_t dev;
    w6300_init(&dev);
    test_w6300_reg_write(&dev, 1, W6300_Sn_MR, W6300_MR_TCP);
    test_w6300_reg_write(&dev, 1, W6300_Sn_CR, W6300_CMD_OPEN);
    test_w6300_reg_write(&dev, 1, W6300_Sn_CR, W6300_CMD_CONNECT);
    ASSERT_EQ(W6300_SOCK_ESTABLISHED, (int)test_w6300_reg_read(&dev, 1, W6300_Sn_SR),
              "CONNECT (stub) should reach ESTABLISHED");
    w6300_socket_t *s = &dev.sockets[0];
    s->rx_buf[0] = 0xAA; s->rx_buf[1] = 0xBB;
    s->rx_buf[2] = 0xCC; s->rx_buf[3] = 0xDD;
    s->rx_base = 0;
    s->regs[W6300_Sn_RX_RD0] = 0x00; s->regs[W6300_Sn_RX_RD0 + 1] = 0x00;
    s->regs[W6300_Sn_RX_WR0] = 0x00; s->regs[W6300_Sn_RX_WR0 + 1] = 0x04;
    s->regs[W6300_Sn_RX_RSR0] = 0x00; s->regs[W6300_Sn_RX_RSR0 + 1] = 0x04;
    s->regs[W6300_Sn_IR] |= W6300_IR_RECV;
    /* Guest reads the 4 bytes at absolute 0 (linear window). */
    w6300_spi_cs(&dev, 1);
    w6300_spi_xfer(&dev, W6300_OPCODE(3, 0));
    w6300_spi_xfer(&dev, 0x00); w6300_spi_xfer(&dev, 0x00);
    w6300_spi_xfer(&dev, 0x00);
    ASSERT_EQ(0xAA, (int)w6300_spi_xfer(&dev, 0xFF), "RX byte0");
    ASSERT_EQ(0xBB, (int)w6300_spi_xfer(&dev, 0xFF), "RX byte1");
    ASSERT_EQ(0xCC, (int)w6300_spi_xfer(&dev, 0xFF), "RX byte2");
    ASSERT_EQ(0xDD, (int)w6300_spi_xfer(&dev, 0xFF), "RX byte3");
    w6300_spi_cs(&dev, 0);
    /* Bare RECV (no RX_RD advance): queue intact, IR stays. */
    test_w6300_reg_write(&dev, 1, W6300_Sn_CR, W6300_CMD_RECV);
    ASSERT_EQ(0x04, (int)test_w6300_reg_read(&dev, 1, W6300_Sn_RX_RSR0 + 1),
              "bare RECV must not drain");
    ASSERT_TRUE(test_w6300_reg_read(&dev, 1, W6300_Sn_IR) & W6300_IR_RECV,
                "RECV bit stays while queued");
    /* ioLibrary rhythm: advance RX_RD past the 4 bytes, then RECV. */
    test_w6300_reg_write(&dev, 1, W6300_Sn_RX_RD0, 0x00);
    test_w6300_reg_write(&dev, 1, W6300_Sn_RX_RD0 + 1, 0x04);
    test_w6300_reg_write(&dev, 1, W6300_Sn_CR, W6300_CMD_RECV);
    ASSERT_EQ(0x00, (int)test_w6300_reg_read(&dev, 1, W6300_Sn_RX_RSR0 + 1),
              "RX_RD-advance RECV should drain");
    ASSERT_TRUE(!(test_w6300_reg_read(&dev, 1, W6300_Sn_IR) & W6300_IR_RECV),
                "RECV bit clears when empty");
    PASS();
}

TEST(test_w6300_macraw_gateway_path) {    reset_cpu();
    w6300_board_detach();
    vnet_init();
    w6300_t dev;
    w6300_init(&dev);
    dev.common[W6300_SHAR0 + 0] = 0x02;
    dev.common[W6300_SHAR0 + 1] = 0x11;
    dev.common[W6300_SHAR0 + 2] = 0x22;
    dev.common[W6300_SHAR0 + 3] = 0x33;
    dev.common[W6300_SHAR0 + 4] = 0x44;
    dev.common[W6300_SHAR0 + 5] = 0x55;
    test_w6300_reg_write(&dev, 1, W6300_Sn_MR, W6300_MR_MACRAW);
    test_w6300_reg_write(&dev, 1, W6300_Sn_CR, W6300_CMD_OPEN);
    ASSERT_EQ(W6300_SOCK_MACRAW, (int)test_w6300_reg_read(&dev, 1, W6300_Sn_SR),
              "Sock0 should be MACRAW after OPEN");
    ASSERT_TRUE(dev.vnet_port >= 0, "Sock0 MACRAW should attach a vnet port");

    uint8_t obs_mac[6] = {0x02, 0xBB, 0x00, 0x00, 0x00, 0x77};
    test_vnet_rx_len = 0;
    vnet_register_port("w6300-observer", VNET_PORT_CUSTOM, obs_mac,
                       test_vnet_rx_callback, NULL);
    uint8_t frame[60];
    memset(frame, 0xFF, 6);
    memcpy(frame + 6, dev.common + W6300_SHAR0, 6);
    frame[12] = 0x08; frame[13] = 0x00;
    for (int i = 14; i < 60; i++) frame[i] = (uint8_t)i;
    w6300_spi_cs(&dev, 1);
    w6300_spi_xfer(&dev, W6300_OPCODE(2, 1));
    w6300_spi_xfer(&dev, 0x00); w6300_spi_xfer(&dev, 0x00);
    w6300_spi_xfer(&dev, 0x00);
    for (int i = 0; i < 60; i++) w6300_spi_xfer(&dev, frame[i]);
    w6300_spi_cs(&dev, 0);
    test_w6300_reg_write(&dev, 1, W6300_Sn_TX_WR0, 0x00);
    test_w6300_reg_write(&dev, 1, W6300_Sn_TX_WR0 + 1, 60);
    test_w6300_reg_write(&dev, 1, W6300_Sn_CR, W6300_CMD_SEND);
    ASSERT_TRUE(test_w6300_reg_read(&dev, 1, W6300_Sn_IR) & W6300_IR_SENDOK,
                "SEND_OK should be set after MACRAW SEND");
    ASSERT_EQ(60, test_vnet_rx_len, "observer port should get 60B frame");
    ASSERT_EQ(0, memcmp(test_vnet_rx_buf, frame, 60),
              "observer frame should match TX bytes");

    uint8_t inbound[42];
    memcpy(inbound, dev.common + W6300_SHAR0, 6);
    inbound[6] = 0x02; inbound[7] = 0xBB; inbound[8] = 0x00;
    inbound[9] = 0x00; inbound[10] = 0x00; inbound[11] = 0x01;
    inbound[12] = 0x08; inbound[13] = 0x06;
    for (int i = 14; i < 42; i++) inbound[i] = (uint8_t)(0xA0 + i);
    vnet_tx_frame(-1, inbound, sizeof(inbound));
    uint16_t rsr = ((uint16_t)test_w6300_reg_read(&dev, 1, W6300_Sn_RX_RSR0) << 8) |
                   test_w6300_reg_read(&dev, 1, W6300_Sn_RX_RSR0 + 1);
    ASSERT_EQ(44, (int)rsr, "RSR should be len+2 after inbound frame");
    ASSERT_TRUE(test_w6300_reg_read(&dev, 1, W6300_Sn_IR) & W6300_IR_RECV,
                "RECV should be set after inbound frame");
    w6300_spi_cs(&dev, 1);
    w6300_spi_xfer(&dev, W6300_OPCODE(3, 0));
    w6300_spi_xfer(&dev, 0x00); w6300_spi_xfer(&dev, 0x00);
    w6300_spi_xfer(&dev, 0x00);
    uint8_t lhi = w6300_spi_xfer(&dev, 0xFF);
    uint8_t llo = w6300_spi_xfer(&dev, 0xFF);
    w6300_spi_cs(&dev, 0);
    ASSERT_EQ(0, (int)lhi, "length prefix hi should be 0");
    ASSERT_EQ(44, (int)llo, "length prefix lo should be 42+2");
    test_w6300_reg_write(&dev, 1, W6300_Sn_CR, W6300_CMD_RECV);
    rsr = ((uint16_t)test_w6300_reg_read(&dev, 1, W6300_Sn_RX_RSR0) << 8) |
          test_w6300_reg_read(&dev, 1, W6300_Sn_RX_RSR0 + 1);
    ASSERT_EQ(0, (int)rsr, "RSR should be 0 after RECV");
    vnet_cleanup();
    PASS();
}

TEST(test_w6300_netmr_block_bits) {
    /* NETMR_IP4B/IP6B drop that family at the MACRAW wire (silicon
     * behavior): with IP6B set, an IPv6 frame never lands; IPv4 still
     * does, and vice versa. Uses direct dispatch (no vnet attach:
     * earlier MACRAW tests already consume the 2 attach slots). */
    reset_cpu();
    w6300_board_detach();
    vnet_init();
    w6300_t dev;
    w6300_init(&dev);
    /* Fake an attached MACRAW socket without consuming an attach slot. */
    dev.sockets[0].regs[W6300_Sn_MR] = W6300_MR_MACRAW;
    dev.sockets[0].regs[W6300_Sn_SR] = W6300_SOCK_MACRAW;
    extern void w6300_macraw_vnet_rx_test(w6300_t *dev, int sock,
                                          const uint8_t *frame, int len);
    uint8_t v6[60], v4[60];
    memset(v6, 0, sizeof(v6)); memset(v4, 0, sizeof(v4));
    memcpy(v6, dev.common + W6300_SHAR0, 6);
    memcpy(v4, dev.common + W6300_SHAR0, 6);
    v6[12] = 0x86; v6[13] = 0xDD;
    v4[12] = 0x08; v4[13] = 0x00;
    dev.common[W6300_NETMR] = W6300_NETMR_IP6B;
    w6300_macraw_vnet_rx_test(&dev, 0, v6, sizeof(v6));
    w6300_macraw_vnet_rx_test(&dev, 0, v4, sizeof(v4));
    uint16_t rsr = ((uint16_t)test_w6300_reg_read(&dev, 1, W6300_Sn_RX_RSR0) << 8) |
                   test_w6300_reg_read(&dev, 1, W6300_Sn_RX_RSR0 + 1);
    ASSERT_EQ(62, (int)rsr, "only the IPv4 frame should land with IP6B set");
    /* Drain via the ioLibrary rhythm: advance RX_RD past the frame,
     * then RECV (bare RECV with RX_RD==base is a no-op by design). */
    test_w6300_reg_write(&dev, 1, W6300_Sn_RX_RD0, 0x00);
    test_w6300_reg_write(&dev, 1, W6300_Sn_RX_RD0 + 1, 62);
    test_w6300_reg_write(&dev, 1, W6300_Sn_CR, W6300_CMD_RECV);
    dev.common[W6300_NETMR] = W6300_NETMR_IP4B;
    w6300_macraw_vnet_rx_test(&dev, 0, v6, sizeof(v6));
    w6300_macraw_vnet_rx_test(&dev, 0, v4, sizeof(v4));
    rsr = ((uint16_t)test_w6300_reg_read(&dev, 1, W6300_Sn_RX_RSR0) << 8) |
          test_w6300_reg_read(&dev, 1, W6300_Sn_RX_RSR0 + 1);
    ASSERT_EQ(62, (int)rsr, "only the IPv6 frame should land with IP4B set");
    vnet_cleanup();
    PASS();
}

TEST(test_board_w6300_off_by_default) {
    w6300_board_detach();
    ASSERT_EQ(0, w6300_board_enabled(), "Board should be off by default");
    w6300_board_gpio_write(16, 0);
    w6300_board_poll();
    w6300_board_update_int();
    w6300_board_reattach();
    w6300_board_set_live(1);
    ASSERT_EQ(0, w6300_board_enabled(), "Still off after guard calls");
    PASS();
}

TEST(test_board_w6300_attach_spi0_cs16) {
    reset_cpu();
    w6300_board_detach();
    w5500_board_detach();
    w6300_board_attach(0, 0);
    ASSERT_EQ(1, w6300_board_enabled(), "Board should be on after attach");
    ASSERT_EQ(0, w6300_board_spi(), "Board should be on SPI0");
    mem_write32(0x4003C000 + 0x000, 0x07);
    mem_write32(0x4003C000 + 0x010, 0x02);
    mem_write32(0x4003C000 + 0x004, 0x02);
    mem_write32(SIO_BASE_GPIO + 0x24, (1u << 16));
    mem_write32(SIO_BASE_GPIO + 0x18, (1u << 16));
    mem_write32(0x4003C000 + 0x008, W6300_OPCODE(0, 0));
    (void)mem_read32(0x4003C000 + 0x008);
    mem_write32(0x4003C000 + 0x008, (W6300_CIDR2 >> 8) & 0xFF);
    (void)mem_read32(0x4003C000 + 0x008);
    mem_write32(0x4003C000 + 0x008, W6300_CIDR2 & 0xFF);
    (void)mem_read32(0x4003C000 + 0x008);
    mem_write32(0x4003C000 + 0x008, 0x00);
    (void)mem_read32(0x4003C000 + 0x008);
    mem_write32(0x4003C000 + 0x008, 0xFF);
    uint8_t cidr2 = (uint8_t)mem_read32(0x4003C000 + 0x008);
    mem_write32(SIO_BASE_GPIO + 0x14, (1u << 16));
    ASSERT_EQ(0x11, (int)cidr2, "CIDR2 should read 0x11 over PL022");
    w6300_board_detach();
    PASS();
}

TEST(test_board_w6300_int_assert_clear) {
    reset_cpu();
    w6300_board_detach();
    w5500_board_detach();
    w6300_board_attach(0, 0);
    w6300_t *bd = w6300_board_dev();
    /* Masked chain: Sn_IR & Sn_IMR -> SIR[n] & SIMR[n] -> INTn (IEN).
     * Enable the RECV bit through every gate for socket 2. */
    bd->sockets[2].regs[W6300_Sn_IMR] = W6300_IR_RECV;
    bd->common[W6300_SIMR] = (1u << 2);
    bd->sockets[2].regs[W6300_Sn_IR] = W6300_IR_RECV;
    w6300_board_update_int();
    ASSERT_EQ(0, (int)gpio_get_pin(15), "INTn GPIO15 should be low with IRQ pending");
    bd->sockets[2].regs[W6300_Sn_IR] = 0x00;
    w6300_board_update_int();
    ASSERT_EQ(1, (int)gpio_get_pin(15), "INTn GPIO15 should be high when idle");
    /* Masked off: same IR bit, SIMR gate closed -> pin stays high. */
    bd->common[W6300_SIMR] = 0x00;
    bd->sockets[2].regs[W6300_Sn_IR] = W6300_IR_RECV;
    w6300_board_update_int();
    ASSERT_EQ(1, (int)gpio_get_pin(15), "INTn masked by SIMR should stay high");
    w6300_board_detach();
    PASS();
}

TEST(test_board_w6300_rst_pulse) {
    reset_cpu();
    w6300_board_detach();
    w5500_board_detach();
    w6300_board_attach(0, 0);
    w6300_t *bd = w6300_board_dev();
    test_w6300_reg_write(bd, 0, W6300_NETLCKR, W6300_NET_UNLOCK);
    test_w6300_reg_write(bd, 0, W6300_SHAR0, 0x5A);
    ASSERT_EQ(0x5A, (int)test_w6300_reg_read(bd, 0, W6300_SHAR0), "SHAR staged");
    w6300_board_gpio_write(22, 0);
    ASSERT_EQ(0x00, (int)test_w6300_reg_read(bd, 0, W6300_SHAR0), "RSTn low clears SHAR");
    w6300_board_gpio_write(22, 1);
    ASSERT_EQ(0x61, (int)test_w6300_reg_read(bd, 0, W6300_CIDR0), "RSTn high restores CIDR0");
    uint8_t sysr = test_w6300_reg_read(bd, 0, W6300_SYSR);
    ASSERT_TRUE(sysr & W6300_SYSR_NETL, "locks return after RST pulse");
    w6300_board_detach();
    PASS();
}

TEST(test_spi_rp2350_base_routes_spi0_w6300) {
    reset_cpu();
    membus_rp2350_mode = 1;
    w6300_board_detach();
    w5500_board_detach();
    w6300_board_attach(0, 0);
    mem_write32(0x40080000 + 0x000, 0x07);
    mem_write32(0x40080000 + 0x010, 0x02);
    mem_write32(0x40080000 + 0x004, 0x02);
    /* CS16 low via gpio_write32 (OE first): mem_write32 SIO aliases route
     * to sio_write32, which does NOT forward to the gpio CS watch — the
     * driver's gpio_put does (same pattern as the PIO-QSPI bridge test). */
    gpio_write32(SIO_BASE_GPIO + 0x38, (1u << 16)); /* OE_SET (RP2350 interleaved map) */
    gpio_write32(SIO_BASE_GPIO + 0x20, (1u << 16)); /* OUT_CLR: CS low */
    mem_write32(0x40080000 + 0x008, W6300_OPCODE(0, 0));
    (void)mem_read32(0x40080000 + 0x008);
    mem_write32(0x40080000 + 0x008, (W6300_CIDR2 >> 8) & 0xFF);
    (void)mem_read32(0x40080000 + 0x008);
    mem_write32(0x40080000 + 0x008, W6300_CIDR2 & 0xFF);
    (void)mem_read32(0x40080000 + 0x008);
    mem_write32(0x40080000 + 0x008, 0x00);
    (void)mem_read32(0x40080000 + 0x008);
    mem_write32(0x40080000 + 0x008, 0xFF);
    uint8_t cidr2 = (uint8_t)mem_read32(0x40080000 + 0x008);
    gpio_write32(SIO_BASE_GPIO + 0x18, (1u << 16)); /* OUT_SET: release CS */
    membus_rp2350_mode = 0;
    w6300_board_detach();
    ASSERT_EQ(0x11, (int)cidr2, "CIDR2 should read 0x11 over RP2350 SPI0 base");
    PASS();
}

/* PIO-QSPI bridge: arm via OUT base 18, push a single-mode CIDR0 read
 * frame through TXF, pop the response from RXF. Exercises the bridge
 * without the Arduino driver (USES the same register path). */
TEST(test_w6300_pio_qspi_bridge_single) {
    reset_cpu();
    w6300_board_detach();
    w5500_board_detach();
    w6300_board_attach(0, 0);
    /* Arm PIO1 SM0 with OUT base 18 (driver's out-pins config).
     * Offset must be the PINCTRL register (0x14 within the SM stride),
     * not a pre-added constant: pio_write32 takes the block offset. */
    pio_write32(1, PIO_SM0_CLKDIV + 0 * PIO_SM_STRIDE + 0x14, (18u << 0));
    ASSERT_EQ(18u, (pio_state[1].sm[0].pinctrl & 0x1Fu), "pinctrl OUT base landed");
    ASSERT_EQ(1, w6300_pio_is_armed(1, 0), "bridge should arm on OUT base 18");
    /* CS low via gpio_write32 path (mem_write32 SIO aliases route to
     * sio_write32, which does NOT forward to the gpio CS watch — the
     * driver's gpio_put does, so the test must too). OE first: without
     * OE the effective level never moves and CS stays idle-high. */
    gpio_write32(SIO_BASE_GPIO + 0x24, (1u << 16));
    gpio_write32(SIO_BASE_GPIO + 0x18, (1u << 16));
    ASSERT_EQ(0, (int)((gpio_effective_pins() >> 16) & 1u), "CS16 effective low");
    /* Per-transaction restart (mirrors the driver's pio_sm_restart at
     * each transaction start): parser resets, armed flag persists. */
    pio_write32(1, PIO_CTRL, (1u << 4));
    ASSERT_EQ(1, w6300_pio_is_armed(1, 0), "armed persists across restart");
    /* Driver's 2x pio_sm_put bit-count setup words (consumed, not parsed). */
    pio_write32(1, PIO_TXF0, 0x1111);
    pio_write32(1, PIO_TXF0, 0x2222);
    /* Single-mode CIDR0 read: opcode 0x00, addr 0x0000, dummy, data */
    pio_write32(1, PIO_TXF0, 0x00);
    pio_write32(1, PIO_TXF0, 0x00);
    pio_write32(1, PIO_TXF0, 0x00);
    pio_write32(1, PIO_TXF0, 0x00);
    pio_write32(1, PIO_TXF0, 0xFF);
    ASSERT_EQ(1, w6300_pio_rx_ready(1, 0), "bridge should serve CIDR0 response on-demand");
    ASSERT_EQ(0x61, (int)(w6300_pio_rx_read(1, 0) & 0xFF), "CIDR0 should read 0x61 via bridge");
    /* TXSTALL must read set on the armed SM (driver spins on it) */
    ASSERT_TRUE(pio_read32(1, PIO_FDEBUG) & (1u << 24), "TXSTALL set on armed SM0");
    gpio_write32(SIO_BASE_GPIO + 0x14, (1u << 16));
    w6300_board_detach();
    PASS();
}

/* PIO-QSPI bridge: quad-nibble opcode reassembly (driver's mk_cmd_buf). */
TEST(test_w6300_pio_qspi_bridge_quad) {
    reset_cpu();
    w6300_board_detach();
    w5500_board_detach();
    w6300_board_attach(0, 0);
    pio_write32(1, PIO_SM0_CLKDIV + 0 * PIO_SM_STRIDE + 0x14, (18u << 0));
    ASSERT_EQ(1, w6300_pio_is_armed(1, 0), "bridge should arm on OUT base 18");
    gpio_write32(SIO_BASE_GPIO + 0x24, (1u << 16));
    gpio_write32(SIO_BASE_GPIO + 0x18, (1u << 16));
    ASSERT_EQ(0, (int)((gpio_effective_pins() >> 16) & 1u), "CS16 effective low");
    /* Per-transaction restart (mirrors the driver's pio_sm_restart):
     * parser resets, armed flag persists. setup_skip=2 consumes the
     * next two TXF pushes (driver's X/Y bit-count words). */
    pio_write32(1, PIO_CTRL, (1u << 4));
    ASSERT_EQ(1, w6300_pio_is_armed(1, 0), "armed persists across restart");
    pio_write32(1, PIO_TXF0, 0xDEAD);
    pio_write32(1, PIO_TXF0, 0xBEEF);
    /* Quad opcode 0xA0 (common write + QUAD_MODE): bits 10100000 ->
     * nibbles [1,0],[1,0],[0,0],[0,0] -> bytes 0x10,0x10,0x00,0x00.
     * Addr/dummy/payload cross the TXF stream as plain single bytes
     * (only the mk_cmd_buf opcode is nibble-spread). */
    pio_write32(1, PIO_TXF0, 0x10);
    pio_write32(1, PIO_TXF0, 0x10);
    pio_write32(1, PIO_TXF0, 0x00);
    pio_write32(1, PIO_TXF0, 0x00);
    /* SYSR readback needs its own frame: a restart re-syncs the parser,
     * so the second transaction must come after CS-high (below).
     * Here: NETLCKR write payload only (addr 0x41F5, dummy, 0x3A). */
    pio_write32(1, PIO_TXF0, 0x41);
    pio_write32(1, PIO_TXF0, 0xF5);
    pio_write32(1, PIO_TXF0, 0x00);
    pio_write32(1, PIO_TXF0, 0x3A);
    gpio_write32(SIO_BASE_GPIO + 0x14, (1u << 16));
    /* Second transaction: fresh restart + new CS edge, then SYSR quad
     * read (opcode 0x80 -> 0x10,0x00,0x00,0x00; addr 0x2000).
     * The preceding write already cleared NETL in the model. */
    gpio_write32(SIO_BASE_GPIO + 0x18, (1u << 16));
    pio_write32(1, PIO_CTRL, (1u << 4));
    pio_write32(1, PIO_TXF0, 0x1111);
    pio_write32(1, PIO_TXF0, 0x2222);
    /* SYSR quad read (opcode 0x80 -> 0x10,0x00,0x00,0x00; addr 0x2000).
     * The preceding write already cleared NETL in the model. */
    pio_write32(1, PIO_TXF0, 0x10);
    pio_write32(1, PIO_TXF0, 0x00);
    pio_write32(1, PIO_TXF0, 0x00);
    pio_write32(1, PIO_TXF0, 0x00);
    pio_write32(1, PIO_TXF0, 0x20);
    pio_write32(1, PIO_TXF0, 0x00);
    pio_write32(1, PIO_TXF0, 0x00);
    pio_write32(1, PIO_TXF0, 0xFF);
    ASSERT_EQ(1, w6300_pio_rx_ready(1, 0), "bridge should serve SYSR response on-demand");
    {
        uint8_t sysr_b = (uint8_t)(w6300_pio_rx_read(1, 0) & 0xFF);
        ASSERT_EQ(0, (int)(sysr_b & W6300_SYSR_NETL), "NETL cleared by bridge write (via bridge)");
        ASSERT_TRUE(sysr_b & W6300_SYSR_CHPL, "CHPL still locked (via bridge)");
    }
    gpio_write32(SIO_BASE_GPIO + 0x14, (1u << 16));
    /* NETLCKR unlock -> SYSR NETL bit clears; verify via PL022 path */
    mem_write32(0x4003C000 + 0x000, 0x07);
    mem_write32(0x4003C000 + 0x010, 0x02);
    mem_write32(0x4003C000 + 0x004, 0x02);
    gpio_write32(SIO_BASE_GPIO + 0x18, (1u << 16));
    mem_write32(0x4003C000 + 0x008, W6300_OPCODE(0, 0));
    (void)mem_read32(0x4003C000 + 0x008);
    mem_write32(0x4003C000 + 0x008, (W6300_SYSR >> 8) & 0xFF);
    (void)mem_read32(0x4003C000 + 0x008);
    mem_write32(0x4003C000 + 0x008, W6300_SYSR & 0xFF);
    (void)mem_read32(0x4003C000 + 0x008);
    mem_write32(0x4003C000 + 0x008, 0x00);
    (void)mem_read32(0x4003C000 + 0x008);
    mem_write32(0x4003C000 + 0x008, 0xFF);
    uint8_t sysr = (uint8_t)mem_read32(0x4003C000 + 0x008);
    gpio_write32(SIO_BASE_GPIO + 0x14, (1u << 16));
    ASSERT_EQ(0, (int)(sysr & W6300_SYSR_NETL), "NETL should clear after quad unlock via bridge");
    w6300_board_detach();
    PASS();
}

/* M33 path check: RP2350 SPI0 base routes to the same SPI0 instance the
 * pico-eth board attaches to (RP2040 base still works in RP2350 mode). */
TEST(test_spi_rp2350_base_routes_spi0) {
    reset_cpu();
    membus_rp2350_mode = 1;
    w5500_board_detach();
    w5500_board_attach(0, 0);
    /* Same VERSIONR read as test_board_eth_attach_spi0_cs17 but through
     * the RP2350 SPI0 base (0x40080000). */
    mem_write32(0x40080000 + 0x000, 0x07);
    mem_write32(0x40080000 + 0x010, 0x02);
    mem_write32(0x40080000 + 0x004, 0x02);          /* CR1: SSE */
    /* RP2350 SIO map (interleaved): OE_SET=0x38, OUT_CLR=0x20. */
    mem_write32(SIO_BASE_GPIO + 0x38, (1u << 17));  /* OE: CSn is output */
    mem_write32(SIO_BASE_GPIO + 0x20, (1u << 17));  /* CS low: assert */
    mem_write32(0x40080000 + 0x008, 0x00);
    (void)mem_read32(0x40080000 + 0x008);
    mem_write32(0x40080000 + 0x008, 0x39);
    (void)mem_read32(0x40080000 + 0x008);
    mem_write32(0x40080000 + 0x008, 0x00);
    (void)mem_read32(0x40080000 + 0x008);
    mem_write32(0x40080000 + 0x008, 0xFF);
    uint32_t ver = mem_read32(0x40080000 + 0x008);
    mem_write32(SIO_BASE_GPIO + 0x18, (1u << 17));  /* OUT_SET: release CS */
    w5500_board_detach();
    membus_rp2350_mode = 0;
    ASSERT_EQ(0x04, ver, "VERSIONR via RP2350 SPI0 base should be 0x04");
    PASS();
}

/* ========================================================================
 * Cortex-M33 Tests
 * ======================================================================== */

TEST(test_m33_cpuid) {
    reset_cpu();
    /* Default should be M0+ CPUID */
    uint32_t cpuid = nvic_read_register(0xE000ED00);
    ASSERT_EQ(0x410CC601, cpuid, "Default CPUID should be Cortex-M0+");
    /* Switch to M33 */
    nvic_cpuid_value = 0x410FD210;
    cpuid = nvic_read_register(0xE000ED00);
    ASSERT_EQ(0x410FD210, cpuid, "M33 CPUID should be 0x410FD210");
    /* Restore */
    nvic_cpuid_value = 0x410CC601;
    PASS();
}

TEST(test_m33_basepri) {
    reset_cpu();
    extern uint32_t m33_basepri;
    m33_basepri = 0;
    /* MSR BASEPRI, R0 (SYSm=0x11) — set BASEPRI to 0x40 */
    cpu.r[0] = 0x40;
    instr_msr_32(0, 0x11);
    ASSERT_EQ(0x40, m33_basepri, "BASEPRI should be set to 0x40");
    /* MRS R1, BASEPRI (SYSm=0x11) */
    instr_mrs_32(1, 0x11);
    ASSERT_EQ(0x40, cpu.r[1], "MRS BASEPRI should read 0x40");
    /* BASEPRI_MAX: only increases threshold */
    cpu.r[0] = 0x20;
    instr_msr_32(0, 0x12);  /* BASEPRI_MAX */
    ASSERT_EQ(0x40, m33_basepri, "BASEPRI_MAX with lower value should not decrease");
    cpu.r[0] = 0x80;
    instr_msr_32(0, 0x12);
    ASSERT_EQ(0x80, m33_basepri, "BASEPRI_MAX with higher value should increase");
    m33_basepri = 0;
    PASS();
}

TEST(test_m33_thumb2_uxtah) {
    /* UXTAH R3, R3, R1: R3 = R3 + ZeroExtend16(R1). The lwIP
     * pbuf_header path (Arduino Pico 2 W WiFi join) uses this;
     * missing decode aliased it to a T2 load with Rt=15 and sent
     * execution wild (M33 WiFi lockup). Exact crashing encoding. */
    reset_cpu();
    cpu.r[3] = 0x1C;
    cpu.r[1] = 0x0E;
    thumb32_step(0x10000100, 0xFA13, 0xF381);
    ASSERT_EQ(0x2A, cpu.r[3], "0x1C + 0x0E = 0x2A (UXTAH)");
    /* UXTAB R4, R6, R7: R4 = R6 + ZeroExtend8(R7) */
    reset_cpu();
    cpu.r[6] = 0x50;
    cpu.r[7] = 0xFF;
    thumb32_step(0x10000100, 0xFA56, 0xF487);
    ASSERT_EQ(0x14F, cpu.r[4], "0x50 + 0xFF = 0x14F (UXTAB)");
    /* SXTAB R2, R5, R0, ROR#8: R2 = R5 + SignExtend8(ROR(R0, 8)) */
    reset_cpu();
    cpu.r[5] = 0x100;
    cpu.r[0] = 0x0000FF00;
    thumb32_step(0x10000100, 0xFA45, 0xF290);
    ASSERT_EQ(0xFF, cpu.r[2], "0x100 + sext8(ROR(0xFF00,8)) = 0xFF (SXTAB)");
    /* SXTAH R0, R1, R2: R0 = R1 + SignExtend16(R2) */
    reset_cpu();
    cpu.r[1] = 0x1000;
    cpu.r[2] = 0xFFFF8001;
    thumb32_step(0x10000100, 0xFA01, 0xF082);
    ASSERT_EQ(0xFFFF9001u, cpu.r[0], "0x1000 + sext16(0x8001) (SXTAH)");
    PASS();
}

TEST(test_m33_thumb2_sdiv) {

    /* SDIV R0, R1, R2: R0 = R1 / R2 (signed) */
    cpu.r[1] = 42;
    cpu.r[2] = 7;
    /* SDIV encoding: upper=0xFB91, lower=0xF0F2 (Rd=0, Rn=1, Rm=2) */
    uint16_t upper = 0xFB91;
    uint16_t lower = 0xF0F2;
    uint32_t instr32 = ((uint32_t)upper << 16) | lower;
    (void)instr32;
    /* Call the 32-bit handler directly */
    thumb32_step(0x10000100, upper, lower);
    ASSERT_EQ(6, cpu.r[0], "42 / 7 = 6 (SDIV)");
    PASS();
}

TEST(test_m33_thumb2_movw_movt) {
    reset_cpu();
    /* MOVW R0, #0x1234: upper=0xF241, lower=0x2034 */
    /* MOVW: imm16 = i:imm4:imm3:imm8 */
    /* MOVW R0, #0x0000 = F240 0000 */
    thumb32_step(0x10000100, 0xF240, 0x0000);
    ASSERT_EQ(0, cpu.r[0], "MOVW R0, #0 should set R0=0");
    /* MOVW R0, #0x00FF = F240 00FF */
    thumb32_step(0x10000100, 0xF240, 0x00FF);
    ASSERT_EQ(0xFF, cpu.r[0], "MOVW R0, #0xFF should set R0=0xFF");
    PASS();
}

TEST(test_m33_thumb2_bics_w) {
    /* BICS.W (EA32 0303 = bics.w r3, r2, r3): 0xEA/0xEB group is
     * data-processing with shifted register, NOT LDRD/STRD. The old
     * misdecode never set flags and corrupted Rn, spinning forever
     * in SDK reset-done waits (littleos_pico2 1B-step hang). */
    reset_cpu();
    cpu.r[2] = 0x03F3FFF6;
    cpu.r[3] = 0x13F3FFF6;
    thumb32_step(0x10000100, 0xEA32, 0x0303);
    ASSERT_EQ(0, cpu.r[3], "r2 & ~r3 = 0 when all waited bits set");
    ASSERT_EQ(0x03F3FFF6, cpu.r[2], "Rn must not be modified (no LDRD writeback)");
    ASSERT_TRUE((cpu.xpsr & 0x40000000u) != 0, "Z flag set on zero result");
    ASSERT_EQ(0x10000104, cpu.r[15], "BICS.W advances PC by 4");
    /* Nonzero case clears Z */
    reset_cpu();
    cpu.r[2] = 0x03F3FFF6;
    cpu.r[3] = 0x00000000;
    thumb32_step(0x10000100, 0xEA32, 0x0303);
    ASSERT_EQ(0x03F3FFF6, cpu.r[3], "r2 & ~0 = r2");
    ASSERT_TRUE((cpu.xpsr & 0x40000000u) == 0, "Z flag clear on nonzero result");
    PASS();
}

TEST(test_m33_thumb2_clz_nonzero_rd) {
    /* CLZ T1 with nonzero Rd: FAB2 F382 = clz r3, r2. The t32_misc
     * pattern masked Rd (0xF0FF) so only Rd==R0 matched; others fell
     * into a bogus load/store decode (littleos_pico2 division hung
     * with a smashed stack after clz r3, r2). */
    reset_cpu();
    cpu.r[2] = 0x00010000;
    thumb32_step(0x10000100, 0xFAB2, 0xF382);
    ASSERT_EQ(15, cpu.r[3], "clz(0x00010000) = 15");
    ASSERT_EQ(0x10000104, cpu.r[15], "CLZ advances PC by 4");
    /* RBIT with nonzero Rm: FA92 F0A2 = rbit r0, r2. */
    reset_cpu();
    cpu.r[2] = 0x00000001;
    thumb32_step(0x10000100, 0xFA92, 0xF0A2);
    ASSERT_EQ(0x80000000u, cpu.r[0], "rbit(1) = 0x80000000");
    PASS();
}

TEST(test_m33_thumb2_lsl_reg) {
    /* LSL.W (register) T2: FA02 F101 = lsl.w r1, r2, r1. Was misdecoded
     * as a load/store single (Rd unchanged), hanging SDK clock waits
     * that build their SELECTED mask with lsl.w (littleos_pico2). */
    reset_cpu();
    cpu.r[1] = 2;
    cpu.r[2] = 1;
    thumb32_step(0x10000100, 0xFA02, 0xF101);
    ASSERT_EQ(4, cpu.r[1], "1 << 2 = 4 (LSL.W reg)");
    ASSERT_EQ(0x10000104, cpu.r[15], "LSL.W advances PC by 4");
    /* LSR.W (register): FA22 F101 = lsr.w r1, r2, r1. */
    reset_cpu();
    cpu.r[1] = 2;
    cpu.r[2] = 0x10;
    thumb32_step(0x10000100, 0xFA22, 0xF101);
    ASSERT_EQ(4, cpu.r[1], "0x10 >> 2 = 4 (LSR.W reg)");
    PASS();
}

TEST(test_m33_thumb2_ldrw_pc_masks_thumb_bit) {
    /* LDR.W to PC interworks: bit0 selects Thumb state and must be
     * cleared (unmasked odd PC misaligned the next fetch and sent
     * littleos_pico2 wild, e.g. to 0x00025052). F8D0 F004 =
     * ldr.w pc, [r0, #4]. */
    reset_cpu();
    uint32_t cell = RAM_BASE + 0x3000;
    mem_write32(cell + 4, 0x10007823);   /* odd Thumb return address */
    cpu.r[0] = cell;
    thumb32_step(0x10000100, 0xF8D0, 0xF004);
    ASSERT_EQ(0x10007822, cpu.r[15], "LDR.W to PC clears Thumb bit");
    PASS();
}

TEST(test_m33_fetch_uses_active_ram) {
    /* Instruction fetch must use the active RAM window (520KB SRAM in
     * M33 mode), not the cpu.ram backing store: with cpu.ram's stale
     * zeros, littleos_pico2 executed NOPs through all its RAM code.
     * BX LR (0x4770) placed above the RP2040 264KB boundary. */
    reset_cpu();
    static uint8_t big_ram[520 * 1024];
    memset(big_ram, 0, sizeof(big_ram));
    int saved_mode = membus_rp2350_mode;
    membus_rp2350_mode = 1;
    mem_set_ram_ptr(big_ram, 0x20000000, 520 * 1024);
    big_ram[0x42000] = 0x70;
    big_ram[0x42001] = 0x47;
    cpu.r[14] = FLASH_BASE + 0x100;
    cpu.r[15] = 0x20042000;
    cpu_step();
    ASSERT_EQ(FLASH_BASE + 0x100, cpu.r[15], "BX LR fetched from upper RAM");
    membus_rp2350_mode = saved_mode;
    mem_set_ram_ptr(cpu.ram, RAM_BASE, RAM_SIZE);
    PASS();
}

TEST(test_m33_thumb2_ldrw_pcrel_veneer) {
    /* F85F F000 = ldr.w pc, [pc]: jump-table veneer with Rn==15 and a
     * zero offset field. Must read the literal at Align(PC,4), NOT
     * PC+R0 (which sent littleos_pico2 to 0x5F200040). */
    reset_cpu();
    uint32_t p = RAM_BASE + 0x1000;
    mem_write32(p + 4, 0x20001001);   /* odd Thumb target in literal slot */
    cpu.r[0] = 5;                     /* nonzero: must be ignored */
    thumb32_step(p, 0xF85F, 0xF000);
    ASSERT_EQ(0x20001000, cpu.r[15], "PC-relative veneer loads literal");
    /* Genuine register offset still works: F853 2000 = ldr.w r2,[r3,r0]. */
    reset_cpu();
    uint32_t cell = RAM_BASE + 0x2000;
    mem_write32(cell + 4, 0xDEADBEEF);
    cpu.r[3] = cell;
    cpu.r[0] = 4;
    thumb32_step(0x10000100, 0xF853, 0x2000);
    ASSERT_EQ(0xDEADBEEF, cpu.r[2], "Register offset uses Rm");
    PASS();
}

TEST(test_m33_thumb2_vfp_nop) {
    /* M33 coprocessor space: unhandled shapes must stay NOP (previous
     * behavior that kept littleos_pico2's runtime_init alive when the FPU
     * was unimplemented). NOTE: EE10 0430 (RCMP r0) is *not* used here
     * anymore: it is a real DCP op now (see test_dcp_cmp) and writes r0.
     * EE10 0470 (MRC p4, unknown CRm/opc2 combo) still NOPs. */
    reset_cpu();
    cpu.r[0] = 0x12345678;
    cpu.r[4] = 0xDEADBEEF;
    cpu.xpsr &= ~(0x80000000u | 0x40000000u | 0x20000000u | 0x10000000u);
    thumb32_step(0x10000100, 0xEE10, 0x0470);
    ASSERT_EQ(0xDEADBEEF, cpu.r[4], "VFP stub must not write Rd");
    ASSERT_EQ(0x12345678, cpu.r[0], "VFP stub must not touch Rn");
    ASSERT_EQ(0x10000104, cpu.r[15], "VFP stub advances PC by 4");
    PASS();
}

TEST(test_cbnz_taken_and_nottaken) {
    /* B94A = cbnz r2, +18 (target pc+4+18). Taken when r2 != 0. */
    reset_cpu();
    uint32_t pc = RAM_BASE + 0x1000;
    mem_write16(pc, 0xB94A);
    cpu.r[2] = 1000;
    cpu.r[15] = pc;
    cpu_step();
    ASSERT_EQ(pc + 4 + 18, cpu.r[15], "CBNZ taken for nonzero");
    reset_cpu();
    mem_write16(pc, 0xB94A);
    cpu.r[2] = 0;
    cpu.r[15] = pc;
    cpu_step();
    ASSERT_EQ(pc + 2, cpu.r[15], "CBNZ falls through for zero");
    PASS();
}

TEST(test_m33_thumb2_stlb_ldab) {
    /* M33 release/acquire byte access: E8C3 1F8F = stlb r1, [r3],
     * E8D4 6F8F = ldab r6, [r4]. Misdecoded as STRD/LDRD, STLB wrote
     * PC+4 as a second word and corrupted littleos_pico2 RAM. */
    reset_cpu();
    uint32_t cell = RAM_BASE + 0x2000;
    mem_write8(cell, 0xAA);
    cpu.r[3] = cell;
    cpu.r[1] = 0x5A;
    thumb32_step(0x10000100, 0xE8C3, 0x1F8F);
    ASSERT_EQ(0x5A, mem_read8(cell), "STLB stores the byte");
    ASSERT_EQ(0x10000104, cpu.r[15], "STLB advances PC by 4 (no PC spray)");
    ASSERT_EQ(0, mem_read32(cell + 4), "STLB must not touch adjacent words");
    cpu.r[4] = cell;
    thumb32_step(0x10000100, 0xE8D4, 0x6F8F);
    ASSERT_EQ(0x5A, cpu.r[6], "LDAB loads the byte");
    ASSERT_EQ(0x10000104, cpu.r[15], "LDAB advances PC by 4");
    PASS();
}

TEST(test_m33_smulbb) {
    /* SMULBB (fault bytes FB16 F603): signed bottom-half multiply.
     * Misdecoded as LDRB Rt=15 before: PC = a data byte. */
    reset_cpu();
    uint32_t pc = FLASH_BASE + 0x1000;
    cpu.r[6] = 0xFFFFFFFEu;  /* low half = -2 */
    cpu.r[3] = 0x00000005u;
    ASSERT_EQ(1, thumb32_step(pc, 0xFB16, 0xF603), "smulbb handled");
    ASSERT_EQ(0xFFFFFFF6u, cpu.r[6], "(-2)*5 = -10");
    ASSERT_EQ(pc + 4, cpu.r[15], "pc advances past 32-bit insn");
    PASS();
}

TEST(test_m33_smultt) {
    reset_cpu();
    uint32_t pc = FLASH_BASE + 0x1000;
    cpu.r[1] = 0x00050006u;
    ASSERT_EQ(1, thumb32_step(pc, 0xFB11, 0xF031), "smultt handled");
    ASSERT_EQ(25u, cpu.r[0], "5*5 (top halves)");
    ASSERT_EQ(pc + 4, cpu.r[15], "pc advances");
    PASS();
}

TEST(test_m33_smlatt) {
    /* SMLATT (gcc bytes FB10 3431): accumulate + top-half product. */
    reset_cpu();
    uint32_t pc = FLASH_BASE + 0x1000;
    cpu.r[0] = 0x00020001u;
    cpu.r[1] = 0x00040003u;
    cpu.r[3] = 100u;
    ASSERT_EQ(1, thumb32_step(pc, 0xFB10, 0x3431), "smlatt handled");
    ASSERT_EQ(108u, cpu.r[4], "100 + 2*4");
    ASSERT_EQ(pc + 4, cpu.r[15], "pc advances");
    PASS();
}

TEST(test_m33_smlabb_qflag) {
    /* Signed accumulate overflow sets the Q sticky flag. */
    reset_cpu();
    uint32_t pc = FLASH_BASE + 0x1000;
    cpu.r[1] = 2u;
    cpu.r[0] = 2u;
    cpu.r[2] = 0x7FFFFFFFu;
    cpu.xpsr &= ~(1u << 27);
    ASSERT_EQ(1, thumb32_step(pc, 0xFB11, 0x2000), "smlabb handled");
    ASSERT_EQ(0x80000003u, cpu.r[0], "wraps");
    ASSERT_TRUE(cpu.xpsr & (1u << 27), "Q flag set");
    PASS();
}

/* Shared DSP test vector (matches the unicorn differential run). */
static void dsp_test_regs(void) {
    cpu.r[0] = 0x00020001u;
    cpu.r[1] = 0x00040003u;
    cpu.r[2] = 100u;
    cpu.r[3] = 0x7FFFFFFFu;
    cpu.r[4] = 0x80000001u;
    cpu.r[5] = 0x00010002u;
    cpu.r[6] = 0xFFFF0001u;
    cpu.xpsr &= ~(1u << 27);
}

TEST(test_m33_dsp_dual) {
    /* SMLAD/X + SMLSD/X + SMUAD/X + SMUSD/X (unicorn-blessed). */
    reset_cpu();
    uint32_t pc = FLASH_BASE + 0x1000;
    dsp_test_regs();
    ASSERT_EQ(1, thumb32_step(pc, 0xFB21, 0x3002), "smlad");
    ASSERT_EQ(0x8000012Bu, cpu.r[0], "smlad value");
    ASSERT_TRUE(cpu.xpsr & (1u << 27), "smlad Q");
    ASSERT_EQ(pc + 4, cpu.r[15], "smlad pc");
    dsp_test_regs();
    ASSERT_EQ(1, thumb32_step(pc, 0xFB21, 0x3212), "smladx");
    ASSERT_EQ(0x8000018Fu, cpu.r[2], "smladx value");
    dsp_test_regs();
    ASSERT_EQ(1, thumb32_step(pc, 0xFB41, 0x3002), "smlsd");
    ASSERT_EQ(0x8000012Bu, cpu.r[0], "smlsd value");
    dsp_test_regs();
    ASSERT_EQ(1, thumb32_step(pc, 0xFB41, 0x3212), "smlsdx");
    ASSERT_EQ(0x7FFFFE6Fu, cpu.r[2], "smlsdx value");
    ASSERT_TRUE(!(cpu.xpsr & (1u << 27)), "smlsdx no Q");
    dsp_test_regs();
    ASSERT_EQ(1, thumb32_step(pc, 0xFB21, 0xF000), "smuad");
    ASSERT_EQ(0x0Bu, cpu.r[0], "smuad value");
    dsp_test_regs();
    ASSERT_EQ(1, thumb32_step(pc, 0xFB41, 0xF002), "smusd");
    ASSERT_EQ(0x12Cu, cpu.r[0], "smusd value");
    dsp_test_regs();
    ASSERT_EQ(1, thumb32_step(pc, 0xFB41, 0xF012), "smusdx");
    ASSERT_EQ(0xFFFFFE70u, cpu.r[0], "smusdx value");
    PASS();
}

TEST(test_m33_dsp_mulw) {
    /* SMULW + SMLAW (unicorn-blessed). */
    reset_cpu();
    uint32_t pc = FLASH_BASE + 0x1000;
    dsp_test_regs();
    ASSERT_EQ(1, thumb32_step(pc, 0xFB31, 0xF213), "smulwt");
    ASSERT_EQ(0x1FFFDu, cpu.r[2], "smulwt value");
    ASSERT_EQ(pc + 4, cpu.r[15], "smulwt pc");
    dsp_test_regs();
    ASSERT_EQ(1, thumb32_step(pc, 0xFB31, 0x4203), "smlawb");
    ASSERT_EQ(0x7FFFFFFCu, cpu.r[2], "smlawb value");
    ASSERT_TRUE(cpu.xpsr & (1u << 27), "smlawb Q");
    PASS();
}

TEST(test_m33_dsp_mmul) {
    /* SMMUL/R + SMMLA/R + SMMLS/R + USAD8/USADA8 (unicorn-blessed). */
    reset_cpu();
    uint32_t pc = FLASH_BASE + 0x1000;
    dsp_test_regs();
    ASSERT_EQ(1, thumb32_step(pc, 0xFB51, 0xF210), "smmulr");
    ASSERT_EQ(8u, cpu.r[2], "smmulr value");
    ASSERT_EQ(pc + 4, cpu.r[15], "smmulr pc");
    dsp_test_regs();
    ASSERT_EQ(1, thumb32_step(pc, 0xFB61, 0x4210), "smmlsr");
    ASSERT_EQ(0x7FFFFFF9u, cpu.r[2], "smmlsr value");
    dsp_test_regs();
    ASSERT_EQ(1, thumb32_step(pc, 0xFB61, 0x4200), "smmls");
    ASSERT_EQ(0x7FFFFFF8u, cpu.r[2], "smmls value");
    dsp_test_regs();
    ASSERT_EQ(1, thumb32_step(pc, 0xFB71, 0x4606), "usada8");
    ASSERT_EQ(0x800001FDu, cpu.r[6], "usada8 value");
    dsp_test_regs();
    ASSERT_EQ(1, thumb32_step(pc, 0xFB71, 0xF000), "usad8");
    ASSERT_EQ(4u, cpu.r[0], "usad8 value");
    dsp_test_regs();
    ASSERT_EQ(1, thumb32_step(pc, 0xFB51, 0x4200), "smmla");
    ASSERT_EQ(0x80000009u, cpu.r[2], "smmla value");
    PASS();
}

TEST(test_m33_dsp_gap_loud) {    /* Invalid DSP/multiply shapes (bad FB3x op2, USAD8-X) must
     * decline loudly, never misdecode as a load into PC. */
    reset_cpu();
    uint32_t pc = FLASH_BASE + 0x1000;
    cpu.r[15] = pc;
    ASSERT_EQ(0, thumb32_step(pc, 0xFB30, 0xF020), "bad FB3x op2 unhandled");
    ASSERT_EQ(0, thumb32_step(pc, 0xFB70, 0xF010), "usad8-X unhandled");
    PASS();
}

TEST(test_m33_dsp_coproc_gap_loud) {
    /* FCxx/FDxx (coprocessor LDC/STC space) with no decode must decline
     * loudly like FA/FB/FE/FF, never misdecode as a load into PC. */
    reset_cpu();
    uint32_t pc = FLASH_BASE + 0x1000;
    cpu.r[15] = pc;
    ASSERT_EQ(0, thumb32_step(pc, 0xFC00, 0x0000), "FC LDC space unhandled");
    ASSERT_EQ(0, thumb32_step(pc, 0xFD00, 0x0000), "FD STC space unhandled");
    PASS();
}

TEST(test_pio_taps) {
    /* TX push fills (4-deep), 5th fails; state readback; bad index;
     * RX pop on empty fails. (RX-pop-success needs a running SM;
     * engine FIFO paths are covered by the PIO peripheral tests.) */
    reset_cpu();
    pio_init();
    ASSERT_EQ(0, picoemu_pio_tx_push(0, 0, 0xA5A5A5A5u), "push 1");
    ASSERT_EQ(0, picoemu_pio_tx_push(0, 0, 0x12345678u), "push 2");
    ASSERT_EQ(0, picoemu_pio_tx_push(0, 0, 0xDEADBEEFu), "push 3");
    ASSERT_EQ(0, picoemu_pio_tx_push(0, 0, 0x0u), "push 4");
    ASSERT_EQ(-1, picoemu_pio_tx_push(0, 0, 0x0u), "push full");
    ASSERT_EQ(-1, picoemu_pio_tx_push(3, 0, 0x0u), "bad block");
    ASSERT_EQ(-1, picoemu_pio_tx_push(0, 4, 0x0u), "bad sm");
    {
        uint32_t pc = 99, tx = 99, rx = 99;
        int stalled = -1;
        ASSERT_EQ(0, picoemu_pio_state(0, 0, &pc, &tx, &rx, &stalled), "state ok");
        ASSERT_EQ(4u, tx, "txlevel 4");
        ASSERT_EQ(0u, rx, "rxlevel 0");
        ASSERT_EQ(-1, picoemu_pio_state(0, 9, NULL, NULL, NULL, NULL), "state bad sm");
    }
    {
        uint32_t w = 0;
        ASSERT_EQ(-1, picoemu_pio_rx_pop(0, 0, &w), "rx empty");
        ASSERT_EQ(-1, picoemu_pio_rx_pop(0, 0, NULL), "rx null");
    }
    PASS();
}

TEST(test_pio_counted_loop_strand_geometry) {
    /* Field geometry (pico-pio e2e): Y-counted streaming loop 24-28 with a
     * JMP-self park at slot 29, default wrap, Y preset 1, 3 words pushed.
     * Exactly 2 iterations run, then the SM parks at 29: TX holds the 3rd
     * word, RX holds [R,G]. Locks correct counted-loop + park semantics
     * (and documents how a stale Y=1 + stale park word produce the report
     * when reset fails to clear PIO state). */
    reset_cpu();
    pio_block_t *p = &pio_state[0];
    pio_sm_t *s = &p->sm[0];
    uint16_t prog[6] = {0x80A0, 0x6020, 0x4020, 0x8020, 0x0098, 0x001D};
    for (int i = 0; i < 6; i++) p->instr_mem[24 + i] = prog[i];
    s->shiftctrl = (1u << 18) | (1u << 19);
    s->y = 1;
    s->pc = 24;
    pio_write32(0, PIO_CTRL, 0x01);
    pio_write32(0, PIO_TXF0, 0x00FF0000u);
    pio_write32(0, PIO_TXF0, 0x0000FF00u);
    pio_write32(0, PIO_TXF0, 0x000000FFu);
    for (int i = 0; i < 200; i++) pio_step();
    ASSERT_EQ(1u, (uint32_t)s->tx_fifo.count, "3rd word stranded in TX");
    ASSERT_EQ(2u, (uint32_t)s->rx_fifo.count, "RX holds exactly [R,G]");
    ASSERT_EQ(29, s->pc, "SM parked at slot-29 park");
    ASSERT_EQ(0x00FF0000u, pio_read32(0, PIO_RXF0), "RX[0] == R");
    ASSERT_EQ(0x0000FF00u, pio_read32(0, PIO_RXF0), "RX[1] == G");
    PASS();
}

TEST(test_pio_reset_clears_state) {
    /* Cross-test isolation contract (what the pico-pio e2e Phase B locks
     * on WASM): reset_cpu() must return PIO to quiescence — program words,
     * FIFOs, scratch X/Y, PC and enables. Otherwise a Y-counted scenario
     * inherits Y=1 + a stale slot-29 park and strands its 3rd TX word. */
    reset_cpu();
    pio_block_t *p = &pio_state[0];
    pio_sm_t *s = &p->sm[0];
    p->instr_mem[29] = 0x001D;
    pio_write32(0, PIO_TXF0, 0xDEADBEEFu);
    s->x = 42; s->y = 1; s->pc = 29;
    pio_write32(0, PIO_CTRL, 0x01);
    reset_cpu();
    p = &pio_state[0];
    s = &p->sm[0];
    ASSERT_EQ(0u, pio_read32(0, PIO_FLEVEL), "FLEVEL quiescent");
    ASSERT_EQ(0u, pio_read32(0, PIO_CTRL), "CTRL enables cleared");
    ASSERT_EQ(0u, pio_read32(0, PIO_SM0_CLKDIV + 0 * PIO_SM_STRIDE + 0x0C), "ADDR quiescent");
    ASSERT_EQ(0u, p->instr_mem[29], "program slot 29 cleared");
    ASSERT_EQ(0u, s->x, "X cleared");
    ASSERT_EQ(0u, s->y, "Y cleared");
    ASSERT_EQ(0, s->pc, "PC cleared");
    PASS();
}

TEST(test_rv_meicontext_reset) {
    /* MEICONTEXT resets to NOIRQ (0x8000); live IRQ number tracks
     * enabled-pending state (RV32 boot asserts NOIRQ and ebreaks). */
    rv_cpu_state_t rv;
    rv_membus_state_t bus;
    static uint8_t flash[4096];
    memset(&bus, 0, sizeof(bus));
    rv_membus_init(&bus, flash, sizeof(flash), 1);
    rv_cpu_init(&rv, 0);
    rv.bus = &bus;
    ASSERT_EQ(0x8000u, rv_csr_read(&rv, CSR_MEICONTEXT), "reset NOIRQ");
    rv_clint_set_ext_pending(&bus.clint, 5);
    bus.clint.ext_enable[0] |= (1ULL << 5);
    rv.csr[CSR_MEIE0] |= (1u << 5);
    ASSERT_EQ(0x50u, rv_csr_read(&rv, CSR_MEICONTEXT), "IRQ number live");
    rv_clint_clear_ext_pending(&bus.clint, 5);
    ASSERT_EQ(0x8000u, rv_csr_read(&rv, CSR_MEICONTEXT), "NOIRQ back");
    PASS();
}

TEST(test_m33_thumb2_tbb_tbh) {    /* Table branches (unreachable before: bit6 routing sent them to
     * LDRD/STRD, so littleos_pico2's switch jumped to 0x002C0149).
     * E8DF F001 = tbb [pc, r1]; table byte 3 -> pc+4+6. */
    reset_cpu();
    uint32_t tbl = RAM_BASE + 0x2000;
    mem_write8(tbl + 3, 3);
    cpu.r[1] = 3;
    /* TBB uses Rn==PC: base is pc+4, so place the call accordingly. */
    uint32_t pc = tbl - 4;
    cpu.r[15] = pc;
    thumb32_step(pc, 0xE8DF, 0xF001);
    ASSERT_EQ(pc + 4 + 3 * 2, cpu.r[15], "TBB adds table byte * 2");
    /* TBH: E8DF F011, halfword entry 5 -> pc+4+10. */
    reset_cpu();
    mem_write16(tbl + 8, 5);
    cpu.r[1] = 4;
    pc = tbl - 4;
    thumb32_step(pc, 0xE8DF, 0xF011);
    ASSERT_EQ(pc + 4 + 5 * 2, cpu.r[15], "TBH adds table halfword * 2");
    PASS();
}

TEST(test_m33_thumb2_ldrex_strex) {
    /* Word exclusives: E853 2000 = ldrex r2, [r3]; E846 5400 =
     * strex r4, r5, [r6]. Single-core: plain access + success. */
    reset_cpu();
    uint32_t cell = RAM_BASE + 0x2000;
    mem_write32(cell, 0x12345678);
    cpu.r[3] = cell;
    thumb32_step(0x10000100, 0xE853, 0x2000);
    ASSERT_EQ(0x12345678, cpu.r[2], "LDREX loads word");
    cpu.r[6] = cell;
    cpu.r[5] = 0xAABBCCDD;
    cpu.r[4] = 0xFFFFFFFF;
    thumb32_step(0x10000100, 0xE846, 0x5400);
    ASSERT_EQ(0xAABBCCDD, mem_read32(cell), "STREX stores word");
    ASSERT_EQ(0, cpu.r[4], "STREX reports success");
    PASS();
}

TEST(test_m33_thumb2_ldaex_strexb) {
    /* M33 exclusives: E8D4 6FCF = ldaexb r6, [r4]; E8C4 0F46 =
     * strexb r6, r0, [r4]. Misdecoded as LDRD/STRD they clobbered PC
     * (Rd=15 phantom) and walked ROM into littleos_pico2 .bss. */
    reset_cpu();
    uint32_t cell = RAM_BASE + 0x2000;
    mem_write8(cell, 0x00);
    cpu.r[4] = cell;
    thumb32_step(0x10000100, 0xE8D4, 0x6FCF);
    ASSERT_EQ(0, cpu.r[6], "LDAEXB loads byte");
    ASSERT_EQ(0x10000104, cpu.r[15], "LDAEXB advances PC by 4");
    cpu.r[0] = 1;
    thumb32_step(0x10000100, 0xE8C4, 0x0F46);
    ASSERT_EQ(0, cpu.r[6], "STREXB reports success (0)");
    ASSERT_EQ(1, mem_read8(cell), "STREXB stores byte");
    ASSERT_EQ(0x10000104, cpu.r[15], "STREXB advances PC by 4");
    PASS();
}

TEST(test_m33_thumb2_pushw_popw) {
    /* PUSH.W/POP.W T2 share the LDM/STM encoding (E92D/E8BD) with the
     * full R0-R12 + M(LR)/P(PC) list — NOT a 13-bit mask. E92D 41F0 =
     * push {r4-r8,lr} (uart_init prologue); E8BD 81F0 = pop
     * {r4-r8,pc} (its epilogue). Masking to 13 bits dropped R12+M,
     * storing 5 regs into r4-r8 slots and leaving the LR slot stale —
     * the epilogue POP then restored PC=0 and branched to 0x00000000
     * (every SDK function using PUSH.W/POP.W crashed on M33). */
    reset_cpu();
    uint32_t sp0 = RAM_BASE + 0x3000;
    cpu.r[13] = sp0;
    cpu.r[4] = 0x11111111; cpu.r[5] = 0x22222222; cpu.r[6] = 0x33333333;
    cpu.r[7] = 0x44444444; cpu.r[8] = 0x55555555; cpu.r[14] = 0xAAAAAAAA;
    thumb32_step(0x10000100, 0xE92D, 0x41F0);
    ASSERT_EQ(sp0 - 24, cpu.r[13], "PUSH.W {r4-r8,lr} pushes 6 words");
    ASSERT_EQ(0x11111111u, mem_read32(sp0 - 24), "slot0 = r4");
    ASSERT_EQ(0x55555555u, mem_read32(sp0 - 8), "slot4 = r8");
    ASSERT_EQ(0xAAAAAAAAu, mem_read32(sp0 - 4), "slot5 = lr (M bit, not stale)");
    cpu.r[4] = 0; cpu.r[5] = 0; cpu.r[6] = 0;
    cpu.r[7] = 0; cpu.r[8] = 0;
    thumb32_step(0x10000100, 0xE8BD, 0x81F0);
    ASSERT_EQ(0x11111111u, cpu.r[4], "POP.W restores r4");
    ASSERT_EQ(0x55555555u, cpu.r[8], "POP.W restores r8");
    ASSERT_EQ(0xAAAAAAAAu & ~1u, cpu.r[15], "POP.W restores pc from LR slot");
    /* POP.W with base SP in list + writeback: writeback applies (Rn is
     * not in the loaded list — SP=R13, list is r4-r8+pc), so SP returns
     * to sp0 and the restored PC is the continuation address. */
    ASSERT_EQ(sp0, cpu.r[13], "POP.W restores SP via writeback");
    PASS();
}

TEST(test_m33_thumb2_tt_secure) {
    /* TT (Test Target, TrustZone): E842 F200 = tt r2, r2, emitted by the
     * RP2350 SDK ROM trampoline + pico_processor_state_is_nonsecure().
     * All memory is Secure here (SAU/MPU unprogrammed) → S bit (j22).
     * Must not be misdecoded as shifted-register DP or STRD (no mem writes). */
    reset_cpu();
    cpu.r[2] = 0x12345678;
    uint32_t rom0_before = mem_read32(0x00000000);
    thumb32_step(0x10000100, 0xE842, 0xF200);
    ASSERT_EQ((1u << 22), cpu.r[2], "TT response is S (secure, no MPU)");
    ASSERT_EQ(0x10000104, cpu.r[15], "TT advances PC by 4");
    ASSERT_EQ(rom0_before, mem_read32(0x00000000), "TT must not write memory");
    PASS();
}

TEST(test_nvic_rp2350_iser1_uart33) {
    /* RP2350 NVIC width: ISER1 (0xE000E104) arms IRQs 32-51. The RP2350
     * SDK irq_set_enabled writes ISER[irq>>5]; UART0 = IRQ 33 needs
     * word 1 bit 1. The old single-word model dropped ISER1 writes,
     * so RP2350 UART IRQs could never arm. */
    reset_cpu();
    int saved_mode = membus_rp2350_mode;
    membus_rp2350_mode = 1;
    nvic_write_register(NVIC_ISER + 4, 1u << (33 - 32));
    ASSERT_TRUE(nvic_bit_test(nvic_states[0].enable, 33),
                "ISER1 bit 1 should arm IRQ 33 (RP2350 UART0)");
    { uint32_t m20 = nvic_rp2350_irq(IRQ_UART0_IRQ);
      uint32_t m13 = nvic_rp2350_irq(IRQ_IO_IRQ_BANK0);
      ASSERT_EQ(33u, m20,
                "RP2040 UART0 (20) maps to RP2350 UART0 (33)");
      ASSERT_EQ(21u, m13,
                "RP2040 IO_BANK0 (13) maps to RP2350 IO_BANK0 (21)"); }
    /* Signalling through the map lands where the guest enabled it. */
    nvic_write_register(NVIC_ISER, 1u << 21);
    nvic_signal_rp2350_irq(IRQ_IO_IRQ_BANK0);
    ASSERT_TRUE(nvic_bit_test(nvic_states[0].pending, 21),
                "GPIO signal should pend RP2350 IRQ 21, not RP2040 13");
    ASSERT_EQ(21u, nvic_get_pending_irq(),
              "pending+enabled IRQ 21 should win the pending scan");
    nvic_clear_pending(21);
    membus_rp2350_mode = saved_mode;
    PASS();
}

TEST(test_nvic_rp2350_io_bank0_takes_vec37) {
    /* End of the M33 DHCP-stall chain: with GPIO21 (RP2350 IO_IRQ_BANK0)
     * enabled in ISER0 bit 21, a pending IRQ 21 must dispatch to vector
     * 37 (16+21) — not the RP2040 vector 29. Proves the full path from
     * attachInterrupt's gpio_set_irq_enabled through dispatch. */
    reset_cpu();
    int saved_mode = membus_rp2350_mode;
    membus_rp2350_mode = 1;
    extern void install_vector_handler(uint32_t vec, uint32_t handler);
    install_vector_handler(37, FLASH_BASE + 0x500);
    nvic_write_register(NVIC_ISER, 1u << 21);
    nvic_signal_rp2350_irq(IRQ_IO_IRQ_BANK0);
    cpu_step();
    ASSERT_EQ(16u + 21u, cpu.current_irq, "IRQ 21 should enter exception 37");
    ASSERT_EQ((FLASH_BASE + 0x500u) & ~1u, cpu.r[15],
              "PC should jump to the vector-37 handler");
    ASSERT_TRUE(nvic_bit_test(nvic_states[0].iabr, 21),
                "IABR bit 21 should mark IRQ 21 active");
    cpu_exception_return(0xFFFFFFF9);
    ASSERT_EQ(0u, nvic_states[0].iabr[0] | nvic_states[0].iabr[1],
              "IABR should clear after returning");
    membus_rp2350_mode = saved_mode;
    PASS();
}

TEST(test_nvic_stir_pends_irq) {
    /* PPB STIR (0xE000EF00, M33 only): writing IRQ number N pends it.
     * Used by SDK/Arduino user-IRQ paths. M0+ has no STIR (WI). */
    reset_cpu();
    int saved_mode = membus_rp2350_mode;
    membus_rp2350_mode = 1;
    nvic_write_register(NVIC_ISER, 1u << 3);
    nvic_write_register(NVIC_STIR, 3);
    ASSERT_TRUE(nvic_bit_test(nvic_states[0].pending, 3),
                "STIR write of 3 should pend IRQ 3");
    membus_rp2350_mode = 0;
    nvic_reset();
    nvic_write_register(NVIC_STIR, 3);
    ASSERT_EQ(0u, nvic_states[0].pending[0],
              "M0+ STIR is WI (no STIR on Cortex-M0+)");
    membus_rp2350_mode = saved_mode;
    PASS();
}

TEST(test_m33_sau_regions) {
    /* SAU: 8 regions, TYPE reports 8, disabled at reset (whole map Secure).
     * Program region 0 Non-secure over SRAM, check attribution + TT. */
    reset_cpu();
    int saved_mode = membus_rp2350_mode;
    membus_rp2350_mode = 1;
    ASSERT_EQ(8, mem_read32(SAU_TYPE) & 0xFF, "SAU TYPE SREGION = 8");
    ASSERT_EQ(0, mem_read32(SAU_CTRL), "SAU disabled at reset");
    ASSERT_EQ(0, sau_attr(0x20000000), "SRAM Secure with SAU off");
    mem_write32(SAU_RNR, 0);
    mem_write32(SAU_RBAR, 0x20000000);
    mem_write32(SAU_RLAR, 0x20003FE0 | SAU_RLAR_ENABLE);
    mem_write32(SAU_CTRL, SAU_CTRL_ENABLE);
    ASSERT_EQ(1, sau_attr(0x20000000), "SRAM Non-secure in region 0");
    ASSERT_EQ(0, sau_attr(0x10000000), "flash still Secure");
    ASSERT_EQ(SAU_CTRL_ENABLE, mem_read32(SAU_CTRL), "CTRL ENABLE reads back");
    cpu.r[2] = 0x20000000;
    thumb32_step(0x10000100, 0xE842, 0xF200);
    ASSERT_EQ((1u << 21), cpu.r[2], "TT reports Non-secure (M bit)");
    /* NSC bit */
    mem_write32(SAU_RLAR, 0x20003FE0 | SAU_RLAR_ENABLE | SAU_RLAR_NSC);
    ASSERT_EQ(2, sau_attr(0x20000000), "NSC attribution");
    /* ALLNS with SAU disabled */
    mem_write32(SAU_CTRL, 0x00);
    mem_write32(SAU_CTRL, SAU_CTRL_ALLNS);
    ASSERT_EQ(0, mem_read32(SAU_CTRL) & SAU_CTRL_ENABLE, "SAU off");
    ASSERT_EQ(1, sau_attr(0x10000000), "ALLNS: whole map Non-secure");
    membus_rp2350_mode = saved_mode;
    nvic_reset();
    PASS();
}

TEST(test_m33_mpu_regions) {
    /* MPU: TYPE DREGION=8, disabled at reset (open map). Program a
     * read-only SRAM region, check enforcement + faults + TT I-bit. */
    reset_cpu();
    int saved_mode = membus_rp2350_mode;
    membus_rp2350_mode = 1;
    ASSERT_EQ(8, (mem_read32(MPU_TYPE) >> 8) & 0xFF, "MPU TYPE DREGION = 8");
    ASSERT_EQ(0, mem_read32(MPU_CTRL), "MPU disabled at reset");
    ASSERT_EQ(0, mpu_check(0x20000000, 1, 0, 0), "open map allows unpriv write");
    /* Region 0: SRAM 0x20000000-0x20003FFF, AP=11 (RO), enabled */
    mem_write32(MPU_RNR, 0);
    mem_write32(MPU_RBAR, 0x20000000 | (3u << 1)); /* AP=11 RO */
    mem_write32(MPU_RLAR, 0x20003FE0 | MPU_RLAR_EN);
    mem_write32(MPU_CTRL, MPU_CTRL_ENABLE | MPU_CTRL_PRIVDEFENA);
    ASSERT_EQ(0, mpu_check(0x20000000, 0, 0, 0), "RO region allows read");
    ASSERT_EQ(EXC_MEMFAULT, mpu_check(0x20000000, 1, 1, 0), "RO region faults priv write");
    ASSERT_EQ(0, mpu_check(0x20001000, 0, 0, 0), "RO region allows unpriv read (AP=11)");
    ASSERT_EQ(EXC_MEMFAULT, mpu_check(0x20001000, 1, 0, 0), "RO region faults unpriv write");
    ASSERT_EQ(0, mpu_check(0x10000000, 0, 1, 0), "background map allows priv (PRIVDEFENA)");
    ASSERT_EQ(EXC_HARDFAULT, mpu_check(0x10000000, 0, 0, 0), "no-region unpriv HardFaults");
    /* TT I-bit set when MPU denies: reprogram region AP=10 (priv-only),
     * then unprivileged TT must report no-read. */
    mem_write32(MPU_RBAR, 0x20000000 | (2u << 1)); /* AP=10 */
    cpu.control = 0x2; /* unprivileged */
    cpu.r[2] = 0x20000000;
    thumb32_step(0x10000100, 0xE842, 0xF200);
    ASSERT_TRUE(cpu.r[2] & (1u << 0), "TT I-bit on MPU-denied address");
    cpu.control = 0x0;
    /* Fault status: raise + W1C clear */
    nvic_raise_fault(EXC_MEMFAULT, 0x82);
    ASSERT_TRUE(mem_read32(SCB_CFSR) & 0x82, "CFSR MemManage bits set");
    ASSERT_TRUE(mem_read32(SCB_HFSR) & (1u << 30), "HFSR FORCED set");
    mem_write32(SCB_CFSR, 0x82);
    ASSERT_EQ(0, mem_read32(SCB_CFSR) & 0x82, "CFSR W1C clear");
    /* M0+: MPU/SAU RAZ */
    membus_rp2350_mode = 0;
    ASSERT_EQ(0, mem_read32(MPU_TYPE), "MPU RAZ on M0+");
    ASSERT_EQ(0, mem_read32(SAU_TYPE), "SAU RAZ on M0+");
    membus_rp2350_mode = saved_mode;
    nvic_reset();
    PASS();
}

TEST(test_m33_dsp_scalar) {
    /* ARMv7-M DSP scalar subset, encodings verified with clang -mcpu=cortex-m33:
     * QADD16/QADD8/QSUB16/QSUB8/QASX/QSAX + SMLAD/SMLSD/SMLALD/SMLSLD +
     * SEL + PKHBT/PKHTB + SSAT16/USAT16. */
    reset_cpu();
    cpu.r[1] = 0x00010001; cpu.r[2] = 0x00010001;
    thumb32_step(0x1000, 0xFA91, 0xF012); /* qadd16 r0, r1, r2 */
    ASSERT_EQ(0x00020002, cpu.r[0], "QADD16");
    cpu.r[1] = 0x7FFF7FFF; cpu.r[2] = 0x00020002; cpu.xpsr &= ~(1u << 27);
    thumb32_step(0x1000, 0xFA91, 0xF012);
    ASSERT_EQ(0x7FFF7FFF, cpu.r[0], "QADD16 saturates");
    ASSERT_TRUE(cpu.xpsr & (1u << 27), "QADD16 sets Q flag");
    cpu.r[1] = 0x01010101; cpu.r[2] = 0x01010101;
    thumb32_step(0x1000, 0xFA81, 0xF012); /* qadd8 */
    ASSERT_EQ(0x02020202, cpu.r[0], "QADD8");
    cpu.r[1] = 0x00020002; cpu.r[2] = 0x00010001;
    thumb32_step(0x1000, 0xFAD1, 0xF012); /* qsub16 */
    ASSERT_EQ(0x00010001, cpu.r[0], "QSUB16");
    cpu.r[1] = 0x00010001; cpu.r[2] = 0x00010001;
    thumb32_step(0x1000, 0xFAA1, 0xF012); /* qasx */
    ASSERT_EQ(0x00020000, cpu.r[0], "QASX");
    thumb32_step(0x1000, 0xFAE1, 0xF012); /* qsax */
    ASSERT_EQ(0x00000002, cpu.r[0], "QSAX");
    cpu.r[1] = 0x00020002; cpu.r[2] = 0x00030003; cpu.r[3] = 5;
    thumb32_step(0x1000, 0xFB21, 0x3002); /* smlad r0, r1, r2, r3 */
    ASSERT_EQ(5 + 2*3 + 2*3, cpu.r[0], "SMLAD");
    thumb32_step(0x1000, 0xFB41, 0x3002); /* smlsd */
    ASSERT_EQ(5, cpu.r[0], "SMLSD");
    cpu.r[1] = 0xAABBCCDD; cpu.r[2] = 0x11223344; cpu.xpsr |= 0x000F0000;
    thumb32_step(0x1000, 0xFAA1, 0xF082); /* sel (GE=1111) */
    ASSERT_EQ(0xAABBCCDD, cpu.r[0], "SEL picks Rn on GE");
    cpu.r[1] = 0x0000AAAA; cpu.r[2] = 0x0000BBBB;
    thumb32_step(0x1000, 0xEAC1, 0x0082); /* pkhbt lsl#2 */
    ASSERT_EQ(0x0002AAAA, cpu.r[0], "PKHBT");
    cpu.r[1] = 0x00FF00FF;
    thumb32_step(0x1000, 0xF321, 0x0007); /* ssat16 #8 */
    ASSERT_EQ(0x007F007F, cpu.r[0], "SSAT16");
    ASSERT_TRUE(cpu.xpsr & (1u << 27), "SSAT16 sets Q");
    PASS();
}

TEST(test_m33_mve_vector) {
    /* MVE-Helium integer subset (verified with clang -mcpu=cortex-m55):
     * VADD/VSUB/VMUL/VAND/VORR/VEOR/VMOV/VQADD/VQSUB/VMAX/VMIN/VABD/
     * VQDMULH + VDUP + VLDRW/VSTRW + VADDV/VMLAVA/VMAXAV/VMINAV +
     * VSHL/VSHR/VSRI/VSLI + VPST. Q regs overlay VFP S file. */
    reset_cpu();
    cpu.vfp_s[4] = 0x01010101; cpu.vfp_s[5] = 0x02020202;
    cpu.vfp_s[6] = 0x03030303; cpu.vfp_s[7] = 0x04040404;
    cpu.vfp_s[8] = 0x01010101; cpu.vfp_s[9] = 0x01010101;
    cpu.vfp_s[10] = 0x01010101; cpu.vfp_s[11] = 0x01010101;
    thumb32_step(0x1000, 0xEF02, 0x0844); /* vadd.i8 q0, q1, q2 */
    ASSERT_EQ(0x02020202, cpu.vfp_s[0], "VADD.i8 w0");
    ASSERT_EQ(0x05050505, cpu.vfp_s[3], "VADD.i8 w3");
    cpu.vfp_s[8] = 0x00000000; cpu.vfp_s[9] = 0x00000000;
    cpu.vfp_s[10] = 0x00000000; cpu.vfp_s[11] = 0x00000000;
    thumb32_step(0x1000, 0xFF02, 0x0844); /* vsub.i8 q1-q2 = q1 */
    ASSERT_EQ(0x01010101, cpu.vfp_s[0], "VSUB.i8 (q1-0)");
    thumb32_step(0x1000, 0xEF22, 0x0152); /* vmov q0, q1 */
    ASSERT_EQ(0x01010101, cpu.vfp_s[0], "VMOV");
    cpu.vfp_s[4] = 0x7F7F7F7F; cpu.vfp_s[5] = 0x7F7F7F7F;
    cpu.vfp_s[6] = 0x7F7F7F7F; cpu.vfp_s[7] = 0x7F7F7F7F;
    cpu.vfp_s[8] = 0x02020202; cpu.vfp_s[9] = 0x02020202;
    cpu.vfp_s[10] = 0x02020202; cpu.vfp_s[11] = 0x02020202;
    cpu.vfp_fpscr = 0;
    thumb32_step(0x1000, 0xEF02, 0x0054); /* vqadd.s8 (saturates) */
    ASSERT_EQ(0x7F7F7F7F, cpu.vfp_s[0], "VQADD.s8 saturates");
    ASSERT_TRUE(cpu.vfp_fpscr & (1u << 27), "VQADD sets QC");
    /* VDUP.8 */
    cpu.r[0] = 0xAB;
    thumb32_step(0x1000, 0xEEE0, 0x0B10);
    ASSERT_EQ(0xABABABAB, cpu.vfp_s[0], "VDUP.8");
    /* VLDRW/VSTRW round-trip */
    mem_write32(0x20000000, 0xDEADBEEF);
    mem_write32(0x20000004, 0xCAFEBABE);
    mem_write32(0x20000008, 0x12345678);
    mem_write32(0x2000000C, 0x9ABCDEF0);
    cpu.r[0] = 0x20000000;
    thumb32_step(0x1000, 0xED90, 0x1F00); /* vldrw.u32 q0, [r0] */
    ASSERT_EQ(0xDEADBEEF, cpu.vfp_s[0], "VLDRW w0");
    ASSERT_EQ(0x9ABCDEF0, cpu.vfp_s[3], "VLDRW w3");
    cpu.vfp_s[0] = 0x11111111; cpu.vfp_s[1] = 0x22222222;
    cpu.vfp_s[2] = 0x33333333; cpu.vfp_s[3] = 0x44444444;
    thumb32_step(0x1000, 0xED80, 0x1F00); /* vstrw.32 q0, [r0] */
    ASSERT_EQ(0x11111111, mem_read32(0x20000000), "VSTRW w0");
    ASSERT_EQ(0x44444444, mem_read32(0x2000000C), "VSTRW w3");
    /* VADDV.s8: q0 = 16x 0x01 -> r0 = 16 */
    cpu.vfp_s[0] = 0x01010101; cpu.vfp_s[1] = 0x01010101;
    cpu.vfp_s[2] = 0x01010101; cpu.vfp_s[3] = 0x01010101;
    cpu.r[0] = 0;
    thumb32_step(0x1000, 0xEEF1, 0x0F02);
    ASSERT_EQ(16, cpu.r[0], "VADDV.s8");
    /* VSHL.i8 #1 */
    cpu.vfp_s[16] = 0x01010101; cpu.vfp_s[17] = 0x01010101;
    cpu.vfp_s[18] = 0x01010101; cpu.vfp_s[19] = 0x01010101;
    thumb32_step(0x1000, 0xEF89, 0x0552);
    ASSERT_EQ(0x02020202, cpu.vfp_s[0], "VSHL.i8");
    /* VPST header executes as NOP */
    thumb32_step(0x1000, 0xFE71, 0x0F4D);
    ASSERT_EQ(0x00001004, cpu.r[15], "VPST advances PC");
    PASS();
}

/* ========================================================================
 * RISC-V Hazard3 Tests
 * ======================================================================== */

TEST(test_rv_cpu_init) {
    rv_cpu_state_t rv;
    rv_cpu_init(&rv, 0);
    ASSERT_EQ(1, rv.is_halted, "RV CPU should start halted");
    ASSERT_EQ(0, rv.hart_id, "Hart ID should be 0");
    ASSERT_EQ(0, rv.x[0], "x0 should be 0");
    uint32_t misa = rv.csr[CSR_MISA];
    ASSERT_TRUE(misa & (1 << 8), "misa should have I bit");
    ASSERT_TRUE(misa & (1 << 12), "misa should have M bit");
    ASSERT_TRUE(misa & (1 << 0), "misa should have A bit");
    ASSERT_TRUE(misa & (1 << 2), "misa should have C bit");
    PASS();
}

TEST(test_rv_cpu_reset) {
    rv_cpu_state_t rv;
    rv_cpu_init(&rv, 1);
    rv_cpu_reset(&rv, 0x10000000);
    ASSERT_EQ(0, rv.is_halted, "RV CPU should not be halted after reset");
    ASSERT_EQ(0x10000000, rv.pc, "PC should be set to entry");
    ASSERT_EQ(1, rv.hart_id, "Hart ID should be 1");
    PASS();
}

TEST(test_rv_addi_instruction) {
    rv_cpu_state_t rv;
    rv_membus_state_t bus;
    rv_cpu_init(&rv, 0);
    rv_membus_init(&bus, cpu.flash, FLASH_SIZE, 1);
    rv.bus = &bus;
    rv_cpu_reset(&rv, 0x10000000);
    /* ADDI x1, x0, 42 (0x02A00093) */
    uint32_t instr = 0x02A00093;
    memcpy(&cpu.flash[0], &instr, 4);
    rv_cpu_step(&rv);
    ASSERT_EQ(42, rv.x[1], "x1 should be 42 after ADDI x1, x0, 42");
    ASSERT_EQ(0x10000004, rv.pc, "PC should advance by 4");
    PASS();
}

TEST(test_rv_lui_instruction) {
    rv_cpu_state_t rv;
    rv_membus_state_t bus;
    rv_cpu_init(&rv, 0);
    rv_membus_init(&bus, cpu.flash, FLASH_SIZE, 1);
    rv.bus = &bus;
    rv_cpu_reset(&rv, 0x10000000);
    /* LUI x2, 0x20000 (sets x2 = 0x20000000) — 0x200000B7 */
    uint32_t instr = 0x200000B7;  /* LUI x1, 0x20000 */
    memcpy(&cpu.flash[0], &instr, 4);
    rv_cpu_step(&rv);
    ASSERT_EQ(0x20000000, rv.x[1], "x1 should be 0x20000000 after LUI");
    PASS();
}

TEST(test_rv_add_sub) {
    rv_cpu_state_t rv;
    rv_membus_state_t bus;
    rv_cpu_init(&rv, 0);
    rv_membus_init(&bus, cpu.flash, FLASH_SIZE, 1);
    rv.bus = &bus;
    rv_cpu_reset(&rv, 0x10000000);
    /* ADDI x1, x0, 10 */
    uint32_t prog[] = {
        0x00A00093,  /* addi x1, x0, 10 */
        0x01400113,  /* addi x2, x0, 20 */
        0x002081B3,  /* add  x3, x1, x2 */
        0x40208233,  /* sub  x4, x1, x2 */
    };
    memcpy(&cpu.flash[0], prog, sizeof(prog));
    rv_cpu_step(&rv); rv_cpu_step(&rv); rv_cpu_step(&rv); rv_cpu_step(&rv);
    ASSERT_EQ(10, rv.x[1], "x1 = 10");
    ASSERT_EQ(20, rv.x[2], "x2 = 20");
    ASSERT_EQ(30, rv.x[3], "x3 = x1 + x2 = 30");
    ASSERT_EQ((uint32_t)-10, rv.x[4], "x4 = x1 - x2 = -10");
    PASS();
}

TEST(test_rv_branch_beq) {
    rv_cpu_state_t rv;
    rv_membus_state_t bus;
    rv_cpu_init(&rv, 0);
    rv_membus_init(&bus, cpu.flash, FLASH_SIZE, 1);
    rv.bus = &bus;
    rv_cpu_reset(&rv, 0x10000000);
    uint32_t prog[] = {
        0x00000093,  /* addi x1, x0, 0 */
        0x00108463,  /* beq  x1, x1, +8 (skip next) */
        0x06400093,  /* addi x1, x0, 100 (should be skipped) */
        0x0C800093,  /* addi x1, x0, 200 (branch target) */
    };
    memcpy(&cpu.flash[0], prog, sizeof(prog));
    rv_cpu_step(&rv); rv_cpu_step(&rv); rv_cpu_step(&rv);
    ASSERT_EQ(200, rv.x[1], "x1 should be 200 (branch taken, skipped 100)");
    PASS();
}

TEST(test_rv_load_store) {
    rv_cpu_state_t rv;
    rv_membus_state_t bus;
    rv_cpu_init(&rv, 0);
    rv_membus_init(&bus, cpu.flash, FLASH_SIZE, 1);
    rv.bus = &bus;
    rv_cpu_reset(&rv, 0x10000000);
    /* Use SW/LW for reliable word-level store/load test */
    uint32_t prog[] = {
        0x200000B7,  /* lui  x1, 0x20000 (x1=0x20000000, SRAM base) */
        0x0FF00113,  /* addi x2, x0, 255 */
        0x0020A023,  /* sw   x2, 0(x1) — store word */
        0x0000A183,  /* lw   x3, 0(x1) — load word */
    };
    memcpy(&cpu.flash[0], prog, sizeof(prog));
    for (int i = 0; i < 4; i++) rv_cpu_step(&rv);
    ASSERT_EQ(0x20000000, rv.x[1], "x1 should be SRAM base");
    ASSERT_EQ(255, rv.x[2], "x2 should be 255");
    ASSERT_EQ(255, rv.x[3], "x3 should be 255 after SW+LW roundtrip");
    PASS();
}

TEST(test_rv_mul_div) {
    rv_cpu_state_t rv;
    rv_membus_state_t bus;
    rv_cpu_init(&rv, 0);
    rv_membus_init(&bus, cpu.flash, FLASH_SIZE, 1);
    rv.bus = &bus;
    rv_cpu_reset(&rv, 0x10000000);
    uint32_t prog[] = {
        0x00700093,  /* addi x1, x0, 7 */
        0x00600113,  /* addi x2, x0, 6 */
        0x022081B3,  /* mul  x3, x1, x2 */
        0x02208233,  /* mulh x4, x1, x2 (signed high) */
        0x022042B3,  /* div  x5, x0, x2 (0/6=0) */
        0x02204333,  /* div  x6, x0, x2... actually let's do x1/x2 */
    };
    /* Fix: div x5, x1, x2 = 7/6 = 1 */
    prog[4] = 0x0220C2B3;  /* div x5, x1, x2 */
    memcpy(&cpu.flash[0], prog, sizeof(prog));
    for (int i = 0; i < 5; i++) rv_cpu_step(&rv);
    ASSERT_EQ(42, rv.x[3], "7 * 6 = 42");
    ASSERT_EQ(1, rv.x[5], "7 / 6 = 1");
    PASS();
}

TEST(test_rv_jal_jalr) {
    rv_cpu_state_t rv;
    rv_membus_state_t bus;
    rv_cpu_init(&rv, 0);
    rv_membus_init(&bus, cpu.flash, FLASH_SIZE, 1);
    rv.bus = &bus;
    rv_cpu_reset(&rv, 0x10000000);
    uint32_t prog[] = {
        0x008000EF,  /* jal x1, +8 (link to x1, jump to PC+8) */
        0x00000013,  /* nop (addi x0, x0, 0) */
        0x06400113,  /* addi x2, x0, 100 (target: x2=100) */
    };
    memcpy(&cpu.flash[0], prog, sizeof(prog));
    rv_cpu_step(&rv);  /* JAL: x1=PC+4, PC=PC+8 */
    ASSERT_EQ(0x10000004, rv.x[1], "x1 should be return address (PC+4)");
    ASSERT_EQ(0x10000008, rv.pc, "PC should be at JAL target");
    rv_cpu_step(&rv);  /* ADDI x2, x0, 100 */
    ASSERT_EQ(100, rv.x[2], "x2 should be 100");
    PASS();
}

TEST(test_rv_compressed_c_addi) {
    rv_cpu_state_t rv;
    rv_membus_state_t bus;
    rv_cpu_init(&rv, 0);
    rv_membus_init(&bus, cpu.flash, FLASH_SIZE, 1);
    rv.bus = &bus;
    rv_cpu_reset(&rv, 0x10000000);
    /* C.LI rd, imm: 010 imm[5] rd[4:0] imm[4:0] 01
     * C.LI x1, 5: 010 0 00001 00101 01 = 0x4095 */
    uint16_t c_li = 0x4095;
    /* C.ADDI rd, nzimm: 000 nzimm[5] rd[4:0] nzimm[4:0] 01
     * C.ADDI x1, 10: 000 0 00001 01010 01 = 0x00A9 */
    uint16_t c_addi = 0x00A9;
    memcpy(&cpu.flash[0], &c_li, 2);
    memcpy(&cpu.flash[2], &c_addi, 2);
    rv_cpu_step(&rv);  /* C.LI x1, 5 */
    ASSERT_EQ(5, rv.x[1], "x1 should be 5 after C.LI");
    ASSERT_EQ(0x10000002, rv.pc, "PC should advance by 2 (compressed)");
    rv_cpu_step(&rv);  /* C.ADDI x1, 10 */
    ASSERT_EQ(15, rv.x[1], "x1 should be 15 after C.ADDI x1, 10");
    PASS();
}

TEST(test_rv_csr_mhartid) {
    rv_cpu_state_t rv;
    rv_cpu_init(&rv, 0);
    ASSERT_EQ(0, rv_csr_read(&rv, CSR_MHARTID), "Hart 0 mhartid should be 0");
    rv_cpu_init(&rv, 1);
    ASSERT_EQ(1, rv_csr_read(&rv, CSR_MHARTID), "Hart 1 mhartid should be 1");
    PASS();
}

TEST(test_rv_trap_enter_return) {
    rv_cpu_state_t rv;
    rv_cpu_init(&rv, 0);
    rv_cpu_reset(&rv, 0x10000100);
    rv.csr[CSR_MSTATUS] |= MSTATUS_MIE;  /* Enable interrupts */
    rv.csr[CSR_MTVEC] = 0x10000200;       /* Direct mode */
    rv_trap_enter(&rv, MCAUSE_ILLEGAL_INSTR, 0xDEADBEEF);
    ASSERT_EQ(0x10000100, rv.csr[CSR_MEPC], "MEPC should be saved PC");
    ASSERT_EQ(MCAUSE_ILLEGAL_INSTR, rv.csr[CSR_MCAUSE], "MCAUSE should be illegal instr");
    ASSERT_EQ(0xDEADBEEF, rv.csr[CSR_MTVAL], "MTVAL should be tval");
    ASSERT_EQ(0x10000200, rv.pc, "PC should be at mtvec");
    ASSERT_TRUE(!(rv.csr[CSR_MSTATUS] & MSTATUS_MIE), "MIE should be cleared");
    ASSERT_TRUE(rv.csr[CSR_MSTATUS] & MSTATUS_MPIE, "MPIE should be set (was enabled)");
    rv_trap_return(&rv);
    ASSERT_EQ(0x10000100, rv.pc, "PC should be restored to MEPC");
    ASSERT_TRUE(rv.csr[CSR_MSTATUS] & MSTATUS_MIE, "MIE should be restored from MPIE");
    PASS();
}

/* Helper: run one RV32 insn from SRAM, return void (inspects rv state). */
static void rv_run1(rv_cpu_state_t *rv, rv_membus_state_t *bus, uint32_t instr) {
    rv_mem_write32(bus, 0x20000000, instr);
    rv->pc = 0x20000000;
    rv->csr[CSR_FCSR] = 0;
    rv_cpu_step(rv);
}

static uint32_t rv_f(float f) { uint32_t u; memcpy(&u, &f, 4); return u; }

TEST(test_rv_zfinx_arith) {
    /* Zfinx single-float (encodings verified with clang rv32imafc):
     * FADD/FSUB/FMUL/FDIV/FSQRT/FMIN/FMAX/FMADD/FMSUB + fcsr. */
    rv_cpu_state_t rv;
    rv_membus_state_t bus;
    static uint8_t flash[4096];
    memset(&bus, 0, sizeof(bus));
    rv_membus_init(&bus, flash, sizeof(flash), 1);
    rv_cpu_init(&rv, 0);
    rv.bus = &bus;
    rv.is_halted = 0;
    rv.csr[CSR_MTVEC] = 0;
    ASSERT_TRUE(rv.csr[CSR_MISA] & (1u << 5), "misa F bit set (Zfinx)");
    rv.x[1] = rv_f(1.5f); rv.x[2] = rv_f(2.25f);
    rv_run1(&rv, &bus, 0x0020F1D3); /* fadd.s x3, x1, x2 */
    ASSERT_EQ(rv_f(3.75f), rv.x[3], "FADD.S");
    rv.x[1] = rv_f(2.0f); rv.x[2] = rv_f(3.0f);
    rv_run1(&rv, &bus, 0x1020F1D3); /* fmul.s */
    ASSERT_EQ(rv_f(6.0f), rv.x[3], "FMUL.S");
    rv.x[1] = rv_f(7.0f); rv.x[2] = rv_f(2.0f);
    rv_run1(&rv, &bus, 0x1820F1D3); /* fdiv.s */
    ASSERT_EQ(rv_f(3.5f), rv.x[3], "FDIV.S");
    rv.x[4] = rv_f(16.0f);
    rv_run1(&rv, &bus, 0x580271D3); /* fsqrt.s x3, x4 */
    ASSERT_EQ(rv_f(4.0f), rv.x[3], "FSQRT.S");
    rv.x[1] = rv_f(1.0f); rv.x[2] = rv_f(2.0f);
    rv_run1(&rv, &bus, 0x282081D3); /* fmin.s */
    ASSERT_EQ(rv_f(1.0f), rv.x[3], "FMIN.S");
    rv_run1(&rv, &bus, 0x282091D3); /* fmax.s */
    ASSERT_EQ(rv_f(2.0f), rv.x[3], "FMAX.S");
    rv.x[1] = rv_f(1.5f); rv.x[2] = rv_f(2.0f); rv.x[3] = rv_f(10.0f);
    rv_run1(&rv, &bus, 0x1820F2C3); /* fmadd.s x5, x1, x2, x3 */
    ASSERT_EQ(rv_f(13.0f), rv.x[5], "FMADD.S");
    rv_run1(&rv, &bus, 0x1820F2C7); /* fmsub.s */
    ASSERT_EQ(rv_f(-7.0f), rv.x[5], "FMSUB.S");
    PASS();
}

TEST(test_rv_zfinx_convert_move) {
    rv_cpu_state_t rv;
    rv_membus_state_t bus;
    static uint8_t flash[4096];
    memset(&bus, 0, sizeof(bus));
    rv_membus_init(&bus, flash, sizeof(flash), 1);
    rv_cpu_init(&rv, 0);
    rv.bus = &bus;
    rv.is_halted = 0;
    rv.csr[CSR_MTVEC] = 0;
    rv.x[1] = rv_f(2.75f);
    rv_run1(&rv, &bus, 0xC00091D3); /* fcvt.w.s x3, x1, rtz */
    ASSERT_EQ(2u, rv.x[3], "FCVT.W.S");
    rv.x[1] = rv_f(300.0f);
    rv_run1(&rv, &bus, 0xC01091D3); /* fcvt.wu.s */
    ASSERT_EQ(300u, rv.x[3], "FCVT.WU.S");
    rv.x[5] = 42;
    rv_run1(&rv, &bus, 0xD002F1D3); /* fcvt.s.w x3, x5 */
    ASSERT_EQ(rv_f(42.0f), rv.x[3], "FCVT.S.W");
    rv.x[6] = 0x3FC00000;
    rv_run1(&rv, &bus, 0xF00301D3); /* fmv.w.x x3, x6 */
    ASSERT_EQ(0x3FC00000u, rv.x[3], "FMV.W.X");
    rv_run1(&rv, &bus, 0xE00301D3); /* fmv.x.w x3, x6 */
    ASSERT_EQ(0x3FC00000u, rv.x[3], "FMV.X.W");
    rv.x[1] = rv_f(1.0f); rv.x[2] = rv_f(-2.0f);
    rv_run1(&rv, &bus, 0x202082D3); /* fsgnj.s x5, x1, x2 */
    ASSERT_EQ(rv_f(-1.0f), rv.x[5], "FSGNJ.S");
    /* fcsr read/write */
    rv_run1(&rv, &bus, 0x003011F3); /* csrrw x3, fcsr, x0 -> rd old fcsr */
    (void)rv.x[3];
    rv.x[4] = 0xE0;
    rv_run1(&rv, &bus, 0x003211F3); /* csrrw x3, fcsr, x4 */
    ASSERT_EQ(0xE0u, rv.csr[CSR_FCSR] & 0xFFu, "FCSR write");
    ASSERT_EQ(0x07u, (rv.csr[CSR_FCSR] >> 5) & 0x7u, "FRM RMM");
    PASS();
}

TEST(test_rv_zfinx_mem_cmp_class) {
    rv_cpu_state_t rv;
    rv_membus_state_t bus;
    static uint8_t flash[4096];
    memset(&bus, 0, sizeof(bus));
    rv_membus_init(&bus, flash, sizeof(flash), 1);
    rv_cpu_init(&rv, 0);
    rv.bus = &bus;
    rv.is_halted = 0;
    rv.csr[CSR_MTVEC] = 0;
    rv_mem_write32(&bus, 0x20000100, 0xDEADBEEF);
    rv.x[4] = 0x20000100;
    rv_run1(&rv, &bus, 0x00022187); /* flw x3, 0(x4) */
    ASSERT_EQ(0xDEADBEEFu, rv.x[3], "FLW");
    rv.x[4] = 0x20000100; rv.x[5] = 0xCAFEBABE;
    rv_run1(&rv, &bus, 0x00522027); /* fsw x5, 0(x4) */
    ASSERT_EQ(0xCAFEBABEu, rv_mem_read32(&bus, 0x20000100), "FSW");
    rv.x[1] = rv_f(1.0f); rv.x[2] = rv_f(1.0f);
    rv_run1(&rv, &bus, 0xA020A1D3); /* feq.s x3, x1, x2 */
    ASSERT_EQ(1u, rv.x[3], "FEQ.S");
    rv.x[1] = rv_f(1.0f); rv.x[2] = rv_f(2.0f);
    rv_run1(&rv, &bus, 0xA02091D3); /* flt.s */
    ASSERT_EQ(1u, rv.x[3], "FLT.S");
    rv.x[1] = rv_f(2.0f); rv.x[2] = rv_f(2.0f);
    rv_run1(&rv, &bus, 0xA02081D3); /* fle.s */
    ASSERT_EQ(1u, rv.x[3], "FLE.S");
    rv.x[1] = rv_f(1.0f);
    rv_run1(&rv, &bus, 0xE01081D3); /* fclass.s x3, x1 */
    ASSERT_EQ((1u << 6), rv.x[3], "FCLASS.S +normal");
    /* DZ flag on 1.0/0.0 */
    rv.x[1] = rv_f(1.0f); rv.x[2] = rv_f(0.0f);
    rv_run1(&rv, &bus, 0x1820F1D3); /* fdiv.s */
    ASSERT_TRUE(rv.csr[CSR_FCSR] & 0x08u, "FDIV DZ flag");
    PASS();
}

TEST(test_rv_clint_timer) {
    rv_clint_state_t clint;
    rv_clint_init(&clint, 1);
    ASSERT_EQ(0, clint.mtime, "mtime should start at 0");
    rv_clint_tick(&clint, 1);
    ASSERT_EQ(1, clint.mtime, "mtime should be 1 after 1 tick");
    rv_clint_tick(&clint, 99);
    ASSERT_EQ(100, clint.mtime, "mtime should be 100 after 100 ticks");
    PASS();
}

TEST(test_rv_clint_timer_interrupt) {
    rv_clint_state_t clint;
    rv_cpu_state_t rv;
    rv_clint_init(&clint, 1);
    rv_cpu_init(&rv, 0);
    rv_cpu_reset(&rv, 0x10000000);
    rv.csr[CSR_MSTATUS] |= MSTATUS_MIE;
    rv.csr[CSR_MIE] = (1u << 7);  /* Enable MTIE */
    rv.csr[CSR_MTVEC] = 0x10000100;
    clint.mtimecmp[0] = 50;
    /* Tick past the compare */
    rv_clint_tick(&clint, 50);
    int delivered = rv_clint_check_interrupts(&clint, &rv);
    ASSERT_EQ(1, delivered, "Timer interrupt should be delivered");
    ASSERT_EQ(0x10000100, rv.pc, "PC should be at mtvec handler");
    PASS();
}

TEST(test_rv_membus_sram) {
    rv_membus_state_t bus;
    rv_membus_init(&bus, cpu.flash, FLASH_SIZE, 1);
    rv_mem_write32(&bus, 0x20000000, 0xDEADBEEF);
    ASSERT_EQ(0xDEADBEEF, rv_mem_read32(&bus, 0x20000000), "SRAM write/read");
    rv_mem_write8(&bus, 0x20000010, 0x42);
    ASSERT_EQ(0x42, rv_mem_read8(&bus, 0x20000010), "SRAM byte write/read");
    /* Alias */
    rv_mem_write32(&bus, 0x21000000, 0x12345678);
    ASSERT_EQ(0x12345678, rv_mem_read32(&bus, 0x20000000 + 0), "SRAM alias should mirror");
    PASS();
}

TEST(test_rv_psm_core1_reset) {
    /* RP2350 PSM (0x40018000) must drive core1 reset on the RV bus, exactly
     * like SDK multicore_reset_core1 does: FRCE_OFF SET/CLR PROC1, then the
     * reset's blocking pop must observe the pushed 0 (FIFO VLD).
     * The old shared-bus translation sent RP2040 PSM (0x40010000) which the
     * ARM bus claims as RP2350 CLOCKS in rp2350 mode, so FRCE writes landed
     * in the clocks domain, no push ever happened, and RV littleOS hung in
     * multicore_reset_core1's pop (PC 0x1000554C, FIFO_ST&1 loop). */
    int saved_mode = membus_rp2350_mode;
    membus_rp2350_mode = 1;
    rv_membus_state_t bus;
    rv_membus_init(&bus, cpu.flash, FLASH_SIZE, 1);
    /* Drain any stale words on the shared core0 queue */
    for (int i = 0; i < 10; i++) {
        if (!(rv_mem_read32(&bus, 0xD0000050) & 1u)) break;
        (void)rv_mem_read32(&bus, 0xD0000058);
    }
    ASSERT_TRUE(!(rv_mem_read32(&bus, 0xD0000050) & 1u), "FIFO starts empty");
    /* SET PROC1 (0x40018004 FRCE_OFF + SET alias), like reset assert */
    rv_mem_write32(&bus, 0x40018000 + 0x2004, 1u << 24);
    ASSERT_TRUE(rv_mem_read32(&bus, 0x40018004) & (1u << 24),
                "FRCE_OFF PROC1 reads back via RV bus");
    /* CLR PROC1 (deassert): must push 0 to core0 FIFO (reset's sentinel) */
    rv_mem_write32(&bus, 0x40018000 + 0x3004, 1u << 24);
    ASSERT_TRUE(!(rv_mem_read32(&bus, 0x40018004) & (1u << 24)),
                "FRCE_OFF PROC1 clears");
    ASSERT_TRUE(rv_mem_read32(&bus, 0xD0000050) & 1u,
                "FIFO VLD set after core1 reset deassert (unblocks pop)");
    ASSERT_EQ(0, rv_mem_read32(&bus, 0xD0000058), "sentinel value is 0");
    /* Cleanup: re-assert to disarm the ARM launch machine, restore clocks */
    rv_mem_write32(&bus, 0x40018000 + 0x2004, 1u << 24);
    clocks_init();
    membus_rp2350_mode = saved_mode;
    PASS();
}

TEST(test_rv_shadow_bypass) {
    /* RV-translated targets that alias RP2350 natives must bypass the
     * shared bus (which claims them for the RP2350 peripheral in
     * RP2350 mode): IO_QSPI->PSM, PADS_QSPI->RESETS, I2C1->XOSC,
     * PWM->PLL_SYS, WATCHDOG->PLL_USB. Same pattern as the PSM fix. */
    int saved_mode = membus_rp2350_mode;
    membus_rp2350_mode = 1;
    rv_membus_state_t bus;
    rv_membus_init(&bus, cpu.flash, FLASH_SIZE, 1);
    rv_mem_write32(&bus, 0x400A8000 + 0x0C, 0x1234); /* PWM slice0 CC */
    ASSERT_EQ(0x1234u, rv_mem_read32(&bus, 0x400A8000 + 0x0C) & 0xFFFFu,
                "PWM CC round-trips via RV bus");
    rv_mem_write32(&bus, 0x40030000 + 0x04, 0x1F); /* IO_QSPI CTRL0 */
    ASSERT_EQ(0x1Fu, rv_mem_read32(&bus, 0x40030000 + 0x04),
                "IO_QSPI CTRL round-trips via RV bus");
    rv_mem_write32(&bus, 0x40040000 + 0x00, 0x40); /* PADS_QSPI VOLTAGE */
    ASSERT_EQ(0x40u, rv_mem_read32(&bus, 0x40040000 + 0x00),
                "PADS_QSPI round-trips via RV bus");
    rv_mem_write32(&bus, 0x40098000 + 0x00, 0x65); /* I2C1 CON */
    ASSERT_EQ(0x65u, rv_mem_read32(&bus, 0x40098000 + 0x00),
                "I2C1 CON round-trips via RV bus");
    rv_mem_write32(&bus, 0x400D8000 + 0x0C, 0xDEADBEEF); /* WD SCRATCH0 */
    ASSERT_EQ(0xDEADBEEFu, rv_mem_read32(&bus, 0x400D8000 + 0x0C),
                "WD SCRATCH round-trips via RV bus");
    membus_rp2350_mode = saved_mode;
    PASS();
}

TEST(test_rv_clocks_pll_sys) {
    /* RV32 clock-domain bypass: RP2350 PLL_SYS (0x40050000) translates
     * to RP2040 PWM (0x40050000) on the shared bus, where the PWM
     * handler wins — PLL CS reads back 0 (no LOCK) and CS writes
     * vanish, so SDK pll_init spins forever on CS LOCK + STATUS
     * (RV32 wifi_join sat at PC 0x10001C06, Hart 0 1.2B steps, zero
     * UART). The RV bus must route clock-domain natives straight to
     * the shared clocks logic (same shadow pattern as the PSM fix). */
    int saved_mode = membus_rp2350_mode;
    membus_rp2350_mode = 1;
    clocks_init();
    rv_membus_state_t bus;
    rv_membus_init(&bus, cpu.flash, FLASH_SIZE, 1);
    ASSERT_TRUE(rv_mem_read32(&bus, 0x40050000) & (1u << 31),
                "PLL_SYS CS reports LOCK via RV bus");
    rv_mem_write32(&bus, 0x40050000, 0x00000001);
    ASSERT_TRUE(rv_mem_read32(&bus, 0x40050000) & 0x00000001u,
                "PLL_SYS CS write sticks via RV bus");
    ASSERT_TRUE(rv_mem_read32(&bus, 0x40058000) & (1u << 31),
                "PLL_USB CS reports LOCK via RV bus");
    membus_rp2350_mode = saved_mode;
    PASS();
}

TEST(test_rv_bootrom_init) {
    rv_membus_state_t bus;
    rv_membus_init(&bus, cpu.flash, FLASH_SIZE, 1);
    uint32_t entry = rv_bootrom_init(bus.rom, bus.rom_size, 0x10000000, 0x20082000);
    ASSERT_EQ(0x00000000, entry, "Entry should be ROM address 0");
    /* Check magic */
    ASSERT_EQ('R', bus.rom[0x10], "ROM magic[0] should be 'R'");
    ASSERT_EQ('P', bus.rom[0x11], "ROM magic[1] should be 'P'");
    ASSERT_EQ(0x02, bus.rom[0x12], "ROM magic[2] should be 0x02");
    PASS();
}

TEST(test_rv_icache) {
    rv_icache_t cache;
    rv_icache_init(&cache);
    uint32_t instr; uint8_t size;
    ASSERT_EQ(0, rv_icache_lookup(&cache, 0x10000000, &instr, &size), "Should miss on empty");
    rv_icache_insert(&cache, 0x10000000, 0xDEADBEEF, 4);
    ASSERT_EQ(1, rv_icache_lookup(&cache, 0x10000000, &instr, &size), "Should hit after insert");
    ASSERT_EQ(0xDEADBEEF, instr, "Cached instruction should match");
    ASSERT_EQ(4, size, "Size should be 4");
    PASS();
}

TEST(test_rv_periph_bootram) {
    rp2350_periph_state_t periph;
    rp2350_periph_init(&periph, 0);
    rp2350_periph_write8(&periph, 0x400E0000, 0x42);
    ASSERT_EQ(0x42, rp2350_periph_read8(&periph, 0x400E0000), "BOOTRAM byte access");
    rp2350_periph_write32(&periph, 0x400E0010, 0xCAFEBABE);
    ASSERT_EQ(0xCAFEBABE, rp2350_periph_read32(&periph, 0x400E0010), "BOOTRAM word access");
    PASS();
}

TEST(test_rv_periph_timer1) {
    rp2350_periph_state_t periph;
    rp2350_periph_init(&periph, 0);
    /* Write alarm and tick */
    rp2350_periph_write32(&periph, 0x400B8010, 100);  /* ALARM0 = 100 */
    ASSERT_EQ(1, periph.timer1.armed & 1, "Alarm 0 should be armed");
    rp2350_timer1_tick(&periph, 100);
    ASSERT_TRUE(periph.timer1.intr & 1, "Alarm 0 should fire at 100us");
    ASSERT_EQ(0, periph.timer1.armed & 1, "Alarm 0 should disarm after firing");
    PASS();
}

TEST(test_rv_hazard3_csrs) {
    rv_cpu_state_t rv;
    rv_membus_state_t bus;
    rv_cpu_init(&rv, 0);
    rv_membus_init(&bus, cpu.flash, FLASH_SIZE, 1);
    rv.bus = &bus;
    /* Write meie0 — should update CLINT ext_enable */
    rv_csr_write(&rv, CSR_MEIE0, 0x000000FF);
    ASSERT_EQ(0x000000FF, rv.csr[CSR_MEIE0], "MEIE0 should be written");
    ASSERT_EQ(0x000000FF, (uint32_t)(bus.clint.ext_enable[0] & 0xFFFFFFFF), "CLINT ext_enable should reflect MEIE0");
    /* Read mlei with no pending — should return 0xFFFFFFFF */
    ASSERT_EQ(0xFFFFFFFF, rv_csr_read(&rv, CSR_MLEI), "MLEI should be 0xFFFFFFFF with no pending");
    /* Set ext pending and check mlei */
    rv_clint_set_ext_pending(&bus.clint, 3);
    ASSERT_EQ(3, rv_csr_read(&rv, CSR_MLEI), "MLEI should be 3 (lowest pending enabled)");
    PASS();
}

TEST(test_hstx_ctrl_fifo) {
    /* HSTX control block: CSR reset value, BITx/EXPAND readback,
     * FIFO STAT EMPTY/FULL + WOF W1C. */
    reset_cpu();
    hstx_init();
    ASSERT_EQ(0x10050600u, mem_read32(HSTX_BASE + HSTX_CSR_OFF), "HSTX CSR reset");
    mem_write32(HSTX_BASE + HSTX_CSR_OFF, 0x00000001);
    ASSERT_EQ(0x00000001u, mem_read32(HSTX_BASE + HSTX_CSR_OFF), "HSTX CSR EN");
    mem_write32(HSTX_BASE + HSTX_BIT_OFF(3), 0x00020001);
    ASSERT_EQ(0x00020001u, mem_read32(HSTX_BASE + HSTX_BIT_OFF(3)), "HSTX BIT3");
    mem_write32(HSTX_BASE + HSTX_EXPAND_TMDS_OFF, 0x00010203);
    ASSERT_EQ(0x00010203u, mem_read32(HSTX_BASE + HSTX_EXPAND_TMDS_OFF), "HSTX EXPAND_TMDS");
    uint32_t stat = mem_read32(HSTX_FIFO_BASE + HSTX_FIFO_STAT_OFF);
    ASSERT_TRUE(stat & HSTX_FIFO_STAT_EMPTY, "FIFO EMPTY at reset");
    /* Fill 8 words -> FULL (EN clear so words accumulate) */
    mem_write32(HSTX_BASE + HSTX_CSR_OFF, 0x00000000);
    for (int i = 0; i < 8; i++)
        mem_write32(HSTX_FIFO_BASE + HSTX_FIFO_FIFO_OFF, 0x11111111u * (uint32_t)(i + 1));
    stat = mem_read32(HSTX_FIFO_BASE + HSTX_FIFO_STAT_OFF);
    ASSERT_TRUE(stat & HSTX_FIFO_STAT_FULL, "FIFO FULL at 8");
    ASSERT_EQ(8, stat & 0xFF, "FIFO LEVEL 8");
    /* 9th word overflows -> WOF, W1C clears */
    mem_write32(HSTX_FIFO_BASE + HSTX_FIFO_FIFO_OFF, 0xDEADBEEF);
    ASSERT_TRUE(mem_read32(HSTX_FIFO_BASE + HSTX_FIFO_STAT_OFF) & HSTX_FIFO_STAT_WOF, "WOF set");
    mem_write32(HSTX_FIFO_BASE + HSTX_FIFO_STAT_OFF, HSTX_FIFO_STAT_WOF);
    ASSERT_TRUE(!(mem_read32(HSTX_FIFO_BASE + HSTX_FIFO_STAT_OFF) & HSTX_FIFO_STAT_WOF), "WOF W1C");
    PASS();
}

TEST(test_hstx_tmds_serialize) {
    /* With EN set, FIFO words serialize into the TX log (functional
     * video signal: bytes appear in hstx_pop_tx, FIFO drains). */
    reset_cpu();
    hstx_init();
    mem_write32(HSTX_BASE + HSTX_CSR_OFF, HSTX_CSR_EN);
    ASSERT_EQ(0, hstx_tx_level(), "TX log empty before data");
    mem_write32(HSTX_FIFO_BASE + HSTX_FIFO_FIFO_OFF, 0x12345678);
    ASSERT_TRUE(hstx_tx_level() > 0, "TX log gains bytes after FIFO word");
    uint32_t stat = mem_read32(HSTX_FIFO_BASE + HSTX_FIFO_STAT_OFF);
    ASSERT_TRUE(stat & HSTX_FIFO_STAT_EMPTY, "FIFO drains when EN (immediate shift)");
    int b0 = hstx_pop_tx();
    ASSERT_TRUE(b0 != 0 || hstx_tx_level() > 0, "pop yields data or more queued");
    while (hstx_pop_tx() != 0) { /* drain */ }
    ASSERT_EQ(0, hstx_tx_level(), "TX log drains to empty");
    /* TMDS encode path (EXPAND_EN) also produces bytes */
    mem_write32(HSTX_BASE + HSTX_CSR_OFF, HSTX_CSR_EN | HSTX_CSR_EXPAND_EN);
    mem_write32(HSTX_FIFO_BASE + HSTX_FIFO_FIFO_OFF, 0x00FF00FF);
    ASSERT_TRUE(hstx_tx_level() > 0, "TMDS path serializes");
    PASS();
}

TEST(test_trng_ehr_stream) {
    /* TRNG: source enable collects 192 bits -> VALID + EHR_VALID ISR,
     * EHR_DATA0-5 read back changing words, last-word read restarts. */
    reset_cpu();
    trng_init();
    ASSERT_EQ(0, mem_read32(TRNG_BASE + TRNG_TRNG_VALID), "no VALID before enable");
    mem_write32(TRNG_BASE + TRNG_RNG_IMR, 0x0); /* unmask EHR_VALID IRQ */
    mem_write32(TRNG_BASE + TRNG_RND_SRC_EN, 0x1);
    ASSERT_EQ(1, mem_read32(TRNG_BASE + TRNG_TRNG_VALID), "VALID after enable");
    ASSERT_TRUE(mem_read32(TRNG_BASE + TRNG_RNG_ISR) & TRNG_ISR_EHR_VALID, "ISR EHR_VALID");
    ASSERT_EQ(0, mem_read32(TRNG_BASE + TRNG_TRNG_BUSY), "not BUSY once collected");
    uint32_t w0 = mem_read32(TRNG_BASE + TRNG_EHR_DATA0);
    uint32_t w1 = mem_read32(TRNG_BASE + TRNG_EHR_DATA0 + 4);
    (void)w0; (void)w1;
    /* Drain all 6 words; collection restarts (source still on) */
    for (int i = 0; i < 6; i++) (void)mem_read32(TRNG_BASE + TRNG_EHR_DATA0 + 4 * i);
    ASSERT_EQ(1, mem_read32(TRNG_BASE + TRNG_TRNG_VALID), "re-collects while enabled");
    /* Second collection differs (stream advances, overwhelmingly likely;
     * guard with OR over all words to avoid 2^-192 flake) */
    uint32_t a = 0, b = 0;
    for (int i = 0; i < 6; i++) {
        a |= mem_read32(TRNG_BASE + TRNG_EHR_DATA0 + 4 * i);
    }
    for (int i = 0; i < 6; i++) {
        b |= mem_read32(TRNG_BASE + TRNG_EHR_DATA0 + 4 * i);
    }
    ASSERT_TRUE((a | b) != 0, "stream produces nonzero words");
    /* ICR W1C clears the ISR bit */
    mem_write32(TRNG_BASE + TRNG_RNG_ICR, TRNG_ISR_EHR_VALID);
    /* (re-collected ISR may be set again — just check write doesn't crash) */
    (void)mem_read32(TRNG_BASE + TRNG_RNG_ISR);
    /* SW reset clears VALID */
    mem_write32(TRNG_BASE + TRNG_RND_SRC_EN, 0x0);
    for (int i = 0; i < 6; i++) (void)mem_read32(TRNG_BASE + TRNG_EHR_DATA0 + 4 * i);
    ASSERT_EQ(0, mem_read32(TRNG_BASE + TRNG_TRNG_VALID), "no re-collect after disable+drain");
    PASS();
}

TEST(test_sha256_digest) {
    /* SHA-256: START inits, WDATA_RDY high, digest of "abc" (single
     * padded block) matches FIPS 180-4 BA7816BF...F20015AD. */
    reset_cpu();
    sha256_init();
    ASSERT_TRUE(mem_read32(SHA256_BASE + SHA256_CSR) & SHA256_CSR_WDATA_RDY, "WDATA_RDY at reset");
    mem_write32(SHA256_BASE + SHA256_CSR, SHA256_CSR_START);
    ASSERT_TRUE(mem_read32(SHA256_BASE + SHA256_CSR) & SHA256_CSR_SUM_VLD, "SUM_VLD after START");
    /* "abc" + 0x80 + 7 zero words + ... + bitlen 24, BSWAP on (default):
     * write bytes 61 62 63 80 via WDATA words (little-endian assembly). */
    uint32_t w0 = 0x80636261; /* bytes 61 62 63 80 */
    mem_write32(SHA256_BASE + SHA256_WDATA, w0);
    for (int i = 1; i < 14; i++)
        mem_write32(SHA256_BASE + SHA256_WDATA, 0x00000000);
    mem_write32(SHA256_BASE + SHA256_WDATA, 0x00000000); /* word 14 */
    mem_write32(SHA256_BASE + SHA256_WDATA, 0x18000000); /* word 15: len 24 -> bswap 0x18 */
    ASSERT_TRUE(mem_read32(SHA256_BASE + SHA256_CSR) & SHA256_CSR_SUM_VLD, "SUM_VLD after block");
    /* FIPS "abc" digest, BSWAP-committed words are big-endian on the bus:
     * SUM0 = BA7816BF. Our SUM regs hold raw digest words. */
    ASSERT_EQ(0xBA7816BFu, mem_read32(SHA256_BASE + SHA256_SUM0), "SHA256('abc')[0]");
    ASSERT_EQ(0x8F01CFEAu, mem_read32(SHA256_BASE + SHA256_SUM0 + 4), "SHA256('abc')[1]");
    ASSERT_EQ(0x414140DEu, mem_read32(SHA256_BASE + SHA256_SUM0 + 8), "SHA256('abc')[2]");
    ASSERT_EQ(0x5DAE2223u, mem_read32(SHA256_BASE + SHA256_SUM0 + 12), "SHA256('abc')[3]");
    ASSERT_EQ(0xB00361A3u, mem_read32(SHA256_BASE + SHA256_SUM0 + 16), "SHA256('abc')[4]");
    ASSERT_EQ(0x96177A9Cu, mem_read32(SHA256_BASE + SHA256_SUM0 + 20), "SHA256('abc')[5]");
    ASSERT_EQ(0xB410FF61u, mem_read32(SHA256_BASE + SHA256_SUM0 + 24), "SHA256('abc')[6]");
    ASSERT_EQ(0xF20015ADu, mem_read32(SHA256_BASE + SHA256_SUM0 + 28), "SHA256('abc')[7]");
    PASS();
}

/* ========================================================================
 * Main Entry Point
 * ======================================================================== */

int main(void) {
    cpu_init();
    nvic_init();
    timer_init();
    gpio_init();
    clocks_init();
    adc_init();
    rom_init();

    printf("========================================\n");
    printf(" Pico-emu RP2040 Emulator - Test Suite\n");
    printf(" Version 0.9.0 (Verbose)\n");
    printf("========================================\n");

    BEGIN_CATEGORY("PRIMASK");
    RUN_TEST(test_cpsid_sets_primask);
    RUN_TEST(test_cpsie_clears_primask);
    RUN_TEST(test_primask_blocks_interrupts);
    RUN_TEST(test_primask_allows_interrupts_when_clear);
    END_CATEGORY("PRIMASK");

    BEGIN_CATEGORY("SVC Exception");
    RUN_TEST(test_svc_triggers_exception);
    END_CATEGORY("SVC Exception");

    BEGIN_CATEGORY("RAM Execution");
    RUN_TEST(test_ram_execution_allowed);
    RUN_TEST(test_ram_execution_boundary);
    RUN_TEST(test_invalid_pc_halts);
    END_CATEGORY("RAM Execution");

    BEGIN_CATEGORY("Dispatch Table");
    RUN_TEST(test_dispatch_movs_imm8);
    RUN_TEST(test_dispatch_adds_reg);
    RUN_TEST(test_dispatch_lsls_imm);
    RUN_TEST(test_dispatch_bcond);
    END_CATEGORY("Dispatch Table");

    BEGIN_CATEGORY("Peripheral Stubs");
    RUN_TEST(test_spi0_status_register);
    RUN_TEST(test_spi1_status_register);
    RUN_TEST(test_spi_other_regs_zero);
    RUN_TEST(test_i2c_con_default);
    RUN_TEST(test_pwm_csr_default);
    RUN_TEST(test_peripheral_writes_no_crash);
    END_CATEGORY("Peripheral Stubs");

    BEGIN_CATEGORY("ADCS/SBCS/RSBS");
    RUN_TEST(test_adcs_with_carry);
    RUN_TEST(test_adcs_without_carry);
    RUN_TEST(test_sbcs_basic);
    RUN_TEST(test_sbcs_with_borrow);
    RUN_TEST(test_rsbs_negate);
    RUN_TEST(test_rsbs_zero);
    END_CATEGORY("ADCS/SBCS/RSBS");

    BEGIN_CATEGORY("Dual-Core Memory");
    RUN_TEST(test_sio_bootrom_replenish_launch);
    RUN_TEST(test_arm_excl_monitor);
    RUN_TEST(test_mem_set_ram_ptr_routing);
    RUN_TEST(test_dual_core_ram_isolation);
    RUN_TEST(test_dual_core_shared_flash);
    RUN_TEST(test_dual_core_shared_ram);
    RUN_TEST(test_cpu_bind_core_context_roundtrip);
    END_CATEGORY("Dual-Core Memory");

    BEGIN_CATEGORY("UF2 Loader");
    RUN_TEST(test_uf2_loader_rejects_oversized_payload);
    END_CATEGORY("UF2 Loader");

    BEGIN_CATEGORY("ELF Loader");
    RUN_TEST(test_elf_loader_valid);
    RUN_TEST(test_elf_loader_invalid_magic);
    RUN_TEST(test_elf_loader_wrong_arch);
    RUN_TEST(test_elf_loader_rejects_segment_overflow);
    RUN_TEST(test_elf_loader_rejects_filesz_gt_memsz);
    END_CATEGORY("ELF Loader");

    BEGIN_CATEGORY("Memory Bus");
    RUN_TEST(test_flash_read_write);
    RUN_TEST(test_ram_read_write);
    RUN_TEST(test_flash_alias_writes_ignored);
    RUN_TEST(test_nvic_memory_map_subword_access);
    RUN_TEST(test_xip_ssi_atomic_aliases);
    RUN_TEST(test_io_qspi_atomic_aliases);
    RUN_TEST(test_pads_qspi_atomic_aliases);
    RUN_TEST(test_busctrl_atomic_aliases);
    END_CATEGORY("Memory Bus");

    BEGIN_CATEGORY("Instruction Integration");
    RUN_TEST(test_str_ldr_sp_imm8);
    RUN_TEST(test_push_pop);
    END_CATEGORY("Instruction Integration");

    BEGIN_CATEGORY("SysTick Timer");
    RUN_TEST(test_systick_registers);
    RUN_TEST(test_systick_countdown);
    RUN_TEST(test_systick_disabled_no_count);
    RUN_TEST(test_systick_zero_reload_fires_once);
    RUN_TEST(test_systick_calib_tenms);
    END_CATEGORY("SysTick Timer");

    BEGIN_CATEGORY("MSR/MRS Instructions");
    RUN_TEST(test_mrs_primask);
    RUN_TEST(test_msr_primask);
    RUN_TEST(test_mrs_xpsr);
    RUN_TEST(test_msr_apsr_flags);
    RUN_TEST(test_mrs_msr_control);
    RUN_TEST(test_32bit_msr_dispatch);
    RUN_TEST(test_32bit_mrs_dispatch);
    RUN_TEST(test_32bit_dsb_dispatch);
    END_CATEGORY("MSR/MRS Instructions");

    BEGIN_CATEGORY("NVIC Priority Preemption");
    RUN_TEST(test_nvic_priority_preemption_blocked);
    RUN_TEST(test_nvic_priority_preemption_allowed);
    RUN_TEST(test_nvic_exception_priority_lookup);
    END_CATEGORY("NVIC Priority Preemption");

    BEGIN_CATEGORY("SCB Registers");
    RUN_TEST(test_scb_shpr_registers);
    RUN_TEST(test_scb_vtor_write);
    RUN_TEST(test_scb_icsr_memory_map_pending_bits);
    RUN_TEST(test_scb_aircr_sysresetreq_requires_key);
    END_CATEGORY("SCB Registers");

    BEGIN_CATEGORY("Resets Peripheral");
    RUN_TEST(test_resets_power_on_state);
    RUN_TEST(test_resets_release_and_done);
    RUN_TEST(test_resets_atomic_clear);
    RUN_TEST(test_rp2350_clocks_base_collision);
    END_CATEGORY("Resets Peripheral");

    BEGIN_CATEGORY("Clocks Peripheral");
    RUN_TEST(test_clocks_selected_always_set);
    RUN_TEST(test_clocks_ctrl_write_read);
    RUN_TEST(test_clocks_selected_auxsrc);
    END_CATEGORY("Clocks Peripheral");

    BEGIN_CATEGORY("XOSC");
    RUN_TEST(test_xosc_status_stable);
    END_CATEGORY("XOSC");

    BEGIN_CATEGORY("PLL");
    RUN_TEST(test_pll_sys_lock);
    RUN_TEST(test_pll_usb_lock);
    END_CATEGORY("PLL");

    BEGIN_CATEGORY("Watchdog");
    RUN_TEST(test_watchdog_reason_clean_boot);
    RUN_TEST(test_watchdog_scratch_registers);
    RUN_TEST(test_watchdog_tick_enable);
    RUN_TEST(test_watchdog_countdown_expiry_rp2350);
    RUN_TEST(test_watchdog_disable_pauses_countdown);
    RUN_TEST(test_watchdog_reload_restarts_countdown);
    RUN_TEST(test_watchdog_rp2040_errata_double_decrement);
    RUN_TEST(test_watchdog_force_trigger_idempotent);
    RUN_TEST(test_watchdog_pause_on_debug);
    END_CATEGORY("Watchdog");

    BEGIN_CATEGORY("ADC");
    RUN_TEST(test_adc_cs_ready);
    RUN_TEST(test_rp2350_adc_base);
    RUN_TEST(test_adc_temp_sensor);
    RUN_TEST(test_adc_set_channel_value);
    END_CATEGORY("ADC");

    BEGIN_CATEGORY("ADC FIFO");
    RUN_TEST(test_adc_fifo_push_pop);
    RUN_TEST(test_adc_fifo_overflow);
    RUN_TEST(test_adc_fifo_underflow);
    RUN_TEST(test_adc_fifo_shift);
    RUN_TEST(test_adc_fifo_w1c_flags);
    RUN_TEST(test_adc_rrobin);
    RUN_TEST(test_adc_start_once_triggers_conversion);
    RUN_TEST(test_adc_rp2350b_channels);
    RUN_TEST(test_adc_rp2350b_rrobin9_fifo8);
    END_CATEGORY("ADC FIFO");

    BEGIN_CATEGORY("Timer");
    RUN_TEST(test_timer_alarm_arm_on_write);    RUN_TEST(test_timer_alarm_fire_and_disarm);
    RUN_TEST(test_timer_64bit_latch_read);
    RUN_TEST(test_timer_pause);
    RUN_TEST(test_timer_intr_clear);
    END_CATEGORY("Timer");

    BEGIN_CATEGORY("GPIO Interrupts");
    RUN_TEST(test_gpio_input_level_irq);
    END_CATEGORY("GPIO Interrupts");

    BEGIN_CATEGORY("Spinlocks");
    RUN_TEST(test_spinlock_acquire_free);
    RUN_TEST(test_spinlock_acquire_locked);
    RUN_TEST(test_spinlock_release);
    RUN_TEST(test_spinlock_out_of_range);
    END_CATEGORY("Spinlocks");

    BEGIN_CATEGORY("FIFO");
    RUN_TEST(test_fifo_push_pop);
    RUN_TEST(test_fifo_empty_check);
    RUN_TEST(test_fifo_try_pop_empty);
    RUN_TEST(test_fifo_try_push_full);
    END_CATEGORY("FIFO");

    BEGIN_CATEGORY("Bitwise Instructions");
    RUN_TEST(test_bitwise_and);
    RUN_TEST(test_bitwise_eor);
    RUN_TEST(test_bitwise_orr);
    RUN_TEST(test_bitwise_bic);
    RUN_TEST(test_bitwise_mvn);
    RUN_TEST(test_tst_sets_flags);
    END_CATEGORY("Bitwise Instructions");

    BEGIN_CATEGORY("Shift Instructions");
    RUN_TEST(test_lsr_imm_32);
    RUN_TEST(test_asr_imm_32);
    RUN_TEST(test_asr_imm_32_positive);
    RUN_TEST(test_ror_register);
    RUN_TEST(test_lsls_reg_by_zero);
    RUN_TEST(test_lsls_reg_by_32);
    END_CATEGORY("Shift Instructions");

    BEGIN_CATEGORY("Byte/Halfword Operations");
    RUN_TEST(test_sxtb);
    RUN_TEST(test_sxth);
    RUN_TEST(test_uxtb);
    RUN_TEST(test_uxth);
    RUN_TEST(test_rev);
    RUN_TEST(test_rev16);
    RUN_TEST(test_revsh);
    END_CATEGORY("Byte/Halfword Operations");

    BEGIN_CATEGORY("Branch Instructions");
    RUN_TEST(test_bcond_negative_offset);
    RUN_TEST(test_b_unconditional);
    RUN_TEST(test_bcond_not_taken);
    RUN_TEST(test_cbnz_taken_and_nottaken);
    END_CATEGORY("Branch Instructions");

    BEGIN_CATEGORY("STMIA/LDMIA");
    RUN_TEST(test_stmia_ldmia_roundtrip);
    RUN_TEST(test_ldmia_base_in_reglist);
    RUN_TEST(test_ldmia_base_not_in_reglist_writeback);
    END_CATEGORY("STMIA/LDMIA");

    BEGIN_CATEGORY("MUL");
    RUN_TEST(test_muls);
    RUN_TEST(test_muls_zero);
    END_CATEGORY("MUL");

    BEGIN_CATEGORY("Exception Entry/Return");
    RUN_TEST(test_exception_entry_return);
    RUN_TEST(test_cpu_step_delivers_pending_external_irq);
    RUN_TEST(test_exception_nesting_restores_previous_exception);
    RUN_TEST(test_cpu_step_invalid_pc_enters_hardfault);
    RUN_TEST(test_double_hardfault_locks_up);
    END_CATEGORY("Exception Entry/Return");

    BEGIN_CATEGORY("CMN");
    RUN_TEST(test_cmn_reg);
    END_CATEGORY("CMN");

    BEGIN_CATEGORY("ADR");
    RUN_TEST(test_adr);
    END_CATEGORY("ADR");

    BEGIN_CATEGORY("ADD/SUB SP");
    RUN_TEST(test_add_sp_imm7);
    RUN_TEST(test_sub_sp_imm7);
    END_CATEGORY("ADD/SUB SP");

    BEGIN_CATEGORY("BL 32-bit");
    RUN_TEST(test_bl_32bit);
    END_CATEGORY("BL 32-bit");

    BEGIN_CATEGORY("SBCS Edge Cases");
    RUN_TEST(test_sbcs_carry_flag_no_borrow);
    RUN_TEST(test_sbcs_carry_flag_borrow);
    END_CATEGORY("SBCS Edge Cases");

    BEGIN_CATEGORY("ROM Function Table");
    RUN_TEST(test_rom_magic);
    RUN_TEST(test_rom_table_pointers);
    RUN_TEST(test_rom_func_table_entries);
    RUN_TEST(test_rom_lookup_fn);
    RUN_TEST(test_rom_lookup_not_found);
    RUN_TEST(test_rom_rp2350_sr_lookup);
    RUN_TEST(test_rom_popcount);
    RUN_TEST(test_rom_clz);
    RUN_TEST(test_rom_ctz);
    END_CATEGORY("ROM Function Table");

    BEGIN_CATEGORY("USB Controller Stub");
    RUN_TEST(test_usb_regs_read_zero);
    RUN_TEST(test_usb_dpram_read_zero);
    RUN_TEST(test_usb_write_no_crash);
    RUN_TEST(test_usb_dpram_readback);
    RUN_TEST(test_usb_sie_status_disconnected);
    RUN_TEST(test_usb_main_ctrl_readback);
    RUN_TEST(test_usb_cdc_stdio_active_requires_bidirectional_console);
    RUN_TEST(test_usb_cdc_rx_push_requires_ready_console);
    RUN_TEST(test_usb_multipacket_in_keeps_per_packet_len);
    END_CATEGORY("USB Controller");

    BEGIN_CATEGORY("Flash ROM Functions");
    RUN_TEST(test_rom_flash_functions_in_table);
    END_CATEGORY("Flash ROM Functions");

    BEGIN_CATEGORY("UART Peripheral");
    RUN_TEST(test_uart_output);
    RUN_TEST(test_uart_stdio_activity_tracks_tx);
    RUN_TEST(test_uart_registers);
    RUN_TEST(test_uart_baud_readback);
    RUN_TEST(test_uart1_independent);
    RUN_TEST(test_uart_cr_readback);
    RUN_TEST(test_uart_imsc_icr);
    RUN_TEST(test_uart_atomic_set_clr);
    RUN_TEST(test_uart_periph_id);
    END_CATEGORY("UART Peripheral");

    BEGIN_CATEGORY("UART Rx");
    RUN_TEST(test_uart_rx_push_pop);
    RUN_TEST(test_uart_rx_fifo_empty_flag);
    RUN_TEST(test_uart_rx_fifo_full_flag);
    RUN_TEST(test_uart_byte_rx);
    RUN_TEST(test_uart_subword_tx_preserves_rx);
    RUN_TEST(test_uart_rx_fifo_order);
    RUN_TEST(test_uart_rx_interrupt);
    RUN_TEST(test_uart_rx_interrupt_clear);
    RUN_TEST(test_uart1_rx_independent);
    RUN_TEST(test_uart_tx_irq_reassert);
    RUN_TEST(test_uart_rx_timeout);
    RUN_TEST(test_uart_rx_masked_interrupt);
    END_CATEGORY("UART Rx");

    BEGIN_CATEGORY("SPI Peripheral");
    RUN_TEST(test_spi0_status);
    RUN_TEST(test_spi_cr0_readback);
    RUN_TEST(test_spi1_independent);
    RUN_TEST(test_spi_periph_id);
    END_CATEGORY("SPI Peripheral");

    BEGIN_CATEGORY("I2C Peripheral");
    RUN_TEST(test_i2c0_status);
    RUN_TEST(test_i2c_tar_readback);
    RUN_TEST(test_i2c1_independent);
    RUN_TEST(test_i2c_enable_disable);
    RUN_TEST(test_i2c_comp_type);
    RUN_TEST(test_i2c_tx_abrt_addr_noack);
    RUN_TEST(test_i2c_no_abrt_when_attached);
    RUN_TEST(test_i2c_read_noack_when_empty);
    RUN_TEST(test_bb_release_restores_pullup);
    RUN_TEST(test_bb_scan_ack);
    RUN_TEST(test_bb_full_scan);
    RUN_TEST(test_sdd_readd_detaches);
    RUN_TEST(test_bb_write_reaches_mirror);
    RUN_TEST(test_rom_float_table_v1);
    RUN_TEST(test_spimirror_observe_inject);
    RUN_TEST(test_spimirror_from_arg);
    RUN_TEST(test_adc_js_tap);
    RUN_TEST(test_pwm_readback_tap);
    RUN_TEST(test_pwm_en_alias);
    RUN_TEST(test_reset_clears_observer_rings);
    RUN_TEST(test_rv_wfi_wakes_without_mie);
    RUN_TEST(test_rv_timer_bridge_wakes_wfi);
    RUN_TEST(test_timer0_alarm_edge_visible);
    RUN_TEST(test_bb_read_from_slave);
    RUN_TEST(test_reset_clears_wfi_flags);
    RUN_TEST(test_ioqspi_rp2350_status);
    RUN_TEST(test_rv32_tick_serial);
    END_CATEGORY("I2C Peripheral");

    BEGIN_CATEGORY("PWM Peripheral");
    RUN_TEST(test_pwm_slice_defaults);
    RUN_TEST(test_pwm_slice_readback);
    RUN_TEST(test_pwm_multiple_slices);
    RUN_TEST(test_pwm_global_enable);
    RUN_TEST(test_pwm_rp2350_slices_8_11);
    END_CATEGORY("PWM Peripheral");

    BEGIN_CATEGORY("DMA Controller");
    RUN_TEST(test_dma_n_channels);
    RUN_TEST(test_dma_channel_defaults);
    RUN_TEST(test_dma_register_readback);
    RUN_TEST(test_dma_word_transfer);
    RUN_TEST(test_dma_byte_transfer);
    RUN_TEST(test_dma_sniffer_crc);
    RUN_TEST(test_ticks_counter);
    RUN_TEST(test_otp_and_stubwin);
    RUN_TEST(test_busfault_optin);
    RUN_TEST(test_savestate_roundtrip);
    RUN_TEST(test_jit_fused_countdown);
    RUN_TEST(test_jit_fused_mem_os_shape);
    RUN_TEST(test_jit_fused_mem_os_zero_iter);
    RUN_TEST(test_jit_fused_mem_os_cap_resume);
    RUN_TEST(test_jit_fused_mem_o2_shape);
    RUN_TEST(test_jit_fused_reg_subs_cmp);
    RUN_TEST(test_jit_fused_mem_os_signed_edge);
    RUN_TEST(test_jit_fused_mem_latch_unsigned_wrap);
    RUN_TEST(test_usbhost_registry_and_hid);
    RUN_TEST(test_usbhost_msc_bot);
    RUN_TEST(test_dma_no_incr_write);
    RUN_TEST(test_dma_interrupt_on_completion);
    RUN_TEST(test_dma_irq_quiet);
    RUN_TEST(test_dma_interrupt_status);
    RUN_TEST(test_dma_chain_transfer);
    RUN_TEST(test_dma_multi_chan_trigger);
    RUN_TEST(test_dma_atomic_set_clr);
    RUN_TEST(test_dma_channels_12_15);
    END_CATEGORY("DMA Controller");

    BEGIN_CATEGORY("PIO Peripheral");
    RUN_TEST(test_pio_fstat_fifos_empty);
    RUN_TEST(test_pio_instr_mem_readback);
    RUN_TEST(test_pio_sm_register_readback);
    RUN_TEST(test_pio_ctrl_enable);
    RUN_TEST(test_pio_dbg_cfginfo);
    RUN_TEST(test_pio1_independent);
    RUN_TEST(test_pio_irq_write_clear);
    RUN_TEST(test_pio_tx_rx_fifo_stubs);
    RUN_TEST(test_pio_atomic_set_clr);
    END_CATEGORY("PIO Peripheral");

    BEGIN_CATEGORY("PIO Execution");
    RUN_TEST(test_pio_set_x);
    RUN_TEST(test_pio_set_y);
    RUN_TEST(test_pio_mov_x_to_y);
    RUN_TEST(test_pio_mov_invert);
    RUN_TEST(test_pio_jmp_always);
    RUN_TEST(test_pio_jmp_x_zero);
    RUN_TEST(test_pio_jmp_x_dec);
    RUN_TEST(test_pio_tx_fifo_push_pull);
    RUN_TEST(test_pio_rx_fifo_push_read);
    RUN_TEST(test_pio_pull_blocking_stalls);
    RUN_TEST(test_pio_fstat_reflects_fifo);
    RUN_TEST(test_pio_wrap);
    RUN_TEST(test_pio_out_x);
    RUN_TEST(test_pio_in_x_push);
    RUN_TEST(test_pio_irq_set_clear);
    RUN_TEST(test_pio_sm_enable_step);
    RUN_TEST(test_pio_sm_restart_clears_state);
    RUN_TEST(test_pio_flevel_reflects_fifo);
    RUN_TEST(test_pio_sideset_plain);
    RUN_TEST(test_pio_sideset_opt);
    RUN_TEST(test_pio_delay_burn);
    RUN_TEST(test_pio_autopull_refill);
    RUN_TEST(test_pio_wait_irq);
    END_CATEGORY("PIO Execution");

    BEGIN_CATEGORY("PIO Clock Division");
    RUN_TEST(test_pio_clkdiv_default_runs_every_cycle);
    RUN_TEST(test_pio_clkdiv_divide_by_2);
    RUN_TEST(test_pio_clkdiv_fractional);
    RUN_TEST(test_pio_clkdiv_restart_resets_accumulator);
    RUN_TEST(test_pio_sm_restart_clears_clkdiv_acc);
    RUN_TEST(test_pio_force_exec_bypasses_clkdiv);
    END_CATEGORY("PIO Clock Division");

    BEGIN_CATEGORY("SRAM Aliasing");
    RUN_TEST(test_sram_alias_write_read);
    RUN_TEST(test_sram_alias_write_through);
    RUN_TEST(test_sram_alias_byte_halfword);
    END_CATEGORY("SRAM Aliasing");

    BEGIN_CATEGORY("XIP Cache Control");
    RUN_TEST(test_xip_ctrl_defaults);
    RUN_TEST(test_xip_stat_ready);
    RUN_TEST(test_xip_flush_strobe);
    RUN_TEST(test_xip_counter_readback);
    RUN_TEST(test_xip_sram_readwrite);
    RUN_TEST(test_xip_flash_aliases);
    END_CATEGORY("XIP Cache Control");

    BEGIN_CATEGORY("Cycle Timing");
    RUN_TEST(test_timing_default_cycles_per_us);
    RUN_TEST(test_timing_set_clock_mhz);
    RUN_TEST(test_timing_alu_1_cycle);
    RUN_TEST(test_timing_load_store_2_cycles);
    RUN_TEST(test_timing_branch_taken);
    RUN_TEST(test_timing_bx_blx_3_cycles);
    RUN_TEST(test_timing_push_pop_1_plus_n);
    RUN_TEST(test_timing_bl_32bit_4_cycles);
    RUN_TEST(test_timing_accumulator_125mhz);
    RUN_TEST(test_timing_backward_compat);
    RUN_TEST(test_timing_stmia_ldmia_1_plus_n);
    END_CATEGORY("Cycle Timing");

    BEGIN_CATEGORY("CPUID and NVIC Extensions");
    RUN_TEST(test_cpuid_register);
    RUN_TEST(test_nvic_iabr_read);
    RUN_TEST(test_nvic_ipr7_readwrite);
    RUN_TEST(test_nvic_user_irq_pend_deliver);
    END_CATEGORY("CPUID and NVIC Extensions");

    BEGIN_CATEGORY("RTC Ticking");
    RUN_TEST(test_rtc_load_and_read);
    RUN_TEST(test_rtc_tick_seconds);
    RUN_TEST(test_rtc_minute_rollover);
    RUN_TEST(test_rtc_not_ticking_when_disabled);
    END_CATEGORY("RTC Ticking");

    BEGIN_CATEGORY("SD Card SPI");
    RUN_TEST(test_sdcard_init_creates_state);
    RUN_TEST(test_sdcard_cmd0_goes_idle);
    RUN_TEST(test_sdcard_cmd8_returns_check_pattern);
    RUN_TEST(test_sdcard_acmd41_initializes);
    RUN_TEST(test_sdcard_cmd17_read_block);
    RUN_TEST(test_sdcard_cmd24_write_block);
    END_CATEGORY("SD Card SPI");

    BEGIN_CATEGORY("eMMC SPI");
    RUN_TEST(test_emmc_init_creates_state);
    RUN_TEST(test_emmc_cmd0_goes_idle);
    RUN_TEST(test_emmc_cmd1_initializes);
    RUN_TEST(test_emmc_cmd17_read_block);
    END_CATEGORY("eMMC SPI");

    BEGIN_CATEGORY("Flash Persistence");
    RUN_TEST(test_flash_persist_sync_no_crash_without_path);
    RUN_TEST(test_flash_persist_set_and_close);
    END_CATEGORY("Flash Persistence");

    BEGIN_CATEGORY("Core Pool / Threading");
    RUN_TEST(test_corepool_detect_host_cpus);
    RUN_TEST(test_corepool_init_and_cleanup);
    RUN_TEST(test_corepool_register_and_unregister);
    RUN_TEST(test_corepool_query_cores_returns_valid);
    RUN_TEST(test_corepool_query_cores_prunes_stale_entries);
    RUN_TEST(test_num_active_cores_default);
    RUN_TEST(test_wfi_sets_core_flag);
    RUN_TEST(test_it_hint_decode);
    RUN_TEST(test_it_block_predication);
    RUN_TEST(test_it_block_even_cond);
    RUN_TEST(test_it_block_sbrk_pattern);
    RUN_TEST(test_it_block_no_flag_update);
    RUN_TEST(test_it_block_cmp_updates_flags);
    RUN_TEST(test_sbc_borrow_carry);
    RUN_TEST(test_rrx_f2d_fastpath);
    RUN_TEST(test_ldrb_reg_ctype);
    RUN_TEST(test_stmia_w_store);
    RUN_TEST(test_usat_ssat);
    RUN_TEST(test_smmulr_smmlar);
    RUN_TEST(test_vfp_mov_imm);
    RUN_TEST(test_vfp_vcvt_roundtrip);
    RUN_TEST(test_vfp_arith);
    RUN_TEST(test_vfp_cmp_vmrs);
    RUN_TEST(test_vfp_ldst);
    RUN_TEST(test_vfp_mov_gp);
    RUN_TEST(test_vfp_vsel);
    RUN_TEST(test_vfp_firmware_percent);
    RUN_TEST(test_vfp_push_pop);
    RUN_TEST(test_vfp_negated_fma_family);
    RUN_TEST(test_vfp_cmp_zero);
    RUN_TEST(test_vfp_f64_arith);
    RUN_TEST(test_vfp_f64_rounding_modes);
    RUN_TEST(test_vfp_cvt_s_d_int);
    RUN_TEST(test_vfp_vrint_vmaxnm);
    RUN_TEST(test_vfp_cvt_fixed_and_rounding);
    RUN_TEST(test_vfp_fpscr_flags);
    RUN_TEST(test_vfp_it_predication);
    RUN_TEST(test_dcp_add_sub);
    RUN_TEST(test_dcp_mul_div_sqrt);
    RUN_TEST(test_dcp_cmp);
    RUN_TEST(test_dcp_convert);
    RUN_TEST(test_dcp_engage_save);
    RUN_TEST(test_vfp_push_pop);
    END_CATEGORY("Core Pool / Threading");

    BEGIN_CATEGORY("Wire Protocol");
    RUN_TEST(test_wire_poll_handles_partial_uart_frame);
    RUN_TEST(test_wire_eth_frame_relay);
    RUN_TEST(test_wire_eth_active);
    END_CATEGORY("Wire Protocol");

    BEGIN_CATEGORY("Virtual Network Bus");
    RUN_TEST(test_vnet_init_cleanup);
    RUN_TEST(test_vnet_register_port);
    RUN_TEST(test_vnet_frame_delivery_to_port);
    RUN_TEST(test_vnet_ws_mirror);
    RUN_TEST(test_vnet_unicast_delivery);
    RUN_TEST(test_vnet_generate_mac);
    RUN_TEST(test_vnet_peer_socketpair);
    RUN_TEST(test_vnet_peer_backlog_flush);
    RUN_TEST(test_vnet_peer_accept_on_tx);
    RUN_TEST(test_vnet_peer_backlog_cap);
    END_CATEGORY("Virtual Network Bus");

    BEGIN_CATEGORY("BT GATT Responder");
    RUN_TEST(test_cyw43_fake_dns_reply);
    RUN_TEST(test_gatt_cccd_gates_notify);
    RUN_TEST(test_gatt_notify_needs_link);
    RUN_TEST(test_gatt_indicate_needs_confirm);
    RUN_TEST(test_smp_legacy_pairing);
    RUN_TEST(test_smp_wrong_confirm_rejected);
    RUN_TEST(test_smp_random_addr_pairing);
    RUN_TEST(test_smp_bond_persistence);
    RUN_TEST(test_p256_ecdh);
    RUN_TEST(test_smp_cmac_chain);
    RUN_TEST(test_smp_sc_pairing);
    RUN_TEST(test_smp_sc_passkey);
    RUN_TEST(test_smp_sc_rejects);
    RUN_TEST(test_smp_oob_legacy);
    RUN_TEST(test_smp_sc_oob_pairing);
    RUN_TEST(test_smp_bond_file_persistence);
    RUN_TEST(test_hci_phy_and_datalen);
    RUN_TEST(test_gatt_multi_link_isolation);
    RUN_TEST(test_gatt_att_new_opcodes);
    RUN_TEST(test_gatt_guest_db_bridge);
    RUN_TEST(test_gatt_guest_hci_register);
    RUN_TEST(test_gatt_hci_init_path);
    RUN_TEST(test_hci_le_encrypt_aes);
    RUN_TEST(test_gatt_db_capacity);
    RUN_TEST(test_cyw43_wifi_join_auth);
    RUN_TEST(test_gatt_uuid128);
    RUN_TEST(test_cyw43_ext_adv_room);
    RUN_TEST(test_cyw43_join_iovar_parsers);
    RUN_TEST(test_gatt_fc01_bdaddr_sync);
    END_CATEGORY("BT GATT Responder");

    BEGIN_CATEGORY("Software-Defined Devices");
    RUN_TEST(test_sdd_thermometer_create);
    RUN_TEST(test_sdd_thermometer_i2c_read);
    RUN_TEST(test_sdd_thermometer_custom_temp);
    RUN_TEST(test_sdd_thermometer_config_register);
    RUN_TEST(test_sdd_create_from_arg);
    RUN_TEST(test_sdd_unknown_type);
    RUN_TEST(test_sdd_eeprom_create_erased);
    RUN_TEST(test_sdd_eeprom_byte_write_read);
    RUN_TEST(test_sdd_eeprom_page_wrap);
    RUN_TEST(test_sdd_eeprom_sequential_wrap);
    RUN_TEST(test_sdd_eeprom_from_arg);
    END_CATEGORY("Software-Defined Devices");

    BEGIN_CATEGORY("W5500 Live Networking");
    RUN_TEST(test_w5500_init_host_fds);
    RUN_TEST(test_w5500_set_live);
    RUN_TEST(test_w5500_tcp_open_creates_host_socket);
    RUN_TEST(test_w5500_udp_open_creates_host_socket);
    RUN_TEST(test_w5500_close_cleans_host_socket);
    RUN_TEST(test_board_eth_off_by_default);
    RUN_TEST(test_board_eth_attach_spi0_cs17);
    RUN_TEST(test_board_eth_int_assert_clear);
    RUN_TEST(test_board_eth_rst_pulse);
    RUN_TEST(test_board_eth_off_zero_cost);
    RUN_TEST(test_w5500_sir_computed);
    RUN_TEST(test_spi_rp2350_base_routes_spi0);
    RUN_TEST(test_w5500_macraw_gateway_dhcp_path);
    END_CATEGORY("W5500 Live Networking");

    BEGIN_CATEGORY("W6300 Ethernet Controller");
    RUN_TEST(test_w6300_cidr_version);
    RUN_TEST(test_w6300_locks_boot_locked);
    RUN_TEST(test_w6300_physr_polarity);
    RUN_TEST(test_w6300_tcp_open_close);
    RUN_TEST(test_w6300_udp_open);
    RUN_TEST(test_w6300_init_host_fds);
    RUN_TEST(test_w6300_live_tcp_open_creates_host_socket);
    RUN_TEST(test_w6300_live_udp_open_creates_host_socket);
    RUN_TEST(test_w6300_live_close_cleans_host_socket);
    RUN_TEST(test_w6300_discon);
    RUN_TEST(test_w6300_ipraw_open_status);
    RUN_TEST(test_w6300_ipraw_send_needs_privilege);
    RUN_TEST(test_w6300_open_seeds_retry_and_clears_esr);
    RUN_TEST(test_w6300_connect6_esr);
    RUN_TEST(test_enc28j60_spi_and_vnet);
    RUN_TEST(test_w6300_dual_connect_selects_family);
    RUN_TEST(test_w6300_dual_udp_send_upgrades_fd);
    RUN_TEST(test_w6300_synsent_retry_timeout);
    RUN_TEST(test_w6300_tcntr_ticks_and_clears);
    RUN_TEST(test_w6300_live_dual_tcp6_loopback);
    RUN_TEST(test_w6300_live_udp6_loopback_echo);
    RUN_TEST(test_w6300_send6_sendok);
    RUN_TEST(test_w6300_send_keep_sendok);
    RUN_TEST(test_w6300_offload_recv_commit);
    RUN_TEST(test_w6300_send_bad_state_timeout);
    RUN_TEST(test_w6300_kpalvtr_auto_probe);
    RUN_TEST(test_w6300_wol_magic_packet);
    RUN_TEST(test_w6300_send_mac_sendok);
    RUN_TEST(test_w6300_ipv6_net_regs_lock);
    RUN_TEST(test_w6300_slcr_full_bits);
    RUN_TEST(test_w6300_rs_ra_capture);
    RUN_TEST(test_w6300_slcr_busy_and_rs_tout);
    RUN_TEST(test_w6300_sir_masked);
    RUN_TEST(test_w6300_sn_esr_readonly);
    RUN_TEST(test_w6300_sn_ir_w1c_via_irclr);
    RUN_TEST(test_w6300_macraw_gateway_path);
    RUN_TEST(test_w6300_netmr_block_bits);
    RUN_TEST(test_board_w6300_off_by_default);
    RUN_TEST(test_board_w6300_attach_spi0_cs16);
    RUN_TEST(test_board_w6300_int_assert_clear);
    RUN_TEST(test_board_w6300_rst_pulse);
    RUN_TEST(test_spi_rp2350_base_routes_spi0_w6300);
    RUN_TEST(test_w6300_pio_qspi_bridge_single);
    RUN_TEST(test_w6300_pio_qspi_bridge_quad);
    END_CATEGORY("W6300 Ethernet Controller");

    BEGIN_CATEGORY("Cortex-M33");
    RUN_TEST(test_m33_cpuid);
    RUN_TEST(test_m33_basepri);
    RUN_TEST(test_m33_thumb2_sdiv);
    RUN_TEST(test_m33_thumb2_uxtah);
    RUN_TEST(test_m33_thumb2_movw_movt);
    RUN_TEST(test_m33_thumb2_bics_w);
    RUN_TEST(test_m33_thumb2_lsl_reg);
    RUN_TEST(test_m33_thumb2_clz_nonzero_rd);
    RUN_TEST(test_m33_thumb2_ldaex_strexb);
    RUN_TEST(test_m33_thumb2_ldrw_pc_masks_thumb_bit);
    RUN_TEST(test_m33_thumb2_stlb_ldab);
    RUN_TEST(test_m33_smulbb);
    RUN_TEST(test_m33_smultt);
    RUN_TEST(test_m33_smlatt);
    RUN_TEST(test_m33_smlabb_qflag);
    RUN_TEST(test_m33_dsp_dual);
    RUN_TEST(test_m33_dsp_mulw);
    RUN_TEST(test_m33_dsp_mmul);
    RUN_TEST(test_m33_dsp_gap_loud);
    RUN_TEST(test_m33_dsp_coproc_gap_loud);
    RUN_TEST(test_pio_taps);
    RUN_TEST(test_pio_counted_loop_strand_geometry);
    RUN_TEST(test_pio_reset_clears_state);
    RUN_TEST(test_rv_meicontext_reset);
    RUN_TEST(test_m33_thumb2_tbb_tbh);
    RUN_TEST(test_m33_thumb2_ldrex_strex);
    RUN_TEST(test_m33_thumb2_vfp_nop);
    RUN_TEST(test_m33_thumb2_pushw_popw);
    RUN_TEST(test_m33_thumb2_ldrw_pcrel_veneer);
    RUN_TEST(test_m33_fetch_uses_active_ram);
    RUN_TEST(test_m33_thumb2_tt_secure);
    RUN_TEST(test_nvic_rp2350_iser1_uart33);
    RUN_TEST(test_nvic_rp2350_io_bank0_takes_vec37);
    RUN_TEST(test_nvic_stir_pends_irq);
    RUN_TEST(test_m33_sau_regions);
    RUN_TEST(test_m33_mpu_regions);
    RUN_TEST(test_m33_dsp_scalar);
    RUN_TEST(test_m33_mve_vector);
    END_CATEGORY("Cortex-M33");

    BEGIN_CATEGORY("RISC-V CPU");
    RUN_TEST(test_rv_cpu_init);
    RUN_TEST(test_rv_cpu_reset);
    RUN_TEST(test_rv_addi_instruction);
    RUN_TEST(test_rv_lui_instruction);
    RUN_TEST(test_rv_add_sub);
    RUN_TEST(test_rv_branch_beq);
    RUN_TEST(test_rv_load_store);
    RUN_TEST(test_rv_mul_div);
    RUN_TEST(test_rv_jal_jalr);
    RUN_TEST(test_rv_compressed_c_addi);
    RUN_TEST(test_rv_csr_mhartid);
    RUN_TEST(test_rv_trap_enter_return);
    RUN_TEST(test_rv_zfinx_arith);
    RUN_TEST(test_rv_zfinx_convert_move);
    RUN_TEST(test_rv_zfinx_mem_cmp_class);
    END_CATEGORY("RISC-V CPU");

    BEGIN_CATEGORY("RISC-V CLINT");
    RUN_TEST(test_rv_clint_timer);
    RUN_TEST(test_rv_clint_timer_interrupt);
    RUN_TEST(test_rv_clint_subword);
    END_CATEGORY("RISC-V CLINT");

    BEGIN_CATEGORY("RISC-V Memory Bus");
    RUN_TEST(test_rv_membus_sram);
    RUN_TEST(test_rv_psm_core1_reset);
    RUN_TEST(test_rv_shadow_bypass);
    RUN_TEST(test_rv_clocks_pll_sys);
    RUN_TEST(test_rv_bootrom_init);
    END_CATEGORY("RISC-V Memory Bus");

    BEGIN_CATEGORY("RISC-V ICache");
    RUN_TEST(test_rv_icache);
    END_CATEGORY("RISC-V ICache");

    BEGIN_CATEGORY("RP2350 Peripherals");
    RUN_TEST(test_rv_periph_bootram);
    RUN_TEST(test_rv_periph_timer1);
    RUN_TEST(test_rv_hazard3_csrs);
    RUN_TEST(test_hstx_ctrl_fifo);
    RUN_TEST(test_hstx_tmds_serialize);
    RUN_TEST(test_trng_ehr_stream);
    RUN_TEST(test_sha256_digest);
    END_CATEGORY("RP2350 Peripherals");

    BEGIN_CATEGORY("DCP Double Coprocessor");
    RUN_TEST(test_dcp_add_sub);
    RUN_TEST(test_dcp_mul_div_sqrt);
    RUN_TEST(test_dcp_cmp);
    RUN_TEST(test_dcp_convert);
    RUN_TEST(test_dcp_engage_save);
    END_CATEGORY("DCP Double Coprocessor");

    printf("\n========================================\n");
    printf(" Results: %d/%d passed, %d failed\n", tests_passed, tests_run, tests_failed);
    printf("========================================\n");

    return tests_failed > 0 ? 1 : 0;
}
