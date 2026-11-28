#include "platform.h"

#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wunused-parameter" /* in ESP-IDF's regi2c_ctrl.h */
#include "hal/clk_tree_ll.h"
#include "hal/regi2c_ctrl_ll.h"
#pragma GCC diagnostic pop
#include "hal/systimer_ll.h"
#include "soc/efuse_reg.h"
#include "soc/lp_wdt_reg.h"
#include "soc/pcr_struct.h"
#include "soc/rtc.h"
#include "soc/timer_group_reg.h"
#include "soc/uart_reg.h"
#include "esp_rom_sys.h"
#include "soc/usb_serial_jtag_reg.h"

#define WDT_WRITE_KEY 0x50D83AA1u
#define USB_PACKET_BYTES 64
#define USB_WRITE_TIMEOUT_US 50000u /* 50 ms per packet */

static uint32_t cpu_clock_mhz = 48; /* until platform_init() reads the clock in effect */

/* Timer group watchdogs and the LP watchdog off; the super watchdog, which
 * cannot be switched off, feeds itself. */
static void disable_watchdogs(void)
{
    for (unsigned group = 0; group < 2; group++) {
        REG(TIMG_WDTWPROTECT_REG(group)) = WDT_WRITE_KEY;
        REG(TIMG_WDTCONFIG0_REG(group)) &= ~TIMG_WDT_EN;
        REG(TIMG_WDTWPROTECT_REG(group)) = 0;
    }
    REG(LP_WDT_WPROTECT_REG) = WDT_WRITE_KEY;
    REG(LP_WDT_CONFIG0_REG) &= ~LP_WDT_WDT_EN;
    REG(LP_WDT_WPROTECT_REG) = 0;
    REG(LP_WDT_SWD_WPROTECT_REG) = WDT_WRITE_KEY;
    REG(LP_WDT_SWD_CONFIG_REG) |= LP_WDT_SWD_AUTO_FEED_EN;
    REG(LP_WDT_SWD_WPROTECT_REG) = 0;
}

/*
 * CPU from PLL_F240M (or PLL_F160M), AHB at 40 MHz, through ESP-IDF's
 * rtc_clk_cpu_freq_set_config(): it sets the BBPLL to 480 MHz and calibrates
 * it first. The ROM loader leaves the BBPLL at 576 MHz (measured: switching
 * only the CPU's clock source ran it at 288 MHz and PARLIO's "240 MHz" source
 * at 288 MHz). An early attempt at this cut USB: the analog I2C master's clock,
 * through which the PLL is set, was not on yet.
 */
void pmu_init(void); /* ESP-IDF's esp_hw_support/port/esp32c5/pmu_init.c */
/* ESP-IDF's esp_hw_support/port/esp32c5/pmu_pvt.c */
void pvt_auto_dbias_init(void);
void charge_pump_init(void);
void pvt_func_enable(bool enable);
void charge_pump_enable(bool enable);

static void cpu_to_pll(void)
{
    /* As ESP-IDF's rtc_clk_cpu_freq_to_pll_*_mhz() with CONFIG_ESP_ENABLE_PVT:
     * the PVT monitor takes over the digital core voltage (dbias) and the
     * charge pump before the CPU runs from the PLL. Without it the chip runs
     * at 240 MHz only while it draws little current; the PHY calibration then
     * read ROM code with flipped bits. */
    pvt_auto_dbias_init();
    charge_pump_init();
    pvt_func_enable(true);
    charge_pump_enable(true);
    rtc_cpu_freq_config_t cpu;
    if (rtc_clk_cpu_freq_mhz_to_config(CPU_MHZ, &cpu))
        rtc_clk_cpu_freq_set_config(&cpu);
}

/* The analog I2C master (regi2c) needs its clock before any access to the
 * analog blocks: PLL, PVT, and the PHY library's calibration. ESP-IDF's
 * bootloader_hardware_init() switches it on first thing and keeps it on. */
static void enable_analog_i2c(void)
{
    _regi2c_ctrl_ll_master_enable_clock(true);
    regi2c_ctrl_ll_master_force_enable_clock(true);
    regi2c_ctrl_ll_master_configure_clock();
}

/*
 * Access permission management: after a load through the ROM loader the
 * permission checks of the HP, CPU and LP access-path managers are on (their
 * reset values), and the LP CPU's security mode is 3. A running ESP-IDF
 * application has all of them at 0 (measured over JTAG against the Zephyr
 * firmware). With the checks on, the GDMA may not read its descriptors from
 * SRAM (IN_DSCR_ERR as soon as PARLIO delivers data).
 */
#define HP_APM_FUNC_CTRL_REG 0x600990C4u
#define CPU_APM_FUNC_CTRL_REG 0x6009A0C4u
#define LP_APM_FUNC_CTRL_REG 0x600B38C4u
#define LP_APM_CLOCK_GATE_REG 0x600B38ECu
#define LP_TEE_M0_MODE_CTRL_REG 0x600B3400u

static void open_access_paths(void)
{
    REG(HP_APM_FUNC_CTRL_REG) = 0;
    REG(CPU_APM_FUNC_CTRL_REG) = 0;
    REG(LP_APM_FUNC_CTRL_REG) = 0;
    REG(LP_APM_CLOCK_GATE_REG) = 0;
    REG(LP_TEE_M0_MODE_CTRL_REG) = 0;
    memory_barrier();
}

void platform_init(void)
{
    boot_announce();
    disable_watchdogs();
    boot_mark("watchdogs off");
    enable_analog_i2c();
    boot_mark("analog i2c clock on");
    /* ESP-IDF's PMU set-up, as at every application start: the HP and LP
     * power states (ACTIVE, MODEM, SLEEP) with their power domains, clocks and
     * regulators, the voltage reference calibration after power-on, and the
     * PVT control of the core voltage. The ROM loader leaves the PMU at its
     * reset values, with which the Wi-Fi baseband does not run. */
    pmu_init();
    boot_mark("pmu initialised");
    open_access_paths();
    boot_mark("access permission checks off");

    rtc_cpu_freq_config_t cpu;
    rtc_clk_cpu_freq_get_config(&cpu);
    boot_mark_value("cpu mhz before", cpu.freq_mhz);
    cpu_to_pll();
    rtc_clk_cpu_freq_get_config(&cpu);
    cpu_clock_mhz = cpu.freq_mhz;
    /* As ESP-IDF after every CPU clock change: the ROM's ets_delay_us(),
     * which the PHY library calls, counts in CPU ticks per microsecond. */
    esp_rom_set_cpu_ticks_per_us(cpu_clock_mhz);
    boot_mark_value("cpu mhz now", cpu_clock_mhz);

    PCR.systimer_conf.systimer_clk_en = 1;
    PCR.systimer_conf.systimer_rst_en = 1;
    PCR.systimer_conf.systimer_rst_en = 0;
    systimer_ll_enable_clock(&SYSTIMER, true);
    systimer_ll_enable_counter(&SYSTIMER, 0, true);
    boot_mark("systimer on");
    {   /* measured CPU clock: cycles over 16000 system timer ticks (1 ms at 16 MHz) */
        uint64_t t = timer_ticks();
        while (timer_ticks() == t) {
        }
        t = timer_ticks();
        uint32_t c = cpu_cycles();
        while (timer_ticks() - t < 16000u) {
        }
        boot_mark_value("cpu kHz measured", (cpu_cycles() - c));
    }
}

/* ---- bring-up diagnostics ------------------------------------------------------------- */

/* Breadcrumb: every bring-up line is also kept in RAM at a fixed address,
 * with a running count. It survives a reset into the ROM loader, so
 * `esptool dump_mem 0x4081FF00 128` reads it back when USB has gone quiet. */
#define BREADCRUMB ((volatile uint32_t *)0x4081FF00u) /* [0] magic, [1] count, [2..] last line */
#define BREADCRUMB_MAGIC 0xC5B00700u

static void breadcrumb(const char *line, unsigned n)
{
    if (BREADCRUMB[0] != BREADCRUMB_MAGIC) {
        BREADCRUMB[0] = BREADCRUMB_MAGIC;
        BREADCRUMB[1] = 0;
    }
    BREADCRUMB[1]++;
    for (unsigned i = 0; i < 30; i++) {
        uint32_t word = 0;
        for (unsigned b = 0; b < 4; b++) {
            unsigned at = 4 * i + b;
            word |= (uint32_t)(at < n ? (uint8_t)line[at] : 0) << (8 * b);
        }
        BREADCRUMB[2 + i] = word;
    }
    memory_barrier();
}

static unsigned put_text(char *out, unsigned at, const char *text)
{
    while (*text && at < 60)
        out[at++] = *text++;
    return at;
}

static unsigned put_hex(char *out, unsigned at, uint32_t value)
{
    out[at++] = '0';
    out[at++] = 'x';
    for (int shift = 28; shift >= 0; shift -= 4)
        out[at++] = "0123456789ABCDEF"[(value >> shift) & 15];
    return at;
}

/* The same lines also go to UART0 (the board's CH343 port, at the ROM
 * loader's 115200 baud): it keeps working when USB does not. */
static void uart_mirror(const char *line, unsigned n)
{
    for (unsigned i = 0; i < n; i++) {
        uint32_t since = cpu_cycles();
        while (((REG(UART_STATUS_REG(0)) >> UART_TXFIFO_CNT_S) & UART_TXFIFO_CNT_V) > 100)
            if (cpu_cycles() - since > 2000u * cpu_clock_mhz) /* 2 ms */
                return;
        REG(UART_FIFO_REG(0)) = (uint8_t)line[i];
    }
}

void boot_mark_value(const char *text, uint32_t value)
{
    char line[64];
    unsigned n = put_text(line, 0, "#C5 ");
    n = put_text(line, n, text);
    line[n++] = ' ';
    n = put_hex(line, n, value);
    line[n++] = '\n';
    breadcrumb(line, n);
    uart_mirror(line, n);
    serial_write(line, n);
}

void boot_mark(const char *text)
{
    char line[64];
    unsigned n = put_text(line, 0, "#C5 ");
    n = put_text(line, n, text);
    line[n++] = '\n';
    breadcrumb(line, n);
    uart_mirror(line, n);
    serial_write(line, n);
}

/* Runs before platform_init(), at the 48 MHz crystal clock the ROM loader
 * leaves (measured: about 0.33 s per 16 M cycles): 0.1 s per line, 2 s in all. */
void boot_announce(void)
{
    for (unsigned i = 0; i < 20; i++) {
        boot_mark("start");
        uint32_t since = cpu_cycles();
        while (cpu_cycles() - since < 4800000u) {
        }
    }
}

void trap_report(uint32_t cause, uint32_t pc, uint32_t value, uint32_t ra, uint32_t sp)
{
    for (;;) {
        boot_mark_value("TRAP mcause", cause);
        boot_mark_value("TRAP mepc", pc);
        boot_mark_value("TRAP mtval", value);
        boot_mark_value("TRAP ra", ra);
        boot_mark_value("TRAP sp", sp);
        uint32_t since = cpu_cycles();
        while (cpu_cycles() - since < 48000000u) {
        }
    }
}

uint32_t cpu_mhz(void) { return cpu_clock_mhz; }

uint64_t timer_ticks(void)
{
    systimer_ll_counter_snapshot(&SYSTIMER, 0);
    while (!systimer_ll_is_counter_value_valid(&SYSTIMER, 0)) {
    }
    return ((uint64_t)systimer_ll_get_counter_value_high(&SYSTIMER, 0) << 32) |
           systimer_ll_get_counter_value_low(&SYSTIMER, 0);
}

void delay_us(uint32_t us)
{
    uint32_t start = cpu_cycles();
    while (cpu_cycles() - start < us * cpu_clock_mhz) {
    }
}

/* USB-Serial-JTAG, as in the ESP32-S3 firmware: bulk IN packets are flushed
 * every 64 bytes and at the end of each write; a write gives up after 50 ms
 * without host progress, so a disconnected host cannot wedge the firmware. */
void serial_write(const void *data, size_t size)
{
    const uint8_t *bytes = data;
    const uint32_t timeout = USB_WRITE_TIMEOUT_US * cpu_clock_mhz;
    unsigned in_packet = 0;
    uint32_t waiting_since = cpu_cycles();
    while (size) {
        if (!(REG(USB_SERIAL_JTAG_EP1_CONF_REG) & USB_SERIAL_JTAG_SERIAL_IN_EP_DATA_FREE)) {
            if (cpu_cycles() - waiting_since > timeout)
                return;
            continue;
        }
        REG(USB_SERIAL_JTAG_EP1_REG) = *bytes++;
        size--;
        if (++in_packet == USB_PACKET_BYTES) {
            REG(USB_SERIAL_JTAG_EP1_CONF_REG) = USB_SERIAL_JTAG_WR_DONE;
            in_packet = 0;
            waiting_since = cpu_cycles();
        }
    }
    /* A write ending exactly on a packet boundary needs a zero-length packet
     * to complete the host's transfer; shorter final packets end it anyway. */
    if (!in_packet) {
        waiting_since = cpu_cycles();
        while (!(REG(USB_SERIAL_JTAG_EP1_CONF_REG) & USB_SERIAL_JTAG_SERIAL_IN_EP_DATA_FREE))
            if (cpu_cycles() - waiting_since > timeout)
                return;
    }
    REG(USB_SERIAL_JTAG_EP1_CONF_REG) = USB_SERIAL_JTAG_WR_DONE;
}

bool serial_try_write(const void *data, size_t size)
{
    const uint8_t *bytes = data;
    if (!(REG(USB_SERIAL_JTAG_EP1_CONF_REG) & USB_SERIAL_JTAG_SERIAL_IN_EP_DATA_FREE))
        return false;
    for (size_t i = 0; i < size && (REG(USB_SERIAL_JTAG_EP1_CONF_REG) & USB_SERIAL_JTAG_SERIAL_IN_EP_DATA_FREE); i++)
        REG(USB_SERIAL_JTAG_EP1_REG) = bytes[i];
    REG(USB_SERIAL_JTAG_EP1_CONF_REG) = USB_SERIAL_JTAG_WR_DONE;
    return true;
}

bool serial_rx_pending(void)
{
    return REG(USB_SERIAL_JTAG_EP1_CONF_REG) & USB_SERIAL_JTAG_SERIAL_OUT_EP_DATA_AVAIL;
}

int serial_read(void)
{
    if (!serial_rx_pending())
        return -1;
    return REG(USB_SERIAL_JTAG_EP1_REG) & 0xFF;
}

/* Factory MAC from eFuse. The eFuse words hold it last byte first. */
void read_mac(uint8_t mac[6])
{
    uint32_t low = REG(EFUSE_RD_MAC_SYS0_REG);
    uint32_t high = REG(EFUSE_RD_MAC_SYS1_REG) & 0xFFFF;
    uint8_t raw[6] = {(uint8_t)low, (uint8_t)(low >> 8), (uint8_t)(low >> 16), (uint8_t)(low >> 24),
                      (uint8_t)high, (uint8_t)(high >> 8)};
    for (unsigned i = 0; i < 6; i++)
        mac[i] = raw[5 - i];
}

/* The toolchain's freestanding code may still reference these. */
void __attribute__((noreturn)) abort(void)
{
    for (;;)
        __asm__ volatile("nop");
}

void __assert_func(const char *file, int line, const char *function, const char *expression)
{
    (void)file;
    (void)line;
    (void)function;
    (void)expression;
    abort();
}
