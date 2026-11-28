/*
 * ESP32-C5 receiver, milestone 2: modem clocks and PHY calibration.
 *
 * Implements the interface of firmware/src/radio.h for the shared command
 * loop. The bring-up follows what ESP-IDF's esp_phy_enable() does on the C5:
 * the modem clocks of the PHY and of its calibration (both independent of
 * the CPU's peripheral clocks on this chip), the BBPLL kept for USB, then the
 * vendor PHY library's full calibration. Tuning and the I/Q path follow.
 */
#include "radio.h"

#include <stdbool.h>

#include "control.h"
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wunused-parameter" /* in ESP-IDF's modem headers */
#include "esp_phy_init.h"
#include "hal/adc_ll.h"
#include "hal/modem_clock_hal.h"
#include "hal/regi2c_ctrl_ll.h"
#include "hal/temperature_sensor_ll.h"
#include "hal/modem_lpcon_ll.h"
#include "hal/modem_syscon_ll.h"
#pragma GCC diagnostic pop
#include "platform.h"
#include "transmit.h"

/* libphy.a (declared in ESP-IDF's esp_private/phy.h, which needs its RTOS lock types). */
void phy_bbpll_en_usb(bool en);
int register_chipv7_phy(const esp_phy_init_data_t *init_data, esp_phy_calibration_data_t *cal_data,
                        esp_phy_calibration_mode_t cal_mode);
/* Further PHY entry points (libphy.a and the ROM's PHY table; prototypes as the vendor library uses them). */
void phy_wifi_enable_set(uint8_t enable);
void phy_stop_tx_tone(unsigned int enable);
void phy_pbus_workmode(void);
void phy_pbus_xpd_tx_off(void);
void phy_pbus_xpd_rx_on(unsigned int enable);
void phy_set_rxclk_en(unsigned int enable);
void phy_set_chanfreq(unsigned int mhz, unsigned int mode);       /* any MHz above 14; mode 0: 20 MHz */
void phy_set_rf_freq_offset(unsigned int xtal, unsigned int mhz, int khz);
extern unsigned char phy_param[];                                  /* byte 49: the crystal selector */
#define PHY_PARAM_XTAL 49
void force_rx_gain(unsigned int force, unsigned int index, unsigned int bt); /* librftest.a */

/* AGC register of the C5: bits 14:8 hold the highest gain index the table allows. */
#define AGC_FORCE_REG 0x600A702Cu
#define AGC_GAIN_MAX_SHIFT 8
#define AGC_GAIN_MAX_MASK 0x7Fu
#define AGC_GAIN_MAX_VALID 89u
#define RADIO_C5_GAIN 40u      /* default gain index, the working point measured on 13 cm */

/* Receive LO range of this port, MHz: the 2.4 GHz path, and the 5 GHz path
 * from 4500 MHz. Measured so far: 2320 MHz and 5650..5850 MHz. */
#define C5_LO_MIN_2G4_MHZ 2200u
#define C5_LO_MAX_2G4_MHZ 2600u
#define C5_LO_MIN_5G_MHZ 4900u
#define C5_LO_MAX_5G_MHZ 5950u

static uint32_t lo_khz = RADIO_LO_HZ / 1000u;
static unsigned gain_index = RADIO_C5_GAIN;

/* The PHY library's diagnostic output goes nowhere. */
int phy_printf(const char *format, ...)
{
    (void)format;
    return 0;
}

extern const esp_phy_init_data_t phy_init_data; /* ESP-IDF's esp_phy/esp32c5/phy_init_data.c */

static unsigned radio_status = ESP_RADIO_PHY_FAILED;
static esp_phy_calibration_data_t calibration; /* filled by the PHY library */

/* All clocks of ESP-IDF's PERIPH_PHY_MODULE (I2C master, ADC common and
 * private front end) and PERIPH_PHY_CALIBRATION_MODULE (Wi-Fi APB, Wi-Fi
 * baseband with its 44 MHz clock, BT/802.15.4 common baseband), plus the
 * Wi-Fi MAC and coexistence clocks ESP-IDF enables with Wi-Fi. */
/* Clock gating of the modem domains per PMU state, as ESP-IDF's
 * modem_clock_module_icg_map_init_all() sets it before it enables any modem
 * clock: bit 2 = not gated in the ACTIVE state, bit 1 = in the MODEM state.
 * Without it the Wi-Fi baseband's clocks stay gated although they are
 * enabled, and the PHY calibration waits for ever for its I/Q estimate. */
#define ICG_ACTIVE (1u << 2)
#define ICG_MODEM (1u << 1)
static const uint8_t modem_icg[MODEM_CLOCK_DOMAIN_MAX] = {
    [MODEM_CLOCK_DOMAIN_MODEM_APB] = ICG_ACTIVE | ICG_MODEM,
    [MODEM_CLOCK_DOMAIN_MODEM_PERIPH] = ICG_ACTIVE,
    [MODEM_CLOCK_DOMAIN_WIFI] = ICG_ACTIVE | ICG_MODEM,
    [MODEM_CLOCK_DOMAIN_BT] = ICG_ACTIVE,
    [MODEM_CLOCK_DOMAIN_MODEM_FE] = ICG_ACTIVE | ICG_MODEM,
    [MODEM_CLOCK_DOMAIN_IEEE802154] = ICG_ACTIVE,
    [MODEM_CLOCK_DOMAIN_LP_APB] = ICG_ACTIVE | ICG_MODEM,
    [MODEM_CLOCK_DOMAIN_I2C_MASTER] = ICG_ACTIVE | ICG_MODEM,
    [MODEM_CLOCK_DOMAIN_COEX] = ICG_ACTIVE | ICG_MODEM,
    [MODEM_CLOCK_DOMAIN_WIFIPWR] = ICG_ACTIVE | ICG_MODEM,
};

static void ungate_modem_domains(void)
{
    modem_clock_hal_context_t hal = {.syscon_dev = &MODEM_SYSCON, .lpcon_dev = &MODEM_LPCON};
    for (unsigned d = 0; d < MODEM_CLOCK_DOMAIN_MAX; d++) {
        modem_clock_domain_t domain = (modem_clock_domain_t)d;
        uint32_t code = modem_clock_hal_get_clock_domain_icg_bitmap(&hal, domain);
        modem_clock_hal_set_clock_domain_icg_bitmap(&hal, domain, code | modem_icg[d]);
    }
}

static void enable_modem_clocks(void)
{
    ungate_modem_domains();
    modem_lpcon_ll_enable_coex_clock(&MODEM_LPCON, true);
    modem_syscon_ll_enable_fe_apb_clock(&MODEM_SYSCON, true);
    modem_syscon_ll_enable_fe_80m_clock(&MODEM_SYSCON, true);
    modem_syscon_ll_enable_fe_160m_clock(&MODEM_SYSCON, true);
    modem_syscon_ll_enable_fe_dac_clock(&MODEM_SYSCON, true);
    modem_syscon_ll_enable_fe_pwdet_clock(&MODEM_SYSCON, true);
    modem_syscon_ll_enable_fe_adc_clock(&MODEM_SYSCON, true);
    modem_syscon_ll_enable_wifi_apb_clock(&MODEM_SYSCON, true);
    modem_syscon_ll_enable_wifi_mac_clock(&MODEM_SYSCON, true);
    modem_syscon_ll_clk_wifibb_configure(&MODEM_SYSCON, true);
    modem_syscon_ll_enable_wifibb_44m_clock(&MODEM_SYSCON, true);
    modem_syscon_ll_enable_bt_apb_clock(&MODEM_SYSCON, true);
    modem_syscon_ll_enable_bt_clock(&MODEM_SYSCON, true);
    memory_barrier();
}

/*
 * A Wi-Fi MAC register that gates the receive samples: bit 4 (0x41 -> 0x51;
 * the Wi-Fi driver sets bits 4 and 5, bit 5 is not needed). Without it the
 * dump engine records one constant word, and it must stay set while the ring
 * runs. Found by comparing the registers with a running Wi-Fi-driver
 * firmware over JTAG and narrowing 137 differing MAC registers down to this
 * one, then testing the bits singly (milestones 3 and 4).
 */
#define MAC_RX_GATE_REG 0x600A4DD8u
#ifndef MAC_RX_GATE_BITS
#define MAC_RX_GATE_BITS 0x10u
#endif

/*
 * With that bit the MAC receives too: a strong signal makes it take a "frame"
 * and write it through its own DMA, following its receive descriptor
 * pointers, which nothing has set up here (0x600A4084 pointed at 0x40800000,
 * this image's code). With a HackRF carrier the stream then stopped within
 * milliseconds (its GDMA ran into a damaged chain). The Wi-Fi driver points
 * them at its own buffers; here they point at one empty descriptor that the
 * CPU owns, so the MAC finds nowhere to write. Measured: with this, 10 s at
 * 250 kS/s with the carrier 69 dB above the noise, nothing lost. The
 * registers take the address's low 24 bits.
 */
#define MAC_RX_DSCR_REG0 0x600A4084u
#define MAC_RX_DSCR_REG1 0x600A408Cu
#define MAC_RX_DSCR_REG2 0x600A4090u
#define MAC_RX_DSCR_REG3 0x600A4094u
static volatile uint32_t mac_rx_dummy[16] __attribute__((aligned(16))); /* descriptor (3 words) and a scrap of buffer */

static void park_mac_receive(void)
{
    uint32_t d = (uint32_t)&mac_rx_dummy[0];
    mac_rx_dummy[0] = 0;                        /* size 0, length 0, owner CPU */
    mac_rx_dummy[1] = (uint32_t)&mac_rx_dummy[4];
    mac_rx_dummy[2] = d;                        /* next: itself */
    memory_barrier();
    REG(MAC_RX_DSCR_REG0) = d & 0x00FFFFFFu;
    REG(MAC_RX_DSCR_REG1) = d & 0x00FFFFFFu;
    REG(MAC_RX_DSCR_REG2) = d & 0x00FFFFFFu;
    REG(MAC_RX_DSCR_REG3) = d & 0x00FFFFFFu;
    memory_barrier();
}

/* Receive path of the PHY, in the order the vendor's own RX setup uses:
 * no test tone, PBUS work mode, transmitter off, receiver and its clock on,
 * then the gain. */
static void apply_gain(void);
static void receive_path(void)
{
    phy_stop_tx_tone(1);
    phy_pbus_workmode();
    phy_pbus_xpd_tx_off();
    phy_pbus_xpd_rx_on(1);
    phy_set_rxclk_en(1);
    apply_gain();
    park_mac_receive();
    REG(MAC_RX_GATE_REG) |= MAC_RX_GATE_BITS;
}

/* The channel set-up takes any whole MHz above 14 (the 5 GHz path from 4500
 * MHz); a remainder goes to the PLL as a kHz offset. The channel set-up
 * leaves the receive path to be set up again: tune() does both, in that
 * order, and lets the front end settle. */
#define RX_SETTLE_US 3000u /* as the Zephyr firmware after a retune */
/*
 * The kHz offset goes to the PLL as it is. (In milestone 3 it moved the LO by
 * only 5/6 of the request and the LO sat 16.9 kHz high at 2320 MHz: both came
 * from the BBPLL, which the ROM loader leaves at 576 instead of 480 MHz; with
 * 480 MHz, measured with a HackRF carrier in milestone 4, both are gone.)
 */
static void tune(uint32_t khz)
{
    unsigned mhz = khz / 1000u;
    int rest = (int)(khz - mhz * 1000u);
    phy_set_chanfreq(mhz, 0);
    if (rest)
        phy_set_rf_freq_offset(phy_param[PHY_PARAM_XTAL], mhz, rest);
    receive_path();
    delay_us(RX_SETTLE_US);
}

unsigned radio_init(void)
{
    enable_modem_clocks();
    boot_mark("radio: modem clocks on");

    phy_bbpll_en_usb(true); /* the BBPLL also clocks USB-Serial-JTAG: the PHY must not stop it */
    read_mac(calibration.mac);
    boot_mark("radio: calibrating");
    int result = register_chipv7_phy(&phy_init_data, &calibration, PHY_RF_CAL_FULL);
    boot_mark_value("radio: register_chipv7_phy", (uint32_t)result);
    if (result != 0) {
        radio_status = ESP_RADIO_PHY_FAILED;
        return radio_status;
    }
    phy_wifi_enable_set(1);
    radio_status = ESP_RADIO_OK;
    tune(lo_khz);
    boot_mark_value("radio: tuned, kHz", lo_khz);
    boot_mark_value("radio: phy_param[49] (crystal selector)", phy_param[PHY_PARAM_XTAL]);
    return radio_status;
}

static unsigned gain_max(void)
{
    unsigned max = (REG(AGC_FORCE_REG) >> AGC_GAIN_MAX_SHIFT) & AGC_GAIN_MAX_MASK;
    return max <= AGC_GAIN_MAX_VALID ? max : 0;
}

static void apply_gain(void)
{
    unsigned max = gain_max();
    force_rx_gain(1, gain_index < max ? gain_index : max, 0);
}

/*
 * Chip temperature, answered to TX_OP_TEMP as by the ESP32-S3 firmware:
 * range << 24 | the sum of 16 raw readings. The C5 sensor has the S3's five
 * ranges (DAC codes 5, 7, 15, 11, 10; offsets -2..2) and the same conversion,
 * 0.4386 * raw - 27.88 * (range - 2) - 20.52 degC, which the host
 * (src/espdr/txlink.py) applies unchanged. Power-up as ESP-IDF's
 * temperature_sensor_power_acquire(): the SAR I2C bus, the ADC's bus and
 * function clocks (the C5 sensor depends on the ADC), the sensor's clock, its
 * range, then 200 us for its first conversion.
 */
static const uint8_t tsens_dac[5] = {5, 7, 15, 11, 10};

/* ESP-IDF's application-side regi2c write, which the temperature sensor's
 * range macro uses: here directly the ROM routine (patched for the C5 by
 * esp_rom_hp_regi2c_esp32c5.c), as in ESP-IDF's bootloader. */
void esp_rom_regi2c_write_mask(uint8_t block, uint8_t host_id, uint8_t reg_add, uint8_t msb, uint8_t lsb, uint8_t data);
void regi2c_ctrl_write_reg_mask(uint8_t block, uint8_t host_id, uint8_t reg_add, uint8_t msb, uint8_t lsb, uint8_t data)
{
    esp_rom_regi2c_write_mask(block, host_id, reg_add, msb, lsb, data);
}
static bool tsens_on;

static uint32_t chip_temperature(unsigned range)
{
    if (range > 4)
        range = 2;
    if (!tsens_on) {
        regi2c_ctrl_ll_i2c_sar_periph_enable();
        adc_ll_enable_bus_clock(true);
        adc_ll_enable_func_clock(true);
        temperature_sensor_ll_bus_clk_enable(true);
        temperature_sensor_ll_reset_module();
        temperature_sensor_ll_enable(true);
        tsens_on = true;
    }
    temperature_sensor_ll_set_range(tsens_dac[range]);
    delay_us(200);
    uint32_t sum = 0;
    for (unsigned k = 0; k < 16; k++) {
        sum += temperature_sensor_ll_get_raw_value();
        delay_us(50);
    }
    return (range << 24) | sum;
}

static bool lo_allowed(uint32_t khz)
{
    uint32_t mhz = khz / 1000u;
    return (mhz >= C5_LO_MIN_2G4_MHZ && mhz < C5_LO_MAX_2G4_MHZ) || (mhz >= C5_LO_MIN_5G_MHZ && mhz < C5_LO_MAX_5G_MHZ);
}

unsigned radio_set(unsigned op, uint32_t value, uint32_t *effective)
{
    if (radio_status != ESP_RADIO_OK)
        return op >= ESP_SET_LO && op <= ESP_SET_IQ ? CTL_NOT_READY : CTL_UNKNOWN_OP;
    switch (op) {
    case ESP_SET_LO: /* Hz, as on the S3: reaches up to 4294 MHz, so the 2.4 GHz path only */
        if (!lo_allowed(value / 1000u))
            return CTL_BAD_ARGUMENT;
        lo_khz = (value + 500u) / 1000u;
        tune(lo_khz);
        *effective = lo_khz * 1000u;
        return CTL_OK;
    case C5_SET_LO_KHZ: /* kHz, both bands */
        if (!lo_allowed(value))
            return CTL_BAD_ARGUMENT;
        lo_khz = value;
        tune(lo_khz);
        *effective = lo_khz;
        return CTL_OK;
    case TX_OP_TEMP: /* also in the receiver build, as the C5's only temperature source */
        *effective = chip_temperature(value);
        return CTL_OK;
    case C5_BURST: {
        unsigned count = value & 0xFFFFu, rate = value >> 16;
        unsigned status = capture_burst(rate, count);
        if (status != CTL_OK)
            return status;
        serial_write((const void *)C5_BURST_ADDR, 4u * count); /* before the response */
        *effective = count;
        return CTL_OK;
    }
    case ESP_SET_GAIN:
        if (value > AGC_GAIN_MAX_VALID)
            return CTL_BAD_ARGUMENT;
        gain_index = value;
        apply_gain();
        *effective = gain_index < gain_max() ? gain_index : gain_max();
        return CTL_OK;
    default:
        return op >= ESP_SET_LO && op <= ESP_SET_IQ ? CTL_BAD_ARGUMENT : CTL_UNKNOWN_OP;
    }
}

uint32_t radio_stat(unsigned index)
{
    switch (index) {
    case ESP_STAT_RADIO: return radio_status;
    case ESP_STAT_LO_HZ: return lo_khz <= 4294967u ? lo_khz * 1000u : 0; /* 0: above the Hz field */
    case ESP_STAT_GAIN: return gain_index;
    default: return 0;
    }
}

/* main.c starts ESP_RUN only with the 16 Msps bit: on the C5 it means that the
 * receiver is up and capture_run() can stream (the ring has its own rate). */
uint32_t radio_dump_control(void) { return radio_status == ESP_RADIO_OK ? DUMP_CTRL_16MSPS : 0; }

unsigned radio_pairs_per_tick(void) { return 1; }
