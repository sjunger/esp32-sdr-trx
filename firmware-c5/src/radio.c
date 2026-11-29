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

#ifdef ESPDR_TX
/*
 * ---- transmitter (experimental, TX=1 builds) ----------------------------------------------
 *
 * The S3's transmit protocol (firmware/protocol/transmit.h) on the C5: the same session, records,
 * status frames, end reasons and response values, so that espdr-tx drives both. What differs is how
 * a record reaches the antenna. The S3 steers its PLL word (polar modulation); the C5 plays I/Q
 * through its transmit DAC: the vendor's CW tone turns the transmit chain on at the LO, stopping the
 * tone hands the DAC to the "TX DC" register, and the CPU writes that register at 12 samples a
 * record (480 kS/s at 40 000 records/s) from a numerically controlled oscillator: phase-continuous,
 * at the record's frequency offset and amplitude. The DAC replicas at multiples of that rate need a
 * filter before any antenna, as measured before on this chip.
 */
#include "transmit.h"

void esp_phy_wifi_tx_tone(uint32_t start, uint32_t chan, uint32_t backoff); /* librftest.a; chan: MHz above 14 */

#define TXDC_REG 0x600A0C08u          /* I 9:0, Q 19:10; bit 26 injects them into the DAC */
#define TXDC_IQ_MASK 0xFFFFFu
#define TXDC_INJECT (1u << 26)
#define TX_TONE_BACKOFF 120u          /* quarter dB: the tone path's attenuation, 30 dB (the weakest setting used so far) */
#define TX_RING ((volatile uint32_t *)CAPTURE_BANK_BASE) /* 192 KiB: the capture banks, unused while transmitting */
#define TX_RING_RECORDS (TX_RING_BYTES / TX_RECORD_BYTES)
#define TX_DAC_RATE 480000u           /* target DAC sample rate; the samples per record follow from the record rate */
#define TX_AMPLITUDE_MAX 240          /* DAC counts at gain code 64: the TX DC path is linear to about 250 */
#define TX_WATCHDOG_US 500000u
#define TX_STATUS_PERIOD_US 5000u
#define TX_SINE_BITS 10u

/* The C5's transmit bands: 13 cm as on the S3 (transmit.h), and 6 cm, which the tone path tunes as well. */
#define C5_TX_6CM_MIN_HZ 5650000000ull
#define C5_TX_6CM_MAX_HZ 5850000000ull

static bool tx_band(uint64_t hz)
{
    return (hz >= TX_MIN_HZ && hz <= TX_MAX_HZ) || (hz >= C5_TX_6CM_MIN_HZ && hz <= C5_TX_6CM_MAX_HZ);
}

static struct {
    uint64_t lo_hz; /* 6 cm does not fit 32 bits */
    uint32_t rate_hz, limit_s;
    int32_t drift_hz;
    uint32_t word;
    int32_t residual_hz; /* LO the host assumes (the S3's PLL word) minus the LO tuned here */
    bool prepared;
} tx = {.rate_hz = 40000, .limit_s = 600};

static int16_t sine[1u << TX_SINE_BITS];           /* sin, Q15 */
static uint16_t amplitude[TX_GAIN_WEAKEST - TX_GAIN_STRONGEST + 1];

/* Tables without libm: a rotation by 2 pi / 1024 in Q30, and 0.28 dB steps of the S3's gain code. */
static void tx_tables(void)
{
    static bool done;
    if (done)
        return;
    const int64_t c1 = 1073721611, s1 = 6588356; /* cos, sin of 2 pi / 1024, Q30 */
    int64_t c = 1 << 30, s = 0;
    for (unsigned k = 0; k < (1u << TX_SINE_BITS); k++) {
        sine[k] = (int16_t)((s + (1 << 14)) >> 15);
        int64_t cn = (c * c1 - s * s1) >> 30, sn = (s * c1 + c * s1) >> 30;
        c = cn;
        s = sn;
    }
    uint32_t a = (uint32_t)TX_AMPLITUDE_MAX << 16;
    for (unsigned g = 0; g < sizeof(amplitude) / sizeof(amplitude[0]); g++) {
        amplitude[g] = (uint16_t)((a + 0x8000u) >> 16);
        a = (uint32_t)(((uint64_t)a * 63457u) >> 16); /* 10^(-0.28 / 20) = 0.96828 */
    }
    done = true;
}

static inline uint32_t dac_word(int32_t i, int32_t q)
{
    i = i > 511 ? 511 : i < -511 ? -511 : i;
    q = q > 511 ? 511 : q < -511 ? -511 : q;
    return ((uint32_t)i & 0x3FFu) | (((uint32_t)q & 0x3FFu) << 10);
}

unsigned radio_tx_set(unsigned op, uint32_t arg)
{
    switch (op) {
    case TX_OP_LO:
        if (!tx_band((uint64_t)arg * 100u))
            return CTL_BAD_ARGUMENT;
        tx.lo_hz = (uint64_t)arg * 100u;
        return CTL_OK;
    case TX_OP_RATE:
        if (arg < 8000 || arg > 40000)
            return CTL_BAD_ARGUMENT;
        tx.rate_hz = arg;
        return CTL_OK;
    case TX_OP_DRIFT:
        tx.drift_hz = (int16_t)arg;
        return tx.drift_hz >= -2000 && tx.drift_hz <= 2000 ? CTL_OK : CTL_BAD_ARGUMENT;
    case TX_OP_LIMIT:
        if (arg < 1 || arg > 3600)
            return CTL_BAD_ARGUMENT;
        tx.limit_s = arg;
        return CTL_OK;
    default:
        return CTL_UNKNOWN_OP;
    }
}

uint32_t radio_tx_temp(unsigned range) { return chip_temperature(range); }

/*
 * Prepares the carrier, still off: the transmit chain on at the LO's MHz (the tone path tunes the
 * whole MHz itself), the kHz rest as in tune(), the tone stopped so that the DAC takes our words.
 * Answers the PLL word the S3 would program, which espdr-tx checks; the NCO adds the difference
 * between that word's frequency and the LO tuned here.
 */
unsigned radio_tx_begin(uint32_t *word)
{
    tx.prepared = false;
    if (!tx_band(tx.lo_hz))
        return CTL_BAD_ARGUMENT;
    if (radio_status != ESP_RADIO_OK)
        return CTL_NOT_READY;
    tx_tables();
    uint32_t w = (uint32_t)((tx.lo_hz * 65536u + 15000000u) / 30000000u) - 32u * 65536u;
    uint64_t word_hz = ((uint64_t)(w + 32u * 65536u) * 30000000u + 32768u) / 65536u;
    uint32_t khz = (uint32_t)((word_hz + 500u) / 1000u);
    unsigned mhz = khz / 1000u;
    int rest = (int)(khz - mhz * 1000u);
    tx.residual_hz = (int32_t)((int64_t)word_hz - (int64_t)khz * 1000);
    esp_phy_wifi_tx_tone(1, mhz, TX_TONE_BACKOFF);
    phy_stop_tx_tone(1);
    if (rest)
        phy_set_rf_freq_offset(phy_param[PHY_PARAM_XTAL], mhz, rest);
    tx.word = w;
    *word = w;
    tx.prepared = true;
    return CTL_OK;
}

static inline void tx_pull_byte(volatile uint32_t *ring, uint32_t *head, uint32_t tail, uint32_t *stage, unsigned *count,
                                uint32_t *last_rx)
{
    int c = serial_read();
    if (c < 0)
        return;
    *stage |= (uint32_t)c << (8 * *count);
    *last_rx = cpu_cycles();
    if (++*count == TX_RECORD_BYTES) {
        uint32_t next = *head + 1 == TX_RING_RECORDS ? 0 : *head + 1;
        if (next != tail) { /* a full ring drops: the host keeps to the fill level */
            ring[*head] = *stage;
            *head = next;
        }
        *stage = 0;
        *count = 0;
    }
}

static inline uint32_t sat8(uint32_t v) { return v > 255 ? 255 : v; }

static void tx_status(uint32_t seq, uint32_t fill, uint32_t underruns, uint32_t late, bool carrier)
{
    uint8_t f[TX_STATUS_BYTES] = {TX_STATUS_MAGIC, (uint8_t)seq, (uint8_t)fill, (uint8_t)(fill >> 8),
                                  (uint8_t)sat8(underruns), (uint8_t)sat8(late), carrier ? TX_STATUS_CARRIER : 0, 0};
    f[7] = (uint8_t)(0x100 - (f[0] + f[1] + f[2] + f[3] + f[4] + f[5] + f[6]));
    serial_try_write(f, sizeof(f));
}

uint32_t radio_tx_run(void)
{
    volatile uint32_t *ring = TX_RING;
    uint32_t head = 0, tail = 0, stage = 0, underruns = 0, late = 0, last_rx = cpu_cycles(), seq = 0;
    unsigned staged = 0, reason = TX_END_REQUESTED;
    bool ended = false, carrier = false;
    const uint32_t mhz = cpu_mhz();
    uint32_t status_due = cpu_cycles(), started = status_due;

    /* the prefill, or a short clip that already carries the end record */
    for (;;) {
        tx_pull_byte(ring, &head, tail, &stage, &staged, &last_rx);
        uint32_t fill = head >= tail ? head - tail : head + TX_RING_RECORDS - tail;
        if (fill >= TX_PREFILL)
            break;
        if (fill && ((ring[(head ? head : TX_RING_RECORDS) - 1] >> 24) & TX_FLAG_END))
            break;
        if (cpu_cycles() - started > 3000000u * mhz) {
            reason = TX_END_WATCHDOG;
            ended = true;
            break;
        }
        if ((int32_t)(cpu_cycles() - status_due) >= 0) {
            tx_status(seq++, fill, 0, 0, false);
            status_due += TX_STATUS_PERIOD_US * mhz;
        }
    }

    const uint32_t orig = REG(TXDC_REG);
    if (!ended) {
        const uint32_t per_record = (TX_DAC_RATE + tx.rate_hz / 2) / tx.rate_hz;
        const uint32_t dac_rate = tx.rate_hz * per_record;
        const uint32_t period = (uint32_t)(((uint64_t)mhz * 1000000u) / dac_rate);
        /* Phase increment per DAC sample for 1/16 of an S3 PLL step (30 MHz / 2^20 = 28.61 Hz), Q16, and for 1 Hz. */
        const int64_t inc_per_step16 = (int64_t)(((uint64_t)30000000u << 28) / dac_rate);  /* 2^32 / 2^20 * 2^16 */
        const int64_t inc_per_hz = (int64_t)(((uint64_t)1 << 48) / dac_rate);              /* 2^32 * 2^16 */
        /* Drift correction at switch-on, decaying with time constant 32768 / rate s, as on the S3. Q16 Hz. */
        int64_t drift = -(int64_t)tx.drift_hz << 16;
        const uint32_t upper = (orig & ~TXDC_IQ_MASK) | TXDC_INJECT;
        uint32_t phase = 0, record = (uint32_t)TX_GAIN_WEAKEST << 16, played = 0, k = 0, status_count = 0;
        const uint32_t total = tx.limit_s * tx.rate_hz, status_every = tx.rate_hz / 200u;
        uint32_t inc = 0, a = amplitude[TX_GAIN_WEAKEST - TX_GAIN_STRONGEST];
        uint32_t next_word = upper | dac_word(0, 0);
        carrier = true;
        uint32_t target = cpu_cycles() + period;
        while (!ended) {
            if ((int32_t)(cpu_cycles() - target) > (int32_t)period)
                late++;
            while ((int32_t)(cpu_cycles() - target) < 0)
                ;
            REG(TXDC_REG) = next_word;
            target += period;
            tx_pull_byte(ring, &head, tail, &stage, &staged, &last_rx);
            if (k == 0) { /* the next record */
                if (tail != head) {
                    record = ring[tail];
                    tail = tail + 1 == TX_RING_RECORDS ? 0 : tail + 1;
                    if ((record >> 24) & TX_FLAG_END)
                        ended = true;
                } else {
                    underruns++;
                    if (cpu_cycles() - last_rx > TX_WATCHDOG_US * mhz) {
                        reason = TX_END_WATCHDOG;
                        break;
                    }
                }
                unsigned g = (record >> 16) & 0xFF;
                g = g < TX_GAIN_STRONGEST ? TX_GAIN_STRONGEST : g > TX_GAIN_WEAKEST ? TX_GAIN_WEAKEST : g;
                a = amplitude[g - TX_GAIN_STRONGEST];
                int32_t steps16 = (int16_t)(record & 0xFFFF);
                steps16 = steps16 > 16 * TX_MAX_STEPS ? 16 * TX_MAX_STEPS : steps16 < -16 * TX_MAX_STEPS ? -16 * TX_MAX_STEPS : steps16;
                drift -= drift >> 15;
                int64_t inc64 = (int64_t)steps16 * inc_per_step16 + ((((int64_t)tx.residual_hz << 16) + drift) >> 16) * inc_per_hz;
                inc = (uint32_t)(inc64 >> 16);
                played++;
                if (played >= total) {
                    reason = TX_END_LIMIT;
                    ended = true;
                }
                if (++status_count >= status_every) {
                    status_count = 0;
                    uint32_t fill = head >= tail ? head - tail : head + TX_RING_RECORDS - tail;
                    tx_status(seq++, fill, underruns, late, true);
                }
            }
            if (++k == per_record)
                k = 0;
            phase += inc;
            unsigned idx = phase >> (32 - TX_SINE_BITS);
            int32_t s = sine[idx], c = sine[(idx + (1u << (TX_SINE_BITS - 2))) & ((1u << TX_SINE_BITS) - 1)];
            next_word = upper | dac_word((int32_t)(c * (int32_t)a) >> 15, (int32_t)(s * (int32_t)a) >> 15);
        }
    }

    REG(TXDC_REG) = orig;
    esp_phy_wifi_tx_tone(0, (uint32_t)(tx.lo_hz / 1000000u), TX_TONE_BACKOFF);
    if (radio_status == ESP_RADIO_OK)
        tune(lo_khz); /* back to receive at the frequency in use */
    tx.prepared = false;
    (void)carrier;
    return (uint32_t)reason << 24 | sat8(underruns) << 16 | (late > 0xFFFF ? 0xFFFF : late);
}
#endif
