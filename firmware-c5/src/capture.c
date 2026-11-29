/*
 * ESP32-C5 capture, milestone 3: bursts from the PHY's sample dump engine.
 *
 * The engine writes raw receive words, one per I/Q pair, into SRAM block 1
 * (128 KiB at 0x40820000), starting 64 KiB into it, up to 16380 words per
 * burst. While it owns the block, the CPU cannot touch any of it; this image
 * lives in block 0. Each word: I in bits 19:10, Q in bits 9:0, both signed
 * 10 bit. The rate is an index: 80, 40, 20, 10, 8, 4 MS/s.
 *
 * Milestone 4, the gapless stream (capture_run()): the dump engine runs free
 * and puts the receive samples on the modem's diagnostic bus. The GPIO matrix
 * takes 8 of its 20 lanes out on GPIO 0, 1, 3, 4, 5, 7, 10, 23 and back into
 * the PARLIO receiver, which samples them at 40 MHz into a GDMA ring: one
 * byte per I/Q pair, Q in bits 3:0 and I in bits 7:4, both the bits
 * lsb..lsb+3 of the 10-bit sample (lsb from the signal level). Every four
 * finished DMA nodes become one unit of the S3's stream.c, decimated by
 * dsp_c5.c.
 * Nothing may be connected to those 8 pins: they toggle at up to 40 MHz.
 * (Method as in the ESPsoup and esp-sdr-zephyr firmwares; this code follows
 * ESP-IDF's register descriptions.)
 */
#include "capture.h"

#include <stdbool.h>

#include "board.h"
#include "control.h"
#include "narrowband.h"
#include "platform.h"
#include "stream.h"
#include "soc/hp_system_reg.h"
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wunused-parameter" /* in ESP-IDF's HAL headers */
#include "esp_rom_gpio.h"
#include "hal/ahb_dma_ll.h"
#include "hal/dma_types.h"
#include "hal/gdma_ll.h"
#include "hal/gpio_ll.h"
#include "hal/parlio_ll.h"
#include "soc/pcr_struct.h"
#include "soc/gpio_sig_map.h"
#pragma GCC diagnostic pop

/* Dump engine registers (Wi-Fi baseband, 0x600A9000). */
#define DUMP_CTRL_REG 0x600A9004u
#define DUMP_CTRL_RUN (1u << 31)
#define DUMP_CTRL_TRIGGER (1u << 19)
#define DUMP_CTRL_DONE (1u << 18)
#define DUMP_CTRL_COUNT_MASK 0x1FFFFu
#define DUMP_MODE_REG 0x600A9008u
#define DUMP_MODE_SOURCE_SHIFT 17
#define DUMP_MODE_SOURCE_MASK (0xFu << DUMP_MODE_SOURCE_SHIFT)
#define DUMP_MODE_RATE_SHIFT 21
#define DUMP_MODE_RATE_MASK (0x7u << DUMP_MODE_RATE_SHIFT)
#define DUMP_SOURCE_IQ 15u
#define DUMP_CONFIG_REG 0x600A9018u
#define DUMP_CONFIG_LANES_MASK 0x1FFFFFFu
#define DUMP_CONFIG_IQ (24u | (25u << 6) | (26u << 12) | (27u << 18) | (1u << 24))
#define DUMP_CLK_FORCE_REG 0x600A9C04u /* modem clocks forced on during a dump */
#define DUMP_CLK_EN_REG 0x600A0800u
#define DUMP_CLK_EN_BIT (1u << 2)
#define DUMP_TIMEOUT_US 20000u

/* SRAM block 1 for the engine (usage bit 8 + block), samples 64 KiB into it. */
#define DUMP_BLOCK 1u
#define DUMP_USAGE ((1u << (HP_SYSTEM_SRAM_USAGE_S + DUMP_BLOCK)) | HP_SYSTEM_MAC_DUMP_ALLOC)
#define DUMP_USAGE_MASK (HP_SYSTEM_SRAM_USAGE_M | HP_SYSTEM_MAC_DUMP_ALLOC_M)
#define BURST_SENTINEL 0xA5A0055Au

volatile uint32_t *const capture_burst_words = (volatile uint32_t *)C5_BURST_ADDR;

unsigned capture_burst(unsigned rate_index, unsigned count)
{
    if (rate_index > 5 || count < C5_BURST_MIN || count > C5_BURST_MAX)
        return CTL_BAD_ARGUMENT;
    volatile uint32_t *words = capture_burst_words;
    /* The engine fills the block in order: a sentinel left at either end means a short burst. */
    words[0] = BURST_SENTINEL;
    words[count - 1] = BURST_SENTINEL;
    memory_barrier();

    uint32_t saved = REG(HP_SYSTEM_SRAM_USAGE_CONF_REG);
    REG(DUMP_CTRL_REG) = 0;
    REG(DUMP_CLK_FORCE_REG) = 0xFFFFFFFFu;
    REG(DUMP_CLK_EN_REG) |= DUMP_CLK_EN_BIT;
    REG(DUMP_CONFIG_REG) = (REG(DUMP_CONFIG_REG) & ~DUMP_CONFIG_LANES_MASK) | DUMP_CONFIG_IQ;
    REG(DUMP_MODE_REG) = (REG(DUMP_MODE_REG) & ~(DUMP_MODE_SOURCE_MASK | DUMP_MODE_RATE_MASK)) |
                         (DUMP_SOURCE_IQ << DUMP_MODE_SOURCE_SHIFT) | (rate_index << DUMP_MODE_RATE_SHIFT);
    REG(HP_SYSTEM_SRAM_USAGE_CONF_REG) = (saved & ~DUMP_USAGE_MASK) | DUMP_USAGE;
    memory_barrier(); /* the block must belong to the engine before it writes */
    (void)REG(HP_SYSTEM_SRAM_USAGE_CONF_REG);

    uint32_t ctrl = DUMP_CTRL_RUN | (count & DUMP_CTRL_COUNT_MASK);
    REG(DUMP_CTRL_REG) = (count & DUMP_CTRL_COUNT_MASK) | DUMP_CTRL_DONE; /* clear a stale done flag */
    REG(DUMP_CTRL_REG) = ctrl;
    REG(DUMP_CTRL_REG) = ctrl | DUMP_CTRL_TRIGGER;
    REG(DUMP_CTRL_REG) = ctrl;

    uint32_t start = cpu_cycles();
    bool done;
    do {
        done = REG(DUMP_CTRL_REG) & DUMP_CTRL_DONE;
    } while (!done && cpu_cycles() - start < DUMP_TIMEOUT_US * cpu_mhz());

    REG(DUMP_CTRL_REG) = 0;
    REG(HP_SYSTEM_SRAM_USAGE_CONF_REG) = saved; /* the block back to the CPU */
    memory_barrier();
    (void)REG(HP_SYSTEM_SRAM_USAGE_CONF_REG);

    if (!done || words[0] == BURST_SENTINEL || words[count - 1] == BURST_SENTINEL)
        return CTL_FAILED;
    return CTL_OK;
}

/* ---- the gapless ring ----------------------------------------------------------------- */

#define DIAG_PINS 8
static const uint8_t diag_pin[DIAG_PINS] = {0, 1, 3, 4, 5, 7, 10, 23};
#define DIAG_LSB_MAX 6u
#define DUMP_ENDLESS 0x1FFFFu  /* counts above 65535 never reach DONE: the engine runs for good */
#ifndef PARLIO_DIV
#define PARLIO_DIV 6u /* PLL_F240M / 6: 40 MHz byte clock */
#endif
#define DMA_CH 0u
#define DMA_TRIG_PARLIO 9      /* GDMA peripheral id of PARLIO */
#define NODE_BYTES 3584u       /* a multiple of 16 and of 4, below 4096 */
#define NODES 16u
#define RING_BYTES (NODE_BYTES * NODES) /* 57344 */
#define UNIT_NODES 4u          /* nodes per stream unit: 14336 bytes, about 90 samples at 250 kS/s */
/* Ring and descriptors in SRAM block 1, below the burst area at 0x40830000. */
#define RING_ADDR 0x40820000u
static uint8_t *const ring = (uint8_t *)RING_ADDR;
static volatile dma_descriptor_t *const desc = (volatile dma_descriptor_t *)(RING_ADDR + RING_BYTES);
#ifndef C5_RUN_START_TICKS
#define C5_RUN_START_TICKS (16000000u / 2) /* 0.5 s without data ends a run */
#endif

void dsp_c5_set_lsb(unsigned value); /* dsp_c5.c */
uint32_t dsp_c5_produced(void);

static struct {
    uint32_t status, units, bytes_lo, bytes_hi, ticks_lo, ticks_hi, service_max, stopped, lsb, overruns;
    uint32_t dbg[4]; /* bring-up: DMA RX interrupt status after its start, after PARLIO's, 100 us later; RX state then */
} run_stats;

/* Lane of ring bit k for the nibble window at lsb: Q is lanes 0..9, I lanes 10..19. */
static unsigned lane_of(unsigned k, unsigned window)
{
    return k < 4 ? window + k : 10u + window + (k - 4);
}

static void pads_route(unsigned window)
{
    for (unsigned k = 0; k < DIAG_PINS; k++) {
        uint32_t p = diag_pin[k];
        gpio_ll_func_sel(&GPIO, p, PIN_FUNC_GPIO);
        gpio_ll_pullup_dis(&GPIO, p);
        gpio_ll_pulldown_dis(&GPIO, p);
        gpio_ll_set_drive_capability(&GPIO, p, GPIO_DRIVE_CAP_0);
        gpio_ll_input_enable(&GPIO, p);
        esp_rom_gpio_connect_out_signal(p, MODEM_DIAG0_IDX + lane_of(k, window), false, false); /* also enables the output */
        esp_rom_gpio_connect_in_signal(p, PARL_RX_DATA0_IDX + k, false);
    }
}

static void pads_release(void)
{
    for (unsigned k = 0; k < DIAG_PINS; k++) {
        uint32_t p = diag_pin[k];
        gpio_ll_output_disable(&GPIO, p);
        gpio_ll_input_disable(&GPIO, p);
        esp_rom_gpio_connect_out_signal(p, SIG_GPIO_OUT_IDX, false, false);
        gpio_ll_output_disable(&GPIO, p);
    }
}

/*
 * Nibble window from the level. The ring takes bits lsb..lsb+3 of each 10-bit sample, so a sample beyond 8 << lsb does
 * not clip but wraps to the other side: a click. One burst (51 us) caught a pause of speech as often as a syllable, and
 * SSB speech then wrapped at every louder sound (measured: the envelope matched the original only 0.5 to 0.6). So the
 * level is the highest 99.9 % point of |I| and |Q| over LEVEL_BURSTS bursts across about 50 ms, and the window sits
 * LEVEL_HEADROOM steps (6 dB each) above what that level needs.
 */
#define LEVEL_BURSTS 16u
#define LEVEL_GAP_US 3000u
#define LEVEL_HEADROOM 2u

static uint32_t burst_level(void)
{
    static uint16_t hist[513];
    if (capture_burst(0, 4096) != CTL_OK)
        return 0;
    for (unsigned i = 0; i < 513; i++)
        hist[i] = 0;
    for (unsigned n = 0; n < 4096; n++) {
        uint32_t w = capture_burst_words[n];
        int32_t q = ((int32_t)(w << 22)) >> 22, i = ((int32_t)(w << 12)) >> 22;
        uint32_t aq = (uint32_t)(q < 0 ? -q : q), ai = (uint32_t)(i < 0 ? -i : i);
        hist[aq > 512 ? 512 : aq]++;
        hist[ai > 512 ? 512 : ai]++;
    }
    uint32_t acc = 0, p = 0;
    for (; p < 512; p++) {
        acc += hist[p];
        if (acc * 1000u >= 2u * 4096u * 999u)
            break;
    }
    return p;
}

static unsigned level_window(void)
{
    uint32_t p = 0;
    for (unsigned b = 0; b < LEVEL_BURSTS; b++) {
        uint32_t level = burst_level();
        if (level > p)
            p = level;
        delay_us(LEVEL_GAP_US);
    }
    unsigned window = 0;
    while (window < DIAG_LSB_MAX && p >= (8u << window))
        window++;
    window += LEVEL_HEADROOM;
    return window > DIAG_LSB_MAX ? DIAG_LSB_MAX : window;
}

/*
 * Each descriptor is written as whole words: the first word holds size,
 * length, flags and owner, and its reserved bits must be 0. Setting only the
 * bit fields left whatever the RAM held in them, and the DMA refused the
 * first descriptor (IN_DSCR_ERR).
 */
static void ring_init(void)
{
    for (unsigned i = 0; i < NODES; i++) {
        volatile uint32_t *w = (volatile uint32_t *)&desc[i];
        w[0] = NODE_BYTES | ((uint32_t)DMA_DESCRIPTOR_BUFFER_OWNER_DMA << 31); /* size, length 0, owner DMA */
        w[1] = (uint32_t)(ring + i * NODE_BYTES);
        w[2] = (uint32_t)&desc[(i + 1) % NODES];
    }
    memory_barrier();
}

static void engine_free_run(void)
{
    uint32_t saved = REG(HP_SYSTEM_SRAM_USAGE_CONF_REG);
    REG(DUMP_CTRL_REG) = 0;
    REG(DUMP_CLK_FORCE_REG) = 0xFFFFFFFFu;
    REG(DUMP_CLK_EN_REG) |= DUMP_CLK_EN_BIT;
    REG(DUMP_CONFIG_REG) = (REG(DUMP_CONFIG_REG) & ~DUMP_CONFIG_LANES_MASK) | DUMP_CONFIG_IQ;
    REG(DUMP_MODE_REG) = (REG(DUMP_MODE_REG) & ~(DUMP_MODE_SOURCE_MASK | DUMP_MODE_RATE_MASK)) |
                         (DUMP_SOURCE_IQ << DUMP_MODE_SOURCE_SHIFT); /* rate index 0: 80 MS/s */
    REG(HP_SYSTEM_SRAM_USAGE_CONF_REG) = (saved & ~DUMP_USAGE_MASK) | DUMP_USAGE;
    memory_barrier();
    uint32_t ctrl = DUMP_CTRL_RUN | DUMP_ENDLESS;
    REG(DUMP_CTRL_REG) = DUMP_ENDLESS | DUMP_CTRL_DONE;
    REG(DUMP_CTRL_REG) = ctrl;
    REG(DUMP_CTRL_REG) = ctrl | DUMP_CTRL_TRIGGER;
    REG(DUMP_CTRL_REG) = ctrl;
    /* The block goes back to the CPU at once: the samples leave over the diagnostic bus. */
    REG(HP_SYSTEM_SRAM_USAGE_CONF_REG) = saved;
    memory_barrier();
    (void)REG(HP_SYSTEM_SRAM_USAGE_CONF_REG);
}

static void parlio_rx_setup(void)
{
    parl_io_dev_t *dev = &PARL_IO;
    hal_utils_clk_div_t d = {.integer = PARLIO_DIV};
    PCR.parl_io_conf.parl_clk_en = 1; /* parlio_ll_enable_bus_clock(), outside its RCC macro */
    PCR.parl_io_conf.parl_rst_en = 1; /* parlio_ll_reset_register() */
    PCR.parl_io_conf.parl_rst_en = 0;
    parlio_ll_rx_reset_clock(dev);
    parlio_ll_rx_reset_fifo(dev);
    parlio_ll_rx_enable_clock(dev, false);
    parlio_ll_rx_start(dev, false);
    parlio_ll_rx_set_clock_source(dev, PARLIO_CLK_SRC_PLL_F240M);
    parlio_ll_rx_set_clock_div(dev, &d);
    parlio_ll_rx_set_bus_width(dev, 8);
    parlio_ll_rx_enable_clock_gating(dev, false);
    parlio_ll_rx_set_sample_clock_edge(dev, PARLIO_SAMPLE_EDGE_POS);
    parlio_ll_rx_set_bit_pack_order(dev, PARLIO_BIT_PACK_ORDER_LSB);
    parlio_ll_rx_set_soft_recv_mode(dev);
    parlio_ll_rx_set_recv_bit_len(dev, RING_BYTES * 8u);
    parlio_ll_rx_set_eof_condition(dev, PARLIO_LL_RX_EOF_COND_RX_FULL);
    parlio_ll_rx_enable_timeout(dev, false);
    parlio_ll_rx_update_config(dev);
}

static void dma_rx_setup(void)
{
    ahb_dma_dev_t *dma = AHB_DMA_LL_GET_HW(0);
    _gdma_ll_enable_bus_clock(0, true);
    _gdma_ll_reset_register(0);
    ahb_dma_ll_force_enable_reg_clock(dma, true);
    ahb_dma_ll_set_default_memory_range(dma);
    ahb_dma_ll_rx_reset_channel(dma, DMA_CH);
    ahb_dma_ll_rx_enable_owner_check(dma, DMA_CH, false);
    ahb_dma_ll_rx_disconnect_from_periph(dma, DMA_CH);
    ahb_dma_ll_rx_connect_to_periph(dma, DMA_CH, GDMA_TRIG_PERIPH_PARLIO, DMA_TRIG_PARLIO);
    ahb_dma_ll_rx_clear_interrupt_status(dma, DMA_CH, AHB_DMA_LL_RX_EVENT_MASK);
    ahb_dma_ll_rx_set_desc_addr(dma, DMA_CH, (uint32_t)&desc[0]);
    ahb_dma_ll_rx_start(dma, DMA_CH);
}

static void ring_stop(void)
{
    ahb_dma_dev_t *dma = AHB_DMA_LL_GET_HW(0);
    parlio_ll_rx_start_soft_recv(&PARL_IO, false);
    parlio_ll_rx_start(&PARL_IO, false);
    parlio_ll_rx_enable_clock(&PARL_IO, false);
    ahb_dma_ll_rx_stop(dma, DMA_CH);
    ahb_dma_ll_rx_disconnect_from_periph(dma, DMA_CH);
    pads_release();
    REG(DUMP_CTRL_REG) = 0;
}

/*
 * ESP_RUN: streams until `seconds` have passed, or, with 0, until the host
 * sends a byte (ESP_STOP). Polls the ring's descriptors (the DMA writes the
 * received length into each node it finishes), hands every node to
 * stream_unit() in order and pumps USB in between. Returns 0 or ESP_FAIL_*.
 */
unsigned capture_run(unsigned seconds)
{
    for (unsigned i = 0; i < sizeof(run_stats) / 4; i++)
        ((uint32_t *)&run_stats)[i] = 0;
    unsigned window = level_window();
    run_stats.lsb = window;
    dsp_c5_set_lsb(window);
    stream_begin();
    ring_init();
    engine_free_run();
    pads_route(window);
    parlio_rx_setup();
    dma_rx_setup();
    run_stats.dbg[0] = REG(DR_REG_AHB_DMA_BASE + 0x0);
    /* As ESP-IDF's PARLIO RX: DMA armed, then the unit and its clock, then the soft delimiter. */
    parlio_ll_rx_start(&PARL_IO, true);
    parlio_ll_rx_enable_clock(&PARL_IO, true);
    parlio_ll_rx_start_soft_recv(&PARL_IO, true);
    run_stats.dbg[1] = REG(DR_REG_AHB_DMA_BASE + 0x0);
    delay_us(100);
    run_stats.dbg[2] = REG(DR_REG_AHB_DMA_BASE + 0x0);
    run_stats.dbg[3] = REG(DR_REG_AHB_DMA_BASE + 0x84);

    uint64_t t0 = timer_ticks(), deadline = t0 + (uint64_t)seconds * 16000000u;
    uint64_t bytes = 0, last_data = t0;
    uint32_t sequence = 0;
    unsigned head = 0, status = 0;
    for (;;) {
        stream_pump();
        uint64_t now = timer_ticks();
        if (seconds ? now >= deadline : serial_rx_pending()) {
            run_stats.stopped = seconds ? 0 : 1;
            break;
        }
        /* Count the finished nodes from head on: all of them finished means the ring may have lapped us. */
        unsigned ready = 0;
        while (ready < NODES && desc[(head + ready) % NODES].dw0.length)
            ready++;
        if (ready == NODES) {
            status = ESP_FAIL_LATE_POLL;
            run_stats.overruns++;
            break;
        }
        if (ready < UNIT_NODES) {
            if (now - last_data > C5_RUN_START_TICKS) { /* no data for so long */
                status = ESP_FAIL_START;
                break;
            }
            continue;
        }
        last_data = now;
        /* UNIT_NODES nodes, contiguous in the ring (head is a multiple of UNIT_NODES), make one unit. */
        unsigned len = 0;
        for (unsigned k = 0; k < UNIT_NODES; k++)
            len += desc[head + k].dw0.length;
        uint32_t began = cpu_cycles();
        /* The packet's first sample index: what the decimator has produced so far (0 for the first unit). */
        uint32_t out_start = sequence ? dsp_c5_produced() : 0;
        stream_unit(sequence, (const uint32_t *)desc[head].buffer, 0, 0, len & ~15u, (uint32_t)bytes, out_start);
        uint32_t spent = cpu_cycles() - began;
        if (spent > run_stats.service_max)
            run_stats.service_max = spent;
        for (unsigned k = 0; k < UNIT_NODES; k++) /* back to the DMA, flags clear */
            *(volatile uint32_t *)&desc[head + k] = NODE_BYTES | ((uint32_t)DMA_DESCRIPTOR_BUFFER_OWNER_DMA << 31);
        memory_barrier();
        bytes += len;
        sequence++;
        head = (head + UNIT_NODES) % NODES;
    }
    ring_stop();
    stream_finish();
    uint64_t ticks = timer_ticks() - t0;
    run_stats.status = status;
    run_stats.units = sequence;
    run_stats.bytes_lo = (uint32_t)bytes;
    run_stats.bytes_hi = (uint32_t)(bytes >> 32);
    run_stats.ticks_lo = (uint32_t)ticks;
    run_stats.ticks_hi = (uint32_t)(ticks >> 32);
    return status;
}

uint32_t capture_stat(unsigned index)
{
    switch (index) {
    case ESP_STAT_STATUS: return run_stats.status;
    case ESP_STAT_UNITS0: return run_stats.units;
    case ESP_STAT_PAIRS0_LO: return run_stats.bytes_lo;   /* ring bytes = I/Q pairs at 40 MS/s */
    case ESP_STAT_PAIRS0_HI: return run_stats.bytes_hi;
    case ESP_STAT_TICKS_LO: return run_stats.ticks_lo;
    case ESP_STAT_TICKS_HI: return run_stats.ticks_hi;
    case ESP_STAT_SERVICE_MAX0: return run_stats.service_max;
    case ESP_STAT_STOPPED_BY_HOST: return run_stats.stopped;
    case ESP_STAT_DETAIL: return run_stats.dbg[0];
    case ESP_STAT_FAIL_LANE: return run_stats.dbg[1];
    case ESP_STAT_UNITS1: return run_stats.dbg[2];
    case ESP_STAT_PAIRS1_LO: return run_stats.dbg[3];
    default: return 0;
    }
}
