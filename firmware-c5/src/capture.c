/*
 * ESP32-C5 capture, milestone 3: bursts from the PHY's sample dump engine.
 *
 * The engine writes raw receive words, one per I/Q pair, into SRAM block 1
 * (128 KiB at 0x40820000), starting 64 KiB into it, up to 16380 words per
 * burst. While it owns the block, the CPU cannot touch any of it; this image
 * lives in block 0. Each word: I in bits 19:10, Q in bits 9:0, both signed
 * 10 bit. The rate is an index: 80, 40, 20, 10, 8, 4 MS/s.
 *
 * The gapless stream for milestone 4 is not here yet: capture_run() still
 * fails, and main.c refuses ESP_RUN before it gets there (no 16 Msps bit).
 */
#include "capture.h"

#include "board.h"
#include "control.h"
#include "platform.h"
#include "soc/hp_system_reg.h"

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

unsigned capture_run(unsigned seconds)
{
    (void)seconds;
    return ESP_FAIL_RADIO;
}

uint32_t capture_stat(unsigned index) { return index == ESP_STAT_STATUS ? ESP_FAIL_RADIO : 0; }
