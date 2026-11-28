/*
 * Board wiring and the ESP32-C5 registers this firmware uses directly.
 * Board: Waveshare ESP32-C5-WIFI6-KIT-N32R8-U (ESP32-C5-WROOM-1U, 48 MHz crystal).
 *
 * Takes the place of firmware/src/board.h for the shared sources (main.c,
 * stream.c, dsp.c), with the names they expect.
 */
#pragma once

#include <stdint.h>

#define REG(address) (*(volatile uint32_t *)(address))

/* Firmware identity returned by CTL_INFO 0 (the S3 firmware answers CTL_ESP_FIRMWARE_ID). */
#define CTL_ESP32C5_FIRMWARE_ID 0x49514305

/* CPU clock: 240 (default) or 160 MHz, `make CPU_MHZ=160`. The shared sources'
 * time-outs assume 240 MHz; at 160 they take 1.5 times as long. */
#ifndef CPU_MHZ
#define CPU_MHZ 240
#endif

/*
 * Capture memory: three 64 KiB banks at 0x40820000..0x4084FFFF, outside the
 * loaded image. The upper part overlaps the ROM loader's download buffers
 * (0x4084E5A0..0x4085C5A0), which are free once the image runs; the ROM's
 * stack, .data and .bss above 0x4085C5A0 stay untouched. stream.c uses the
 * banks as scratch memory for its benchmarks.
 */
#define CAPTURE_BANK_BASE 0x40820000u
#define CAPTURE_BANK_BYTES 0x10000u
#define CAPTURE_BANKS 3

/* Sample dump control word bits that main.c tests (radio_dump_control()).
 * The C5 radio is not brought up yet, so no rate bit is ever set. */
#define DUMP_CTRL_16MSPS 0x00010000u

/* C5 additions to the control protocol (firmware/protocol/control.h). The
 * S3's ESP_SET_LO and ESP_STAT_LO_HZ carry Hz in 32 bits, at most 4294 MHz:
 * the 5 GHz band needs kHz. ESP_STAT_LO_HZ reads 0 while the LO is above that. */
#define C5_SET_LO_KHZ 0x60   /* receive LO, kHz: 2200..2600 or 4900..5950 MHz; answers the LO in effect, kHz */

/*
 * Raw bursts from the dump engine (src/capture.c), milestone 3. C5_BURST
 * takes count | rate index << 16 (with ESP_ARG_HIGH): count 256..16380 I/Q
 * words, rate index 0..5 = 80, 40, 20, 10, 8, 4 MS/s. The firmware sends the
 * count raw 32-bit words (little-endian; I in bits 19:10, Q in bits 9:0,
 * signed 10 bit) and then the response, whose value is the count sent.
 */
#define C5_BURST 0x61
#define C5_BURST_ADDR 0x40830000u /* SRAM block 1, 64 KiB in: where the engine writes */
#define C5_BURST_MIN 256u
#define C5_BURST_MAX 16380u
unsigned capture_burst(unsigned rate_index, unsigned count); /* CTL_* status; words at C5_BURST_ADDR */
