/*
 * ESP32-C5 decimator for the diagnostic-bus ring (milestone 4), with the
 * interface of firmware/src/dsp.h, so that the S3's stream.c packs and sends
 * its output unchanged.
 *
 * Input: ring bytes at 40 MS/s, each two signed 4-bit values, Q in bits 3:0
 * and I in bits 7:4: the bits lsb..lsb+3 of the 10-bit receive samples
 * (dsp_c5_set_lsb()). A "unit" is a block of ring bytes, a multiple of 16.
 *   1. Sum of 16 bytes (a boxcar of 16): 2.5 MS/s.
 *   2. Third-order CIC, decimation R = 10 (r2 = 4: 250 kS/s) or 5 (r2 = 2:
 *      500 kS/s). The filter state runs on from unit to unit; a unit with
 *      have_prev = 0 starts it afresh (the first three outputs are dropped).
 *   3. Scaled to raw 10-bit counts times 16, then shifted out: cs16 by
 *      `shift`, cs8 by `shift + 2` (the default shift 4 gives counts / 4).
 *   4. Q negated: the stream carries LO minus RF, as the S3's does.
 * The CIC's droop over the passband is not compensated yet.
 *
 * The 16-byte sum works on whole words: flipping the top bit of every nibble
 * turns the signed value v into v + 8 (0..15); four words add up to at most
 * 60 per byte lane, and a multiply by 0x01010101 sums the four lanes.
 */
#include <stdint.h>

#include "board.h"
#include "dsp.h"
#include "narrowband.h"

#define BOX_BYTES 16u

static struct {
    uint32_t i1, i2, i3, q1, q2, q3;       /* integrators at 2.5 MS/s, wrapping on purpose */
    uint32_t di1, di2, di3, dq1, dq2, dq3; /* comb delays at the output rate */
    uint32_t phase, settle;
} cic;

static unsigned lsb;           /* nibble window of the ring, 0..6 */
static unsigned scale_r;       /* R the scale was computed for */
static uint32_t scale_inv;     /* 2^32 * 2^lsb / R^3 */

static uint32_t produced; /* output samples since the run began: the next packet's first index */

uint32_t dsp_c5_produced(void) { return produced; }

void dsp_c5_set_lsb(unsigned value)
{
    lsb = value;
    scale_r = 0;
}

static inline unsigned r_of(const dsp_config *cfg) { return cfg->r2 == 2 ? 5u : 10u; }

static inline void box16(const uint32_t *w, int32_t *si, int32_t *sq)
{
    const uint32_t m = 0x0F0F0F0Fu, x = 0x88888888u;
    uint32_t a = w[0] ^ x, b = w[1] ^ x, c = w[2] ^ x, d = w[3] ^ x;
    uint32_t lo = (a & m) + (b & m) + (c & m) + (d & m);
    uint32_t hi = ((a >> 4) & m) + ((b >> 4) & m) + ((c >> 4) & m) + ((d >> 4) & m);
    *sq = (int32_t)((lo * 0x01010101u) >> 24) - 128;
    *si = (int32_t)((hi * 0x01010101u) >> 24) - 128;
}

static inline int32_t scaled(int32_t sum, unsigned shift)
{
    return (int32_t)(((int64_t)sum * scale_inv) >> 32) >> shift;
}

static __attribute__((noinline)) unsigned run(const dsp_config *cfg, const uint32_t *w, unsigned bytes, uint8_t *out,
                                              void (*idle)(void))
{
    const unsigned r = r_of(cfg);
    if (scale_r != r) {
        scale_inv = (uint32_t)((((uint64_t)1 << 32) << lsb) / ((uint64_t)r * r * r));
        scale_r = r;
    }
    const unsigned cs8 = cfg->format == NB_FORMAT_CS8;
    const unsigned shift = cfg->shift + (cs8 ? 2u : 0u);
    uint32_t i1 = cic.i1, i2 = cic.i2, i3 = cic.i3, q1 = cic.q1, q2 = cic.q2, q3 = cic.q3;
    uint32_t phase = cic.phase;
    unsigned n = 0;
    for (unsigned boxes = bytes / BOX_BYTES; boxes; boxes--, w += 4) {
        if (idle && !(boxes & 63)) /* every 1024 ring bytes (26 us): stream.c's USB pump, as the S3's decimator does */
            idle();
        int32_t si, sq;
        box16(w, &si, &sq);
        i1 += (uint32_t)si;
        i2 += i1;
        i3 += i2;
        q1 += (uint32_t)sq;
        q2 += q1;
        q3 += q2;
        if (++phase < r)
            continue;
        phase = 0;
        uint32_t ti = i3 - cic.di1, tq = q3 - cic.dq1;
        uint32_t ui = ti - cic.di2, uq = tq - cic.dq2;
        uint32_t vi = ui - cic.di3, vq = uq - cic.dq3;
        cic.di1 = i3;
        cic.dq1 = q3;
        cic.di2 = ti;
        cic.dq2 = tq;
        cic.di3 = ui;
        cic.dq3 = uq;
        if (cic.settle) {
            cic.settle--;
            continue;
        }
        /* -Q: the stream carries LO minus RF like the S3's (docs/internals.md; espdr-rx conjugates it); the C5's
         * radio delivers RF minus LO. */
        int32_t oi = scaled((int32_t)vi, shift), oq = -scaled((int32_t)vq, shift);
        if (cs8) {
            oi = oi > 127 ? 127 : oi < -128 ? -128 : oi;
            oq = oq > 127 ? 127 : oq < -128 ? -128 : oq;
            out[2 * n] = (uint8_t)oi;
            out[2 * n + 1] = (uint8_t)oq;
        } else {
            oi = oi > 32767 ? 32767 : oi < -32768 ? -32768 : oi;
            oq = oq > 32767 ? 32767 : oq < -32768 ? -32768 : oq;
            out[4 * n] = (uint8_t)oi;
            out[4 * n + 1] = (uint8_t)(oi >> 8);
            out[4 * n + 2] = (uint8_t)oq;
            out[4 * n + 3] = (uint8_t)(oq >> 8);
        }
        if (++n == DSP_MAX_OUTPUTS)
            break;
    }
    cic.i1 = i1;
    cic.i2 = i2;
    cic.i3 = i3;
    cic.q1 = q1;
    cic.q2 = q2;
    cic.q3 = q3;
    cic.phase = phase;
    return n;
}

unsigned dsp_unit(const dsp_config *cfg, const uint32_t *cur, const uint32_t *prev, unsigned first, unsigned count,
                  uint32_t start, int have_prev, uint8_t *out, void (*idle)(void))
{
    (void)prev;
    (void)first;
    (void)start;
    if (!have_prev) {
        cic = (typeof(cic)){.settle = 3};
        produced = 0;
    }
    unsigned n = run(cfg, cur, count, out, idle);
    produced += n;
    return n;
}

/* One core: stream.c's core-1 entry is the same code. */
unsigned dsp_unit_core1(const dsp_config *cfg, const uint32_t *cur, const uint32_t *prev, unsigned first,
                        unsigned count, uint32_t start, int have_prev, uint8_t *out, void (*idle)(void))
{
    return dsp_unit(cfg, cur, prev, first, count, start, have_prev, out, idle);
}
