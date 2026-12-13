// SPDX-License-Identifier: Apache-2.0
// SenseEdge Rev. A: firmware classifier on the chip's FFT bins.
//
// Rev. A silicon (taped-out RTL, commit 87b075d) computes the 64-point FFT correctly, but:
//   * its capture stores shift_reg[11:0] instead of the 12-bit code, so the FFT sees
//     2*(code-2048) + B1 (gain 2, plus bit 1 of the code), wrapping when |code-2048| >= 1024;
//   * its feature extractor accumulates one cycle late: index j receives bin j+1, bin 1 is lost
//     and DC (bin 0) lands at index 31, in the high band, so the chip's 8 features are not the
//     designed ones;
//   * its weight decoder reaches only 22 of the 212 network parameters, so the chip's class
//     result is meaningless.
// The firmware therefore reads the 32 bins and does the rest itself:
//   1. halve the bins (undo the capture gain),
//   2. optionally drop bin 0 (DC: the v1.0 board couples the accelerometer to the ADC directly),
//   3. compute the 8 designed features exactly as the corrected RTL does,
//   4. run the 8-16-4 network exactly as the corrected nn_engine.v does,
//   5. run the alarm rule of alarm_logic.v.
// Steps 3-5 are bit-exact to verilog/dv/audit/ref_models.py (features, nn_infer, alarm_model);
// verilog/dv/reva_fw/run_reva_check.py checks that on the host build of this file.
//
// Pure C, no libraries, and no multiply or divide operators: the management core is rv32i and
// the Caravel firmware build links no libgcc helpers. All products go through se_mul().

#ifndef REVA_CLASSIFIER_H
#define REVA_CLASSIFIER_H

#include <stdint.h>

#define REVA_SKIP_DC      1u   // flag: zero bin 0 before the features
#define REVA_NO_GAIN_COMP 2u   // flag: use the bins as read (analog swing halved before the ADC)

// a * b for |b| < 2^bits, by shift and add.
static inline int32_t se_mul(int32_t a, int32_t b, int bits)
{
    uint32_t ub = (uint32_t)(b < 0 ? -b : b), ua = (uint32_t)a, r = 0;
    for (int i = 0; i < bits && ub; i++, ub >>= 1, ua <<= 1)
        if (ub & 1u) r += ua;
    return b < 0 ? -(int32_t)r : (int32_t)r;
}

static inline uint32_t se_sat24(uint32_t v)
{
    v &= 0xFFFFFFu;
    return (v >> 16) ? 255u : ((v >> 8) & 0xFFu);
}

// bins: the 32 magnitudes read from FFT_DATA. mag: the bins after gain and DC handling.
static void reva_prepare(const uint16_t bins[32], uint16_t mag[32], uint32_t flags)
{
    for (int k = 0; k < 32; k++)
        mag[k] = (flags & REVA_NO_GAIN_COMP) ? bins[k] : (uint16_t)(bins[k] >> 1);
    if (flags & REVA_SKIP_DC)
        mag[0] = 0;
}

// feature_extract.v of the corrected RTL: bands 1-4, 5-10, 11-20, 21-31; peak (first index of
// the maximum), centroid and total over bins 0-31.
static void reva_features(const uint16_t mag[32], uint8_t f[8])
{
    uint32_t b0 = 0, b1 = 0, b2 = 0, b3 = 0, total = 0, wsum = 0, pk = 0, pkbin = 0;
    for (int k = 0; k < 32; k++) {
        uint32_t m = mag[k];
        if (k >= 1 && k <= 4) b0 += m;
        else if (k >= 5 && k <= 10) b1 += m;
        else if (k >= 11 && k <= 20) b2 += m;
        else if (k >= 21) b3 += m;
        total += m;
        wsum += (uint32_t)se_mul((int32_t)m, k, 5);
        if (m > pk) { pk = m; pkbin = (uint32_t)k; }
    }
    total &= 0xFFFFFFu;
    f[0] = (uint8_t)se_sat24(b0);
    f[1] = (uint8_t)se_sat24(b1);
    f[2] = (uint8_t)se_sat24(b2);
    f[3] = (uint8_t)se_sat24(b3);
    f[4] = (uint8_t)((pkbin << 3) & 0xFFu);
    f[5] = (uint8_t)((pk >> 8) & 0xFFu);
    f[6] = total ? (uint8_t)((wsum >> 16) & 0xFFu) : 0;
    f[7] = (uint8_t)se_sat24(total);
}

static inline int32_t se_wrap(int32_t v, int bits)
{
    uint32_t m = 1u << bits, h = m >> 1;
    return (int32_t)(((uint32_t)v + h) & (m - 1u)) - (int32_t)h;
}

// nn_engine.v of the corrected RTL. p: 212 parameters in the nn_weights.h layout.
// Returns the class; *conf is the winning output clamped to [0, 255].
static int reva_nn(const uint8_t x[8], const int8_t p[212], uint8_t *conf, int32_t logits[4])
{
    int32_t hid[16];
    for (int n = 0; n < 16; n++) {
        int32_t a = p[128 + n];
        for (int i = 0; i < 8; i++)
            a += se_mul(x[i], p[n * 8 + i], 8);
        a = se_wrap(a, 16);
        hid[n] = a < 0 ? 0 : a;
    }
    int best = 0;
    for (int n = 0; n < 4; n++) {
        int32_t a = p[208 + n];
        for (int i = 0; i < 16; i++)
            a += se_mul(hid[i], p[144 + n * 16 + i], 8);
        logits[n] = se_wrap(a, 24);
        if (logits[n] > logits[best]) best = n;
    }
    int32_t m = logits[best];
    *conf = (uint8_t)(m < 0 ? 0 : (m > 255 ? 255 : m));
    return best;
}

// alarm_logic.v: a decision is a fault when its class is not 0 and conf >= threshold; the alarm
// sets on the fault that finds the counter already at n_consec, the counter saturates at 15,
// any other decision clears it, and a healthy decision at or above the threshold clears the alarm.
typedef struct { uint8_t count, alarm, threshold, n_consec; } reva_alarm_t;

static int reva_alarm_step(reva_alarm_t *s, int cls, uint8_t conf)
{
    if (cls != 0 && conf >= s->threshold) {
        if (s->count >= s->n_consec) s->alarm = 1;
        if (s->count < 15) s->count++;
    } else {
        s->count = 0;
        if (cls == 0 && conf >= s->threshold) s->alarm = 0;
    }
    return s->alarm;
}

#endif
