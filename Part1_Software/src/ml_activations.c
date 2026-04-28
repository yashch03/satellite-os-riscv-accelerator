/* ============================================================
 * ml_activations.c
 *
 * Bit-exact C port of Part2_Hardware/pcpi_activations.v's
 * domain-extended hyperbolic CORDIC. Every constant (shift
 * sequence, atanh LUT, K_inv, TANH_CLAMP) and every state
 * transition below is copied directly from the RTL's always
 * block, so this is a genuine software model of the hardware
 * — not a libm stand-in. See ml_activations.h for why this
 * exists and what it does/doesn't claim.
 *
 * Relies on arithmetic (sign-extending) right shift for negative
 * signed integers, which gcc/clang both guarantee in practice —
 * this matches Verilog's `>>>` used throughout the RTL.
 * ============================================================ */
#include <stdint.h>
#include "ml_activations.h"

#define FP_ONE      ((int32_t)0x00010000)
#define FP_NEG_ONE  ((int32_t)0xFFFF0000)
#define FP_HALF     ((int32_t)0x00008000)
#define FP_ZERO     ((int32_t)0x00000000)

/* Recomputed for the 23-step extended sequence — matches pcpi_activations.v */
#define FP_K_H_INV  ((int32_t)0x00027A8F)   /* 2.47875 */
#define TANH_CLAMP  ((int32_t)0x0003DC28)   /* 3.86    */

#define CORDIC_STEPS 23

/* shift_seq[] / atanh_lut[] — copied verbatim from pcpi_activations.v.
 * The five repeated i=1 entries at the start (and the repeats at
 * indices 8/9 and 18/19) are the domain-extension iterations, not
 * a typo — see the RTL's "Domain Extension" comments. */
static const uint8_t shift_seq[CORDIC_STEPS] = {
    1, 1, 1, 1, 1, 1, 2, 3, 4, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 13, 14, 15, 16
};
static const int32_t atanh_lut[CORDIC_STEPS] = {
    0x00008C9F, 0x00008C9F, 0x00008C9F, 0x00008C9F, 0x00008C9F, 0x00008C9F,
    0x00004163, 0x0000202B, 0x00001005, 0x00001005, 0x00000801, 0x00000400,
    0x00000200, 0x00000100, 0x00000080, 0x00000040, 0x00000020, 0x00000010,
    0x00000008, 0x00000008, 0x00000004, 0x00000002, 0x00000001
};

/* --- Saturating 32-bit add/sub, matching the RTL's sat_add/sat_sub functions --- */
static int32_t sat_add(int32_t a, int32_t b) {
    int64_t full = (int64_t)a + (int64_t)b;
    if (full > (int64_t)INT32_MAX) return INT32_MAX;
    if (full < (int64_t)INT32_MIN) return INT32_MIN;
    return (int32_t)full;
}

static int32_t sat_sub(int32_t a, int32_t b) {
    int64_t full = (int64_t)a - (int64_t)b;
    if (full > (int64_t)INT32_MAX) return INT32_MAX;
    if (full < (int64_t)INT32_MIN) return INT32_MIN;
    return (int32_t)full;
}

/* Core CORDIC rotation producing signed tanh(original_signed_input),
 * given the ALREADY-CLAMP-CANDIDATE absolute value and the original
 * sign. Mirrors ST_CORDIC_INIT -> ST_CORDIC_ITER -> ST_CORDIC_GAIN. */
static int32_t cordic_tanh_core(int32_t abs_input, int input_negative) {
    int32_t clamped = (abs_input > TANH_CLAMP) ? TANH_CLAMP : abs_input;

    int32_t x = FP_K_H_INV;
    int32_t y = FP_ZERO;
    int32_t z = clamped;

    for (int i = 0; i < CORDIC_STEPS; i++) {
        int32_t x_shift = x >> shift_seq[i];
        int32_t y_shift = y >> shift_seq[i];
        int32_t x_new, y_new, z_new;

        if (z >= 0) {
            x_new = sat_add(x, y_shift);
            y_new = sat_add(y, x_shift);
            z_new = sat_sub(z, atanh_lut[i]);
        } else {
            x_new = sat_sub(x, y_shift);
            y_new = sat_sub(y, x_shift);
            z_new = sat_add(z, atanh_lut[i]);
        }
        x = x_new;
        y = y_new;
        z = z_new;
    }

    int64_t num64 = (int64_t)y << 16;
    int32_t tanh_result = (int32_t)(num64 / x);

    if (tanh_result > FP_ONE)     tanh_result = FP_ONE;
    if (tanh_result < FP_NEG_ONE) tanh_result = FP_NEG_ONE;
    if (input_negative) tanh_result = sat_sub(FP_ZERO, tanh_result);

    return tanh_result;
}

/* ============================================================ */

q16_t ml_relu(q16_t x) {
    return (x > FP_ZERO) ? x : FP_ZERO;
}

q16_t ml_l_relu(q16_t x, q16_t alpha) {
    if (x >= FP_ZERO) return x;

    if (alpha == FP_ZERO) {
        return x >> 3;   /* default slope 1/8, matches RTL's rs2==0 case */
    }

    int64_t mul64 = (int64_t)x * (int64_t)alpha;
    mul64 >>= 16;
    if (mul64 > (int64_t)INT32_MAX) return INT32_MAX;
    if (mul64 < (int64_t)INT32_MIN) return INT32_MIN;
    return (int32_t)mul64;
}

q16_t ml_tanh_approx(q16_t x) {
    int input_negative = (x < 0);
    int32_t abs_input  = input_negative ? sat_sub(FP_ZERO, x) : x;
    return cordic_tanh_core(abs_input, input_negative);
}

q16_t ml_sigm_approx(q16_t x) {
    int input_negative = (x < 0);
    int32_t abs_input  = input_negative ? sat_sub(FP_ZERO, x) : x;

    /* sigmoid(x) = tanh(x/2)/2 + 0.5 — halve BEFORE clamping, exactly
     * as ST_CORDIC_INIT does for the sigmoid_reg case. */
    abs_input >>= 1;

    int32_t tanh_result = cordic_tanh_core(abs_input, input_negative);
    int32_t half_tanh    = tanh_result >> 1;
    int32_t sig_out       = sat_add(half_tanh, FP_HALF);

    if (sig_out > FP_ONE)  sig_out = FP_ONE;
    if (sig_out < FP_ZERO) sig_out = FP_ZERO;

    return sig_out;
}
