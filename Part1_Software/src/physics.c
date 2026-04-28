/* ============================================================
 * physics.c  — Orbital mechanics engine (Q16.16, no FPU)
 *
 * KEY DESIGN:
 *   - Keplerian elements (YOUR strong physics) kept intact
 *   - Polar coordinate output (as REQUIRED by problem spec)
 *   - Proximity metric: dr + dtheta/200  (Vignesh's insight:
 *     balances units so ~1 mdeg ≈ 5 m at LEO)
 *   - 4-candidate maneuver predictor added for T3 lookahead
 * ============================================================ */
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "physics.h"

/* ---- Global state ---- */
SatState    g_sat;
DebrisEntry g_debris[MAX_DEBRIS];
int         g_debris_count = 0;

/* ============================================================
 * 1. FIXED-POINT TRIGONOMETRY  (Bhaskara I approximation)
 *    Max error ~0.17 %  — well within satellite navigation needs
 * ============================================================ */
q16_t q16_sin(q16_t x) {
    /* Normalise to [-π, π] */
    while (x >  Q16_PI)  x = Q16_SUB(x, Q16_TWO_PI);
    while (x < -Q16_PI)  x = Q16_ADD(x, Q16_TWO_PI);

    q16_t abs_x       = Q16_ABS(x);
    q16_t pi_minus    = Q16_SUB(Q16_PI, abs_x);
    /* numerator:   16 * x * (π - |x|) */
    q16_t num         = Q16_MUL(FLOAT_TO_Q16(16.0f), Q16_MUL(x, pi_minus));
    /* denominator: 5π² - 4|x|(π-|x|) */
    q16_t pi_sq       = Q16_MUL(Q16_PI, Q16_PI);
    q16_t term1       = Q16_MUL(FLOAT_TO_Q16(5.0f), pi_sq);
    q16_t term2       = Q16_MUL(FLOAT_TO_Q16(4.0f), Q16_MUL(abs_x, pi_minus));
    q16_t den         = Q16_SUB(term1, term2);

    if (den == 0) return Q16_ZERO;
    return Q16_DIV(num, den);
}

q16_t q16_cos(q16_t x) {
    return q16_sin(Q16_ADD(x, Q16_HALF_PI));
}

/* ============================================================
 * 2. KEPLER EQUATION SOLVER  (Newton-Raphson, 5 iterations)
 *    Solves E - e*sin(E) = M  for eccentric anomaly E
 * ============================================================ */
q16_t solve_kepler(q16_t M, q16_t e) {
    q16_t E = M;   /* initial guess */
    for (int i = 0; i < 5; i++) {
        q16_t sinE    = q16_sin(E);
        q16_t cosE    = q16_cos(E);
        q16_t f_E     = Q16_SUB(Q16_SUB(E, Q16_MUL(e, sinE)), M);
        q16_t fp_E    = Q16_SUB(Q16_ONE, Q16_MUL(e, cosE));
        if (fp_E == 0) break;
        E = Q16_SUB(E, Q16_DIV(f_E, fp_E));
    }
    return E;
}

/* ============================================================
 * 3. SATELLITE PROPAGATION
 *    Updates Keplerian M, solves Kepler, derives polar coords
 * ============================================================ */
void physics_propagate_sat(uint32_t dt_ms) {
    /* dt in seconds as Q16 */
    q16_t dt_s = Q16_DIV(INT_TO_Q16((int32_t)dt_ms), INT_TO_Q16(1000));

    /* Advance mean anomaly */
    g_sat.M = Q16_ADD(g_sat.M, Q16_MUL(g_sat.n, dt_s));
    while (g_sat.M >  Q16_TWO_PI) g_sat.M = Q16_SUB(g_sat.M, Q16_TWO_PI);
    while (g_sat.M < Q16_ZERO)    g_sat.M = Q16_ADD(g_sat.M, Q16_TWO_PI);

    /* Solve Kepler → eccentric anomaly E */
    q16_t E    = solve_kepler(g_sat.M, g_sat.e);
    q16_t cosE = q16_cos(E);
    q16_t sinE = q16_sin(E);

    /* ----- RADIUS: r = a*(1 - e*cos(E)) -----
     * This is exact for an ellipse and avoids squaring large Q16 values
     * (which would overflow int32 for a ≈ 6771 km in Q16 format). */
    q16_t one_minus_ecosE = Q16_SUB(Q16_ONE, Q16_MUL(g_sat.e, cosE));
    q16_t r_km_q16        = Q16_MUL(g_sat.a, one_minus_ecosE);
    /* r_km_q16 is km in Q16.16; convert to metres */
    g_sat.r_m = (int32_t)((q16_wide_t)r_km_q16 * 1000LL >> 16);

    /* ----- ANGLE: atan2(y, x) in millidegrees -----
     * x = a*(cos(E) - e),  y ≈ a*sin(E)  (valid for small eccentricity) */
    q16_t x_km = Q16_MUL(g_sat.a, Q16_SUB(cosE, g_sat.e));
    q16_t y_km = Q16_MUL(g_sat.a, sinE);

    if (x_km != 0 || y_km != 0) {
        q16_t ax = Q16_ABS(x_km);
        q16_t ay = Q16_ABS(y_km);
        q16_t atan_val;
        if (ax >= ay) {
            /* |slope| ≤ 1: atan(t) ≈ (π/4)*t */
            q16_t ratio = Q16_DIV(ay, ax);
            atan_val = Q16_MUL(Q16_DIV(Q16_PI, FLOAT_TO_Q16(4.0f)), ratio);
        } else {
            /* |slope| > 1: atan(t) = π/2 - atan(1/t) */
            q16_t ratio = Q16_DIV(ax, ay);
            atan_val = Q16_SUB(Q16_HALF_PI,
                               Q16_MUL(Q16_DIV(Q16_PI, FLOAT_TO_Q16(4.0f)), ratio));
        }
        /* Quadrant correction → result in [0, 2π) */
        if      (x_km >= 0 && y_km >= 0) { /* Q1 — no change */ }
        else if (x_km <  0 && y_km >= 0) atan_val = Q16_SUB(Q16_PI,     atan_val); /* Q2 */
        else if (x_km <  0 && y_km <  0) atan_val = Q16_ADD(Q16_PI,     atan_val); /* Q3 */
        else                              atan_val = Q16_SUB(Q16_TWO_PI, atan_val); /* Q4 */

        /* radians → millidegrees */
        g_sat.theta_mdeg = (int32_t)((q16_wide_t)atan_val * 180000LL /
                                     (q16_wide_t)Q16_PI >> 16);
    }
    while (g_sat.theta_mdeg <       0) g_sat.theta_mdeg += 360000;
    while (g_sat.theta_mdeg >= 360000) g_sat.theta_mdeg -= 360000;

    /* Update angular velocity (for reporting) */
    g_sat.omega_mdegps = (int32_t)((q16_wide_t)g_sat.n * 180000LL /
                                    (q16_wide_t)Q16_PI >> 16);
}

/* ============================================================
 * 4. DEBRIS PROPAGATION  (linear interpolation, as spec says)
 *    Simple: r += vr*dt,  theta += vt/r * dt
 * ============================================================ */
void physics_propagate_debris(uint32_t dt_ms) {
    for (int i = 0; i < g_debris_count; i++) {
        DebrisEntry *d = &g_debris[i];
        if (!d->active) continue;

        /* radial drift: vr in cm/s → convert to m/ms */
        d->r_m     += (int32_t)((int64_t)d->vr_cms * (int32_t)dt_ms / 100000);

        /* tangential drift: omega = vt / r  (rad/s → mdeg/s) */
        /* omega_mdegps = (vt_cms / r_m) * (180000/π) / 100  */
        /* Avoid division if r is too small */
        if (d->r_m > 0) {
            int64_t omega_num = (int64_t)d->vt_cms * 180000LL;
            int64_t omega_den = (int64_t)d->r_m * 100LL;   /* cm→m factor */
            int32_t omega_mdegps = (int32_t)(omega_num / omega_den);
            d->theta_mdeg += (int32_t)((int64_t)omega_mdegps * (int32_t)dt_ms / 1000);
        }

        /* Keep in [0, 360000) */
        while (d->theta_mdeg <       0) d->theta_mdeg += 360000;
        while (d->theta_mdeg >= 360000) d->theta_mdeg -= 360000;
    }
}

/* ============================================================
 * 5. PROXIMITY METRIC  (Vignesh's formula, size-unscaled)
 *    proximity = |Δr| + |Δθ| / 200
 *    (~1 mdeg ≈ 5 m at LEO radius of ~6.7M m)
 * ============================================================ */
int32_t physics_proximity(const SatState *sat, const DebrisEntry *d) {
    int32_t dr = sat->r_m - d->r_m;
    if (dr < 0) dr = -dr;

    int32_t dth = sat->theta_mdeg - d->theta_mdeg;
    if (dth < 0) dth = -dth;
    /* Wrap to shortest angular path */
    if (dth > 180000) dth = 360000 - dth;

    return dr + dth / 200;
}

/* ============================================================
 * 6. MANEUVER APPLICATION  (updates satellite orbital state)
 * ============================================================ */
void physics_apply_maneuver(int32_t dv_cms, int32_t dr_m) {
    /* Apply radial offset directly */
    g_sat.r_m += dr_m;

    /* Tangential ΔV → orbital radius change via vis-viva:
     * Δa ≈ (2a/v) * Δv  — simplified for circular orbit
     * v ≈ sqrt(μ/r) ≈ 7784 m/s at LEO
     * We store change in km for Keplerian 'a': */
    int32_t delta_a_m = (int32_t)((int64_t)dv_cms * 2LL * g_sat.r_m / 778400LL);
    /* Convert m → km → Q16 */
    q16_t delta_a_q16 = FLOAT_TO_Q16((float)delta_a_m / 1000.0f);
    g_sat.a = Q16_ADD(g_sat.a, delta_a_q16);
}

/* ============================================================
 * 7. MANEUVER PREDICTOR  (copy-propagate for T3 candidate eval)
 *    Returns predicted proximity after lookahead_ms
 * ============================================================ */
int32_t physics_predict_proximity(const SatState *sat,
                                   const DebrisEntry *d_orig,
                                   int32_t dv_cms, int32_t dr_m,
                                   uint32_t lookahead_ms) {
    /* Work on local copies – no global state modified */
    SatState    tmp_sat  = *sat;
    DebrisEntry tmp_d    = *d_orig;

    /* Apply maneuver to temp sat */
    tmp_sat.r_m    += dr_m;
    int32_t delta_a_m = (int32_t)((int64_t)dv_cms * 2LL * tmp_sat.r_m / 778400LL);
    q16_t delta_a_q16 = FLOAT_TO_Q16((float)delta_a_m / 1000.0f);
    tmp_sat.a = Q16_ADD(tmp_sat.a, delta_a_q16);

    /* Propagate sat one step */
    {
        q16_t dt_s = Q16_DIV(INT_TO_Q16((int32_t)lookahead_ms), INT_TO_Q16(1000));
        tmp_sat.M  = Q16_ADD(tmp_sat.M, Q16_MUL(tmp_sat.n, dt_s));
        while (tmp_sat.M > Q16_TWO_PI) tmp_sat.M = Q16_SUB(tmp_sat.M, Q16_TWO_PI);
        q16_t E2    = solve_kepler(tmp_sat.M, tmp_sat.e);
        q16_t cosE2 = q16_cos(E2);
        q16_t sinE2 = q16_sin(E2);
        /* r = a*(1 - e*cos(E)) */
        q16_t r_q16 = Q16_MUL(tmp_sat.a,
                               Q16_SUB(Q16_ONE, Q16_MUL(tmp_sat.e, cosE2)));
        tmp_sat.r_m = (int32_t)((q16_wide_t)r_q16 * 1000LL >> 16);
        /* angle */
        q16_t x2 = Q16_MUL(tmp_sat.a, Q16_SUB(cosE2, tmp_sat.e));
        q16_t y2 = Q16_MUL(tmp_sat.a, sinE2);
        if (x2 != 0 || y2 != 0) {
            q16_t ax2 = Q16_ABS(x2), ay2 = Q16_ABS(y2);
            q16_t av;
            if (ax2 >= ay2) {
                av = Q16_MUL(Q16_DIV(Q16_PI, FLOAT_TO_Q16(4.0f)), Q16_DIV(ay2, ax2));
            } else {
                av = Q16_SUB(Q16_HALF_PI,
                             Q16_MUL(Q16_DIV(Q16_PI, FLOAT_TO_Q16(4.0f)), Q16_DIV(ax2, ay2)));
            }
            if      (x2 >= 0 && y2 >= 0) { }
            else if (x2 <  0 && y2 >= 0) av = Q16_SUB(Q16_PI,     av);
            else if (x2 <  0 && y2 <  0) av = Q16_ADD(Q16_PI,     av);
            else                          av = Q16_SUB(Q16_TWO_PI, av);
            tmp_sat.theta_mdeg = (int32_t)((q16_wide_t)av * 180000LL / (q16_wide_t)Q16_PI >> 16);
        }
        while (tmp_sat.theta_mdeg <       0) tmp_sat.theta_mdeg += 360000;
        while (tmp_sat.theta_mdeg >= 360000) tmp_sat.theta_mdeg -= 360000;
    }

    /* Propagate debris one step */
    {
        tmp_d.r_m     += (int32_t)((int64_t)tmp_d.vr_cms * (int32_t)lookahead_ms / 100000);
        if (tmp_d.r_m > 0) {
            int64_t om = (int64_t)tmp_d.vt_cms * 180000LL /
                         ((int64_t)tmp_d.r_m * 100LL);
            tmp_d.theta_mdeg += (int32_t)(om * (int32_t)lookahead_ms / 1000);
        }
        while (tmp_d.theta_mdeg <       0) tmp_d.theta_mdeg += 360000;
        while (tmp_d.theta_mdeg >= 360000) tmp_d.theta_mdeg -= 360000;
    }

    return physics_proximity(&tmp_sat, &tmp_d);
}
