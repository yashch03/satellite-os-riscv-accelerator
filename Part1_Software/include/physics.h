#ifndef PHYSICS_H
#define PHYSICS_H

#include <stdint.h>

/* ============================================================
 * Q16.16 FIXED-POINT ARITHMETIC  (no FPU – as required)
 * Upper 16 bits = integer part, lower 16 bits = fractional
 * ============================================================ */
typedef int32_t  q16_t;
typedef int64_t  q16_wide_t;

#define FLOAT_TO_Q16(f)   ((q16_t)((f) * 65536.0f))
#define Q16_TO_FLOAT(q)   ((float)(q)  / 65536.0f)
#define INT_TO_Q16(i)     ((q16_t)((i) << 16))

#define Q16_ADD(a, b)     ((a) + (b))
#define Q16_SUB(a, b)     ((a) - (b))
#define Q16_MUL(a, b)     ((q16_t)(((q16_wide_t)(a) * (b)) >> 16))
#define Q16_DIV(a, b)     ((q16_t)((((q16_wide_t)(a)) << 16) / (b)))
#define Q16_ABS(a)        ((a) < 0 ? -(a) : (a))

/* Common constants */
#define Q16_PI       FLOAT_TO_Q16(3.14159265f)
#define Q16_TWO_PI   FLOAT_TO_Q16(6.28318530f)
#define Q16_HALF_PI  FLOAT_TO_Q16(1.57079632f)
#define Q16_ONE      FLOAT_TO_Q16(1.0f)
#define Q16_ZERO     ((q16_t)0)

/* Maximum debris objects handled simultaneously */
#define MAX_DEBRIS   64

/* ============================================================
 * SATELLITE STATE  (polar coordinates, per spec)
 * r  = orbital radius (metres) in Q16
 * th = angular position (millidegrees, integer)
 * om = angular velocity (millidegrees/s, Q16)
 * ============================================================ */
typedef struct {
    uint16_t id;
    /* Keplerian elements (your strong physics) */
    q16_t a;   /* semi-major axis, km     */
    q16_t e;   /* eccentricity            */
    q16_t n;   /* mean motion, rad/s      */
    q16_t M;   /* mean anomaly, rad       */
    /* Polar coords derived each propagation step */
    int32_t r_m;          /* radius in metres        */
    int32_t theta_mdeg;   /* angle in millidegrees   */
    int32_t omega_mdegps; /* angular vel mdeg/s      */
} SatState;

/* ============================================================
 * DEBRIS CATALOG ENTRY (polar coords as required by spec)
 * ============================================================ */
typedef struct {
    uint32_t id;
    int32_t  r_m;           /* polar radius (m)         */
    int32_t  theta_mdeg;    /* polar angle (mdeg)       */
    int32_t  vr_cms;        /* radial velocity (cm/s)   */
    int32_t  vt_cms;        /* tangential vel (cm/s)    */
    int32_t  size_cm;       /* size for risk thresholds */
    uint8_t  active;        /* 1 = in catalog           */
} DebrisEntry;

/* ============================================================
 * RISK THRESHOLDS  (size-scaled, per problem spec)
 * HIGH-RISK : proximity < 100 * size_cm
 * WATCH     : proximity < 1000 * size_cm
 * SAFE      : otherwise
 * ============================================================ */
#define HIGH_RISK_MULT   100
#define WATCH_MULT       1000

/* ============================================================
 * TRIG FUNCTIONS (flight-grade, Q16.16, no FPU)
 * Using Bhaskara I approximation – same as your original
 * ============================================================ */
q16_t q16_sin(q16_t x);
q16_t q16_cos(q16_t x);
q16_t solve_kepler(q16_t M, q16_t e);

/* ============================================================
 * PUBLIC PHYSICS STATE (globals accessed by tasks)
 * ============================================================ */
extern SatState    g_sat;
extern DebrisEntry g_debris[MAX_DEBRIS];
extern int         g_debris_count;

/* Update sat polar coords from Keplerian elements */
void physics_propagate_sat(uint32_t dt_ms);

/* Update debris positions using linear interpolation */
void physics_propagate_debris(uint32_t dt_ms);

/* Compute proximity metric between sat and one debris */
int32_t physics_proximity(const SatState *sat, const DebrisEntry *d);

/* Apply a maneuver delta to satellite state */
void physics_apply_maneuver(int32_t dv_cms, int32_t dr_m);

/* Predict proximity after a small maneuver (for T3 lookahead) */
int32_t physics_predict_proximity(const SatState *sat,
                                   const DebrisEntry *d,
                                   int32_t dv_cms, int32_t dr_m,
                                   uint32_t lookahead_ms);

#endif /* PHYSICS_H */
