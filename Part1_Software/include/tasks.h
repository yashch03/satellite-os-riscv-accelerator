#ifndef TASKS_H
#define TASKS_H

#include <stdint.h>
#include "physics.h"

/* ============================================================
 * TASK CONTROL BLOCK  (per problem-spec: TCB with state,
 * priority, next release time, stack pointer)
 * ============================================================ */
typedef enum {
    TASK_READY     = 0,
    TASK_WAITING   = 1,   /* periodic: waiting for next release */
    TASK_SUSPENDED = 2,   /* aperiodic: not yet triggered        */
    TASK_RUNNING   = 3
} TaskState;

typedef struct {
    uint8_t     id;
    const char *name;
    void      (*func)(void);
    uint32_t    period_ms;      /* 0 = aperiodic                  */
    uint32_t    next_release_ms;
    uint8_t     priority;       /* lower number = higher priority */
    TaskState   state;
    uint64_t   *cycle_counter;  /* points into g_runtime          */
} TCB;

/* --- Risk classification (three-tier as spec requires) --- */
typedef enum {
    RISK_SAFE      = 0,
    RISK_WATCH     = 1,
    RISK_HIGH_RISK = 2
} RiskLevel;

/* --- Per-debris risk record --- */
typedef struct {
    uint32_t debris_id;
    RiskLevel level;
    int32_t   proximity;    /* computed metric                   */
    int32_t   dr_m;         /* radial separation (m)             */
    int32_t   dtheta_mdeg;  /* angular separation (millidegrees) */
    q16_t     confidence_q16; /* PCPI SIGM_APPROX-derived continuous
                                * risk confidence, Q16.16 in [0,1] —
                                * see task_t2_collision_risk() */
} RiskRecord;

/* --- Maneuver candidate --- */
typedef struct {
    int32_t delta_v_cms;    /* cm/s tangential */
    int32_t delta_r_m;      /* meter radial    */
    int32_t predicted_prox; /* lower is better */
    uint8_t executed;
} ManeuverCandidate;

/* --- Telemetry packet (packed, CRC-protected) --- */
#pragma pack(push, 1)
typedef struct {
    uint32_t timestamp_ms;
    int32_t  pos_r_m;           /* polar radius in metres        */
    int32_t  pos_theta_mdeg;    /* angle in millidegrees         */
    uint8_t  high_risk_count;
    uint8_t  high_risk_ids[8];  /* up to 8 HIGH-RISK IDs         */
    int32_t  planned_dv;        /* cm/s                          */
    int32_t  planned_dr;        /* m                             */
    uint32_t cpu_util_pct_x100; /* e.g. 1030 = 10.30 %          */
    uint32_t energy_mj_x100;    /* mJ * 100                      */
    uint16_t crc16;
} TelemetryPacket;
#pragma pack(pop)

/* --- Ring buffer for telemetry (16 slots) --- */
#define TELEM_RING_SIZE 16
typedef struct {
    TelemetryPacket buf[TELEM_RING_SIZE];
    uint8_t head, tail, count;
} TelemRing;

/* ---- Public API ---- */
void tasks_init(void);

/* Individual task functions */
void task_t1_orbit_prop(void);
void task_t2_collision_risk(void);
void task_t3_maneuver(void);
void task_t4_telemetry(void);
void task_t5_idle(void);
void task_t6_transmit(void);

/* OS services */
void os_wake_task(uint8_t task_id);
void os_scheduler_run(void);

/* Accessors used by tasks */
RiskRecord *get_risk_records(int *out_count);
ManeuverCandidate *get_planned_maneuver(void);

uint16_t crc16_ccitt(const uint8_t *data, uint32_t len);

#endif /* TASKS_H */
