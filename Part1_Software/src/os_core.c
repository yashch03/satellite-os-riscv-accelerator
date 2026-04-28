/* ============================================================
 * os_core.c  — Minimal RTOS scheduler
 *
 * Implements:
 *   - Task Control Blocks (TCBs) with state, priority,
 *     next_release_ms  (as required by problem spec)
 *   - Rate Monotonic priority assignment (shorter period →
 *     higher priority)
 *   - Preemptive-style simulation: at each 1-ms tick pick
 *     the highest-priority READY task
 *   - Aperiodic T3 triggered by T2 via os_wake_task()
 *   - T5 (idle/sleep) runs when nothing else is READY
 *   - Per-window cycle overrun detection
 *   - MISSION RESOURCE SUMMARY printed at end
 * ============================================================ */
#include <stdio.h>
#include "tasks.h"
#include "runtime.h"
#include "scenario.h"

volatile uint32_t g_system_time_ms = 0;

/* ---- Task table (Rate Monotonic: lower period → lower number = higher prio) ---- */
#define NUM_TASKS 6
static TCB s_tasks[NUM_TASKS] = {
    /* id  name           func                period    next_rel prio  state          cycle_ptr */
    { 1, "T1-ORBIT",    task_t1_orbit_prop,   5000,  0,   1, TASK_READY,     NULL },
    { 2, "T2-RISK",     task_t2_collision_risk,10000, 0,   2, TASK_READY,     NULL },
    { 4, "T4-TELEM",    task_t4_telemetry,    20000,  0,   3, TASK_READY,     NULL },
    { 6, "T6-TX",       task_t6_transmit,     60000,  0,   4, TASK_READY,     NULL },
    { 3, "T3-MANEUVER", task_t3_maneuver,         0,  0,   0, TASK_SUSPENDED, NULL },  /* aperiodic */
    { 5, "T5-IDLE",     task_t5_idle,             0,  0, 255, TASK_READY,     NULL },  /* lowest */
};

void tasks_init(void) {
    /* Wire cycle counters into runtime */
    s_tasks[0].cycle_counter = &g_runtime.task_orbit_cycles;
    s_tasks[1].cycle_counter = &g_runtime.task_risk_cycles;
    s_tasks[2].cycle_counter = &g_runtime.task_telemetry_cycles;
    s_tasks[3].cycle_counter = &g_runtime.task_tx_cycles;
    s_tasks[4].cycle_counter = &g_runtime.task_maneuver_cycles;
    s_tasks[5].cycle_counter = NULL; /* idle has no dedicated counter */
}

/* Wake an aperiodic task (called from T2, not from physics) */
void os_wake_task(uint8_t task_id) {
    for (int i = 0; i < NUM_TASKS; i++) {
        if (s_tasks[i].id == task_id) {
            s_tasks[i].state = TASK_READY;
            return;
        }
    }
}

/* ============================================================
 * MAIN SCHEDULER LOOP
 * Runs until g_system_time_ms >= horizon_ms.
 * Advances time in 1-ms increments.
 * ============================================================ */
void os_scheduler_run(void) {
    uint32_t horizon = g_sim_params.horizon_ms;
    if (horizon == 0) horizon = 120000; /* fallback: 2 minutes */

    runtime_init(g_sim_params.energy_budget_mj_x100);

    printf("[SCENARIO-PARAMETERS]\n");
    scenario_print_params();
    printf("\n");

    while (g_system_time_ms < horizon) {

        /* --- Release periodic tasks whose time has come --- */
        for (int i = 0; i < NUM_TASKS; i++) {
            TCB *t = &s_tasks[i];
            if (t->period_ms > 0 &&
                t->state == TASK_WAITING &&
                g_system_time_ms >= t->next_release_ms) {
                t->state = TASK_READY;
            }
        }

        /* --- Find highest-priority READY task --- */
        int best = -1;
        for (int i = 0; i < NUM_TASKS; i++) {
            if (s_tasks[i].state != TASK_READY) continue;
            if (s_tasks[i].id == 5) continue; /* skip idle unless nobody else */
            if (best < 0 || s_tasks[i].priority < s_tasks[best].priority)
                best = i;
        }

        /* If no real task ready, run idle */
        if (best < 0) {
            for (int i = 0; i < NUM_TASKS; i++) {
                if (s_tasks[i].id == 5 && s_tasks[i].state == TASK_READY) {
                    best = i;
                    break;
                }
            }
        }

        if (best >= 0) {
            TCB *t = &s_tasks[best];
            t->state = TASK_RUNNING;

            t->func(); /* execute task */

            /* After execution: periodic → WAITING, aperiodic → SUSPENDED */
            if (t->period_ms > 0) {
                t->state           = TASK_WAITING;
                t->next_release_ms = g_system_time_ms + t->period_ms;
            } else if (t->id == 5) {
                t->state = TASK_READY; /* idle is always ready */
            } else {
                t->state = TASK_SUSPENDED; /* T3 sleeps until next trigger */
            }
        }

        g_system_time_ms += 1000; /* advance 1-s simulation tick */
    }

    /* ---- End-of-mission summary ---- */
    printf("\n");
    printf("[TELEMETRY-REPORT] timestamp=%u_ms (FINAL)\n", g_system_time_ms);
    printf("  [satellite-state] r_m=%d theta_mdeg=%d\n",
           g_sat.r_m, g_sat.theta_mdeg);
    runtime_print_summary(g_system_time_ms);
}
