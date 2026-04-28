/* ============================================================
 * runtime.c  — CPU cycle counting and energy model
 *
 * Models the abstract 32-bit MIPS-like CPU specified in the
 * problem statement:
 *   Active  : 20 mW
 *   Sleep   : 0.5 mW
 *   Radio   : +50 mW (incremental)
 * Energy tracked as integer units (mJ × 10000) to avoid FPU.
 * ============================================================ */
#include <stdio.h>
#include "runtime.h"

Runtime g_runtime = {0};

void runtime_init(uint64_t budget_mj_x10000) {
    g_runtime.energy_budget = budget_mj_x10000;
}

/* Call at the START of an active task period.
 * ms          = simulated ms that this task occupies
 * task_counter = pointer to the per-task cycle counter
 * task_cycles  = estimated cycles for this task invocation
 */
void runtime_tick_active(uint32_t ms, uint64_t *task_counter, uint32_t task_cycles) {
    *task_counter           += task_cycles;
    g_runtime.active_cycles += task_cycles;
    g_runtime.total_cycles  += task_cycles;
    /* energy: active_ms * ENERGY_ACTIVE_PER_MS */
    g_runtime.energy_consumed += (uint64_t)ms * ENERGY_ACTIVE_PER_MS;
}

void runtime_tick_sleep(uint32_t ms) {
    uint32_t sleep_cycles = ms;          /* 1 cycle/ms in sleep */
    g_runtime.sleep_cycles  += sleep_cycles;
    g_runtime.total_cycles  += sleep_cycles;
    g_runtime.energy_consumed += (uint64_t)ms * ENERGY_SLEEP_PER_MS;
}

void runtime_tick_radio(uint32_t ms) {
    /* Radio is incremental on top of an active period */
    g_runtime.radio_cycles    += ms;
    g_runtime.energy_consumed += (uint64_t)ms * ENERGY_RADIO_PER_MS;
}

void runtime_print_summary(uint32_t sim_end_ms) {
    (void)sim_end_ms;
    uint64_t total_work = g_runtime.active_cycles + g_runtime.sleep_cycles;
    uint32_t util_pct_x100 = 0;
    if (total_work > 0)
        util_pct_x100 = (uint32_t)(g_runtime.active_cycles * 10000ULL / total_work);

    float energy_mj = (float)g_runtime.energy_consumed / 10000.0f;
    float budget_mj = (float)g_runtime.energy_budget    / 10000.0f;

    printf("\n");
    printf("==================================================\n");
    printf("           FINAL RESOURCE REPORT\n");
    printf("==================================================\n");
    printf("[CPU-UTILIZATION]\n");
    printf("  cpu_utilization_pct=%u.%02u\n",
           util_pct_x100 / 100, util_pct_x100 % 100);
    printf("  active_cycles=%llu\n",  (unsigned long long)g_runtime.active_cycles);
    printf("  sleep_cycles=%llu\n",   (unsigned long long)g_runtime.sleep_cycles);
    printf("  radio_cycles=%llu\n",   (unsigned long long)g_runtime.radio_cycles);
    printf("  total_cycles=%llu\n",   (unsigned long long)g_runtime.total_cycles);
    printf("\n");
    printf("[PER-TASK-CYCLES]\n");
    printf("  task_orbit_cycles=%llu\n",    (unsigned long long)g_runtime.task_orbit_cycles);
    printf("  task_risk_cycles=%llu\n",     (unsigned long long)g_runtime.task_risk_cycles);
    printf("  task_maneuver_cycles=%llu\n", (unsigned long long)g_runtime.task_maneuver_cycles);
    printf("  task_telemetry_cycles=%llu\n",(unsigned long long)g_runtime.task_telemetry_cycles);
    printf("  task_tx_cycles=%llu\n",       (unsigned long long)g_runtime.task_tx_cycles);
    printf("\n");
    printf("[PCPI-ML-ACCELERATOR]\n");
    printf("  ml_accel_calls=%u\n",             g_runtime.ml_accel_calls);
    printf("  ml_accel_cycles=%llu\n",          (unsigned long long)g_runtime.task_ml_accel_cycles);
    printf("[ENERGY-BUDGET]\n");
    printf("  estimated_energy_mj=%.4f\n",   energy_mj);
    printf("  budget_mj=%.4f\n",             budget_mj);
    printf("  remaining_energy_mj=%.4f\n",   budget_mj - energy_mj);
    printf("  battery_status=%s\n",
           energy_mj <= budget_mj ? "HEALTHY" : "EXCEEDED");
    printf("\n");
    printf("[OVERRUNS]\n");
    printf("  cycle_overrun_events=%u\n", g_runtime.overrun_count);
    printf("==================================================\n");
}
