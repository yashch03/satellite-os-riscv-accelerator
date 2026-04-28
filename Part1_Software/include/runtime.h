#ifndef RUNTIME_H
#define RUNTIME_H

#include <stdint.h>

/* ============================================================
 * ABSTRACT CPU / POWER MODEL  (32-bit MIPS-like RISC, no FPU)
 * 32-bit MIPS-like RISC, 5-stage pipeline, no FPU
 * ============================================================ */

/* --- Cycle costs per instruction type --- */
#define CYCLES_ALU          1   /* ADD, SUB, AND, OR, XOR, shift */
#define CYCLES_BRANCH       2   /* BEQ/BNE: 1 + 1 taken-penalty  */
#define CYCLES_LOAD         4   /* 1 + 3 off-chip penalty         */
#define CYCLES_STORE        4
#define CYCLES_MULTIPLY     3
#define CYCLES_FAST_MEM     1   /* 4 KB scratchpad – no penalty   */

/* --- PCPI ML-accelerator cycle costs (Part1 <-> Part2 integration) ---
 * Mirrors Part2_Hardware/vivado_utilization.txt's measured latency
 * table for pcpi_activations.v. Charged when T2 calls ml_activations.c
 * (see tasks.c task_t2_collision_risk) so the resource report reflects
 * what issuing the real custom instruction would cost, not what it
 * costs to run the software CORDIC model on the host. */
#define CYCLES_PCPI_RELU     2   /* RTL: 1-2 cycles  */
#define CYCLES_PCPI_LRELU    2   /* RTL: 1-2 cycles  */
#define CYCLES_PCPI_SIGM    25   /* RTL: 23-25 cycles */
#define CYCLES_PCPI_TANH    25   /* RTL: 23-25 cycles */

/* --- Approximate cycle budgets per task (conservative) --- */
#define CYCLES_T1_ORBIT     1800    /* propagation + kepler solve     */
#define CYCLES_T2_RISK      2200    /* per debris object * N_debris   */
#define CYCLES_T3_MANEUVER  2000    /* 4-candidate lookahead search   */
#define CYCLES_T4_TELEMETRY 500
#define CYCLES_T6_TX        400

/* Decide-window budget: T2 + T3 per 10-s window (per-invocation) */
#define CYCLES_MAX_WINDOW   50000   /* generous for N_debris=6 */

/* --- Energy model (per millisecond of wall-clock sim time) --- */
/* Active  : 20 mW  = 0.020 mJ/ms  stored as x10000 → 200 units/ms  */
/* Sleep   : 0.5 mW = 0.0005 mJ/ms stored as x10000 → 5   units/ms  */
/* Radio   : +50 mW = 0.050 mJ/ms  stored as x10000 → 500 units/ms  */
#define ENERGY_ACTIVE_PER_MS   200
#define ENERGY_SLEEP_PER_MS    5
#define ENERGY_RADIO_PER_MS    500  /* additional, on top of active   */

/* --- Runtime state --- */
typedef struct {
    uint64_t total_cycles;
    uint64_t active_cycles;
    uint64_t sleep_cycles;
    uint64_t radio_cycles;
    /* per-task cycle counters */
    uint64_t task_orbit_cycles;
    uint64_t task_risk_cycles;
    uint64_t task_maneuver_cycles;
    uint64_t task_telemetry_cycles;
    uint64_t task_tx_cycles;
    /* PCPI ML-accelerator calls issued from T2 (Part1 <-> Part2 integration) */
    uint64_t task_ml_accel_cycles;
    uint32_t ml_accel_calls;
    /* energy (internal units: mJ x 10000) */
    uint64_t energy_consumed;
    uint64_t energy_budget;
    /* timing */
    uint32_t overrun_count;
} Runtime;

extern Runtime g_runtime;

void runtime_init(uint64_t budget_mj_x10000);
void runtime_tick_active(uint32_t ms, uint64_t *task_counter, uint32_t task_cycles);
void runtime_tick_sleep(uint32_t ms);
void runtime_tick_radio(uint32_t ms);
void runtime_print_summary(uint32_t sim_end_ms);

/* Macro: charge a known instruction mix to a task counter */
#define CHARGE_CYCLES(task_ctr, n) do { \
    *(task_ctr) += (n);                 \
    g_runtime.active_cycles += (n);     \
    g_runtime.total_cycles  += (n);     \
} while(0)

/* Macro: charge a PCPI accelerator call — also tallies call count so
 * the resource report can show total calls issued to Part 2's ISA. */
#define CHARGE_PCPI_CALL(n) do {                  \
    g_runtime.task_ml_accel_cycles += (n);        \
    g_runtime.active_cycles        += (n);        \
    g_runtime.total_cycles         += (n);         \
    g_runtime.ml_accel_calls++;                    \
} while(0)

#endif /* RUNTIME_H */
