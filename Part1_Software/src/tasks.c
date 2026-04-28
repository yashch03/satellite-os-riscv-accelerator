/* ============================================================
 * tasks.c  — All 6 mission tasks (T1–T6)
 *
 * MERGED DESIGN:
 *   T1: Your Keplerian physics (kept intact)
 *   T2: Vignesh's 3-tier risk system (HIGH-RISK/WATCH/SAFE)
 *       with size-scaled thresholds
 *   T3: Vignesh's 4-candidate lookahead search (ΔV × Δr grid)
 *       using YOUR Keplerian predictor
 *   T4: Your packed-struct + ring-buffer + CRC-16 telemetry
 *   T5: Idle / sleep (as required by spec)
 *   T6: Your framed TX downlink window
 * ============================================================ */
#include <stdio.h>
#include <string.h>
#include "tasks.h"
#include "physics.h"
#include "runtime.h"
#include "ml_activations.h"
#include "scenario.h"

/* ---- Shared task state ---- */
static RiskRecord       s_risk[MAX_DEBRIS];
static int              s_risk_count      = 0;
static ManeuverCandidate s_planned        = {0, 0, 0, 0};
static uint8_t          s_collision_alert = 0;   /* set by T2, cleared by T4 */
static TelemRing        s_telem           = {{{0}}, 0, 0, 0};

extern volatile uint32_t g_system_time_ms;

/* ============================================================
 * CRC-16/CCITT  (same as your original)
 * ============================================================ */
uint16_t crc16_ccitt(const uint8_t *data, uint32_t len) {
    uint16_t crc = 0xFFFF;
    for (uint32_t i = 0; i < len; i++) {
        crc ^= (uint16_t)data[i] << 8;
        for (uint8_t j = 0; j < 8; j++)
            crc = (crc & 0x8000) ? (crc << 1) ^ 0x1021 : (crc << 1);
    }
    return crc;
}

/* ---- Ring buffer helpers ---- */
static void telem_push(TelemetryPacket pkt) {
    s_telem.buf[s_telem.head] = pkt;
    s_telem.head = (s_telem.head + 1) % TELEM_RING_SIZE;
    if (s_telem.count < TELEM_RING_SIZE) s_telem.count++;
    else s_telem.tail = (s_telem.tail + 1) % TELEM_RING_SIZE;
}

static int telem_pop(TelemetryPacket *pkt) {
    if (s_telem.count == 0) return 0;
    *pkt = s_telem.buf[s_telem.tail];
    s_telem.tail = (s_telem.tail + 1) % TELEM_RING_SIZE;
    s_telem.count--;
    return 1;
}

/* ============================================================
 * T1: ORBIT PROPAGATION  (every 5 s)
 *     Uses YOUR Keplerian propagator — strongest part of your
 *     original solution.
 * ============================================================ */
void task_t1_orbit_prop(void) {
    runtime_tick_active(1000, &g_runtime.task_orbit_cycles, CYCLES_T1_ORBIT);

    /* Per spec §4.1.1: "T1 ... Updates debris catalog entries when
     * new uplink messages are available." Checked every T1 invocation;
     * a no-op once all scheduled events are applied or none are due. */
    scenario_apply_due_uplinks(g_system_time_ms);

    physics_propagate_sat(5000);    /* 5-second step */
    physics_propagate_debris(5000);

    printf("[T=%05ums] T1 [PHYSICS]   | "
           "sat r=%dm θ=%d mdeg | debris_count=%d\n",
           g_system_time_ms,
           g_sat.r_m, g_sat.theta_mdeg,
           g_debris_count);
}

/* ============================================================
 * T2: COLLISION RISK EVALUATION  (every 10 s)
 *     Three-tier classification: SAFE / WATCH / HIGH-RISK
 *     Uses Vignesh's size-scaled thresholds.
 *     Triggers T3 (aperiodic) when HIGH-RISK found.
 * ============================================================ */
void task_t2_collision_risk(void) {
    runtime_tick_active(1000, &g_runtime.task_risk_cycles,
                        CYCLES_T2_RISK * (uint32_t)g_debris_count);

    /* --- Check cycle budget for this window --- */
    uint64_t window_start = g_runtime.task_risk_cycles +
                            g_runtime.task_maneuver_cycles;
    (void)window_start; /* overrun check done in scheduler */

    s_risk_count = 0;
    int high_risk_found = 0;
    int high_risk_cnt   = 0;
    int watch_cnt       = 0;
    int safe_cnt        = 0;

    printf("[T=%05ums] T2 [COLLISION-RISK-REPORT]\n", g_system_time_ms);

    for (int i = 0; i < g_debris_count; i++) {
        DebrisEntry *d = &g_debris[i];
        if (!d->active) continue;

        int32_t prox = physics_proximity(&g_sat, d);

        /* Size-scaled thresholds (from problem spec) */
        int32_t high_thresh  = (int32_t)d->size_cm * HIGH_RISK_MULT;
        int32_t watch_thresh = (int32_t)d->size_cm * WATCH_MULT;

        RiskLevel lvl;
        if      (prox < high_thresh)  { lvl = RISK_HIGH_RISK; high_risk_found = 1; high_risk_cnt++; }
        else if (prox < watch_thresh) { lvl = RISK_WATCH;     watch_cnt++; }
        else                          { lvl = RISK_SAFE;      safe_cnt++; }

        /* --- Part1 <-> Part2 integration ---
         * The hard tier boundary above stays authoritative for control
         * decisions (T3 triggering etc.). In addition, issue a call to
         * the PCPI accelerator's SIGM_APPROX instruction (via its
         * bit-exact software model, ml_activations.c) to compute a
         * continuous [0,1] risk confidence: how deep into HIGH-RISK
         * territory this object is, relative to the WATCH boundary.
         * This is what actually ties Part 1 to Part 2's ISA instead of
         * the two remaining independent proofs-of-concept.
         * Only issued for non-SAFE objects — an already-safe object
         * doesn't need a confidence score, and this keeps the
         * accelerator call count meaningful (proportional to actual
         * risk-bearing objects, not total debris tracked). */
        q16_t confidence_q16 = Q16_ZERO;
        if (lvl != RISK_SAFE && watch_thresh != 0) {
            q16_t norm_feature = Q16_DIV(INT_TO_Q16(watch_thresh - prox), INT_TO_Q16(watch_thresh));
            q16_t scaled       = Q16_MUL(norm_feature, INT_TO_Q16(3));  /* gain: spread into CORDIC's useful domain */
            confidence_q16     = ml_sigm_approx(scaled);
            CHARGE_PCPI_CALL(CYCLES_PCPI_SIGM);
        }

        /* Compute dr and dtheta for reporting */
        int32_t dr  = g_sat.r_m - d->r_m;
        if (dr < 0) dr = -dr;
        int32_t dth = g_sat.theta_mdeg - d->theta_mdeg;
        if (dth < 0) dth = -dth;
        if (dth > 180000) dth = 360000 - dth;

        if (lvl != RISK_SAFE) {
            printf("  [risk-item] debris_id=%u class=%s"
                   " proximity=%d size_cm=%d dr_m=%d dtheta_mdeg=%d risk_confidence=%.4f\n",
                   d->id,
                   lvl == RISK_HIGH_RISK ? "HIGH-RISK" : "WATCH",
                   prox, d->size_cm, dr, dth,
                   (double)Q16_TO_FLOAT(confidence_q16));
        }

        /* Record */
        if (s_risk_count < MAX_DEBRIS) {
            s_risk[s_risk_count].debris_id     = d->id;
            s_risk[s_risk_count].level         = lvl;
            s_risk[s_risk_count].proximity     = prox;
            s_risk[s_risk_count].dr_m          = dr;
            s_risk[s_risk_count].dtheta_mdeg   = dth;
            s_risk[s_risk_count].confidence_q16= confidence_q16;
            s_risk_count++;
        }
    }

    printf("  [risk-summary] high_risk=%d watch=%d safe=%d\n",
           high_risk_cnt, watch_cnt, safe_cnt);

    if (high_risk_found) {
        s_collision_alert = 1;
        /* T3 is aperiodic — wake it now (clean separation: T2 signals OS) */
        os_wake_task(3);
    }
}

/* ============================================================
 * T3: MANEUVER PLANNING  (aperiodic — triggered by T2)
 *     4-candidate search: ΔV ∈ {-3, +3} cm/s × Δr ∈ {-1, +1} m
 *
 *     MULTI-DEBRIS AVOIDANCE: when more than one object is
 *     currently HIGH-RISK, a single burn affects the satellite's
 *     trajectory relative to ALL of them at once — so each
 *     candidate is scored against every HIGH-RISK object, and the
 *     winner is the one maximizing the WORST (minimum) predicted
 *     separation across the whole set. This is the standard
 *     minimax objective for simultaneous multi-object avoidance:
 *     it refuses to trade a big improvement for one object against
 *     a worse outcome for another, which a single-target search
 *     (only ever looking at the closest object) can't express.
 * ============================================================ */
#define MAX_MANEUVER_TARGETS 8

void task_t3_maneuver(void) {
    runtime_tick_active(1000, &g_runtime.task_maneuver_cycles, CYCLES_T3_MANEUVER);

    /* Check overrun — compare THIS invocation's estimated cycles against budget */
    {
        uint32_t this_window_cycles = CYCLES_T2_RISK * (uint32_t)g_debris_count
                                    + CYCLES_T3_MANEUVER;
        if (this_window_cycles > CYCLES_MAX_WINDOW) {
            printf("[T=%05ums] T3 [WARN] cycle overrun: %u > %u\n",
                   g_system_time_ms,
                   this_window_cycles,
                   (uint32_t)CYCLES_MAX_WINDOW);
            g_runtime.overrun_count++;
        }
    }

    printf("[T=%05ums] T3 [MANEUVER-RECOMMENDATION]\n", g_system_time_ms);

    /* Collect ALL currently HIGH-RISK debris objects (not just the worst) */
    int target_idx[MAX_MANEUVER_TARGETS];
    int32_t target_prox[MAX_MANEUVER_TARGETS];
    int target_count = 0;

    for (int i = 0; i < g_debris_count && target_count < MAX_MANEUVER_TARGETS; i++) {
        if (!g_debris[i].active) continue;
        int32_t p = physics_proximity(&g_sat, &g_debris[i]);
        int32_t threshold = (int32_t)g_debris[i].size_cm * HIGH_RISK_MULT;
        if (p < threshold) {
            target_idx[target_count]  = i;
            target_prox[target_count] = p;
            target_count++;
        }
    }

    if (target_count == 0) {
        printf("  [maneuver-action] type=none reason=no_high_risk_target\n");
        return;
    }

    /* Baseline: current worst-case (minimum) proximity across all targets */
    int32_t baseline_min_prox = target_prox[0];
    for (int t = 1; t < target_count; t++) {
        if (target_prox[t] < baseline_min_prox) baseline_min_prox = target_prox[t];
    }

    printf("  [maneuver-targets] count=%d", target_count);
    for (int t = 0; t < target_count; t++) {
        printf(" id=%u:prox=%d", g_debris[target_idx[t]].id, target_prox[t]);
    }
    printf("\n");

    /* --- 4-candidate grid search, scored across ALL targets (minimax) --- */
    int32_t dv_options[2] = { -3, +3 };   /* cm/s */
    int32_t dr_options[2] = { -1, +1 };   /* m    */
    int32_t best_min_prox = baseline_min_prox;   /* must beat current worst case */
    int32_t best_dv = 0, best_dr = 0;
    int32_t best_per_target[MAX_MANEUVER_TARGETS];

    for (int vi = 0; vi < 2; vi++) {
        for (int ri = 0; ri < 2; ri++) {
            int32_t cand_per_target[MAX_MANEUVER_TARGETS];
            int32_t cand_min_prox = INT32_MAX;

            for (int t = 0; t < target_count; t++) {
                int32_t pred = physics_predict_proximity(
                                   &g_sat, &g_debris[target_idx[t]],
                                   dv_options[vi], dr_options[ri],
                                   10000 /* 10-s lookahead */);
                cand_per_target[t] = pred;
                if (pred < cand_min_prox) cand_min_prox = pred;
            }

            if (cand_min_prox > best_min_prox) {
                best_min_prox = cand_min_prox;
                best_dv = dv_options[vi];
                best_dr = dr_options[ri];
                for (int t = 0; t < target_count; t++) best_per_target[t] = cand_per_target[t];
            }
        }
    }

    if (best_dv == 0 && best_dr == 0) {
        printf("  [maneuver-action] type=none reason=no_improvement_found\n");
        return;
    }

    /* Apply the winning maneuver */
    physics_apply_maneuver(best_dv, best_dr);

    s_planned.delta_v_cms    = best_dv;
    s_planned.delta_r_m      = best_dr;
    s_planned.predicted_prox = best_min_prox;   /* worst-case across all targets */
    s_planned.executed       = 1;

    printf("  [maneuver-action] type=thruster_burn"
           " time_to_execute_s=2"
           " delta_v_cms=%d delta_r_m=%d\n",
           best_dv, best_dr);
    printf("  [maneuver-status] executed=true"
           " worst_predicted_prox_after=%d", best_min_prox);
    for (int t = 0; t < target_count; t++) {
        printf(" id=%u:prox_after=%d", g_debris[target_idx[t]].id, best_per_target[t]);
    }
    printf("\n");
}

/* ============================================================
 * T4: TELEMETRY & LOGGING  (every 20 s)
 *     Packs state into ring buffer with CRC-16.
 *     Includes HIGH-RISK list and planned maneuver.
 * ============================================================ */
void task_t4_telemetry(void) {
    runtime_tick_active(500,  &g_runtime.task_telemetry_cycles, CYCLES_T4_TELEMETRY);

    TelemetryPacket pkt;
    memset(&pkt, 0, sizeof(pkt));

    pkt.timestamp_ms  = g_system_time_ms;
    pkt.pos_r_m       = g_sat.r_m;
    pkt.pos_theta_mdeg= g_sat.theta_mdeg;

    /* Collect HIGH-RISK IDs */
    uint8_t hr_cnt = 0;
    for (int i = 0; i < s_risk_count && hr_cnt < 8; i++) {
        if (s_risk[i].level == RISK_HIGH_RISK) {
            pkt.high_risk_ids[hr_cnt++] = (uint8_t)s_risk[i].debris_id;
        }
    }
    pkt.high_risk_count = hr_cnt;

    /* Planned maneuver */
    if (s_planned.executed) {
        pkt.planned_dv = s_planned.delta_v_cms;
        pkt.planned_dr = s_planned.delta_r_m;
    }

    /* CPU and energy */
    {
        uint64_t total_work = g_runtime.active_cycles + g_runtime.sleep_cycles;
        pkt.cpu_util_pct_x100 = (total_work > 0) ?
            (uint32_t)(g_runtime.active_cycles * 10000ULL / total_work) : 0;
        pkt.energy_mj_x100    = (uint32_t)(g_runtime.energy_consumed / 10000);
    }

    /* CRC covers everything except the crc16 field itself */
    pkt.crc16 = crc16_ccitt((const uint8_t *)&pkt,
                             sizeof(pkt) - sizeof(pkt.crc16));

    telem_push(pkt);

    printf("[T=%05ums] T4 [DATALOG]   | ring_buffer count=%d/16"
           " high_risk=%u energy_mj=%.4f\n",
           g_system_time_ms,
           s_telem.count,
           hr_cnt,
           (float)pkt.energy_mj_x100 / 10000.0f);

    s_collision_alert = 0;
    s_planned.executed = 0;
}

/* ============================================================
 * T5: IDLE / POWER MANAGEMENT  (runs when nothing else ready)
 *     Puts CPU into sleep state.
 * ============================================================ */
void task_t5_idle(void) {
    runtime_tick_sleep(1000);
    /* No printf — sleep is invisible to mission log */
}

/* ============================================================
 * T6: DATA TRANSMISSION  (every 60 s)
 *     Drains ring buffer, transmits framed packets.
 *     CRC verified on transmission.
 * ============================================================ */
void task_t6_transmit(void) {
    runtime_tick_active(500, &g_runtime.task_tx_cycles, CYCLES_T6_TX);
    runtime_tick_radio(500);   /* radio TX overhead */

    printf("\n[T=%05ums] --- OPENING TX DOWNLINK WINDOW (T6) ---\n",
           g_system_time_ms);

    TelemetryPacket pkt;
    int tx_count = 0;
    while (telem_pop(&pkt)) {
        /* Re-verify CRC before transmitting */
        uint16_t check = crc16_ccitt((const uint8_t *)&pkt,
                                     sizeof(pkt) - sizeof(pkt.crc16));
        char crc_status = (check == pkt.crc16) ? 'G' : 'E'; /* Good/Error */

        printf("  [TX-FRAME] #%02d [SYNC:0xAA55]"
               " ts=%08X r=%08X th=%08X hr=%u"
               " dv=%d dr=%d"
               " cpu=%u.%02u%% [CRC:%04X %c]\n",
               ++tx_count,
               pkt.timestamp_ms,
               pkt.pos_r_m,
               pkt.pos_theta_mdeg,
               pkt.high_risk_count,
               pkt.planned_dv,
               pkt.planned_dr,
               pkt.cpu_util_pct_x100 / 100,
               pkt.cpu_util_pct_x100 % 100,
               pkt.crc16,
               crc_status);
    }

    if (tx_count == 0)
        printf("  [TX-FRAME] no packets queued\n");

    printf("  --- TX WINDOW CLOSED (%d packets) ---\n\n", tx_count);
}

/* ============================================================
 * ACCESSORS
 * ============================================================ */
RiskRecord *get_risk_records(int *out_count) {
    if (out_count) *out_count = s_risk_count;
    return s_risk;
}

ManeuverCandidate *get_planned_maneuver(void) {
    return &s_planned;
}
