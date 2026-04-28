#ifndef SCENARIO_H
#define SCENARIO_H

#include <stdint.h>
#include "physics.h"

/* ============================================================
 * SCENARIO PARAMETERS  (loaded from JSON file)
 * ============================================================ */
typedef struct {
    uint32_t horizon_ms;           /* total simulation duration     */
    uint32_t decision_step_ms;     /* T2 collision-check cadence    */
    uint64_t energy_budget_mj_x100;/* budget in mJ * 100            */
} SimParams;

extern SimParams g_sim_params;

/* ============================================================
 * UPLINK CATALOG UPDATES  (per problem spec §5.1.4: "Times when
 * new or updated catalog entries arrive... may contain new
 * objects [or] revised states of existing objects.")
 *
 * Parsed once at load time into a bounded static array (no
 * allocation during simulation, consistent with the rest of the
 * design). Applied by scenario_apply_due_uplinks(), called from
 * T1 each invocation per spec §4.1.1 ("T1 ... Updates debris
 * catalog entries when new uplink messages are available").
 * ============================================================ */
#define MAX_UPLINK_EVENTS         16
#define MAX_UPLINK_ENTRIES_PER_EVENT 8

typedef struct {
    uint32_t id;
    int32_t  r_m;
    int32_t  theta_mdeg;
    int32_t  vr_cms;
    int32_t  vt_cms;
    int32_t  size_cm;
} UplinkDebrisUpdate;

typedef struct {
    uint32_t time_ms;                                   /* when this update arrives           */
    UplinkDebrisUpdate entries[MAX_UPLINK_ENTRIES_PER_EVENT];
    int      entry_count;
    uint8_t  applied;                                    /* set once scenario_apply_due_uplinks
                                                            * has processed this event           */
} UplinkEvent;

extern UplinkEvent g_uplink_events[MAX_UPLINK_EVENTS];
extern int         g_uplink_event_count;

/* Apply any not-yet-applied uplink events whose time_ms <= sim_time_ms.
 * Existing debris IDs are revised in place; unknown IDs are appended
 * as new catalog entries (bounded by MAX_DEBRIS). Prints one summary
 * line per applied event. Safe to call every T1 invocation — a no-op
 * once all events are applied or none are due yet. */
void scenario_apply_due_uplinks(uint32_t sim_time_ms);

/* Load scenario from a JSON file.
 * Returns 0 on success, -1 on failure.
 * Populates g_sat, g_debris[], g_debris_count, g_sim_params.
 */
int scenario_load(const char *filename);

/* Print scenario parameters to stdout */
void scenario_print_params(void);

#endif /* SCENARIO_H */
