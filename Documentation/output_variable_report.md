# Output Variable Reference

Complete explanation of every field in the simulation output.

---

## Startup Block

```
[SCENARIO] Loading from 'file.json'
[SCENARIO] horizon=1800000 ms  debris=6  budget=150000.00 mJ
```
| Field | Meaning |
|-------|---------|
| `horizon` | Total simulation duration in milliseconds |
| `debris` | Number of debris objects loaded from catalog |
| `budget` | Energy budget for this mission in millijoules |

---

## SCENARIO-PARAMETERS Block

```
[SCENARIO-PARAMETERS]
  horizon_ms=1800000
  decision_step_ms=10000
  energy_budget_mj=150000.00
  debris_objects_tracked=6
  satellite_r_m=6771000
  satellite_theta_mdeg=0
```
| Field | Meaning |
|-------|---------|
| `horizon_ms` | Total simulation time (ms) |
| `decision_step_ms` | How often T2 evaluates collision risk (ms) |
| `energy_budget_mj` | Maximum allowed energy consumption (mJ) |
| `debris_objects_tracked` | Number of active debris catalog entries |
| `satellite_r_m` | Initial satellite orbital radius (metres) |
| `satellite_theta_mdeg` | Initial satellite angular position (millidegrees, 0–360000) |

---

## T1 Physics Report

```
[T=00000ms] T1 [PHYSICS]   | sat r=6764387m θ=0 mdeg | debris_count=6
```
| Field | Meaning |
|-------|---------|
| `T=Xms` | Simulated time of this event (milliseconds) |
| `sat r=` | Current satellite orbital radius in metres, from Keplerian propagation |
| `θ=` | Current satellite angular position (millidegrees) |
| `debris_count` | Number of active debris being tracked |

### Uplink catalog updates (optional, per spec §5.1.4)

If a scenario file has an `uplink_updates` section, T1 checks for and applies any due events before propagation each invocation:

```
[T=20000ms] T1 [UPLINK] Applied catalog update: new=0 revised=1
```
| Field | Meaning |
|-------|---------|
| `new` | Count of previously-unseen debris IDs appended to the catalog |
| `revised` | Count of existing debris IDs whose state (position/velocity/size) was overwritten |
| `dropped` (only shown if >0) | Entries that couldn't be added because the catalog was at `MAX_DEBRIS` capacity |

See `Part1_Software/scenarios/uplink_demo_scenario.json` for a worked example with both a revision and a new-object arrival.

---

## T2 Collision Risk Report

```
[T=01000ms] T2 [COLLISION-RISK-REPORT]
  [risk-item] debris_id=1 class=HIGH-RISK proximity=141 size_cm=15 dr_m=141 dtheta_mdeg=1 risk_confidence=0.9513
  [risk-summary] high_risk=2 watch=3 safe=1
```
| Field | Meaning |
|-------|---------|
| `debris_id` | Unique identifier of the debris object |
| `class` | Risk tier: `HIGH-RISK`, `WATCH`, or `SAFE` |
| `proximity` | Combined proximity metric: `\|Δr_m\| + \|Δθ_mdeg\| / 200` |
| `size_cm` | Physical size of the debris (cm) — scales the risk thresholds |
| `dr_m` | Radial separation between satellite and debris (metres) |
| `dtheta_mdeg` | Angular separation (millidegrees, shortest path, 0–180000) |
| `risk_confidence` | Continuous [0,1] score from the PCPI accelerator's `SIGM_APPROX` instruction (via its software model, `ml_activations.c`) — how deep into HIGH-RISK territory this object is, relative to the WATCH boundary. Supplementary to `class`, which remains the authoritative tier for control decisions. Only computed for non-SAFE objects. |
| `high_risk` | Count of HIGH-RISK objects in this window |
| `watch` | Count of WATCH objects |
| `safe` | Count of SAFE objects |

**Risk thresholds (size-scaled):**
- HIGH-RISK: `proximity < size_cm × 100`
- WATCH: `proximity < size_cm × 1000`

**Risk confidence formula:** `sigmoid(3 × (watch_thresh − proximity) / watch_thresh)`, computed on Q16.16 fixed-point values by calling into the exact same 23-step domain-extended hyperbolic CORDIC algorithm as `Part2_Hardware/pcpi_activations.v` (see `Part1_Software/src/ml_activations.c`). Each call is charged `CYCLES_PCPI_SIGM` (25 cycles) against the resource budget, mirroring the RTL's measured latency — see the `[PCPI-ML-ACCELERATOR]` block below.

---

## T3 Maneuver Recommendation

```
[T=02000ms] T3 [MANEUVER-RECOMMENDATION]
  [maneuver-targets] count=2 id=1:prox=141 id=5:prox=58
  [maneuver-action] type=thruster_burn time_to_execute_s=2 delta_v_cms=3 delta_r_m=-1
  [maneuver-status] executed=true worst_predicted_prox_after=86 id=1:prox_after=86 id=5:prox_after=111
```
| Field | Meaning |
|-------|---------|
| `count` | Number of debris objects currently HIGH-RISK (all evaluated simultaneously, not just the closest one) |
| `id=X:prox=Y` (targets line) | Each HIGH-RISK object's ID and current proximity, before maneuver |
| `type` | Always `thruster_burn` or `none` |
| `time_to_execute_s` | Assumed burn execution time (seconds) |
| `delta_v_cms` | Tangential velocity change applied (cm/s, negative = retrograde) |
| `delta_r_m` | Radial orbit offset applied (metres) |
| `executed` | `true` if maneuver was applied to satellite state |
| `worst_predicted_prox_after` | The minimum predicted proximity, 10 s after maneuver, across ALL targets — this is what the search actually optimizes |
| `id=X:prox_after=Y` (status line) | Each individual target's predicted proximity after the chosen maneuver |

**Candidate search (multi-debris minimax):** T3 evaluates all 4 combinations of `ΔV ∈ {-3, +3}` and `Δr ∈ {-1, +1}`. Each candidate is scored against *every* currently HIGH-RISK object, and the winner is the candidate maximizing the **worst-case (minimum) predicted proximity across the whole set** — not just the single closest object. This matters once more than one object is HIGH-RISK simultaneously: a burn that helps one object a lot but leaves another one worse off is correctly rejected in favor of a burn that improves the most dangerous outcome overall. If no candidate can improve the worst case for the full set, T3 reports `type=none reason=no_improvement_found` — a more honest result than optimizing only for the single worst object would give, since it would sometimes claim success while quietly leaving a second threat unaddressed.

---

## T4 Datalog Report

```
[T=03000ms] T4 [DATALOG]   | ring_buffer count=1/16 high_risk=2 energy_mj=0.0070
```
| Field | Meaning |
|-------|---------|
| `ring_buffer count=X/16` | Number of packets queued in the 16-slot telemetry ring buffer |
| `high_risk` | Number of HIGH-RISK objects in the most recent T2 report |
| `energy_mj` | Energy consumed so far (millijoules) |

---

## T6 TX Frame

```
[T=04000ms] --- OPENING TX DOWNLINK WINDOW (T6) ---
  [TX-FRAME] #01 [SYNC:0xAA55] ts=00000BB8 r=00673762 th=00000000 hr=2 dv=3 dr=-1 cpu=100.00% [CRC:70DA G]
  --- TX WINDOW CLOSED (1 packets) ---
```
| Field | Meaning |
|-------|---------|
| `#NN` | Packet sequence number within this TX window |
| `SYNC:0xAA55` | Frame sync word (always 0xAA55) |
| `ts=` | Packet timestamp in hex (milliseconds) |
| `r=` | Satellite radius at packet time (hex metres) |
| `th=` | Satellite angle at packet time (hex millidegrees) |
| `hr=` | Number of HIGH-RISK objects in this packet |
| `dv=` | Planned maneuver ΔV (cm/s), 0 if none |
| `dr=` | Planned maneuver Δr (m), 0 if none |
| `cpu=` | CPU utilisation at packet time (%) |
| `CRC:XXXX` | CRC-16/CCITT of the full packet |
| `G` or `E` | CRC verification result — `G` = Good, `E` = Error |

---

## Final Resource Report

```
==================================================
           FINAL RESOURCE REPORT
==================================================
[CPU-UTILIZATION]
  cpu_utilization_pct=75.06
  active_cycles=3221000
  sleep_cycles=1070000
  radio_cycles=15000
  total_cycles=4291000

[PER-TASK-CYCLES]
  task_orbit_cycles=648000
  task_risk_cycles=2376000
  task_maneuver_cycles=140000
  task_telemetry_cycles=45000
  task_tx_cycles=12000

[PCPI-ML-ACCELERATOR]
  ml_accel_calls=894
  ml_accel_cycles=22350

[ENERGY-BUDGET]
  estimated_energy_mj=14685.0000
  budget_mj=150000.0000
  remaining_energy_mj=135315.0000
  battery_status=HEALTHY

[OVERRUNS]
  cycle_overrun_events=0
```

| Field | Meaning |
|-------|---------|
| `cpu_utilization_pct` | `active_cycles / (active + sleep) × 100` |
| `active_cycles` | Total cycles spent executing tasks |
| `sleep_cycles` | Total cycles spent in T5 idle/sleep |
| `radio_cycles` | Total cycles with radio active (T6 windows) |
| `total_cycles` | Sum of all the above |
| `task_orbit_cycles` | Cycles charged to T1 (orbit propagation) |
| `task_risk_cycles` | Cycles charged to T2 (collision evaluation, scales with debris count) |
| `task_maneuver_cycles` | Cycles charged to T3 (candidate search + propagation) |
| `task_telemetry_cycles` | Cycles charged to T4 (ring buffer packing + CRC) |
| `task_tx_cycles` | Cycles charged to T6 (downlink transmission) |
| `ml_accel_calls` | Number of `SIGM_APPROX` calls issued to the PCPI accelerator's software model from T2 (one per non-SAFE debris object per window) |
| `ml_accel_cycles` | Cycles charged for those calls, at `CYCLES_PCPI_SIGM` (25) each — mirrors the RTL's measured latency, already included in `active_cycles`/`total_cycles` above |
| `estimated_energy_mj` | Total energy consumed: `Σ(P_state × Δt)` in millijoules |
| `budget_mj` | Energy budget from scenario file |
| `remaining_energy_mj` | `budget - consumed` (positive = within budget) |
| `battery_status` | `HEALTHY` if within budget, `EXCEEDED` if not |
| `cycle_overrun_events` | Number of T2+T3 windows that exceeded the per-window cycle budget |
