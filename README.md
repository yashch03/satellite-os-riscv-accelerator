# Satellite OS & RISC-V Hardware Accelerator

[![Build & Smoke Test](https://github.com/yashch03/satellite-os-riscv-accelerator/actions/workflows/build.yml/badge.svg)](https://github.com/yashch03/satellite-os-riscv-accelerator/actions/workflows/build.yml)
[![License: MIT](https://img.shields.io/badge/License-MIT-yellow.svg)](LICENSE)
[![Language](https://img.shields.io/badge/C-11-blue.svg)](Part1_Software)
[![Verilog](https://img.shields.io/badge/RTL-Verilog-orange.svg)](Part2_Hardware)

A software + hardware co-design for autonomous, power-constrained satellite flight control:

1. **A real-time OS** for a satellite MCU with no FPU — orbit propagation, collision-risk classification, and maneuver planning, all in Q16.16 fixed-point, budgeted against a hard energy limit.
2. **A RISC-V hardware accelerator** — a PCPI coprocessor for PicoRV32 that computes ML activation functions (ReLU, Leaky ReLU, sigmoid, tanh) in hardware using a domain-extended hyperbolic CORDIC.

> **Origin story:** this project started as my submission for **HackRush 2026, Task 7 (Computer Architecture)**, built under contest time pressure. I've continued working on it since — this repo reflects the current, cleaned-up, actively maintained state rather than a frozen submission snapshot. See [Project History](#project-history) for what's changed since the hackathon.

---

## Table of Contents

- [Why this project](#why-this-project)
- [Architecture](#architecture)
- [Part 1: Satellite OS](#part-1-satellite-os)
- [Part 2: Hardware Accelerator](#part-2-hardware-accelerator)
- [Build & Run](#build--run)
- [Repo Structure](#repo-structure)
- [Sample Output](#sample-output)
- [Beyond the Spec](#beyond-the-spec)
- [Known Limitations & Roadmap](#known-limitations--roadmap)
- [Project History](#project-history)
- [References](#references)

---

## Why this project

Small satellites run on milliwatts, have no floating-point unit, and can't afford to miss a collision-avoidance window because a task scheduler stalled. This project treats that as a systems problem end to end: a cycle-accurate abstract CPU model, a fixed-point-only numerics stack, a priority-driven RTOS scheduler, and — one layer down — custom silicon to accelerate the ML inference that a modern onboard autonomy stack increasingly relies on.

Both halves share the same constraint: **no floating point, anywhere.** Part 1 proves it works in C running on a modeled MIPS-like RISC core. Part 2 proves the same fixed-point philosophy holds up in synthesizable RTL on real FPGA fabric.

## Architecture

```
                     ┌─────────────────────────────┐
                     │   Part 1: Satellite OS       │
                     │   (C, host-simulated MCU)    │
                     │                              │
                     │  Scenario JSON → Scheduler   │
                     │  → T1 Orbit Propagation      │
                     │  → T2 Collision Risk ────┐   │
                     │  → T3 Maneuver Planning  │   │
                     │  → T4 Telemetry → T6 DL  │   │
                     │  → Energy/Cycle Accounting   │
                     └──────────────────────────│───┘
                                                 │ ml_activations.c
                                                 │ SIGM_APPROX(feature)
                                                 ▼
                     ┌─────────────────────────────┐
                     │   Part 2: Hardware Accel     │
                     │   (Verilog, PicoRV32 PCPI)   │
                     │                              │
                     │  Custom RV32 instructions:   │
                     │  RELU · L_RELU · SIGM · TANH │
                     │  via 23-step domain-extended │
                     │  hyperbolic CORDIC            │
                     └─────────────────────────────┘
```

Both build and run independently, but they're no longer disconnected proofs-of-concept: T2's risk classifier calls a bit-exact C port of Part 2's CORDIC algorithm to compute a continuous risk-confidence score, and that call is charged the same cycle cost the real RTL measures. See [Beyond the Spec](#beyond-the-spec) for details.

---

## Part 1: Satellite OS

```
Part1_Software/
├── include/
│   ├── physics.h        Q16.16 types, SatState, DebrisEntry, proximity API
│   ├── tasks.h           TCB struct, 3-tier RiskLevel, TelemetryPacket
│   ├── runtime.h          CPU model constants, energy model, cycle counters
│   ├── scenario.h          JSON scenario loader interface
│   └── ml_activations.h     Software model of Part2_Hardware's PCPI ISA
├── src/
│   ├── main.c             Entry point — loads scenario, starts scheduler
│   ├── physics.c            Keplerian propagator, Newton-Raphson Kepler solver,
│   │                        proximity metric, 4-candidate maneuver predictor
│   ├── scenario.c           JSON parser — loads debris catalog, sim parameters
│   ├── runtime.c             Cycle accounting, energy model, final resource report
│   ├── tasks.c               T1–T6 task implementations
│   ├── os_core.c              RTOS scheduler — TCBs, RMS priorities, aperiodic wake
│   └── ml_activations.c        Bit-exact C port of Part 2's CORDIC (see below)
├── asm/
│   └── runtime_kernels_riscv32.s   Hand-tuned RISC-V assembly kernels
├── scenarios/            Sample debris-conjunction scenarios (JSON) —
│                          includes uplink_demo_scenario.json, a worked
│                          example of the catalog-update feature below
├── results/              Sample simulation logs
└── test_ml_activations.c Verification harness — runs ml_activations.c against
                           Part2_Hardware/tb_pcpi_activations.v's exact test
                           vectors and tolerances (35/35 passing)
```

### Abstract CPU model

| Component | Value |
|-----------|-------|
| Architecture | 32-bit MIPS-like RISC, 5-stage pipeline |
| FPU | None — all arithmetic in Q16.16 fixed-point |
| ALU ops | 1 cycle |
| Load/Store | 4 cycles (1 + 3 off-chip penalty) |
| Multiply | 3 cycles |
| Active power | 20 mW |
| Sleep power | 0.5 mW |
| Radio overhead | +50 mW |

### Task schedule (Rate Monotonic)

| Task | Type | Period | Priority | Description |
|------|------|--------|----------|--------------|
| T3 | Aperiodic | — | 0 (urgent) | 4-candidate maneuver planning |
| T1 | Periodic | 5 s | 1 | Keplerian orbit propagation |
| T2 | Periodic | 10 s | 2 | 3-tier collision risk evaluation |
| T4 | Periodic | 20 s | 3 | Telemetry packing + CRC-16 |
| T6 | Periodic | 60 s | 4 | Framed downlink transmission |
| T5 | Idle | — | 255 (lowest) | CPU sleep / power management |

### Key technical features

- **Orbital mechanics, no FPU:** Keplerian elements propagated in Q16.16; Newton-Raphson Kepler solver (5 iterations, converges to <0.001% error); Bhaskara I sine/cosine approximation (max error 0.17%, no lookup tables).
- **Collision risk classification:** three-tier system with size-scaled thresholds — `HIGH-RISK`, `WATCH`, `SAFE` — based on a combined radial + angular proximity metric.
- **Maneuver planning:** on a HIGH-RISK event, T3 evaluates 4 candidate burns (`ΔV ∈ {-3,+3} cm/s × Δr ∈ {-1,+1} m`), propagates each 10 s forward, and applies whichever maximizes predicted separation.
- **Telemetry:** 16-slot ring buffer, packed wire-format struct, CRC-16/CCITT verified on retransmission.
- **RTOS scheduler:** TCBs with `{id, period, next_release, priority, state, cycle_counter}`; Rate Monotonic priority assignment; clean OS-level `os_wake_task()` interface for aperiodic triggering (no direct task-to-task coupling).
- **Assembly-level optimization:** hand-written RISC-V kernels demonstrate manual instruction scheduling to avoid load-use hazards, Newton-Raphson loop unrolling (removes 5×2-cycle branch penalties), and back-to-back `mul`/`mulh` scheduling for 64-bit multiply pipeline overlap.
- **PCPI accelerator integration:** T2 calls `ml_activations.c` — a bit-exact C port of Part 2's 23-step CORDIC — to compute a continuous risk-confidence score per debris object, charged at the RTL's measured cycle cost (`CYCLES_PCPI_SIGM = 25`). See [Beyond the Spec](#beyond-the-spec).
- **Catalog uplink handling:** T1 applies scheduled `uplink_updates` events (new objects, revised states of existing ones), per spec §5.1.4/§4.1.1 — see `Part1_Software/scenarios/uplink_demo_scenario.json` for a worked example.

---

## Part 2: Hardware Accelerator

A PCPI coprocessor for PicoRV32 implementing four ML activation functions in hardware.

**Key idea — domain-extended CORDIC:** standard hyperbolic CORDIC only converges for `|x| ≤ 1.118`. This design prepends 5 extra `i=1` iterations, extending convergence to `|x| ≤ 3.86` — covering the practical input range for sigmoid/tanh in real inference workloads. The inverse gain constant was recomputed for the resulting 23-step sequence (`K_inv = 2.47875`).

### Custom instructions

| Instruction | funct7 | Semantics |
|-------------|--------|-----------|
| `RELU` | `0000000` | `rd = max(rs1, 0)` |
| `L_RELU` | `0000001` | `rd = (rs1 > 0) ? rs1 : rs1 * alpha` |
| `SIGM_APPROX` | `0000010` | `rd = sigmoid(rs1)` via CORDIC |
| `TANH_APPROX` | `0000011` | `rd = tanh(rs1)` via CORDIC |

All values are Q16.16 fixed-point with saturating arithmetic.

### FPGA resource usage (Artix-7 xc7a35t)

| Resource | Used | Available | % |
|----------|------|-----------|---|
| Slice LUTs | 5,277 | 20,800 | 25.37% |
| Slice Registers | 246 | 41,600 | 0.59% |
| DSP48E1 slices | 4 | 90 | 4.44% |

> The synthesis report shows IOBs over-mapped (119 used vs. 106 available). That's expected for this report — it reflects a **standalone top-level test wrapper** that exposes every internal PCPI signal as a top-level port. Integrated as an actual PicoRV32 coprocessor, only the PCPI bus signals connect externally, well within budget.

### Latency & verification

| Instruction | Cycles |
|-------------|--------|
| RELU / L_RELU | 1–2 |
| SIGM_APPROX / TANH_APPROX | 23–25 |

Self-checking testbench: 35/35 test vectors passing, including zero, `INT32_MAX`/`INT32_MIN`, saturation boundaries, and extended-domain inputs up to ±3.5.

### Demo program

`Part2_Hardware/demo.c` exercises all four instructions against 9 values spanning the extended CORDIC domain (-3.5 to +3.5). It builds in two modes:

- **`HOST_SIM`** (default, plain `gcc`, no RISC-V toolchain needed) — swaps the custom instructions for a double-precision software reference, giving a quick correctness sanity check anywhere.
- **`RV32_HW`** (`-DRV32_HW`, cross-compiled) — emits the real custom instructions via `.insn r`, matching the RTL's exact opcode/funct7 encoding. Verified with `riscv64-linux-gnu-gcc -march=rv32i -mabi=ilp32` + `objdump`, confirming the emitted instructions decode to opcode `0101011` and funct7 `0`/`1`/`2`/`3` exactly as `pcpi_activations.v` expects.

See [Build & Run](#build--run) below for exact commands.

### Physical synthesis (SKY130)

`Part2_Hardware/synthesis/` contains a real, complete standard-cell mapping of `pcpi_activations.v` against SkyWater's actual `sky130_fd_sc_hd` process — this is the RTL-to-gates step of the open-source RTL-to-GDSII flow (Yosys + ABC), the first stage past what the spec asks for.

**Result: 56,722 real SKY130 standard cells, 259 flip-flops, 0.267 mm² chip area.**

Read [`Part2_Hardware/synthesis/SKY130_SYNTHESIS_REPORT.md`](Part2_Hardware/synthesis/SKY130_SYNTHESIS_REPORT.md) before quoting this number anywhere — it documents the methodology honestly, including two real tradeoffs made to get a complete result in constrained compute time:
- Mapped with `abc -fast` (direct mapping, not ABC's full resynthesis optimization) — this is a legitimate but *unoptimized* area figure, not the best achievable.
- Mapped against a trimmed 34-cell subset of the full 428-cell library (all real, fabricable SKY130 cells; fewer drive-strength choices for the mapper).

Not yet done: timing constraints/STA (this is an area-only result), and gate-level simulation to re-confirm functional equivalence against the same testbench that passes 35/35 on the RTL.

---

## Build & Run

### Part 1 — Satellite OS

```bash
# Build
bash build.sh

# Run against a scenario
bash run.sh Part1_Software/scenarios/conic_scenario_dataset.json

# Run and save output
bash run.sh Part1_Software/scenarios/conic_scenario_dataset.json > output.log
```

Or with the Makefile directly:

```bash
cd Part1_Software
make          # build only
make run      # build and run to console
make run-log  # build and run, save to results/
make clean    # remove build artifacts
```

Requires only `gcc` and a C11 standard library — no external dependencies.

**Try the catalog-uplink feature** — new/revised debris arriving mid-simulation:

```bash
bash run.sh Part1_Software/scenarios/uplink_demo_scenario.json
```

**Verify the PCPI accelerator software model** against the RTL testbench's own test vectors:

```bash
gcc -Wall -Wextra -O2 -IPart1_Software/include \
    -o test_ml Part1_Software/test_ml_activations.c Part1_Software/src/ml_activations.c -lm
./test_ml   # expect: === PASSED:35 FAILED:0 TOTAL:35 ===
```

### Part 2 — Hardware Accelerator

Requires [Icarus Verilog](http://iverilog.icarus.com/) (or your simulator of choice):

```bash
cd Part2_Hardware
iverilog -o sim tb_pcpi_activations.v pcpi_activations.v
vvp sim
```

For FPGA synthesis, target a Xilinx Artix-7 (or similar) using Vivado; `vivado_utilization.txt` documents the reference synthesis run.

**Demo program** (`demo.c`) — quick software-reference sanity check, no toolchain required:

```bash
cd Part2_Hardware
gcc -Wall -Wextra -O2 -o demo demo.c -lm
./demo
```

Or cross-compiled for the actual hardware target:

```bash
riscv32-unknown-elf-gcc -march=rv32i -mabi=ilp32 -nostdlib -static \
    -ffreestanding -O2 -DRV32_HW -o demo.elf demo.c
```

---

## Repo Structure

```
.
├── Documentation/
│   ├── Design_Report.md           Full architecture & design rationale
│   └── output_variable_report.md  Field-by-field explanation of simulation output
├── Part1_Software/                RTOS + orbital mechanics (C, RISC-V asm)
├── Part2_Hardware/                PCPI coprocessor (Verilog) + demo.c
│                                   + synthesis/ (real SKY130 gate-level result)
├── build.sh / run.sh              Build & run entry points
├── output.log                     Sample full-run output (current version)
└── submission_test.log            Original HackRush 2026 run log (historical, unmodified)
```

---

## Sample Output

```
[T=00000ms] T1 [PHYSICS]   | sat r=6764387m θ=0 mdeg | debris_count=6
[T=01000ms] T2 [COLLISION-RISK-REPORT]
  [risk-item] debris_id=1 class=HIGH-RISK proximity=141 size_cm=15 dr_m=141 dtheta_mdeg=1 risk_confidence=0.9513
  [risk-item] debris_id=2 class=WATCH proximity=841 size_cm=8 dr_m=841 dtheta_mdeg=50 risk_confidence=0.9361
  [risk-item] debris_id=5 class=HIGH-RISK proximity=58 size_cm=10 dr_m=58 dtheta_mdeg=0 risk_confidence=0.9518
  [risk-summary] high_risk=2 watch=3 safe=1
[T=02000ms] T3 [MANEUVER-RECOMMENDATION]
  [maneuver-targets] count=2 id=1:prox=141 id=5:prox=58
  [maneuver-action] type=thruster_burn time_to_execute_s=2 delta_v_cms=3 delta_r_m=-1
  [maneuver-status] executed=true worst_predicted_prox_after=86 id=1:prox_after=86 id=5:prox_after=111
[T=03000ms] T4 [DATALOG]   | ring_buffer count=1/16 high_risk=2 energy_mj=0.0070

[FINAL RESOURCE REPORT]
  cpu_utilization_pct=75.06
  task_orbit_cycles=648000  task_risk_cycles=2376000
  task_maneuver_cycles=140000  task_tx_cycles=12000
  ml_accel_calls=898  ml_accel_cycles=22450
  estimated_energy_mj=14685  budget_mj=150000  battery_status=HEALTHY
  cycle_overrun_events=0
```

Full field-by-field explanation of every output line — including `risk_confidence`, the multi-target `[maneuver-targets]`/`[maneuver-status]` fields, and the `[PCPI-ML-ACCELERATOR]` block — lives in [`Documentation/output_variable_report.md`](Documentation/output_variable_report.md).

---

## Beyond the Spec

The original problem statement (HackRush 2026, Task 7) set a specific bar. A few things in this repo go past it — worth calling out explicitly rather than folding into a generic "enhanced" claim:

- **CORDIC domain extension.** The spec only requires `SIGM_APPROX`/`TANH_APPROX` to approximate sigmoid/tanh, graded by MSE — it doesn't mandate an algorithm. Standard hyperbolic CORDIC converges only for `|x| ≤ 1.118`; this implementation extends that to `|x| ≤ 3.86` by prepending five extra iterations, which is its own design contribution, not a spec requirement.
- **Full telemetry wire protocol.** The spec's T4 asks only for "packs orbit state, HIGH-RISK list, planned maneuvers, resource usage" — no format specified. This implementation adds a 16-slot ring buffer, a packed wire-format struct, and CRC-16/CCITT verification on retransmission.
- **Self-checking, extended-domain testbench.** The spec asks for waveform-verified coverage of random values, edge cases, and saturation. This testbench automates pass/fail across 35 vectors and specifically stresses inputs beyond the standard CORDIC domain (up to ±3.5), rather than just the required edge cases.
- **A field-by-field output reference** (`Documentation/output_variable_report.md`), on top of the 2–4 page design report the spec requires.
- **Hand-scheduled assembly kernels** with explicit load-use-hazard avoidance and Newton-Raphson loop unrolling — the spec only asks for optional hand-tuned assembly, not this level of pipeline-aware manual scheduling.
- **A real Part 1 ↔ Part 2 dependency.** Nothing in the spec asks the two parts to talk to each other — they're graded as separate deliverables. `Part1_Software/src/ml_activations.c` is a bit-exact C port of `pcpi_activations.v`'s 23-step CORDIC (verified against `tb_pcpi_activations.v`'s own 35 test vectors and tolerances — see `Part1_Software/test_ml_activations.c`), and T2 now calls it every risk-classification window, charged at the RTL's measured cycle cost. This is a software model, not real PCPI silicon in the loop — see the caveat in `ml_activations.h` — but it's a genuine functional dependency, not just a shared numeric convention.
- **Physical synthesis past RTL.** The spec asks for FPGA synthesis utilization numbers (see `vivado_utilization.txt`) and stops there. `Part2_Hardware/synthesis/` goes one step further: a real ASIC standard-cell mapping against SkyWater's actual SKY130 PDK, not FPGA LUTs — 56,722 real fabricable cells, 259 flip-flops, 0.267 mm². See the section above and `SKY130_SYNTHESIS_REPORT.md` for the honest methodology and what's still open (timing closure, gate-level re-verification).
- **Catalog uplink handling**, per spec §5.1.4 ("times when new or updated catalog entries arrive... may contain new objects [or] revised states of existing objects"). `scenario.c` parses an optional `uplink_updates` block (timestamp → array of debris entries, matching the spec's described schema) into a bounded static event list; T1 applies any due event each invocation, per spec §4.1.1's explicit instruction that T1 is responsible for this. Revisions overwrite existing IDs in place; unknown IDs are appended, bounded by `MAX_DEBRIS`. See `Part1_Software/scenarios/uplink_demo_scenario.json` for a worked example.
- **Found and fixed a real parsing bug in the process.** `parse_debris_array()` scanned forward for `{` objects with no bound on the array's own closing `]` — harmless in the original scenario files (nothing followed `debris_catalog`), but it would silently consume objects from any later JSON section into the debris catalog. Adding `uplink_updates` after `debris_catalog` exposed this immediately: the first uplink entry got double-counted as a catalog object, and downstream risk reports briefly printed duplicate `debris_id=1` lines starting from whenever the real revision landed. Now bounded to the array's own matching bracket, same technique used in the new `parse_uplink_updates()`. A CI regression test (`.github/workflows/build.yml`) asserts this specific line never duplicates again.
- **Multi-debris simultaneous maneuvers.** The spec's T3 description only asks for evaluating candidates against "each debris object" without specifying how to combine multiple simultaneous threats. The original implementation picked the single worst-proximity object and optimized only for it. T3 now collects every currently HIGH-RISK object and scores each of the 4 candidate burns by its **worst-case (minimum) predicted proximity across the whole set** — a minimax objective that won't approve a burn that helps one threat while quietly leaving another worse off. When multiple objects are HIGH-RISK at once, this can correctly report `no_improvement_found` in cases where the old single-target search would have reported success while ignoring a second threat.

A few honest deviations worth flagging in the same breath, not enhancements:
- The spec describes a "MIPS-like" CPU and suggests compiling to MIPS32; this implementation's hand-tuned kernels are RISC-V assembly instead (the spec does allow building a custom emulator, so this is within the letter of the rules, just worth naming).
- The simulated timer advances in 1-second ticks rather than the spec's suggested 10 ms — already noted in `Design_Report.md` as a limitation, not something to claim credit for.
- The 4 KB scratchpad / fast-memory region (optional in the spec) is defined as a constant (`CYCLES_FAST_MEM`) but isn't actually wired into cycle accounting — the memory layout described in the Design Report is notional, not functionally modeled.

## Known Limitations & Roadmap

Honest constraints as of the current state, and what's next:

- **2D orbital model.** The debris catalog uses polar 2D coordinates; real conjunction analysis needs 3D TLE-based propagation (SGP4). *Planned: swap in a proper SGP4 propagator.*
- ~~Single-debris maneuvers~~ — **done.** T3 now scores each candidate burn against every currently HIGH-RISK object simultaneously (minimax over worst-case predicted proximity), not just the single closest one. See [Beyond the Spec](#beyond-the-spec).
- **Scratchpad not functionally modeled.** `CYCLES_FAST_MEM` is defined but unused — the 4 KB region described in the Design Report is notional, not wired into cycle accounting.
- ~~No catalog uplink simulation~~ — **done.** T1 now applies scheduled `uplink_updates` events (new objects and revised states), per spec §5.1.4/§4.1.1. See [Beyond the Spec](#beyond-the-spec).
- ~~Part 1 ↔ Part 2 integration~~ — **done.** T2 now calls a bit-exact software model of Part 2's CORDIC (see [Beyond the Spec](#beyond-the-spec)). What's still open: this is a software model running on the host CPU simulation, not Part 1 actually executing on PicoRV32 silicon issuing a real PCPI bus transaction — that would mean porting Part 1 to run as RV32 firmware instead of a host-simulated abstract CPU, a materially larger undertaking.

**Correction worth noting:** an earlier version of this README claimed satellite angle propagation used naive omega-integration and would drift over long horizons. On review, `physics_propagate_sat()` already derives the angle directly from Keplerian elements via an atan2-style quadrant-corrected arctangent each step — it doesn't accumulate error, since it's recomputed fresh rather than integrated. That limitation was stale documentation, not an accurate description of the code, and has been removed rather than "fixed."

**For a complete, effort-estimated breakdown of every remaining next step** — physical design (STA, place & route, GDS, DRC), real PicoRV32 execution, SGP4, and smaller items — see [`Documentation/NEXT_STEPS.md`](Documentation/NEXT_STEPS.md).

## Project History

- **HackRush 2026, Task 7 (Computer Architecture):** initial build under contest constraints — RTOS scheduler, Keplerian propagation, collision-risk classification, maneuver planning, and the CORDIC-based hardware accelerator, all built and verified within the event window.
- **Since then:** repo cleanup (build artifacts removed from version control, CI added, documentation tightened); a previously-missing `Part2_Hardware/demo.c` was written and verified (both a host-runnable software-reference build and a cross-compiled build whose emitted instruction encoding was checked against the RTL with `objdump`); Part 1 and Part 2 were functionally connected via `ml_activations.c`, a bit-exact C port of the RTL's CORDIC that T2 now calls for risk-confidence scoring, verified against the RTL testbench's own 35 test vectors; catalog uplink handling (new/revised debris objects arriving mid-simulation, per spec §5.1.4) was implemented and wired into T1; a real pre-existing parsing bug was found and fixed in the process (`parse_debris_array()` had no bound on its own array's closing bracket — see [Beyond the Spec](#beyond-the-spec)), with a CI regression test added against it; T3's maneuver planner was rewritten to score candidates against all simultaneously HIGH-RISK objects (minimax) instead of only the single worst one; a real SKY130 ASIC standard-cell synthesis was run against `pcpi_activations.v` (56,722 real cells, 0.267 mm², methodology documented in `SKY130_SYNTHESIS_REPORT.md`); and a stale "angle precision drift" limitation was found to no longer match the actual code and removed. The remaining roadmap — SGP4 propagation and running Part 1 as real PicoRV32 firmware instead of a host-simulated CPU — are larger undertakings than what's been tackled so far, tracked honestly as open rather than attempted piecemeal.

## References

1. [Bhaskara I's sine approximation formula](https://en.wikipedia.org/wiki/Bhaskara_I%27s_sine_approximation_formula)
2. Liu & Layland, "Scheduling Algorithms for Multiprogramming in a Hard-Real-Time Environment," *JACM*, 1973.
3. Walther, "A Unified Algorithm for Elementary Functions," *AFIPS*, 1971.
4. [PicoRV32 PCPI interface](https://github.com/YosysHQ/picorv32)

## License

MIT — see [LICENSE](LICENSE).
