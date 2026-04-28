# Design Report — Satellite OS & RISC-V Hardware Accelerator
**HackRush 2026, Task 7 | Computer Architecture**

> **Note (added on later review, not part of the original submission):** This report is preserved as originally written. Two claims below don't match the actual code and are corrected here rather than silently edited into the body:
> - §5.1 and §7.1 describe satellite angle propagation as `θ += ω·dt` with a resulting drift limitation. The actual code (`physics_propagate_sat()` in `physics.c`) derives the angle via an atan2-style quadrant-corrected arctangent from Keplerian x,y each step — it doesn't accumulate error, since it's recomputed fresh rather than integrated. This appears to have been inaccurate even at submission time, not a regression.
> - §4.4 states scratchpad placement "eliminat[es] the +3 cycle off-chip penalty." In the actual code, `CYCLES_FAST_MEM` is defined but never referenced in cycle accounting — the memory layout is notional, not functionally modeled. The benefit described was not actually implemented.
> - §1 describes the two parts as fully independent. Since this report was written, `Part1_Software/src/ml_activations.c` — a bit-exact C port of the Part 2 CORDIC — was added and wired into T2's risk classification, giving the two parts a real functional dependency. See the [README](../README.md#beyond-the-spec) for details and for the current, maintained state of the project generally.
> - §7's known-limitations list originally included "no catalog uplink simulation" (§5.1.4 of the problem statement). This has since been implemented — see the README's Beyond the Spec section — and, in the process, an unrelated pre-existing parsing bug was found and fixed (the debris-catalog parser had no bound on its own array's closing bracket).
> - Beyond what this report or the spec describe, `Part2_Hardware/synthesis/` now contains a real SKY130 ASIC standard-cell mapping of `pcpi_activations.v` (past FPGA synthesis into an actual open-source RTL-to-GDSII flow, stopping at the gate-level netlist stage) — see the README's "Physical synthesis" section for the result and its honest methodology caveats.

---

## 1. System Architecture Overview

The system is split into two independent deliverables that share the same fixed-point philosophy: no floating-point operations anywhere, consistent with a 32-bit MIPS-like RISC CPU with no FPU.

**Part 1** is a bare-metal RTOS simulation running on a host CPU, modelling the abstract hardware spec (5-stage pipeline, active/sleep/radio power states, 128 KB RAM limit, 4 KB scratchpad). **Part 2** is synthesisable Verilog RTL for a PCPI coprocessor attached to PicoRV32.

---

## 2. Emulator Design & Hardware Model Assumptions

The simulation directly implements the abstract CPU model from the spec:

| Model Parameter | Implementation |
|----------------|----------------|
| 32-bit MIPS-like RISC | All data types are `int32_t`/`uint32_t`; no `double` or `float` in critical paths |
| No FPU | Q16.16 fixed-point throughout; sin/cos via Bhaskara I integer approximation |
| 5-stage pipeline | Instruction costs modelled as constants: ALU=1, Load=4 (1+3 off-chip), Mul=3 |
| Load-use hazard | +1 cycle modelled in the assembly kernels |
| Branch penalty | +1 cycle per taken branch; loop unrolling used in Newton-Raphson to eliminate |
| Active: 20 mW | `ENERGY_ACTIVE_PER_MS = 200` (units = mJ × 10000 per ms) |
| Sleep: 0.5 mW | `ENERGY_SLEEP_PER_MS = 5` |
| Radio: +50 mW | `ENERGY_RADIO_PER_MS = 500` (incremental on top of active) |
| 128 KB RAM | Static allocation only; no `malloc`; per-task stacks bounded by fixed TCB size |
| 4 KB scratchpad | Critical structs (`g_sat`, `g_runtime`) placed first in `.bss` to benefit from fast-region locality |

**Additional assumptions:**
- Simulated time advances in 1-second ticks (coarser than the 10 ms tick in spec; sufficient for 1800 s horizon and matches the 5 s / 10 s / 20 s / 60 s task periods).
- Memory layout (notional): `.text` at 0x0000, `.data`/`.bss` at 0x4000, per-task stacks at 0x10000 growing downward, debris catalog static buffer at 0x14000.

---

## 3. OS / Runtime Design

### 3.1 Scheduler

**Type:** Priority-based preemptive simulation via simulated timer tick.

At each 1 ms tick, the scheduler:
1. Releases any periodic task whose `next_release_ms ≤ system_time_ms`
2. Selects the READY task with the lowest priority number (highest urgency)
3. Executes it to completion (cooperative within a tick)
4. Updates state: periodic → WAITING, aperiodic → SUSPENDED, idle → stays READY

**Rate Monotonic assignment** (Liu & Layland 1973): shorter period → higher priority.

| Task | Period | Priority |
|------|--------|----------|
| T3 Maneuver | aperiodic | **0** (urgent — above all periodic) |
| T1 Orbit | 5 s | 1 |
| T2 Risk | 10 s | 2 |
| T4 Telemetry | 20 s | 3 |
| T6 Transmit | 60 s | 4 |
| T5 Idle | — | 255 |

T3 is assigned priority 0 (highest) because a HIGH-RISK event requires immediate response — higher urgency than the periodic orbit update itself.

### 3.2 Task Control Blocks

```c
typedef struct {
    uint8_t     id;
    const char *name;
    void      (*func)(void);     // task function pointer
    uint32_t    period_ms;       // 0 = aperiodic
    uint32_t    next_release_ms; // next scheduled activation
    uint8_t     priority;        // lower = higher urgency
    TaskState   state;           // READY/WAITING/RUNNING/SUSPENDED
    uint64_t   *cycle_counter;   // points into g_runtime for per-task accounting
} TCB;
```

### 3.3 Power Management Policy

- **Active state**: entered when any task (T1–T4, T6) runs. `runtime_tick_active()` charges energy at 20 mW per ms.
- **Sleep state**: entered when only T5 (idle) runs. `runtime_tick_sleep()` charges at 0.5 mW. The scheduler maximises sleep time by immediately yielding when no real task is READY.
- **Radio state**: T6 activates radio during the TX window. `runtime_tick_radio()` adds the 50 mW increment on top of active.
- **Duty cycle**: in the sample 1800 s run, CPU utilisation is 75%, sleep 25% (T5 fires in the gaps between periodic tasks). Longer simulation horizons with less frequent HIGH-RISK events will drive sleep fraction higher.

### 3.4 Memory Management

No dynamic allocation (`malloc` not used). All buffers are static:

| Buffer | Location | Size |
|--------|----------|------|
| `g_debris[MAX_DEBRIS]` | `.bss` | 64 × 28 bytes = 1,792 bytes |
| `g_runtime` | `.bss` | 80 bytes |
| `s_risk[MAX_DEBRIS]` | stack (T2 scope) | 64 × 16 bytes = 1,024 bytes |
| `s_telem.buf[16]` | `.bss` | 16 × 28 bytes = 448 bytes |
| JSON parse buffer | heap-once (freed after load) | ≤ 1 MB, then released |

Total static footprint: ~5 KB, well within 128 KB RAM.

---

## 4. Architecture-Aware Implementation

### 4.1 Fixed-Point Arithmetic

All physical quantities are Q16.16:
- Upper 16 bits: integer part; lower 16 bits: fractional
- `Q16_MUL(a,b)` uses 64-bit intermediate: `((int64_t)a * b) >> 16`
- `Q16_DIV(a,b)` uses 64-bit shift: `((int64_t)a << 16) / b`

**Why Q16.16 for orbital mechanics:**
At LEO (r ≈ 6771 km), Q16.16 gives ~15 cm resolution in position (65536 fractional steps per km). This is adequate for proximity detection at the 100 m – 10 km scales relevant to collision avoidance.

**Overflow guard:** The radius formula `r = a*(1 - e*cos(E))` is used instead of `sqrt(x² + y²)`. Squaring a 6771 km Q16 value (`6771 << 16 ≈ 443,629,568`) would overflow int32 on the multiply step. The ellipse formula avoids this entirely.

### 4.2 Trigonometry (Bhaskara I)

```
sin(x) ≈ 16x(π - |x|) / (5π² - 4|x|(π - |x|))
```
- Max error: 0.17% across [−π, π]
- Requires only 4 multiplies and 1 divide in Q16
- No lookup table — fits entirely in registers
- cos(x) = sin(x + π/2)

On the abstract MIPS CPU, each multiply costs 3 cycles and divide costs ~10 cycles. One Bhaskara evaluation ≈ 22 cycles vs. ~200 cycles for a software Taylor-series sine.

### 4.3 Assembly Optimisations (RISC-V Kernels)

File: `asm/runtime_kernels_riscv32.s`

**Q16 multiply:** `mul` and `mulh` placed back-to-back. On in-order RISC-V pipelines, this allows the hardware to begin fetching the high-word as the low-word multiply completes, removing the read-after-write stall.

**Newton-Raphson unrolling:** The 5-iteration Kepler loop is unrolled. Each iteration has a conditional branch (`if converged, break`). In the rolled version, 5 taken branches × 2 cycles = 10 wasted cycles per satellite per T1 invocation. Unrolling eliminates all 5 branches.

**Load-use scheduling:** After every `lw` that feeds into an arithmetic instruction, a non-dependent instruction is inserted (e.g., the `mv` for a different register) to fill the 1-cycle stall slot.

### 4.4 Data Layout Decisions

- `g_sat` and `g_runtime` are the hottest structs (accessed in every task). Placing them at the start of `.bss` keeps them within the notional 4 KB scratchpad, eliminating the +3 cycle off-chip penalty on every field access.
- The debris catalog `g_debris[]` is accessed sequentially in T2, which is cache-friendly for a simple direct-mapped cache.
- `TelemetryPacket` uses `#pragma pack(push,1)` to remove padding — reduces the byte count CRC must cover and matches real satellite downlink frame requirements.

---

## 5. Orbital Dynamics & Collision Risk

### 5.1 Propagation Model

Two-body Keplerian propagation with Newton-Raphson Kepler equation solver. For each 5-second step:
1. Advance mean anomaly: `M += n * dt`
2. Solve `E - e*sin(E) = M` for eccentric anomaly E (5 Newton-Raphson iterations)
3. Compute radius: `r = a*(1 - e*cos(E))`
4. Update polar angle via angular velocity integration: `θ += ω * dt`

Debris uses linear interpolation (`r += vr*dt`, `θ += (vt/r)*dt`) as specified.

### 5.2 Proximity Metric & Risk Classification

```
proximity = |Δr_m| + |Δθ_mdeg| / 200
```
The /200 factor converts millidegrees to approximate metres at LEO (1 mdeg arc ≈ 5 m at r = 6.77 × 10⁶ m).

Thresholds scale with debris physical size:
- HIGH-RISK: `proximity < size_cm × 100`  (e.g. 15 cm debris → HIGH if within 1,500 m)
- WATCH:     `proximity < size_cm × 1000` (e.g. 15 cm debris → WATCH within 15,000 m)

### 5.3 Maneuver Planning

T3 evaluates a 2×2 candidate grid:
- Tangential burn: ΔV ∈ {−3, +3} cm/s
- Radial offset: Δr ∈ {−1, +1} m

For each candidate, the satellite state is copied (no global mutation), the maneuver applied, and both satellite and target debris are propagated 10 s forward. The candidate producing the largest predicted separation is selected. This directly optimises the maneuver effectiveness metric from section 7.3 of the spec.

---

## 6. Part 2: Hardware Accelerator Design

### 6.1 CORDIC Hyperbolic Algorithm

Standard hyperbolic CORDIC (Walther 1971) converges for |x| ≤ 1.118. This was insufficient for sigmoid/tanh which need inputs up to ±3–4 for full curve coverage.

**Solution:** Prepend 5 additional i=1 iterations (shift by 1, add/subtract atanh(2⁻¹)).
Each extra iteration extends the convergence bound by ~2×. Five iterations extend to |x| ≤ 3.86.

The inverse gain constant K_inv was recomputed for the 23-step sequence:
```
K_inv = 1 / ∏ cosh(atanh(2^{-shift_i}))  for all 23 steps
K_inv = 2.47875  →  FP_K_H_INV = 32'h00027A8F
```

Sigmoid uses the identity: `σ(x) = (tanh(x/2) + 1) / 2`
This reuses the TANH path with a pre-scaling of the input.

### 6.2 State Machine

The FSM has 10 states:

```
IDLE → (relu)  → RELU → IDLE
IDLE → (lrelu) → LRELU_CALC → LRELU_OUT → IDLE
IDLE → (sigm/tanh) → CORDIC_INIT → CORDIC_ITER (×23) → CORDIC_GAIN
     → (tanh) TANH_OUT → IDLE
     → (sigm) SIGMOID_POST → SIGM_OUT → IDLE
```

### 6.3 Saturation Arithmetic

All additions and subtractions use the `sat_add`/`sat_sub` functions:
```verilog
full = {a[31], a} + {b[31], b};  // 33-bit
if (full[32:31] == 2'b01) result = INT32_MAX;  // positive overflow
if (full[32:31] == 2'b10) result = INT32_MIN;  // negative overflow
```
This prevents wrap-around on inputs near the Q16.16 boundary.

---

## 7. Known Limitations

1. **Orbital angle precision**: Omega-based angle integration drifts over long simulations. A full atan2 from Keplerian x,y would be more accurate but costs ~40 extra Q16 operations per step.
2. **Single-target maneuver**: T3 targets only the highest-proximity HIGH-RISK object per window. Multi-body avoidance is future work.
3. **2D orbital model**: Real LEO conjunction analysis requires 3D TLE/SGP4 propagation.
4. **No catalog uplink update**: Ground-truth catalog updates every 10 s (per spec) are not yet handled; the initial catalog is used throughout.
5. **CORDIC area**: 5,277 LUTs is modest but the IOB count (119 > 106 available) is over-mapped for standalone synthesis; in-context with PicoRV32 this resolves as the IOBs are internal signals.

---

## 8. References

1. Liu, C.L. & Layland, J.W. — "Scheduling algorithms for multiprogramming in a hard real-time environment", JACM Vol. 20 No. 1, 1973
2. Walther, J.S. — "A unified algorithm for elementary functions", AFIPS Spring Joint Computer Conference, 1971
3. Bhaskara I sine approximation — Wikipedia / original Sanskrit source (628 CE)
4. PicoRV32 PCPI specification — https://github.com/YosysHQ/picorv32
5. Patterson & Hennessy — "Computer Organisation and Design: RISC-V Edition", 2017
