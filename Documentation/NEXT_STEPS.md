# What's Next

A complete, honest inventory of everything that could reasonably be done next on this
project — organized by area, ordered roughly by payoff-per-effort within each section,
and each item marked with a realistic effort estimate and exactly what "done" would
look like. Nothing here is required; this exists so a decision to skip something is a
choice, not an oversight.

Items already completed this session (PCPI integration, catalog uplink, multi-debris
maneuvers, SKY130 generic synthesis) are **not** repeated here — see the README's
[Beyond the Spec](../README.md#beyond-the-spec) and
[Project History](../README.md#project-history) sections for those.

---

## 1. Physical design (Part 2) — the most natural continuation

The SKY130 synthesis result (`Part2_Hardware/synthesis/`) is a real but partial step
through the RTL-to-GDSII flow. Here's the rest of it, in the order you'd actually do it:

### 1a. Full-effort ABC mapping (smaller, more honest area number)
**Effort: ~30–60 min of compute, on your own machine, not a chat sandbox.**
The current result used `abc -fast` (skips resynthesis optimization) against a trimmed
34-cell library, for reasons documented in `SKY130_SYNTHESIS_REPORT.md`. Re-running
`abc -liberty sky130_fd_sc_hd__tt_025C_1v80.lib` (full 428-cell library, no `-fast`) on
real hardware — not a shared, time-boxed sandbox — will very likely produce a smaller
cell count and area. This is the most direct "finish what was started" item.
```bash
cd Part2_Hardware/synthesis
yosys -p "read_verilog pcpi_activations_generic_netlist.v; hierarchy -check -top pcpi_activations; proc; techmap; opt_clean; dfflibmap -liberty sky130_fd_sc_hd__tt_025C_1v80.lib; abc -liberty sky130_fd_sc_hd__tt_025C_1v80.lib; opt_clean -purge; stat -liberty sky130_fd_sc_hd__tt_025C_1v80.lib; write_verilog sky130_netlist_full.v"
```
**Done looks like:** an updated area number, ideally noticeably smaller than 0.267 mm²,
with the methodology note updated to say "full ABC, full library" instead of the current
caveats.

### 1b. Static timing analysis (OpenSTA) — get an actual clock frequency
**Effort: ~2–4 hours, mostly OpenSTA setup (not in `apt`; build from source or grab a
release binary from the OpenROAD project).**
Needs: the mapped netlist (have it), the same `.lib` file (have it), and a small SDC
file specifying a target clock period on `clk`. Output: worst negative slack (WNS) and
therefore your actual maximum safe clock frequency — the number that turns "we
synthesized this" into "this design runs at X MHz."
**Done looks like:** an STA report checked into `Part2_Hardware/synthesis/`, and a real
MHz number added next to the area number in the README.

### 1c. Gate-level re-verification
**Effort: ~1–2 hours.**
The mapped netlist has never been simulated — only the pre-mapping RTL was checked
against `tb_pcpi_activations.v`'s 35 vectors. Re-run that same testbench against
`sky130_netlist.v` (with SKY130 cell behavioral models, or a generic mapping for
faster simulation) to confirm mapping didn't silently change behavior.
**Done looks like:** the same "35/35 PASSED" line, but against the mapped netlist, not
the RTL — closes the one gap explicitly flagged in `SKY130_SYNTHESIS_REPORT.md`.

### 1d. Floorplan → placement → CTS → routing (OpenROAD) → GDS
**Effort: a weekend for a first clean run, more like a week to actually close timing
without hand-waving.** This is the genuinely large remaining chunk — congestion,
routing failures, and post-placement timing violations are normal here, not signs of
doing it wrong.
Needs: OpenROAD (build from source, or use `OpenROAD-flow-scripts`' `make` wrapper),
plus SKY130's `.lef`/`.tlef` files (physical geometry — different from the `.lib` file
already downloaded, same PDK family).
**Done looks like:** a `.gds` file, plus a placement/routing screenshot worth putting in
the README.

### 1e. DRC (Magic or KLayout)
**Effort: a few hours, once 1d is clean.**
Confirms the GDS is actually manufacturable — no illegal spacing, no shorts. The
natural final step of "RTL to GDSII," which is the exact phrase the original NIELIT
course was built around.

---

## 2. Software (Part 1)

### 2a. Real PicoRV32 execution (replace the host-simulated CPU model)
**Effort: multi-session, genuinely large — this is the one item repeatedly and
correctly called out as too big for a single sitting.**
What it actually requires: the real PicoRV32 RTL (public, on GitHub), a memory-mapped
SoC wrapper connecting PicoRV32 + `pcpi_activations.v` + RAM, a UART model for visible
output (no `printf` on bare silicon), a linker script, and porting `tasks.c`/`os_core.c`
to freestanding firmware with no libc. Every one of those five pieces is individually
approachable; doing all five correctly and getting a working, debuggable result is the
real work.
**Done looks like:** an `iverilog` (or Verilator) simulation of the full SoC — PicoRV32
+ accelerator + a firmware image built from (a port of) Part 1's task logic — producing
output equivalent to today's `output.log`, but from actual RTL execution instead of a
host CPU model.

### 2b. SGP4 propagation (3D orbital mechanics)
**Effort: large, and touches almost every file** — `physics.h`'s `SatState`/
`DebrisEntry`, T2's risk math, the telemetry wire format, every output log, and the
docs all currently assume 2D polar state. This is a redesign, not a patch: decisions
like "does telemetry now carry inclination/RAAN?" need to be made deliberately, not
implied by a diff.
**Done looks like:** either (a) a full 3D state redesign with the wire protocol
explicitly versioned, or (b) a separate, clearly-labeled `sgp4_demo.c` that proves the
propagator works in isolation without disturbing the existing 2D system — the latter is
the more contained, lower-risk way to explore this without a full rewrite.

### 2c. Config-driven risk thresholds
**Effort: ~1 hour.** `HIGH_RISK_MULT`/`WATCH_MULT` are currently compile-time constants
(`physics.h`). Moving them into the scenario JSON (with the current values as defaults)
would let different scenarios model different sensor/conservatism profiles without a
rebuild. Small, contained, genuinely useful.

### 2d. More scenario coverage
**Effort: ~30 min each.** Only three scenarios exist. A scenario stressing `MAX_DEBRIS`
capacity (to exercise the `dropped=` path in uplink handling, never actually hit yet),
and one with zero debris (edge case: does T2/T3 degrade gracefully?) would both be cheap,
concrete additions with immediate CI value.

---

## 3. Repo / process

### 3a. GitHub social preview image
**Effort: 2 minutes, but manual — only you can do this.**
`satellite-os-social-preview.png` was generated earlier this session. Settings →
General → Social preview → Upload an image.

### 3b. `v1.0-hackrush` provenance tag
**Effort: 1 command**, already given in the push instructions.

### 3c. CI for the synthesis flow
**Effort: not worth doing as full CI** — the SKY130 mapping alone took multiple minutes
even scaled down; that's not viable as a per-push GitHub Actions job. If you want any
automation here, the honest version is a *documented, manually-triggered* workflow
(`workflow_dispatch`) rather than one that runs on every push.

### 3d. A short demo video or GIF
**Effort: ~30 min.** A terminal recording of `bash run.sh` on the uplink demo scenario
(catalog update landing mid-run, risk tier flipping, maneuver firing) would read better
on the repo's landing page than another paragraph of README text. Cheap, and this is a
project whose most interesting moments are genuinely visible in the log output.

---

## What I'd actually prioritize, if it were me

1. **1a (full ABC mapping)** — you already have everything needed; it's just compute
   time on a machine that isn't sandboxed and time-boxed the way this session was.
2. **1b (OpenSTA)** — turns "we synthesized this" into a real, checkable performance
   claim, and is the natural resume line the original NIELIT-course conversation was
   chasing in the first place.
3. **2c + 2d** — genuinely one afternoon combined, and closes real (if minor) gaps.
4. Everything else in Part 1/2's larger items (2a, 2b, 1d, 1e) is legitimate, valuable,
   multi-session work — worth doing if the project keeps going, but each deserves its
   own dedicated pass rather than being squeezed into whatever time is left over from
   something else.
