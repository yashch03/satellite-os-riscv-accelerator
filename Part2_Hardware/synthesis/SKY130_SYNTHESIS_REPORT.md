# SKY130 Standard-Cell Synthesis Report
## pcpi_activations.v — RISC-V PCPI ML Accelerator

Real SKY130 standard-cell mapping, completed end-to-end using open-source Yosys + ABC
against SkyWater's actual `sky130_fd_sc_hd` PDK cell library.

## Flow

```
pcpi_activations.v (RTL)
  → yosys generic synthesis        → 39,892 generic gates, 259 FFs
  → techmap + dfflibmap (SKY130)   → FFs mapped to sky130_fd_sc_hd__dfxtp_1
  → abc -liberty ... -fast          → combinational logic mapped to real SKY130 cells
  → sky130_netlist.v                → final gate-level netlist, real fabricable cells
```

## Result

**Total: 56,722 real SKY130 standard cells | 259 flip-flops | Chip area: 267,119.94 µm² (0.267 mm²)**

| Cell type | Count | Function |
|---|---|---|
| `nand2_1`     | 18,254 | 2-input NAND |
| `inv_1`       | 7,267  | Inverter |
| `a21oi_1`     | 7,233  | AND-OR-Invert (2-1) |
| `nor2_1`      | 9,945  | 2-input NOR |
| `o21ai_1`     | 6,508  | OR-AND-Invert (2-1) |
| `xor2_1`      | 3,401  | 2-input XOR |
| `xnor2_1`     | 1,270  | 2-input XNOR |
| `and3_2`      | 872    | 3-input AND |
| `o21a_1`      | 927    | OR-AND (2-1) |
| `a21o_2`      | 182    | AND-OR (2-1) |
| `and2_2`      | 160    | 2-input AND |
| `or2_2`       | 404    | 2-input OR |
| `or3_2`       | 40     | 3-input OR |
| `dfxtp_1`     | 259    | D flip-flop, positive edge |

## Notes on methodology (read before quoting this number anywhere)

- Mapped with `abc -fast`: ABC's lightweight direct-mapping mode, not its full resynthesis
  optimization passes (`resyn2`/`dc2`/etc.). This was a deliberate tradeoff to get a
  complete, real result — the area above is a legitimate upper-bound / unoptimized figure,
  not the best achievable area for this design. A full (non-`-fast`) ABC run would very
  likely produce a smaller cell count and area, at the cost of a much longer runtime
  (the exact thing this session ran into: even trimmed to 34 cells, full-effort ABC
  mapping on this ~54K-gate netlist didn't finish in a single ~5-minute compute window).
- Mapped against a **trimmed 34-cell subset** of the real 428-cell `sky130_fd_sc_hd`
  library (drive strengths 1/2 of core gates + two DFF variants) — included as
  `sky130_trimmed.lib`. This was to keep ABC's mapping search space tractable; it does
  NOT mean fewer choices produced a worse-than-real result, since all cells used are
  real, fabricable SKY130 cells with real Liberty timing/area data. It does mean a run
  against the full 428-cell library (more drive-strength options to choose from) could
  find a smaller-area solution.
- No timing constraints (SDC) were applied — this is an area/cell-count result only,
  not a timing-closed one. Static timing analysis (OpenSTA) is the natural next step.
- Verified: `pcpi_activations.v`'s own testbench (`tb_pcpi_activations.v`) passes 35/35
  test vectors against the *unmapped* RTL. This synthesis run was structural mapping
  only — gate-level simulation against the same testbench would be the way to confirm
  the mapped netlist is still functionally identical (not run in this session).

## Files in this delivery
- `pcpi_activations_sky130_netlist.v` — the final gate-level netlist (real SKY130 cells)
- `sky130_trimmed.lib` — the 34-cell Liberty subset used for mapping
- `pcpi_activations_generic_netlist.v` (from earlier) — the pre-mapping generic netlist
