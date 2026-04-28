#ifndef ML_ACTIVATIONS_H
#define ML_ACTIVATIONS_H

#include "physics.h"   /* q16_t, Q16_* macros */

/* ============================================================
 * ml_activations.h — software execution model of Part2_Hardware's
 * PCPI activation instructions (pcpi_activations.v).
 *
 * WHY THIS FILE EXISTS:
 * Part 1 (this OS) and Part 2 (the RTL accelerator) started as two
 * independent HackRush deliverables sharing only a Q16.16 convention.
 * This module closes that gap: T2's risk classifier (tasks.c) now
 * calls these four functions to compute a continuous risk-confidence
 * score, using EXACTLY the same instruction semantics, funct7 mapping,
 * and Q16.16 saturation behavior as pcpi_activations.v (see also
 * Part2_Hardware/demo.c's HOST_SIM reference path, which this mirrors).
 *
 * THIS IS A SOFTWARE MODEL, NOT REAL HARDWARE:
 * Part 1 runs on a host-simulated abstract CPU (runtime.c), not an
 * actual PicoRV32 + FPGA. There is no PCPI bus to issue a real custom
 * instruction across. What this module DOES provide honestly:
 *   1. The exact same input/output behavior the RTL implements, so a
 *      reader can see what "using the accelerator" would compute.
 *   2. Cycle costs charged into runtime accounting (see runtime.h
 *      CYCLES_PCPI_* constants) that match the RTL's measured latency
 *      table in Part2_Hardware/vivado_utilization.txt, so the OS's
 *      resource report reflects what calling real silicon would cost
 *      — not what it costs to run this software stand-in.
 * Genuine PCPI wiring would require Part 1 to actually run on PicoRV32
 * silicon/simulation instead of the host CPU model; that is a larger,
 * separate undertaking tracked in the README's roadmap.
 * ============================================================ */

/** rd = max(x, 0) */
q16_t ml_relu(q16_t x);

/** rd = (x > 0) ? x : (alpha == 0 ? x >> 3 : x * alpha).
 *  alpha == 0 selects the hardware's default slope (1/8 via shift),
 *  matching pcpi_activations.v's L_RELU behavior when rs2 == 0. */
q16_t ml_l_relu(q16_t x, q16_t alpha);

/** rd = sigmoid(x), computed via the same domain-extended hyperbolic
 *  CORDIC algorithm as pcpi_activations.v (software reference, not
 *  a synthesized CORDIC loop — see file header). */
q16_t ml_sigm_approx(q16_t x);

/** rd = tanh(x), same algorithm family as ml_sigm_approx. */
q16_t ml_tanh_approx(q16_t x);

#endif /* ML_ACTIVATIONS_H */
