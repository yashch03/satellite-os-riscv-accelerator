/* =============================================================================
 * demo.c — Part 2 Demo Program (HackRush 2026, Task 7)
 *
 * Exercises the four custom PCPI instructions implemented in
 * pcpi_activations.v: RELU, L_RELU, SIGM_APPROX, TANH_APPROX.
 *
 * Custom instruction encoding (must match pcpi_activations.v / tb_pcpi_activations.v):
 *   opcode = 7'b0101011   (RISC-V "custom-1" instruction space)
 *   funct3 = 3'b000
 *   funct7 : 0000000 = RELU | 0000001 = L_RELU
 *            0000010 = SIGM_APPROX | 0000011 = TANH_APPROX
 *   rd = rs1 OP rs2   (all operands Q16.16 fixed-point, saturating)
 *
 * ---------------------------------------------------------------------------
 * TWO BUILD MODES
 *
 * 1) HOST_SIM (default — plain gcc, no RISC-V toolchain required):
 *      cc -O2 -o demo demo.c
 *      ./demo
 *    The custom instructions are replaced by an equivalent
 *    double-precision -> Q16.16 SOFTWARE REFERENCE, so this mode builds
 *    and runs anywhere as a correctness sanity check — this is exactly
 *    the "comparison against double-precision software results" that
 *    the problem statement's dataset section asks for (section 6).
 *    It does NOT exercise the actual hardware path.
 *
 * 2) RV32_HW (cross-compiled for the real PicoRV32 target):
 *      riscv32-unknown-elf-gcc -march=rv32i -mabi=ilp32 -nostdlib -static \
 *          -ffreestanding -O2 -DRV32_HW -o demo.elf demo.c
 *      (or, if you only have a riscv64 cross toolchain installed:
 *       riscv64-linux-gnu-gcc -march=rv32i -mabi=ilp32 -nostdlib -static \
 *           -ffreestanding -O2 -DRV32_HW -o demo.elf demo.c)
 *    Verified: objdump confirms the four custom instructions are emitted
 *    with opcode bits [6:0] = 0101011 and funct7 = 0/1/2/3 respectively,
 *    exactly matching pcpi_activations.v's decode logic.
 *    Here the custom instructions are emitted as raw R-type encodings via
 *    the `.insn r` GCC/binutils directive and actually retire on the PCPI
 *    coprocessor. Results are written to RESULTS_BASE, a fixed memory
 *    address that a testbench/memory-dump can inspect post-simulation.
 *
 *    NOTE: RESULTS_BASE below is a PLACEHOLDER. The organizer-provided
 *    top-level (picorv32.v + its memory map / linker script) was not
 *    distributed with this deliverable, so this address must be updated
 *    to match wherever your SoC wrapper maps writable RAM before flashing
 *    this onto the actual harness. The instruction encodings themselves
 *    are harness-independent and match the RTL exactly.
 * ============================================================================= */

#include <stdint.h>

#if !defined(HOST_SIM) && !defined(RV32_HW)
#define HOST_SIM   /* default: build and run with a plain host compiler */
#endif

/* ---- Q16.16 fixed-point (matches Part1_Software/include/physics.h) ---- */
typedef int32_t q16_t;
typedef int64_t q16_wide_t;

#define FLOAT_TO_Q16(f)  ((q16_t)((f) * 65536.0))
#define Q16_TO_FLOAT(q)  ((double)(q) / 65536.0)
#define Q16_ZERO         ((q16_t)0)

/* Default leaky-ReLU slope used when rs2 == 0 (matches pcpi_activations.v) */
#define LRELU_DEFAULT_ALPHA_SHIFT 3   /* alpha = 1/8 via arithmetic shift */

/* ---------------------------------------------------------------------- */
#if defined(RV32_HW)

/* Fixed scratch address for result inspection — SEE NOTE ABOVE. */
#define RESULTS_BASE ((volatile q16_t *)0x00002000)
#define DONE_FLAG    (*(volatile uint32_t *)0x00002100)

static inline q16_t hw_relu(q16_t rs1) {
    q16_t rd;
    asm volatile (".insn r 0x2B, 0, 0x00, %0, %1, %2"
                  : "=r"(rd) : "r"(rs1), "r"(Q16_ZERO));
    return rd;
}

static inline q16_t hw_l_relu(q16_t rs1, q16_t alpha /* 0 = use HW default */) {
    q16_t rd;
    asm volatile (".insn r 0x2B, 0, 0x01, %0, %1, %2"
                  : "=r"(rd) : "r"(rs1), "r"(alpha));
    return rd;
}

static inline q16_t hw_sigm_approx(q16_t rs1) {
    q16_t rd;
    asm volatile (".insn r 0x2B, 0, 0x02, %0, %1, %2"
                  : "=r"(rd) : "r"(rs1), "r"(Q16_ZERO));
    return rd;
}

static inline q16_t hw_tanh_approx(q16_t rs1) {
    q16_t rd;
    asm volatile (".insn r 0x2B, 0, 0x03, %0, %1, %2"
                  : "=r"(rd) : "r"(rs1), "r"(Q16_ZERO));
    return rd;
}

#define RELU(x)         hw_relu(x)
#define L_RELU(x, a)    hw_l_relu((x), (a))
#define SIGM_APPROX(x)  hw_sigm_approx(x)
#define TANH_APPROX(x)  hw_tanh_approx(x)

#else /* HOST_SIM — software reference, no hardware dependency */

#include <math.h>
#include <stdio.h>

static inline q16_t hw_relu(q16_t rs1) {
    return (rs1 > 0) ? rs1 : 0;
}

static inline q16_t hw_l_relu(q16_t rs1, q16_t alpha) {
    if (rs1 > 0) return rs1;
    if (alpha == 0) return rs1 >> LRELU_DEFAULT_ALPHA_SHIFT;   /* default alpha = 1/8 */
    q16_wide_t scaled = ((q16_wide_t)rs1 * alpha) >> 16;
    return (q16_t)scaled;
}

static inline q16_t hw_sigm_approx(q16_t rs1) {
    double x = Q16_TO_FLOAT(rs1);
    double y = 1.0 / (1.0 + exp(-x));
    return FLOAT_TO_Q16(y);
}

static inline q16_t hw_tanh_approx(q16_t rs1) {
    double x = Q16_TO_FLOAT(rs1);
    double y = tanh(x);
    return FLOAT_TO_Q16(y);
}

#define RELU(x)         hw_relu(x)
#define L_RELU(x, a)    hw_l_relu((x), (a))
#define SIGM_APPROX(x)  hw_sigm_approx(x)
#define TANH_APPROX(x)  hw_tanh_approx(x)

#endif

/* ---------------------------------------------------------------------- */
/* A small, fixed set of demo inputs spanning positive, negative, zero,
 * and the extended CORDIC domain (|x| up to 3.5, per Design_Report.md).
 *
 * RV32_HW uses pre-computed Q16.16 integer literals directly (no runtime
 * float-to-fixed conversion) so the freestanding build needs no soft-float
 * libgcc helpers (__muldf3/__fixdfsi) that aren't available with -nostdlib.
 * HOST_SIM uses plain doubles and converts via FLOAT_TO_Q16 at runtime,
 * since it links against a full libc anyway. Both lists represent the
 * same nine values: -3.5, -2.0, -1.0, -0.5, 0.0, 0.5, 1.0, 2.0, 3.5. */

#if defined(RV32_HW)

static const q16_t DEMO_INPUTS_Q16[] = {
    -229376, -131072, -65536, -32768, 0, 32768, 65536, 131072, 229376
};
#define NUM_DEMO_INPUTS (sizeof(DEMO_INPUTS_Q16) / sizeof(DEMO_INPUTS_Q16[0]))

/* Minimal freestanding entry point — no libc, no printf. */
void _start(void) {
    int i;
    volatile q16_t *out = RESULTS_BASE;

    for (i = 0; i < (int)NUM_DEMO_INPUTS; i++) {
        q16_t x = DEMO_INPUTS_Q16[i];

        out[i * 4 + 0] = RELU(x);
        out[i * 4 + 1] = L_RELU(x, Q16_ZERO);
        out[i * 4 + 2] = SIGM_APPROX(x);
        out[i * 4 + 3] = TANH_APPROX(x);
    }

    DONE_FLAG = 1;
    while (1) {
        asm volatile ("nop");
    }
}

#else

static const double DEMO_INPUTS[] = {
    -3.5, -2.0, -1.0, -0.5, 0.0, 0.5, 1.0, 2.0, 3.5
};
#define NUM_DEMO_INPUTS (sizeof(DEMO_INPUTS) / sizeof(DEMO_INPUTS[0]))

int main(void) {
    unsigned i;

    printf("=== PCPI Activation Demo (HOST_SIM reference mode) ===\n");
    printf("%-8s %-10s %-12s %-12s %-12s\n", "x", "RELU(x)", "L_RELU(x)", "SIGM(x)", "TANH(x)");

    for (i = 0; i < NUM_DEMO_INPUTS; i++) {
        q16_t x = FLOAT_TO_Q16(DEMO_INPUTS[i]);

        q16_t r_relu = RELU(x);
        q16_t r_lrelu = L_RELU(x, Q16_ZERO);
        q16_t r_sigm = SIGM_APPROX(x);
        q16_t r_tanh = TANH_APPROX(x);

        printf("%-8.3f %-10.5f %-12.5f %-12.5f %-12.5f\n",
               DEMO_INPUTS[i],
               Q16_TO_FLOAT(r_relu),
               Q16_TO_FLOAT(r_lrelu),
               Q16_TO_FLOAT(r_sigm),
               Q16_TO_FLOAT(r_tanh));
    }

    printf("\nNote: HOST_SIM uses double-precision math.h reference functions,\n");
    printf("not the CORDIC hardware path. Build with -DRV32_HW and a RISC-V\n");
    printf("toolchain to exercise the actual pcpi_activations.v instructions.\n");

    return 0;
}

#endif
