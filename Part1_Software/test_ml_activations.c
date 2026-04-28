#include <stdio.h>
#include <stdint.h>
#include <math.h>
#include "ml_activations.h"

static q16_t r2q(double r) { return (q16_t)(int32_t)(r * 65536.0); }
static double q2r(q16_t q) { return (double)q / 65536.0; }

static int pass = 0, fail = 0;

static void chk(const char *name, q16_t got_q, double exp, double tol) {
    double got = q2r(got_q);
    double err = got - exp;
    if (err < 0) err = -err;
    if (err <= tol) {
        printf("  [PASS] %-18s Got:%f Exp:%f\n", name, got, exp);
        pass++;
    } else {
        printf("  [FAIL] %-18s Got:%f Exp:%f Err:%f\n", name, got, exp, err);
        fail++;
    }
}

int main(void) {
    printf("--- RELU ---\n");
    chk("RELU( 2.5)",   ml_relu(r2q(2.5)),    2.5,    0.001);
    chk("RELU( 0.001)", ml_relu(r2q(0.001)),  0.001,  0.001);
    chk("RELU( 100.0)", ml_relu(r2q(100.0)),  100.0,  0.002);
    chk("RELU(-2.5)",   ml_relu(r2q(-2.5)),   0.0,    0.001);
    chk("RELU(-100.0)", ml_relu(r2q(-100.0)), 0.0,    0.001);
    chk("RELU( 0.0)",   ml_relu(0),           0.0,    0.001);
    chk("RELU(INT_MAX)",ml_relu(0x7FFFFFFF),  32767.9,0.1);
    chk("RELU(INT_MIN)",ml_relu((int32_t)0x80000000), 0.0, 0.001);

    printf("--- L_RELU ---\n");
    chk("LRELU( 3.0,def)",  ml_l_relu(r2q(3.0), 0),          3.0,    0.001);
    chk("LRELU(-4.0,def)",  ml_l_relu(r2q(-4.0), 0),        -0.5,    0.001);
    chk("LRELU(-1.0,def)",  ml_l_relu(r2q(-1.0), 0),        -0.125, 0.001);
    chk("LRELU( 0.0,def)",  ml_l_relu(0, 0),                 0.0,    0.001);
    chk("LRELU(-5,a=0.2)",  ml_l_relu(r2q(-5.0), r2q(0.2)), -1.0,    0.002);
    chk("LRELU(-10,a=0.01)",ml_l_relu(r2q(-10.0), r2q(0.01)),-0.1,   0.002);
    chk("LRELU( 5,a=0.5)",  ml_l_relu(r2q(5.0), r2q(0.5)),   5.0,    0.001);

    printf("--- TANH ---\n");
    chk("TANH( 0.0)", ml_tanh_approx(0),           0.0,     0.002);
    chk("TANH( 1.0)", ml_tanh_approx(r2q(1.0)),    0.76159, 0.002);
    chk("TANH(-1.0)", ml_tanh_approx(r2q(-1.0)),  -0.76159, 0.002);
    chk("TANH( 0.5)", ml_tanh_approx(r2q(0.5)),    0.46211, 0.002);
    chk("TANH( 2.0)", ml_tanh_approx(r2q(2.0)),    0.96402, 0.002);
    chk("TANH(-2.0)", ml_tanh_approx(r2q(-2.0)),  -0.96402, 0.002);
    chk("TANH( 3.0)", ml_tanh_approx(r2q(3.0)),    0.99505, 0.002);
    chk("TANH( 5.0)sat", ml_tanh_approx(r2q(5.0)), 1.0,     0.002);
    chk("TANH(-5.0)sat", ml_tanh_approx(r2q(-5.0)),-1.0,    0.002);

    printf("--- SIGMOID ---\n");
    chk("SIGM( 0.0)", ml_sigm_approx(0),          0.5,     0.002);
    chk("SIGM( 1.0)", ml_sigm_approx(r2q(1.0)),   0.73105, 0.002);
    chk("SIGM(-1.0)", ml_sigm_approx(r2q(-1.0)),  0.26894, 0.002);
    chk("SIGM( 2.0)", ml_sigm_approx(r2q(2.0)),   0.88079, 0.002);
    chk("SIGM(-2.0)", ml_sigm_approx(r2q(-2.0)),  0.11920, 0.002);
    chk("SIGM( 5.0)", ml_sigm_approx(r2q(5.0)),   0.9933,  0.005);
    chk("SIGM(-5.0)", ml_sigm_approx(r2q(-5.0)),  0.0066,  0.005);
    chk("SIGM( 0.5)", ml_sigm_approx(r2q(0.5)),   0.62245, 0.002);
    chk("SIGM(-0.5)", ml_sigm_approx(r2q(-0.5)),  0.37754, 0.002);
    chk("SIGM(INT_MIN)", ml_sigm_approx((int32_t)0x80000000), 0.0, 0.01);
    chk("SIGM(INT_MAX)", ml_sigm_approx(0x7FFFFFFF), 1.0,     0.01);

    printf("\n=== PASSED:%d FAILED:%d TOTAL:%d ===\n", pass, fail, pass + fail);
    return fail == 0 ? 0 : 1;
}
