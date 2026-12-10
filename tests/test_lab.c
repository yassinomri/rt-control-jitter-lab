/* Minimal self-checking tests: plant physics and controller behaviour. */
#include <math.h>
#include <stdio.h>
#include "plant.h"
#include "pi.h"
#include "experiment.h"

static int fails;
#define CHECK(cond, ...) do { \
    if (!(cond)) { fails++; printf("FAIL: "); printf(__VA_ARGS__); printf("\n"); } \
    else { printf("ok:   "); printf(__VA_ARGS__); printf("\n"); } } while (0)

static void test_open_loop_steady_state(void)
{
    motor_params_t p = motor_default_params();
    motor_state_t x = {0};
    motor_step(&p, &x, 6.0, 0.0, 0.5, 5e-6);   /* 0.5 s >> time constants */
    double w_ss = motor_steady_speed(&p, 6.0, 0.0);
    CHECK(fabs(x.w - w_ss) / w_ss < 1e-3,
          "open-loop speed %.3f matches analytic %.3f", x.w, w_ss);
}

static void test_step_size_independence(void)
{
    motor_params_t p = motor_default_params();
    motor_state_t a = {0}, b = {0};
    motor_step(&p, &a, 12.0, 0.0, 0.02, 1e-6);
    motor_step(&p, &b, 12.0, 0.0, 0.02, 2e-5);
    CHECK(fabs(a.w - b.w) < 1e-3, "RK4 converged (h=1us %.5f vs h=20us %.5f)", a.w, b.w);
}

static void test_pi_zero_error_holds(void)
{
    pi_ctrl_t c;
    pi_init(&c, 0.05, 25, 1e-3, -12, 12, 0);
    double u = pi_update(&c, 10, 10, 1e-3);
    CHECK(u == 0.0, "zero error, zero integrator -> zero output");
}

static void test_pi_antiwindup(void)
{
    pi_ctrl_t c;
    pi_init(&c, 0.05, 25, 1e-3, -12, 12, 0);
    for (int i = 0; i < 10000; i++)
        pi_update(&c, 1000, 0, 1e-3);           /* huge error, saturated */
    CHECK(c.integ < 12.0 + 1e-9, "integrator stays bounded under saturation (%.3f)", c.integ);
}

static void test_closed_loop_tracks(void)
{
    scenario_t sc = default_scenario();
    sim_ctx_t ctx;
    ctx_init(&ctx, &sc, NULL, 0);
    pi_ctrl_t c;
    pi_init(&c, 0.05, 25, 1e-3, -12, 12, 0);
    for (int k = 0; k * 1e-3 < sc.duration; k++) {
        ctx_advance(&ctx, k * 1e-3);
        ctx.u = pi_update(&c, sc.ref, ctx.x.w, 1e-3);
    }
    ctx_advance(&ctx, sc.duration);
    ctx_finish(&ctx);
    CHECK(fabs(ctx.x.w - sc.ref) < 0.02 * sc.ref,
          "closed loop ends within 2%% of setpoint (w=%.2f)", ctx.x.w);
    CHECK(ctx.m.t_settle > 0 && ctx.m.t_settle < sc.t_load,
          "step settles before the load hits (t_settle=%.4f s)", ctx.m.t_settle);
}

int main(void)
{
    test_open_loop_steady_state();
    test_step_size_independence();
    test_pi_zero_error_holds();
    test_pi_antiwindup();
    test_closed_loop_tracks();
    printf(fails ? "\n%d FAILED\n" : "\nall passed\n", fails);
    return fails != 0;
}
