#include "plant.h"
#include <math.h>

motor_params_t motor_default_params(void)
{
    motor_params_t p = {
        .J  = 3.2284e-6,
        .b  = 3.5077e-6,
        .Kt = 0.0274,
        .Ke = 0.0274,
        .R  = 4.0,
        .L  = 2.75e-3,
    };
    return p;
}

static void deriv(const motor_params_t *p, const motor_state_t *x,
                  double v, double tl, motor_state_t *dx)
{
    dx->i = (v - p->R * x->i - p->Ke * x->w) / p->L;
    dx->w = (p->Kt * x->i - p->b * x->w - tl) / p->J;
}

static void rk4(const motor_params_t *p, motor_state_t *x,
                double v, double tl, double h)
{
    motor_state_t k1, k2, k3, k4, t;

    deriv(p, x, v, tl, &k1);
    t.i = x->i + 0.5 * h * k1.i; t.w = x->w + 0.5 * h * k1.w;
    deriv(p, &t, v, tl, &k2);
    t.i = x->i + 0.5 * h * k2.i; t.w = x->w + 0.5 * h * k2.w;
    deriv(p, &t, v, tl, &k3);
    t.i = x->i + h * k3.i;       t.w = x->w + h * k3.w;
    deriv(p, &t, v, tl, &k4);

    x->i += h / 6.0 * (k1.i + 2 * k2.i + 2 * k3.i + k4.i);
    x->w += h / 6.0 * (k1.w + 2 * k2.w + 2 * k3.w + k4.w);
}

void motor_step(const motor_params_t *p, motor_state_t *x,
                double v, double tl, double dt, double h_max)
{
    if (dt <= 0.0)
        return;
    int n = (int)ceil(dt / h_max);
    double h = dt / n;
    for (int k = 0; k < n; k++)
        rk4(p, x, v, tl, h);
}

double motor_steady_speed(const motor_params_t *p, double v, double tl)
{
    /* di/dt = 0, dw/dt = 0  ->  solve 2x2 linear system */
    /* R i + Ke w = v ;  Kt i - b w = tl */
    double det = p->R * (-p->b) - p->Ke * p->Kt;
    return (p->R * tl - p->Kt * v) / det;
}
