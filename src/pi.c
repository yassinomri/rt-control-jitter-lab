#include "pi.h"

void pi_init(pi_ctrl_t *c, double kp, double ki, double ts,
             double u_min, double u_max, int use_measured_dt)
{
    c->kp = kp;
    c->ki = ki;
    c->ts = ts;
    c->u_min = u_min;
    c->u_max = u_max;
    c->use_measured_dt = use_measured_dt;
    c->integ = 0.0;
}

static double clamp(double x, double lo, double hi)
{
    return x < lo ? lo : (x > hi ? hi : x);
}

double pi_update(pi_ctrl_t *c, double ref, double meas, double dt_meas)
{
    double e  = ref - meas;
    double dt = c->use_measured_dt ? dt_meas : c->ts;

    double i_new = c->integ + c->ki * dt * e;
    double u     = c->kp * e + i_new;
    double u_sat = clamp(u, c->u_min, c->u_max);

    /* Conditional integration: only accept the new integrator value
     * if we are not saturated, or if the error drives us back out of
     * saturation. Prevents windup during large steps. */
    if (u == u_sat || (u > c->u_max && e < 0) || (u < c->u_min && e > 0))
        c->integ = i_new;

    return u_sat;
}
