#include "experiment.h"
#include <math.h>
#include <string.h>

scenario_t default_scenario(void)
{
    scenario_t s = {
        .duration = 0.40,
        .ref      = 100.0,   /* rad/s, ~955 rpm */
        .t_load   = 0.20,
        .load     = 0.005,   /* N m */
        .h        = 5e-6,
    };
    return s;
}

void ctx_init(sim_ctx_t *c, const scenario_t *sc, FILE *trace, double trace_dt)
{
    memset(c, 0, sizeof(*c));
    c->mp = motor_default_params();
    c->sc = *sc;
    c->trace = trace;
    c->trace_dt = trace_dt;
    c->m.t_settle = -1.0;
    if (trace)
        fprintf(trace, "t,ref,w,u,i\n");
}

/* Integrate the plant from c->t to t_to in steps of h, accumulating
 * metrics on the fine grid (not only at controller samples, which
 * would hide inter-sample behaviour). */
void ctx_advance(sim_ctx_t *c, double t_to)
{
    const scenario_t *s = &c->sc;
    while (c->t < t_to - 1e-12) {
        double h = s->h;
        if (c->t + h > t_to)
            h = t_to - c->t;
        double tl = (c->t >= s->t_load) ? s->load : 0.0;
        motor_step(&c->mp, &c->x, c->u, tl, h, s->h);
        c->t += h;

        double e = s->ref - c->x.w;
        c->m.iae += fabs(e) * h;

        if (c->t < s->t_load) {
            c->m.iae_track += fabs(e) * h;
            double os = (c->x.w - s->ref) / s->ref * 100.0;
            if (os > c->m.overshoot)
                c->m.overshoot = os;
            /* settling: last time the error left the 2% band */
            if (fabs(e) <= 0.02 * s->ref) {
                if (!c->settled_since_valid) {
                    c->settled_since_valid = 1;
                    c->settled_since = c->t;
                }
            } else {
                c->settled_since_valid = 0;
            }
        } else {
            c->m.iae_reject += fabs(e) * h;
            double dip = s->ref - c->x.w;
            if (dip > c->m.load_dip)
                c->m.load_dip = dip;
        }

        if (c->trace && c->t >= c->trace_next) {
            fprintf(c->trace, "%.6f,%.3f,%.4f,%.4f,%.5f\n",
                    c->t, s->ref, c->x.w, c->u, c->x.i);
            c->trace_next += c->trace_dt;
        }
    }
}

void ctx_finish(sim_ctx_t *c)
{
    if (c->settled_since_valid)
        c->m.t_settle = c->settled_since;
}
