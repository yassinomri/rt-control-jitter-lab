/* One closed-loop experiment: speed step at t=0, load-torque step at
 * t = t_load, PI controller sampling the plant with imperfect timing.
 *
 * The plant is simulated in continuous time; only *when* the
 * controller samples and actuates changes between runs. That isolates
 * the effect of timing (jitter, latency) on control performance.
 */
#ifndef EXPERIMENT_H
#define EXPERIMENT_H

#include <stdio.h>
#include "plant.h"
#include "pi.h"

typedef struct {
    double duration;   /* total experiment time [s]                 */
    double ref;        /* speed setpoint [rad/s]                    */
    double t_load;     /* time of load step [s]                     */
    double load;       /* load torque after t_load [N m]            */
    double h;          /* plant integration step [s]                */
} scenario_t;

typedef struct {
    double iae;          /* integral of |e| over whole run [rad]     */
    double iae_track;    /* IAE before load step (tracking)          */
    double iae_reject;   /* IAE after load step (disturbance reject) */
    double overshoot;    /* % over setpoint during tracking phase    */
    double t_settle;     /* 2% settling time of the step [s], -1 = no*/
    double load_dip;     /* max speed drop after load step [rad/s]   */
    long   samples;      /* controller activations                  */
} metrics_t;

/* Simulation context that both the offline and the real-time drivers
 * use: keeps the plant, the held control input and the metrics. */
typedef struct {
    motor_params_t mp;
    motor_state_t  x;
    scenario_t     sc;
    double t;          /* current plant time [s]    */
    double u;          /* control input being held  */
    metrics_t m;
    int    settled_since_valid;
    double settled_since;
    FILE  *trace;      /* optional CSV, may be NULL */
    double trace_dt, trace_next;
} sim_ctx_t;

scenario_t default_scenario(void);
void ctx_init(sim_ctx_t *c, const scenario_t *sc, FILE *trace, double trace_dt);
void ctx_advance(sim_ctx_t *c, double t_to);   /* integrate plant to t_to */
void ctx_finish(sim_ctx_t *c);                 /* finalize metrics        */

#endif
