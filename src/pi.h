/* Discrete PI speed controller with output saturation and
 * conditional-integration anti-windup.
 *
 * Two variants, selected by `use_measured_dt`:
 *   0 - "naive": integrates with the nominal period Ts, as most
 *       firmware does. Timing jitter then becomes an error in the
 *       integral gain.
 *   1 - "jitter-aware": integrates with the measured time since the
 *       previous sample.
 */
#ifndef PI_H
#define PI_H

typedef struct {
    double kp, ki;        /* gains                          */
    double u_min, u_max;  /* actuator limits [V]            */
    double ts;            /* nominal sampling period [s]    */
    int use_measured_dt;  /* 0 = nominal Ts, 1 = measured   */

    double integ;         /* integrator state               */
} pi_ctrl_t;

void   pi_init(pi_ctrl_t *c, double kp, double ki, double ts,
               double u_min, double u_max, int use_measured_dt);
double pi_update(pi_ctrl_t *c, double ref, double meas, double dt_meas);

#endif
