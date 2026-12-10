/* DC motor plant model (armature-controlled), continuous time.
 *
 *   L di/dt = V - R i - Ke w
 *   J dw/dt = Kt i - b w - T_load
 *
 * Integrated with fixed-step RK4. The input voltage is held constant
 * between calls (zero-order hold), which is what a DAC/PWM does.
 */
#ifndef PLANT_H
#define PLANT_H

typedef struct {
    double J;   /* rotor inertia          [kg m^2]   */
    double b;   /* viscous friction       [N m s]    */
    double Kt;  /* torque constant        [N m / A]  */
    double Ke;  /* back-EMF constant      [V s / rad]*/
    double R;   /* armature resistance    [ohm]      */
    double L;   /* armature inductance    [H]        */
} motor_params_t;

typedef struct {
    double i;   /* armature current [A]     */
    double w;   /* shaft speed      [rad/s] */
} motor_state_t;

/* Small brushed DC motor, parameters from the classic CTMS
 * (Univ. of Michigan) position-control example. Mechanical time
 * constant ~17 ms, electrical ~0.7 ms: fast enough that millisecond
 * timing errors in the controller actually matter. */
motor_params_t motor_default_params(void);

/* Advance the state by `dt` seconds with input voltage `v` and load
 * torque `tl`, using RK4 sub-steps no longer than `h_max`. */
void motor_step(const motor_params_t *p, motor_state_t *x,
                double v, double tl, double dt, double h_max);

/* Steady-state speed for a constant voltage and load (for tests). */
double motor_steady_speed(const motor_params_t *p, double v, double tl);

#endif
