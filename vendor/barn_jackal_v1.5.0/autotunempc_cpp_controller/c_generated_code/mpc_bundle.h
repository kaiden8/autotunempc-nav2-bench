#ifndef MPC_BUNDLE_H
#define MPC_BUNDLE_H

/* Sizes for the generated controller. Callers allocate these on the stack. */
#define MPC_NX 3
#define MPC_NU 2
#define MPC_ND 2
#define MPC_HORIZON 30
#define MPC_RTI 1
#define MPC_HAS_TERRAIN_PARAM 1

/* Linearized iteration. Projected gradient on one linearization of f at the current (x, u, d). Not a full nonlinear SQP. Not acados SQP-RTI. */
/* mpc_observer_update and mpc_compute_u0 do not allocate. Zero heap. */
void mpc_observer_update(
    const double* x_hat,
    const double* d_hat,
    const double* u_prev,
    const double* y_meas,
    double* x_hat_next,
    double* d_hat_next);

void mpc_compute_u0(
    const double* x_hat,
    const double* d_hat,
    const double* x_ref,
    const double* u_prev,
    double* u0);

void mpc_compute_u0_terrain(
    const double* x_hat,
    const double* d_hat,
    const double* x_ref,
    const double* u_prev,
    double alpha_terrain,
    double* u0);

#endif
