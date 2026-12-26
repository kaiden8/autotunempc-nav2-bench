#include "mpc_bundle.h"
#include "mpc_f_disc.h"
#include "mpc_jac.h"
#include "mpc_f_disc_terrain.h"
#include "mpc_jac_terrain.h"

/* mpc_compute_u0 linearizes once at the current (x, u, d), then takes projected-gradient steps.
   MPC_RTI selects that single linearization. It is not a full nonlinear SQP and not acados SQP-RTI.
   The exported acados controller is a real SQP; SQP_RTI is that backend's one-QP-per-tick mode.
   mpc_observer_update and mpc_compute_u0 use only stack memory. */

#include <math.h>
#include <string.h>

#define NX 3
#define NU 2
#define ND 2
#define NY 3
#define NAUG 5
#define NHORIZON 30
#define FISTA_ITERS 80

static const double STEP0 = 0.014248765304476024;
static const double Q[NX * NX] = {14, 0, 0, 0, 14, 0, 0, 0, 3.5};
static const double R[NU * NU] = {0.080000000000000002, 0, 0, 0.14999999999999999};
static const double RD[NU * NU] = {0.10000000000000001, 0, 0, 0.20000000000000001};
static const double QF[NX * NX] = {45, 0, 0, 0, 45, 0, 0, 0, 14};
static const double NCROSS[NX * NU] = {0, 0, 0, 0, 0, 0};
static const double CX[NX] = {0, 0, 0};
static const double CU[NU] = {0, 0};
static const double CXF[NX] = {0, 0, 0};
static const double UMIN[NU] = {-0.34999999999999998, -1.8999999999999999};
static const double UMAX[NU] = {0.5, 1.8999999999999999};
static const double DUMIN[NU] = {-0.34999999999999998, -0.55000000000000004};
static const double DUMAX[NU] = {0.34999999999999998, 0.55000000000000004};
/* Nominal linear map. Real-time iteration refreshes A, B, and Bd at the current point. */

static const double CAUG[NY * NAUG] = {1, 0, 0, 0, 0, 0, 1, 0, 0, 0, 0, 0, 1, 0, 0};
static const double LGAIN[NAUG * NY] = {0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0};

static void predict(const double* state, const double* control, const double* disturbance, double alpha_terrain, double* next_state) {
#if MPC_HAS_TERRAIN_PARAM
    const casadi_real* arg[4];
    casadi_real* res[1];
    casadi_real alpha_val = isfinite(alpha_terrain) ? alpha_terrain : 1.0;
    if (alpha_val < 0.6) alpha_val = 0.6;
    if (alpha_val > 2.0) alpha_val = 2.0;
    arg[0] = state;
    arg[1] = control;
    arg[2] = disturbance;
    arg[3] = &alpha_val;
    res[0] = next_state;
    f_disc_terrain(arg, res, 0, 0, 0);
#else
    const casadi_real* arg[3];
    casadi_real* res[1];
    (void)alpha_terrain;
    arg[0] = state;
    arg[1] = control;
    arg[2] = disturbance;
    res[0] = next_state;
    f_disc(arg, res, 0, 0, 0);
#endif
}

static void linearize(const double* state, const double* control, const double* disturbance, double alpha_terrain, double* a_cm, double* b_cm, double* bd_cm) {
#if MPC_HAS_TERRAIN_PARAM
    const casadi_real* arg[4];
    casadi_real* res[3];
    casadi_real alpha_val = isfinite(alpha_terrain) ? alpha_terrain : 1.0;
    if (alpha_val < 0.6) alpha_val = 0.6;
    if (alpha_val > 2.0) alpha_val = 2.0;
    arg[0] = state;
    arg[1] = control;
    arg[2] = disturbance;
    arg[3] = &alpha_val;
    res[0] = a_cm;
    res[1] = b_cm;
    res[2] = bd_cm;
    f_jac_terrain(arg, res, 0, 0, 0);
#else
    const casadi_real* arg[3];
    casadi_real* res[3];
    (void)alpha_terrain;
    arg[0] = state;
    arg[1] = control;
    arg[2] = disturbance;
    res[0] = a_cm;
    res[1] = b_cm;
    res[2] = bd_cm;
    f_jac(arg, res, 0, 0, 0);
#endif
}

static void project_inputs(double* inputs, const double* applied_prev) {
    double previous[NU];
    int stage, axis;
    for (axis = 0; axis < NU; ++axis) {
        double prev_val = applied_prev[axis];
        if (!isfinite(prev_val)) prev_val = 0.0;
        if (prev_val < UMIN[axis]) prev_val = UMIN[axis];
        if (prev_val > UMAX[axis]) prev_val = UMAX[axis];
        previous[axis] = prev_val;
    }
    for (stage = 0; stage < NHORIZON; ++stage) {
        for (axis = 0; axis < NU; ++axis) {
            double value = inputs[stage * NU + axis];
            if (!isfinite(value)) value = 0.0;
            double lower = previous[axis] + DUMIN[axis];
            double upper = previous[axis] + DUMAX[axis];
            double box_lo = UMIN[axis];
            double box_hi = UMAX[axis];
            double lo = lower > box_lo ? lower : box_lo;
            double hi = upper < box_hi ? upper : box_hi;
            if (lo <= hi) {
                if (value < lo) value = lo;
                if (value > hi) value = hi;
            } else {
                /* Slew window and actuator box do not meet. Stay inside the box. */
                if (value < box_lo) value = box_lo;
                if (value > box_hi) value = box_hi;
            }
            inputs[stage * NU + axis] = value;
            previous[axis] = value;
        }
    }
}

static void rollout(const double* state0, const double* inputs, const double* disturbance, double alpha_terrain, double states[][NX]) {
    int stage;
    memcpy(states[0], state0, sizeof(double) * NX);
    for (stage = 0; stage < NHORIZON; ++stage) {
        predict(states[stage], inputs + stage * NU, disturbance, alpha_terrain, states[stage + 1]);
    }
}

static void quadratic_grad(
    const double states[][NX],
    const double* inputs,
    const double* state_ref,
    const double* applied_prev,
    const double* a_cm,
    const double* b_cm,
    const double* u_ref,
    double* grad
) {
    double costate[NX];
    double next_costate[NX];
    int stage, row, col;
    memset(grad, 0, sizeof(double) * NHORIZON * NU);
    for (row = 0; row < NX; ++row) {
        costate[row] = CXF[row];
        for (col = 0; col < NX; ++col) {
            costate[row] += 2.0 * QF[row * NX + col] * (states[NHORIZON][col] - state_ref[col]);
        }
    }
    for (stage = NHORIZON - 1; stage >= 0; --stage) {
        const double* control = inputs + stage * NU;
        const double* earlier = stage == 0 ? applied_prev : inputs + (stage - 1) * NU;
        for (row = 0; row < NU; ++row) {
            double value = CU[row];
            int axis;
            for (axis = 0; axis < NU; ++axis) {
                value += 2.0 * R[row * NU + axis] * (control[axis] - u_ref[axis]);
                value += 2.0 * RD[row * NU + axis] * (control[axis] - earlier[axis]);
            }
            if (stage + 1 < NHORIZON) {
                const double* upcoming = inputs + (stage + 1) * NU;
                for (axis = 0; axis < NU; ++axis) {
                    value -= 2.0 * RD[row * NU + axis] * (upcoming[axis] - control[axis]);
                }
            }
            for (axis = 0; axis < NX; ++axis) {
                value += 2.0 * NCROSS[axis * NU + row] * (states[stage][axis] - state_ref[axis]);
                value += b_cm[row * NX + axis] * costate[axis];
            }
            grad[stage * NU + row] = value;
        }
        if (stage == 0) {
            break;
        }
        for (row = 0; row < NX; ++row) {
            next_costate[row] = CX[row];
            for (col = 0; col < NX; ++col) {
                next_costate[row] += 2.0 * Q[row * NX + col] * (states[stage][col] - state_ref[col]);
                /* Column-major A: (A^T lambda)[row] = sum_col A[col, row] lambda[col]. */
                next_costate[row] += a_cm[row * NX + col] * costate[col];
            }
            for (col = 0; col < NU; ++col) {
                next_costate[row] += 2.0 * NCROSS[row * NU + col] * (control[col] - u_ref[col]);
            }
        }
        memcpy(costate, next_costate, sizeof(costate));
    }
}

void mpc_observer_update(
    const double* x_hat,
    const double* d_hat,
    const double* u_prev,
    const double* y_meas,
    double* x_hat_next,
    double* d_hat_next
) {
    double predicted[NAUG];
    double innovation[NY];
    int row, col;
#if MPC_RTI
    /* Nonlinear prediction. The linear map drops the affine part of f_disc. */
    predict(x_hat, u_prev, d_hat, 1.0, predicted);
    for (row = 0; row < ND; ++row) predicted[NX + row] = d_hat[row];
#else
    double estimate[NAUG];
    for (row = 0; row < NX; ++row) estimate[row] = x_hat[row];
    for (row = 0; row < ND; ++row) estimate[NX + row] = d_hat[row];
    for (row = 0; row < NAUG; ++row) {
        double value = 0.0;
        for (col = 0; col < NAUG; ++col) value += AAUG[row * NAUG + col] * estimate[col];
        for (col = 0; col < NU; ++col) value += BAUG[row * NU + col] * u_prev[col];
        predicted[row] = value;
    }
#endif
    for (row = 0; row < NY; ++row) {
        double value = 0.0;
        for (col = 0; col < NAUG; ++col) value += CAUG[row * NAUG + col] * predicted[col];
        innovation[row] = y_meas[row] - value;
    }
    for (row = 0; row < NAUG; ++row) {
        double value = predicted[row];
        for (col = 0; col < NY; ++col) value += LGAIN[row * NY + col] * innovation[col];
        if (row < NX) x_hat_next[row] = value;
        else d_hat_next[row - NX] = value;
    }
}

static void steady_input(
    const double* a_cm,
    const double* b_cm,
    const double* bd_cm,
    const double* x_ref,
    const double* d_hat,
    double* u_ref
) {
    double rhs[NX];
    double gram[NU * NU];
    double bt_rhs[NU];
    int i, j, k, pivot;
    for (i = 0; i < NX; ++i) {
        double value = x_ref[i];
        for (j = 0; j < NX; ++j) value -= a_cm[i + j * NX] * x_ref[j];
        for (j = 0; j < ND; ++j) value -= bd_cm[i + j * NX] * d_hat[j];
        rhs[i] = value;
    }
    for (j = 0; j < NU; ++j) {
        bt_rhs[j] = 0.0;
        for (i = 0; i < NX; ++i) bt_rhs[j] += b_cm[i + j * NX] * rhs[i];
        for (k = 0; k < NU; ++k) {
            double dot = 0.0;
            for (i = 0; i < NX; ++i) dot += b_cm[i + j * NX] * b_cm[i + k * NX];
            gram[j * NU + k] = dot;
        }
        gram[j * NU + j] += 1e-8;
    }
    for (pivot = 0; pivot < NU; ++pivot) {
        double diag = gram[pivot * NU + pivot];
        if (diag < 1e-12 && diag > -1e-12) diag = 1e-12;
        for (j = pivot + 1; j < NU; ++j) {
            double factor = gram[j * NU + pivot] / diag;
            bt_rhs[j] -= factor * bt_rhs[pivot];
            for (k = pivot; k < NU; ++k) gram[j * NU + k] -= factor * gram[pivot * NU + k];
        }
    }
    for (pivot = NU - 1; pivot >= 0; --pivot) {
        double value = bt_rhs[pivot];
        for (k = pivot + 1; k < NU; ++k) value -= gram[pivot * NU + k] * u_ref[k];
        u_ref[pivot] = value / gram[pivot * NU + pivot];
    }
}

static double trajectory_cost(
    const double states[][NX],
    const double* inputs,
    const double* x_ref,
    const double* u_ref,
    const double* u_prev
) {
    double total = 0.0;
    int stage, i, j;
    for (stage = 1; stage <= NHORIZON; ++stage) {
        const double* weight = stage == NHORIZON ? QF : Q;
        for (i = 0; i < NX; ++i) {
            for (j = 0; j < NX; ++j) {
                total += (states[stage][i] - x_ref[i]) * weight[i * NX + j] * (states[stage][j] - x_ref[j]);
            }
        }
    }
    for (stage = 0; stage < NHORIZON; ++stage) {
        const double* control = inputs + stage * NU;
        const double* earlier = stage == 0 ? u_prev : inputs + (stage - 1) * NU;
        for (i = 0; i < NU; ++i) {
            for (j = 0; j < NU; ++j) {
                total += (control[i] - u_ref[i]) * R[i * NU + j] * (control[j] - u_ref[j]);
                total += (control[i] - earlier[i]) * RD[i * NU + j] * (control[j] - earlier[j]);
            }
        }
    }
    return total;
}

static void mpc_compute_u0_impl(
    const double* x_hat,
    const double* d_hat,
    const double* x_ref,
    const double* u_prev,
    double alpha_terrain,
    double* u0
) {
    double inputs[NHORIZON * NU];
    double trial[NHORIZON * NU];
    double anchor[NHORIZON * NU];
    double gradient[NHORIZON * NU];
    double states[NHORIZON + 1][NX];
    double state_matrix[NX * NX];
    double input_matrix[NX * NU];
    double disturbance_matrix[NX * ND];
    double u_ref[NU];
    double momentum = 1.0;
    int stage, axis, iteration;
    int finite_ok = 1;
    for (axis = 0; axis < NX; ++axis) {
        if (!isfinite(x_hat[axis]) || !isfinite(x_ref[axis])) finite_ok = 0;
    }
    for (axis = 0; axis < ND; ++axis) {
        if (!isfinite(d_hat[axis])) finite_ok = 0;
    }
    for (axis = 0; axis < NU; ++axis) {
        if (!isfinite(u_prev[axis])) finite_ok = 0;
    }
    if (!finite_ok) {
        for (axis = 0; axis < NU; ++axis) {
            double safe = isfinite(u_prev[axis]) ? u_prev[axis] : 0.0;
            if (safe < UMIN[axis]) safe = UMIN[axis];
            if (safe > UMAX[axis]) safe = UMAX[axis];
            u0[axis] = safe;
        }
        return;
    }
    memset(inputs, 0, sizeof(inputs));
    project_inputs(inputs, u_prev);
    memcpy(anchor, inputs, sizeof(inputs));
    linearize(x_hat, u_prev, d_hat, alpha_terrain, state_matrix, input_matrix, disturbance_matrix);
    steady_input(state_matrix, input_matrix, disturbance_matrix, x_ref, d_hat, u_ref);
    for (axis = 0; axis < NU; ++axis) {
        if (!isfinite(u_ref[axis])) u_ref[axis] = 0.0;
    }
    for (iteration = 0; iteration < FISTA_ITERS; ++iteration) {
        double next_momentum = 0.5 * (1.0 + sqrt(1.0 + 4.0 * momentum * momentum));
        double weight = (momentum - 1.0) / next_momentum;
        double step = STEP0;
        int accepted = 0;
        rollout(x_hat, anchor, d_hat, alpha_terrain, states);
        double current_cost = trajectory_cost(states, anchor, x_ref, u_ref, u_prev);
        if (!isfinite(current_cost)) break;
        quadratic_grad(states, anchor, x_ref, u_prev, state_matrix, input_matrix, u_ref, gradient);
        for (stage = 0; stage < 6; ++stage) {
            for (axis = 0; axis < NHORIZON * NU; ++axis) {
                trial[axis] = anchor[axis] - step * gradient[axis];
            }
            project_inputs(trial, u_prev);
            rollout(x_hat, trial, d_hat, alpha_terrain, states);
            double trial_cost = trajectory_cost(states, trial, x_ref, u_ref, u_prev);
            if (isfinite(trial_cost) && trial_cost <= current_cost + 1e-9) {
                accepted = 1;
                break;
            }
            step *= 0.5;
        }
        if (!accepted) memcpy(trial, anchor, sizeof(trial));
        for (axis = 0; axis < NHORIZON * NU; ++axis) {
            double updated = trial[axis];
            anchor[axis] = updated + weight * (updated - inputs[axis]);
            inputs[axis] = updated;
        }
        project_inputs(anchor, u_prev);
        momentum = next_momentum;
    }
    project_inputs(inputs, u_prev);
    for (axis = 0; axis < NU; ++axis) u0[axis] = inputs[axis];
}

void mpc_compute_u0(
    const double* x_hat,
    const double* d_hat,
    const double* x_ref,
    const double* u_prev,
    double* u0
) {
    mpc_compute_u0_impl(x_hat, d_hat, x_ref, u_prev, 1.0, u0);
}
void mpc_compute_u0_terrain(const double* x_hat, const double* d_hat, const double* x_ref, const double* u_prev, double alpha_terrain, double* u0) { mpc_compute_u0_impl(x_hat, d_hat, x_ref, u_prev, alpha_terrain, u0); }
