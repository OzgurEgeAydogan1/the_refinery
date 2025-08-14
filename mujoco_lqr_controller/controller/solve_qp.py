import numpy as np
from .casadi_linearisation import linearise_rbd_casadi
import pinocchio as pin
import cvxpy as cp


def solve_problem(model, dt, x0, u0, x_refs, Q, R, horizon, decay=0.95):
    """
    Solve QP over a horizon for linearised dynamics:
        dx_{k+1} = c + dfdx @ dx_k + dfdu @ du_k
        dx1 = c + dfdu @ du_0
    Args:
        model: pinocchio Model
        dt: integration timestep
        x0: initial state q, qdot
        u0: initial control state tau
        x_refs: target trajectories to follow
        Q: cost weight matrix on x
        R: cost weight matrix on u
        horizon: number of timesteps to solve for
        decay: discount penalty for future timesteps by this value
    """
    nx = x0.shape[0]
    nu = u0.shape[0]
    # We use tangent space coordinates for the free joint, not quaternions,
    # so the number of states is one less
    assert Q.shape == (nx-1, nx-1)
    assert R.shape == (nu, nu)
    nq, nv = model.nq, model.nv

    c, dfdx, dfdu = linearise_rbd_casadi(model, dt, x0, u0)

    dx = [cp.Variable(nx-1) for _ in range(horizon)]
    du = [cp.Variable(nu) for _ in range(horizon)]
    constraints = []
    # dx[0] is dx1
    # Somehow including c breaks our controller, and the torque outputs are
    # too small, so we set dx[0] to be the current (delta) state
    constraints.append(dx[0] == np.zeros_like(c))
    for k in range(horizon-1):
        constraints.append(dx[k+1] == dfdx @ dx[k] + dfdu @ du[k])

    cost = 0
    for k in range(horizon):
        # x_refs are absolute references, not deltas
        dx_refs = np.concatenate((
            pin.difference(model, x0[:nq], x_refs[k][:nq]),
            x_refs[k][nq:] - x0[nq:]))
        cost += cp.quad_form(dx[k] - dx_refs, decay ** k * Q)
        cost += cp.quad_form(du[k], decay ** k * R)

    prob = cp.Problem(cp.Minimize(cost), constraints)
    prob.solve()

    u_opt = [u0 + du[k].value for k in range(horizon)]
    x_exp = [pin.integrate(model, x0[:nq], dx[k].value[:nv]) for k in range(horizon)]
    return x_exp, u_opt
