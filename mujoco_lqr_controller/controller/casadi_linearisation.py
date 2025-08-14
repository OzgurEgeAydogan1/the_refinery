import pinocchio as pin
import pinocchio.casadi as cpin
import casadi as ca
import numpy as np


def linearise_rbd_casadi(model, dt, x0, u0, integration='euler'):
    """
    Linearise rigid body dynamics using CasADi
    This function does not model any external forces or torques.
    Args:
        model: Pinocchio model
        dt: Timestep for the linearisation
        x0: Initial joint configuration, q and qdot (numpy array)
        u0: Initial control input (numpy array)
    Returns:
        A (Jacobian of f wrt x), B (Jacobian of f wrt u)
    """
    integration_approaches = ['euler', 'semi_implicit']
    if integration not in integration_approaches:
        raise ValueError(
            f"{integration} must be one of {integration_approaches}")

    nq, nv = model.nq, model.nv
    assert len(x0) == nq+nv
    assert len(u0) == nv
    dx = ca.SX.sym('dx', 2*nv)
    du = ca.SX.sym('du', nv)

    # Split state
    dq_sym = dx[:nv]
    dv_sym = dx[nv:]

    cmodel = cpin.Model(model)
    cdata = cmodel.createData()

    q_sym = cpin.integrate(cmodel, ca.SX(x0[:nq]), dq_sym)
    v_sym = ca.SX(x0[nq:]) + dv_sym
    u_sym = ca.SX(u0) + du

    # Forward kinematics and dynamics
    # cpin.computeAllTerms(cmodel, cdata, q_sym, v_sym)
    # cpin.updateFramePlacements(cmodel, cdata)

    # Compute M, b, tau
    M = cpin.crba(cmodel, cdata, q_sym)
    # Resymetrize M
    M = 0.5 * (M + M.T)
    # Zero acceleration - compute bias forces only
    b = cpin.rnea(cmodel, cdata, q_sym, v_sym, ca.SX.zeros(nv))

    # Continuous-time dynamics: M(q) * v_dot + b(q, v) = tau
    v_dot = ca.solve(M, u_sym - b)
    x_dot = ca.vertcat(v_sym, v_dot)

    if integration == 'euler':
        # Discrete-time Euler integration
        if model.nq == model.nv:
            dx_next = dt * x_dot
        else:
            # On manifold
            q_next = cpin.integrate(cmodel, q_sym, dt * v_sym)
            dv_next = dt * v_dot
            dx_next = ca.vertcat(
                cpin.difference(cmodel, q_sym, q_next),
                dv_next)
    elif integration == 'semi_implicit':
        # Semi-implicit Euler: v_{k+1} = v_k + dt * v_dot
        #                      q_{k+1} = q_k + dt * v_{k+1}
        if model.nq == model.nv:
            dv_next = dt * v_dot
            v_next = v_sym + dv_next
            dq_next = q_sym + dt * v_next
            dx_next = ca.vertcat(dq_next, dv_next)
        else:
            dv_next = dt * v_dot
            v_next = v_sym + dv_next
            q_next = cpin.integrate(cmodel, q_sym, dt * v_next)
            dq_next = cpin.difference(cmodel, q_sym, q_next)
            dx_next = ca.vertcat(dq_next, dv_next)
    else:
        raise ValueError(f"Unknown integration method: {integration}")

    # Linearise: compute Jacobians at current (q, v)
    J_dfdx = ca.Function('J_dfdx', [dx, du], [ca.jacobian(dx_next, dx)])
    J_dfdu = ca.Function('J_dfdu', [dx, du], [ca.jacobian(dx_next, du)])
    dx0 = np.zeros(2*nv)
    du0 = np.zeros(nv)
    dfdx = np.array(J_dfdx(dx0, du0))
    dfdu = np.array(J_dfdu(dx0, du0))

    c = ca.Function('c_func', [dx, du], [dx_next])

    return np.array(c(dx0, du0)).flatten(), dfdx, dfdu


def make_casadi_linearisation(
        model, dt, x0, u0, integration='euler'):
    """
    Returns a first-order linearesed function f(x, u) -> x_next
    for the given Pinocchio model.

    - x = [q, v]: joint configuration and velocity
    - u = tau: generalized joint torque
    - dt: timestep [s]
    - integration: 'euler' (default) or 'semi_implicit'
    """
    dfdx, dfdu = linearise_rbd_casadi(
        model, dt, x0, u0, integration=integration)

    def f(dx, du):
        return pin.integrate(model, x0, dfdx @ dx + dfdu @ du)
        return dfdx @ dx + dfdu @ du

    return f
