import numpy as np
import pinocchio as pin


def make_pinocchio_linearised_dynamics(
        model, data, dt, x0, u0, integration='euler'):
    """
    Returns a first-order linearesed function f(x, u) -> x_next
    for the given Pinocchio model.

    - x = [q, v]: joint configuration and velocity
    - u = tau: generalized joint torque
    - dt: timestep [s]
    - integration: 'euler' (default) or 'semi_implicit'
    """
    integration_approaches = ['euler', 'semi_implicit']
    if integration not in integration_approaches:
        raise ValueError(
            f"{integration} must be one of {integration_approaches}")
    nq, nv = model.nq, model.nv
    nu = model.nv
    assert len(x0) == nq+nv
    assert len(u0) == nu

    q0 = x0[:nq]
    v0 = x0[nq:]

    # Ensure quaternion normalization if needed
    qidx = 0
    for joint in model.joints:
        if joint.nq == 4:
            q0[qidx:qidx+4] /= q0[qidx:qidx+4]
        qidx += joint.nq

    def linearised_dynamics(dx, du):
        assert len(dx) == nq+nv
        assert len(du) == nu

        # Compute derivatives
        pin.computeABADerivatives(model, data, q0, v0, u0)
        da_dq = data.ddq_dq       # shape: (nv, nq)
        da_dv = data.ddq_dv       # shape: (nv, nv)
        da_dtau = data.Minv       # since ∂a/∂τ = M⁻¹

        # Continuous-time linearisation
        A_top = np.hstack([np.zeros((nv, nq)), np.eye(nv)])        # dq/dx
        A_bottom = np.hstack([da_dq, da_dv])                        # dv/dx
        A = np.vstack([A_top, A_bottom])                            # shape: (2nv, 2nv)
        B = np.vstack([np.zeros((nv, nv)), da_dtau])               # shape: (2nv, nv)

        # Discretisation (Euler or semi-implicit)
        if integration == 'euler':
            Ad = np.eye(2 * nv) + dt * A
            Bd = dt * B
        elif integration == 'semi_implicit':
            # Semi-implicit Euler (better velocity integration)
            Ad = np.eye(2 * nv)
            Ad[nv:, :] += dt * A[nv:, :]
            Ad[:nv, nv:] += dt * np.eye(nv)
            Bd = np.zeros_like(B)
            Bd[nv:, :] = dt * B[nv:, :]
        else:
            raise ValueError(f"Unknown integration method: {integration}")

        # Compute linearised update
        dx_next = Ad @ dx + Bd @ du
        return dx_next

    return linearised_dynamics
