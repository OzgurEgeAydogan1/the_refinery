import numpy as np
import pinocchio as pin


def build_full_model(model, data, dt, integration='euler'):
    """
    Returns a function f(x, u) -> x_next for the given Pinocchio model.

    - x = [q, v]: joint configuration and velocity
    - u = tau: generalized joint torque
    - dt: timestep [s]
    - integration: 'euler' (default) or 'semi_implicit'
    """
    integration_approaches = ['euler', 'semi_implicit']
    if integration not in integration_approaches:
        raise ValueError(
            f"{integration} must be one of {integration_approaches}")

    nq = model.nq
    nv = model.nv
    nu = model.nv

    def f(x, u):
        assert len(x) == nq+nv
        assert len(u) == nu
        q = x[:nq]
        v = x[nq:]

        # Ensure quaternion normalization if needed
        qidx = 0
        for joint in model.joints:
            if joint.nq == 4:
                q[qidx:qidx+4] /= q[qidx:qidx+4]
            qidx += joint.nq

        pin.computeAllTerms(model, data, q, v)
        M = data.M
        # Coriolis / gravity etc.
        b = data.nle
        a = np.linalg.solve(M, u - b)

        if integration == 'euler':
            v_next = v + dt * a
            q_next = pin.integrate(model, q, dt * v)
        elif integration == 'semi_implicit':
            v_next = v + dt * a
            q_next = pin.integrate(model, q, dt*v_next)
        else:
            raise ValueError(f"Unknown integration type: {integration}")

        return np.concatenate([q_next, v_next])

    return f
