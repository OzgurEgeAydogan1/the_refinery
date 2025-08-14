import numpy as np


def eval_system(
        F_full, F_linearised, x0, u0, dx=None, du=None, epsilon=1e-6,
        verbose=True):
    """
    Compares the full dynamics and linearised model around (x0, u0).

    Parameters:
    - F_full:         function(x, u) -> f(x, u)
    - F_linearised:   function(dx, du) -> linearised f(x0 + dx, u0 + du)
    - x0:             nominal state vector
    - u0:             nominal control vector
    - dx:             (optional) perturbation to state
    - du:             (optional) perturbation to control
    - epsilon:        scaling of random perturbation if dx, du not given
    - verbose:        print comparison

    Returns:
    - dict with 'true_delta', 'pred_delta', 'abs_error', 'rel_error'
    """
    x0 = np.array(x0)
    u0 = np.array(u0)

    if dx is None:
        dx = np.random.randn(*x0.shape) * epsilon
    if du is None:
        du = np.random.randn(*u0.shape) * epsilon

    f0 = F_full(x0, u0)
    f1 = F_full(x0 + dx, u0 + du)
    true_delta = f1-f0
    f0_lin = F_linearised(np.zeros_like(dx), np.zeros_like(du))
    f1_lin = F_linearised(dx, du)
    pred_delta = f1_lin - f0_lin
    abs_error = np.linalg.norm(true_delta - pred_delta)
    rel_error = abs_error / (np.linalg.norm(true_delta) + 1e-12)

    if verbose:
        print("True Δf:", true_delta)
        print("Pred Δf:", pred_delta)
        print("Absolute error:", abs_error)
        print("Relative error:", rel_error)

    return {
        'true_delta': true_delta,
        'pred_delta': pred_delta,
        'abs_error': abs_error,
        'rel_error': rel_error
    }
