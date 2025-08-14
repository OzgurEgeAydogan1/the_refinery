import numpy as np
import time


def eval_compute_time(f, x0, u0, du=None, n_steps=1000):
    """
    Calculates the average time for a model to solve per iteration

    Parameters:
    - f:         function(x, u) -> f(x, u)
    - x0:             nominal state vector
    - u0:             nominal control vector
    - du:             (optional) perturbation to control at each step
    - verbose:        print comparison

    Returns:
    - dict with 'true_delta', 'pred_delta', 'abs_error', 'rel_error'
    """
    x = np.array(x0)
    u = np.array(u0)

    if du is None:
        du = np.zeros_like(u)

    start = time.time()
    for _ in range(n_steps):
        x = f(x, u)
        u += du
    end = time.time()
    return (end - start) / n_steps
