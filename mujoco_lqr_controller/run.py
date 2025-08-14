from .eval_linearisation import eval_system
from .linearised_model import make_pinocchio_linearised_dynamics
from .pinocchio_model import build_full_model
from .eval_compute_time import eval_compute_time

from .sim.mj_simulator import MjSimulator
from .controller.solve_qp import solve_problem
from .controller.casadi_linearisation import make_casadi_linearisation

import argparse
import pinocchio as pin
import numpy as np


def test_accuracy(args):
    model = pin.buildModelFromUrdf(args.urdf_path)
    data = model.createData()
    if args.euler:
        integration = 'euler'
    elif args.semi_implicit:
        integration = 'semi_implicit'
    else:
        raise ValueError("Neither --euler or --semi_implicit has been set.")
    dt = 0.01
    x0 = np.zeros((model.nq + model.nv,))
    u0 = np.zeros((model.nv,))
    f_lin_pin = make_pinocchio_linearised_dynamics(
        model, data, dt, x0, u0, integration)
    f_lin = make_casadi_linearisation(
        model, dt, x0, u0, integration)
    f_full = build_full_model(model, data, dt, integration)
    pin_lin_acc = eval_system(f_full, f_lin_pin, x0, u0, verbose=False)
    cas_lin_acc = eval_system(f_full, f_lin, x0, u0, verbose=False)
    t_full = eval_compute_time(f_full, x0, u0)
    t_lin_pin = eval_compute_time(f_lin_pin, x0, u0)
    t_lin_cas = eval_compute_time(f_lin, x0, u0)
    print(f"Absolute error (pin): {pin_lin_acc['abs_error']}")
    print(f"Relative error (pin): {pin_lin_acc['rel_error']}")
    print(f"Absolute error (cas): {cas_lin_acc['abs_error']}")
    print(f"Relative error (cas): {cas_lin_acc['rel_error']}")
    print(f"Time taken (full order): {t_full*1000.} ms per iteration")
    print(f"Time taken (pin linearised): {t_lin_pin*1000.} ms per iteration")
    print(f"Time taken (cas linearised): {t_lin_cas*1000.} ms per iteration")


def solve_qp(args):
    model = pin.buildModelFromUrdf(args.urdf_path)
    nq, nv = model.nq, model.nv
    dt = 0.1
    x0 = np.zeros((nq + nv,))
    u0 = np.zeros((nv,))
    horizon = 10
    x_refs = [np.ones_like(x0) * 0.05 * (k+1) for k in range(horizon)]
    Q = np.eye(x0.shape[0])
    R = np.eye(u0.shape[0])
    decay = 0.95
    import time
    start = time.time()
    x_exp, u_opt = solve_problem(model, dt, x0, u0, x_refs, Q, R, horizon, decay=decay)
    dur = time.time() - start
    errs = [np.linalg.norm(exp - ref) for exp, ref in zip(x_exp, x_refs)]
    for i in reversed(range(horizon)):
        print(f"State error {i+1}: {errs[i]}")
    print(f"u0: {u_opt[0]}")
    print(f"x0: {x0}")
    print(f"x1: {x_exp[0]}")
    print(f"xr1: {x_refs[0]}")
    print(f"Time taken to solve QP: {dur * 1000} ms ({1. / dur} hz)")


def run_simulation(args):
    if args.ascento_controller:
        print("Using Ascento controller")
        from ester_mpc.controller.ascento_controller import AscentoController
        controller = AscentoController(args.urdf_path)
    elif args.qp_controller:
        print("Using QP controller")
        from ester_mpc.controller.qp_controller import QPController
        controller = QPController(args.urdf_path)
    else:
        raise ValueError("No controller specified. Use --ascento_controller or --qp_controller.")
    simulator = MjSimulator(
        args.urdf_path, controller, headless=args.headless,
        verbose_controller=False)
    simulator.run()
    print("Simulation finished.")


def parse_args():
    import sys
    parser = argparse.ArgumentParser()
    parser.add_argument("urdf_path", help="Path to the robot URDF file")

    integration = parser.add_mutually_exclusive_group(required=False)
    integration.add_argument(
        "--euler", action="store_true",
        help="Use Euler integration approach",
        default=True
    )
    integration.add_argument(
        "--semi_implicit", action="store_true",
        help="Use semi-implicit Euler integration approach"
    )

    subcommands = parser.add_subparsers(dest="subcommand", required=True)
    test_accuracy = subcommands.add_parser("test_accuracy", help="Test the accuracy of the linearisation approach")
    test_accuracy.set_defaults(func=test_accuracy)
    solve_qp = subcommands.add_parser("solve_qp", help="Solve an example QP tracking problem")
    solve_qp.set_defaults(func=solve_qp)
    simulate = subcommands.add_parser("simulate", help="Run a simulation with MuJoCo")
    simulate.set_defaults(func=run_simulation)

    simulate.add_argument(
        "--headless", action="store_true",
        help="Run the simulation in headless mode (no GUI)",
        required=False, default=False
    )

    controller = simulate.add_mutually_exclusive_group(required=False)
    controller.add_argument(
        "--ascento_controller", action="store_true",
        help="Use the full Ascento-based controller"
    )
    controller.add_argument(
        "--qp_controller", action="store_true",
        help="Use the QP controller"
    )

    parsed_args = parser.parse_args(sys.argv[1:])
    return parsed_args


if __name__ == '__main__':
    args = parse_args()
    args.func(args)
