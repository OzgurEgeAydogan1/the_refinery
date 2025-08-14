import unittest
import numpy as np
import pinocchio as pin

from ester_mpc.controller.ascento_controller import (
    AscentoController, quat_to_roll, quat_to_pitch, quat_to_yaw
)


class DummyState:
    def __init__(self, nq, nv):
        self.base_pos = np.random.random(3)
        self.base_quat = np.array([0, 0, 0, 1])  # Identity quaternion
        self.q = np.random.random(nq - 7)
        self.base_lin_vel = np.random.random(3)
        self.base_ang_vel = np.random.random(3)
        self.dq = np.random.random(nv - 6)
        self.tau = np.random.random(nv - 6)


class TestAscentoController(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        # Use a minimal URDF or mock model for testing
        cls.urdf_path = "/home/nick/vgcm-legged-experiments/resources/robots/pointfoot/WF_TRON1A/urdf/robot.urdf"
        cls.controller = AscentoController(cls.urdf_path)
        cls.nq, cls.nv = cls.controller.nq, cls.controller.nv
        cls.state = DummyState(cls.nq, cls.nv)

        cls.q = np.concatenate((cls.state.base_pos, cls.state.base_quat, cls.state.q))
        cls.dq = np.concatenate((cls.state.base_lin_vel, cls.state.base_ang_vel, cls.state.dq))
        cls.cmd_pose = pin.SE3.Identity()
        cls.cmd_pose.translation[2] = 0.8  # Set a height for

        cls.du = np.random.random((cls.controller.nu,))
        cls.Fc = np.random.random((cls.controller.nFc,))
        cls.tau = np.random.random((cls.controller.nt,))
        cls.X = np.hstack((cls.du, cls.Fc, cls.tau))
        cls.nx = len(cls.X)

        pin.computeAllTerms(cls.controller.model, cls.controller.data, cls.q, cls.dq)
        pin.updateFramePlacements(cls.controller.model, cls.controller.data)
        pin.computeJointJacobians(cls.controller.model, cls.controller.data, cls.q)

    def test_quaternion_to_euler(self):
        roll = 0.1
        pitch = 0.2
        yaw = 0.3
        R = pin.rpy.rpyToMatrix(roll, pitch, yaw)
        M = pin.SE3(R, np.zeros(3))
        xyzquat = pin.SE3ToXYZQUATtuple(M)
        quat = np.array([xyzquat[3], xyzquat[4], xyzquat[5], xyzquat[6]])
        self.assertAlmostEqual(quat_to_roll(quat), roll)
        self.assertAlmostEqual(quat_to_pitch(quat), pitch)
        self.assertAlmostEqual(quat_to_yaw(quat), yaw)

    def test_eval_target_base_lin_acc(self):
        ctrl = self.controller
        state = self.state
        cmd_pos = np.ones(3)
        cmd_lin_vel = np.ones(3)
        cmd_lin_acc = np.ones(3)
        acc = ctrl._eval_target_base_lin_acc(
            state, cmd_pos, cmd_lin_vel, cmd_lin_acc)
        expected = ctrl.Kp_lin * (cmd_pos - state.base_pos) \
                 + ctrl.Kd_lin * (cmd_lin_vel - state.base_lin_vel) \
                 + cmd_lin_acc
        np.testing.assert_allclose(acc, expected)

    def test_eval_target_base_roll_acc(self):
        ctrl = self.controller
        state = self.state
        cmd_psi = 0.5
        cmd_dpsi = 0.1
        cmd_ddpsi = 0.05
        acc = ctrl._eval_target_base_roll_acc(
            state, cmd_psi, cmd_dpsi, cmd_ddpsi)
        psi = quat_to_roll(state.base_quat)
        dpsi = state.base_ang_vel[0]
        expected = ctrl.Kp_rll * (cmd_psi - psi) \
                 + ctrl.Kd_rll * (cmd_dpsi - dpsi) \
                 + cmd_ddpsi
        self.assertAlmostEqual(acc, expected)

    def test_eval_target_base_yaw_acc(self):
        ctrl = self.controller
        state = self.state
        cmd_phi = 0.5
        cmd_dphi = 0.1
        cmd_ddphi = 0.05
        acc = ctrl._eval_target_base_yaw_acc(
            state, cmd_phi, cmd_dphi, cmd_ddphi)
        phi = quat_to_yaw(state.base_quat)
        dphi = state.base_ang_vel[2]
        expected = ctrl.Kp_yaw * (cmd_phi - phi) \
                 + ctrl.Kd_yaw * (cmd_dphi - dphi) \
                 + cmd_ddphi
        self.assertAlmostEqual(acc, expected)

    def test_calculate_S(self):
        ctrl = self.controller
        S = ctrl._calculate_S()
        # S should be a binary matrix with shape (nt, nv)
        self.assertEqual(S.shape, (ctrl.nt, ctrl.nv))
        self.assertTrue(np.all((S == 0) | (S == 1)))

    def test_dynamics_model_task(self):
        ctrl = self.controller

        M = ctrl.data.M
        b_and_g = ctrl.data.nle
        Ja, Jf, Cf, W, V = ctrl._calculate_Ja_Jf_Cf_W_V(self.dq, 0.01)
        S = ctrl.S
        du, Fc, tau, X = self.du, self.Fc, self.tau, self.X

        expected_result = np.hstack((
            M @ du + b_and_g + (Ja.T + Jf.T @ Cf) @ Fc - S.T @ tau,
            W @ du + V @ self.dq
        ))

        A, b = self.controller._extract_dynamics_model_task(self.dq, 0.01)
        assert A.shape[1] == self.nx, f"A shape: {A.shape}, nx: {self.nx}"
        assert A.shape[0] == b.shape[0], f"b shape: {b.shape}, A rows: {A.shape[0]}"
        controller_result = A @ X - b
        np.testing.assert_allclose(controller_result, expected_result)

    def test_base_height_task(self):
        oMn, dnRo, Jnb, dJnb = self.controller._calculate_N_components(0.01)
        acc_tgt = np.array([0, 0, 0.1])
        A, b = self.controller._extract_base_height_task(Jnb, dJnb, self.dq, acc_tgt)
        assert A.shape[1] == self.nx, f"A shape: {A.shape}, nx: {self.nx}"
        assert A.shape[0] == b.shape[0], f"b shape: {b.shape}, A rows: {A.shape[0]}"
        controller_result = A @ self.X - b
        expected_result = Jnb[2, :] @ self.du + dJnb[2, :] @ self.dq - acc_tgt[2]
        np.testing.assert_allclose(controller_result, expected_result)

    def test_base_roll_task(self):
        oMn, dnRo, Jnb, dJnb = self.controller._calculate_N_components(0.01)
        ddpsi_tgt = 0.05
        A, b = self.controller._extract_base_roll_task(Jnb, dJnb, self.dq, ddpsi_tgt)
        assert A.shape[1] == self.nx, f"A shape: {A.shape}, nx: {self.nx}"
        assert A.shape[0] == b.shape[0], f"b shape: {b.shape}, A rows: {A.shape[0]}"
        controller_result = A @ self.X - b
        expected_result = Jnb[3, :] @ self.du + dJnb[3, :] @ self.dq - ddpsi_tgt
        np.testing.assert_allclose(controller_result, expected_result)

    def test_lqr_balancing_task(self):
        # A, b = self.controller._extract_lqr_balancing_task(
        #     oMn, dnRo, dt, u, tht_tgt, dtht_tgt, v_tgt)
        # assert A.shape[1] == self.nx, f"A shape: {A.shape}, nx: {self.nx}"
        # assert A.shape[0] == b.shape[0], f"b shape: {b.shape}, A rows: {A.shape[0]}"
        self.fail("LQR balancing task extraction not implemented yet")

    def test_base_yaw_task(self):
        oMn, dnRo, Jnb, dJnb = self.controller._calculate_N_components(0.01)
        ddphi_tgt = 0.05
        A, b = self.controller._extract_base_yaw_task(Jnb, dJnb, self.dq, ddphi_tgt)
        assert A.shape[1] == self.nx, f"A shape: {A.shape}, nx: {self.nx}"
        assert A.shape[0] == b.shape[0], f"b shape: {b.shape}, A rows: {A.shape[0]}"
        controller_result = A @ self.X - b
        expected_result = Jnb[5, :] @ self.du + dJnb[5, :] @ self.dq - ddphi_tgt
        np.testing.assert_allclose(controller_result, expected_result)

    def test_torque_min_task(self):
        A, b = self.controller._extract_torque_min_task()
        assert A.shape[1] == self.nx, f"A shape: {A.shape}, nx: {self.nx}"
        assert A.shape[0] == b.shape[0], f"b shape: {b.shape}, A rows: {A.shape[0]}"
        controller_result = A @ self.X - b
        expected_result = self.tau
        np.testing.assert_allclose(controller_result, expected_result)

    def test_actuator_limit_constraint(self):
        ctrl = self.controller
        C, d = ctrl._extract_actuator_limit_constraint()
        assert C.shape[1] == self.nx, f"C shape: {C.shape}, nx: {self.nx}"
        assert C.shape[0] == d.shape[0], f"d shape: {d.shape}, C rows: {C.shape[0]}"
        lm = ctrl.model.effortLimit[-ctrl.nt:]
        x = self.X.copy()
        x[-ctrl.nt:] = lm-1
        np.testing.assert_array_less(np.abs(C @ x), np.abs(d))
        x[-ctrl.nt:] = lm+1
        np.testing.assert_array_less(np.abs(d), np.abs(C @ x))
        x[-ctrl.nt:] = -lm+1
        np.testing.assert_array_less(np.abs(C @ x), np.abs(d))
        x[-ctrl.nt:] = -lm-1
        np.testing.assert_array_less(np.abs(d), np.abs(C @ x))

    def test_contact_force_constraint(self):
        ctrl = self.controller
        C, d = ctrl._extract_contact_force_constraint()
        assert C.shape[1] == self.nx, f"C shape: {C.shape}, nx: {self.nx}"
        assert C.shape[0] == d.shape[0], f"d shape: {d.shape}, C rows: {C.shape[0]}"
        constraint_result = C @ self.X - d
        expected_result = np.array([self.Fc[1], self.Fc[3]])
        np.testing.assert_allclose(constraint_result, expected_result)
        x = self.X.copy()
        # z force < 0. should be a fail
        x[ctrl.nu:ctrl.nu+ctrl.nFc] = np.array([-0.1, -0.1, 0.1, -0.1])
        np.testing.assert_array_less(C @ x, d)
        # z force > 0. should be ok
        x[ctrl.nu:ctrl.nu+ctrl.nFc] = np.array([0.1, 0.1, -0.1, 0.1])
        np.testing.assert_array_less(d, C @ x)

    def test_static_friction_constraint(self):
        ctrl = self.controller
        C, d = ctrl._extract_static_friction_constraint()
        assert C.shape[1] == self.nx, f"C shape: {C.shape}, nx: {self.nx}"
        assert C.shape[0] == d.shape[0], f"d shape: {d.shape}, C rows: {C.shape[0]}"
        constraint_result = C @ self.X - d
        expected_result = np.array([
            self.Fc[0] + ctrl.mu * self.Fc[1],
            -self.Fc[0] + ctrl.mu * self.Fc[1],
            self.Fc[2] + ctrl.mu * self.Fc[3],
            -self.Fc[2] + ctrl.mu * self.Fc[3]
        ])
        np.testing.assert_allclose(constraint_result, expected_result)
        x = self.X.copy()
        # Force Fz to be negative
        x[ctrl.nu+1] = -np.abs(x[ctrl.nu+1])
        x[ctrl.nu+3] = -np.abs(x[ctrl.nu+3])
        # Expected failure
        # Fc-x bigger than Fc-z
        x[ctrl.nu+0] = -ctrl.mu * x[ctrl.nu+1] + 0.1
        x[ctrl.nu+2] = ctrl.mu * x[ctrl.nu+3] - 0.1
        # We only expect 0 and 3 to fail
        result = C @ x
        self.assertLess(d[0], result[0])
        self.assertLess(d[3], result[3])
        # Expected success
        # Fc-x smaller than Fc-z
        x[ctrl.nu+0] = -ctrl.mu * x[ctrl.nu+1] - 0.1
        x[ctrl.nu+2] = ctrl.mu * x[ctrl.nu+3] + 0.1
        np.testing.assert_array_less(C @ x, d)


class TestJacobianFrameChange(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        # Use a real URDF for meaningful Jacobians
        cls.urdf_path = "/home/nick/vgcm-legged-experiments/resources/robots/pointfoot/WF_TRON1A/urdf/robot.urdf"
        cls.controller = AscentoController(cls.urdf_path)
        cls.model = cls.controller.model
        cls.data = cls.controller.data
        cls.nq, cls.nv = cls.model.nq, cls.model.nv

        # Random configuration
        np.random.seed(42)
        cls.q = np.random.rand(cls.nq)
        cls.v = np.random.rand(cls.nv)
        pin.forwardKinematics(cls.model, cls.data, cls.q, cls.v)
        pin.updateFramePlacements(cls.model, cls.data)

        # Pick a frame to test
        cls.frame_id = cls.controller.wheel_L_jnt_id

    def test_frame_only_change(self):
        # Compare WORLD vs LOCAL jacobian using _transform_jacobian
        J_world = pin.getJointJacobian(self.model, self.data, self.frame_id, pin.ReferenceFrame.WORLD)
        J_local = pin.getJointJacobian(self.model, self.data, self.frame_id, pin.ReferenceFrame.LOCAL)
        oMf = self.data.oMf[self.frame_id]
        # Transform LOCAL to WORLD using controller's method
        J_local_to_world = self.controller._transform_jacobian(J_local, np.zeros(3), oMf)
        np.testing.assert_allclose(J_world, J_local_to_world, atol=1e-8)

    def test_derivation_point_only_change(self):
        # Shift derivation point in WORLD frame
        J_world = pin.getJointJacobian(self.model, self.data, self.frame_id, pin.ReferenceFrame.WORLD)
        shift = np.array([0.1, -0.2, 0.3])
        # Pinocchio: shift derivation point
        J_shifted = pin.getJointJacobian(self.model, self.data, self.frame_id, pin.ReferenceFrame.WORLD)
        J_shifted[:3, :] += np.cross(np.eye(3), shift) @ J_shifted[3:, :]
        # Controller: use _transform_jacobian with shift, identity transform
        T_identity = pin.SE3(np.eye(3), np.zeros(3))
        J_custom = self.controller._transform_jacobian(J_world, shift, T_identity)
        np.testing.assert_allclose(J_shifted, J_custom, atol=1e-8)

    def test_frame_and_derivation_point_change(self):
        # LOCAL jacobian, shift, and transform to WORLD
        J_local = pin.getJointJacobian(self.model, self.data, self.frame_id, pin.ReferenceFrame.LOCAL)
        shift = np.array([0.05, 0.1, -0.1])
        oMf = self.data.oMf[self.frame_id]
        # Pinocchio: transform LOCAL to WORLD, then shift
        J_local_to_world = oMf.toActionMatrix() @ J_local
        J_shifted = J_local_to_world.copy()
        J_shifted[:3, :] += np.cross(np.eye(3), shift) @ J_shifted[3:, :]
        # Controller: do both in one call
        J_custom = self.controller._transform_jacobian(J_local, shift, oMf)
        np.testing.assert_allclose(J_shifted, J_custom, atol=1e-8)


# class TestJacobianDerivativeFrameChange(unittest.TestCase):
#     @classmethod
#     def setUpClass(cls):
#         # Use a real URDF for meaningful Jacobians
#         cls.urdf_path = "/home/nick/vgcm-legged-experiments/resources/robots/pointfoot/WF_TRON1A/urdf/robot.urdf"
#         cls.controller = AscentoController(cls.urdf_path)
#         cls.model = cls.controller.model
#         cls.data = cls.controller.data
#         cls.nq, cls.nv = cls.model.nq, cls.model.nv

#         # Random configuration
#         np.random.seed(43)
#         cls.q = np.random.rand(cls.nq)
#         cls.v = np.random.rand(cls.nv)
#         pin.forwardKinematics(cls.model, cls.data, cls.q, cls.v)
#         pin.computeJointJacobians(cls.model, cls.data, cls.q)
#         pin.updateFramePlacements(cls.model, cls.data)
#         pin.computeJointJacobiansTimeVariation(cls.model, cls.data, cls.q, cls.v)

#         # Pick a frame to test
#         cls.frame_id = cls.controller.wheel_R_jnt_id

#     def test_no_change(self):
#         dJ = pin.getJointJacobianTimeVariation(self.model, self.data, self.frame_id, pin.ReferenceFrame.LOCAL)
#         J = pin.getJointJacobian(self.model, self.data, self.frame_id, pin.ReferenceFrame.LOCAL)
#         oMf = pin.SE3.Identity()
#         oWf = pin.Motion.Zero()
#         un_transformed = self.controller._transform_jacobian_derivative(
#             dJ, J, np.zeros(3), np.zeros(3), oMf, oWf)
#         np.testing.assert_allclose(dJ, un_transformed, atol=1e-8)

#     def test_frame_only_change(self):
#         # Compare WORLD vs LOCAL dJ using _transform_jacobian_derivative
#         dJ_world = pin.getJointJacobianTimeVariation(self.model, self.data, self.frame_id, pin.ReferenceFrame.WORLD)
#         dJ_local = pin.getJointJacobianTimeVariation(self.model, self.data, self.frame_id, pin.ReferenceFrame.LOCAL)
#         J_world = pin.getJointJacobian(self.model, self.data, self.frame_id, pin.ReferenceFrame.WORLD)
#         oMf = self.data.oMf[self.frame_id]
#         oWf = self.data.v[self.frame_id]
#         # Transform WORLD to LOCAL using controller's method
#         dJ_world_to_local = self.controller._transform_jacobian_derivative(
#             dJ_world, J_world, np.zeros(3), np.zeros(3), oMf, oWf)
#         np.testing.assert_allclose(dJ_local, dJ_world_to_local, atol=1e-8)

    # def test_derivation_point_only_change(self):
    #     # Shift derivation point in WORLD frame
    #     dJ_world = pin.getJointJacobianTimeVariation(self.model, self.data, self.frame_id, pin.ReferenceFrame.WORLD)
    #     J_world = pin.getJointJacobian(self.model, self.data, self.frame_id, pin.ReferenceFrame.WORLD)
    #     shift = np.array([0.1, -0.2, 0.3])
    #     # Pinocchio: shift derivation point
    #     dJ_shifted = dJ_world.copy()
    #     dJ_shifted[:3, :] += np.cross(np.eye(3), shift) @ dJ_world[3:, :]
    #     dJ_shifted[:3, :] += np.cross(np.eye(3), shift) @ J_world[3:, :]
    #     # Controller: use _transform_jacobian_derivative with shift, identity transform
    #     T_identity = pin.SE3(np.eye(3), np.zeros(3))
    #     oWf = pin.Motion.Zero()
    #     dJ_custom = self.controller._transform_jacobian_derivative(
    #         dJ_world, J_world, shift, T_identity, oWf)
    #     np.testing.assert_allclose(dJ_shifted, dJ_custom, atol=1e-8)

    # def test_frame_and_derivation_point_change(self):
    #     # LOCAL dJ, shift, and transform to WORLD
    #     dJ_local = pin.getJointJacobianTimeVariation(self.model, self.data, self.frame_id, pin.ReferenceFrame.LOCAL)
    #     J_local = pin.getJointJacobian(self.model, self.data, self.frame_id, pin.ReferenceFrame.LOCAL)
    #     shift = np.array([0.05, 0.1, -0.1])
    #     oMf = self.data.oMf[self.frame_id]
    #     oWf = self.data.v[self.frame_id]
    #     # Pinocchio: transform LOCAL to WORLD, then shift
    #     dJ_local_to_world = oMf.toActionMatrix() @ dJ_local
    #     J_local_to_world = oMf.toActionMatrix() @ J_local
    #     dJ_shifted = dJ_local_to_world.copy()
    #     dJ_shifted[:3, :] += np.cross(np.eye(3), shift) @ dJ_local_to_world[3:, :]
    #     dJ_shifted[:3, :] += np.cross(np.eye(3), shift) @ J_local_to_world[3:, :]
    #     # Controller: do both in one call
    #     dJ_custom = self.controller._transform_jacobian_derivative(
    #         dJ_local, J_local, shift, oMf, oWf)
    #     np.testing.assert_allclose(dJ_shifted, dJ_custom, atol=1e-8)


if __name__ == "__main__":
    unittest.main()
