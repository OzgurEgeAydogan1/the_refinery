import pinocchio as pin
import numpy as np


class PinFullController:
    def __init__(self, urdf_path):
        self.model = pin.buildModelFromUrdf(urdf_path)
        self.wheel_L_jnt_id = self.model.getJointId("wheel_L_Joint")
        self.wheel_R_jnt_id = self.model.getJointId("wheel_R_Joint")
        self.base_jnt_id = self.model.getJointId("base_free_joint")
        self.wheel_L_bdy_id = self.model.getBodyId("wheel_L_Body")
        self.wheel_R_bdy_id = self.model.getBodyId("wheel_R_Body")
        self.base_bdy_id = self.model.getBodyId("base_Link")
        self.data = self.model.createData()
        self.nq, self.nv = self.model.nq, self.model.nv
        for name in self.model.names:
            print(f"Joint {name} has id {self.model.getJointId(name)}")
        print(f"Model has {self.nq} positions and {self.nv} velocities.")

        self.dt = 0.05
        jnt_kp = 800
        jnt_kd = 80
        whl_kp = 0
        whl_kd = 20
        Kp_diag = np.ones(self.nq-7, dtype=np.float32) * jnt_kp
        Kd_diag = np.ones(self.nv-6, dtype=np.float32) * jnt_kd
        Kp_diag[[3, 7]] = whl_kp
        Kd_diag[[3, 7]] = whl_kd
        self.Kp = np.diag(Kp_diag)
        self.Kd = np.diag(Kd_diag)

    def to_joint_frame(self, wrench_world, joint_id):
        R_world_to_joint = self.data.oMf[joint_id].rotation.T
        f_local = pin.Force(R_world_to_joint @ wrench_world[:3],
                            R_world_to_joint @ wrench_world[3:])
        return f_local

    def control(self, state, cmd_pose, cmd_vel, print_time=False):
        adj_cmd_vel = cmd_vel[:3].copy()
        adj_cmd_vel[:2] += (cmd_pose.translation[:2] - state.base_pos[:2]) * 5
        full_q = np.zeros(self.nq, dtype=np.float32)
        full_q[7:] = state.q
        full_q[:3] = state.base_pos
        full_q[3:7] = state.base_quat
        full_dq = np.zeros(self.nv, dtype=np.float32)
        full_dq[:3] = state.base_lin_vel
        full_dq[3:6] = state.base_ang_vel
        full_dq[6:] = state.dq
        pin.computeAllTerms(self.model, self.data, full_q, full_dq)
        pin.updateFramePlacements(self.model, self.data)

        vx, vy, omega = adj_cmd_vel
        cmd_twist = np.array([vx, vy, 0, 0, 0, omega,])

        qd, dqd, ddqd = self._compute_joint_targets(
            state.q, state.dq, cmd_pose.translation, cmd_twist)
        full_ddqd = np.concatenate(
            ((cmd_twist[:3] - state.base_lin_vel) / self.dt,
             (cmd_twist[3:] - state.base_ang_vel) / self.dt,
             ddqd)
        )
        tau_ff = pin.rnea(self.model, self.data, full_q, full_dq, full_ddqd)
        wrench_l, wrench_r, tau_bias_comp = self._compute_balance_wrench_torques(
            full_q, cmd_pose, -tau_ff[:6])
        fext = [pin.Force.Zero() for _ in range(self.model.njoints)]
        fext[self.wheel_L_jnt_id] = self.to_joint_frame(wrench_l, self.wheel_L_jnt_id)
        fext[self.wheel_R_jnt_id] = self.to_joint_frame(wrench_r, self.wheel_R_jnt_id)
        tau_pd = self.Kp @ (qd - state.q) + self.Kd @ (dqd - state.dq)

        tau_cmd = tau_bias_comp + tau_ff[6:] + tau_pd
        # tau_cmd = tau_ff[6:] + tau_pd

        return tau_cmd, None, None

    def _compute_joint_targets(self, q0, dq0, cmd_pos, cmd_twist):
        # Compute the target joint positions and velocities
        q = self._compute_stable_foot_positions(q0, cmd_pos)
        q_padded = np.zeros(self.nq, dtype=np.float32)
        q_padded[6] = 1
        q_padded[7:] = q
        v_l, v_r = self._compute_wheel_velocities(q_padded, cmd_twist)

        jnt_q = np.zeros(self.nq-7, dtype=np.float32)
        jnt_q[:] = q[:]
        jnt_q[self.wheel_L_jnt_id-2-7] = v_l * self.dt + q0[self.wheel_L_jnt_id-2-7]
        jnt_q[self.wheel_R_jnt_id-2-7] = v_r * self.dt + q0[self.wheel_R_jnt_id-2-7]

        jnt_dq = (jnt_q - q0) / self.dt
        jnt_ddq = (jnt_dq - dq0) / self.dt
        return q, jnt_dq, jnt_ddq

    def _compute_balance_wrench_torques(self, q, cmd_pose, cmd_wrench):
        # First find the foot positions relative to the base
        base_pos_xyz = self.data.oMf[self.base_jnt_id].translation
        foot_L_pos_xyz = base_pos_xyz - self.data.oMf[self.wheel_L_jnt_id].translation
        foot_R_pos_xyz = base_pos_xyz - self.data.oMf[self.wheel_R_jnt_id].translation
        # Calculate a wrench ratio based on foot positions
        r_left = np.linalg.norm(foot_L_pos_xyz[:2])
        r_right = np.linalg.norm(foot_R_pos_xyz[:2])
        if r_left + r_right < 1e-6:
            return np.zeros(6, dtype=np.float32), np.zeros(6, dtype=np.float32), \
                   np.zeros(self.nv-6, dtype=np.float32)
        foot_ratio_l = r_left / (r_left + r_right)
        foot_ratio_r = r_right / (r_left + r_right)

        wrench_l = cmd_wrench * foot_ratio_l
        wrench_r = cmd_wrench * foot_ratio_r
        # 4 as wheels rotate around the y axis
        axis = [0, 1, 2, 4]
        J_l = pin.computeJointJacobian(
            self.model, self.data, q, self.wheel_L_jnt_id)[axis, 6:]
        J_r = pin.computeJointJacobian(
            self.model, self.data, q, self.wheel_R_jnt_id)[axis, 6:]
        # J_contact = np.hstack((J_l, J_r))
        tau = J_l.T @ wrench_l[axis] + J_r.T @ wrench_r[axis]
        # l_ang_from_vertical = np.degrees(np.arccos(
        #     wrench_l[2] / np.linalg.norm(wrench_l[:3])))
        # r_ang_from_vertical = np.degrees(np.arccos(
        #     wrench_r[2] / np.linalg.norm(wrench_r[:3])))
        # print(f"Wrench L: {wrench_l}\nWrench R: {wrench_r}")
        # print(f"Angle L: {l_ang_from_vertical}, Angle R: {r_ang_from_vertical}")
        return wrench_l, wrench_r, tau

    def _compute_stable_foot_positions(self, q0, T_target):
        # For now just return the same joint positions
        q = np.array([0., 0.3, 0.7, 0., 0., -0.3, -0.7, 0.], dtype=q0.dtype)
        assert q.shape == q0.shape
        return q

    def _compute_wheel_velocities(self, q, chassis_twist):
        wheel_radius = 0.127
        contact_normal = np.array([0, 0, 1], dtype=np.float32)

        v = np.zeros(self.nv, dtype=np.float32)
        v[:6] = chassis_twist[:6]
        pin.forwardKinematics(self.model, self.data, q, v)
        pin.updateFramePlacements(self.model, self.data)

        def get_wheel_velocity(wheel_joint_id):
            v_wheel_world = self.data.v[wheel_joint_id].linear
            R_world_joint = self.data.oMf[wheel_joint_id].rotation

            axis_local = self.data.joints[wheel_joint_id].S[3:]
            axis_world = R_world_joint @ axis_local

            rolling_dir_world = np.cross(axis_world, contact_normal)
            v_slip = rolling_dir_world @ v_wheel_world
            return v_slip / wheel_radius

        return get_wheel_velocity(self.wheel_L_jnt_id), \
            get_wheel_velocity(self.wheel_R_jnt_id)
