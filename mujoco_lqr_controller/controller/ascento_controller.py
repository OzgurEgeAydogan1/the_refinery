import pinocchio as pin
import numpy as np

import cvxpy as cp

from scipy.signal import cont2discrete
from scipy.linalg import solve_discrete_are

import time


class AscentoController:
    """
    A controller based on the Ascento paper for hierarchal control
    of a Wheeled-Biped:
    https://arxiv.org/pdf/2005.11431

    Core equations are referenced as nessessary

    Fair amount of modifications included
    """
    def __init__(self, urdf_path):
        import os
        mesh_dir = os.path.join(
            os.path.dirname(os.path.dirname(urdf_path)),
            'meshes')
        self.model, self.col_model, self.vis_model = \
            pin.buildModelsFromUrdf(urdf_path, mesh_dir)
        self.data = self.model.createData()
        self.nq, self.nv = self.model.nq, self.model.nv

        # Joint velocities (u) / accelerations (du)
        self.nu = self.nv
        # Rolling constraint forces
        self.nFc = 6
        # Joint torques
        self.nt = self.nv - 6  # Ignore base joint
        self.nx = self.nu + self.nFc + self.nt

        self.S = self._calculate_S()
        self.wheel_radius = 0.137

        self.wheel_L_jnt_id = self.model.getJointId("wheel_L_Joint")
        self.wheel_R_jnt_id = self.model.getJointId("wheel_R_Joint")
        self.base_jnt_id = self.model.getJointId("base_free_joint")
        self.wheel_L_frm_id = self.model.getFrameId("wheel_L_Link")
        self.wheel_R_frm_id = self.model.getFrameId("wheel_R_Link")
        self.base_frm_id = self.model.getFrameId("base_Link")

        self.mu = 1.0

        self.Kp_lin = np.array([0.1, 0.1, 1.]) * 0.1
        self.Kd_lin = np.array([0.01, 0.01, 0.1]) * 100.
        self.Kp_rll = 100.
        self.Kd_rll = 10.
        self.Kp_pitch = 10.
        self.Kd_pitch = 0.1
        self.Kp_yaw = 100.
        self.Kd_yaw = 10.
        self.Kp_vwheels = 10.
        self.Kd_vwheels = 0.1

        # Penalise error in angle, angular vel, linear vel
        self.lqr_Q_diag = np.array([2, 0.5, 0.12])
        # Penalise acceleration magnitude
        self.lqr_R_scalar = 1.

        self._wbc_prev_sol = None
        self._prev_cmd_vel = pin.Motion.Zero()

        # For now we calculate Jacobian derivatives numerically
        self._prev_nJ_npi = None
        self._prev_nJ_nb = None
        self._prev_Ja = None

        self.viz = None

        self._prev_base_twist = pin.Motion.Zero()

    def control(self, state, cmd_pose, cmd_vel, ctrl_dt, print_time=False):
        """
        Basically all of Section A / Fig 7
        """
        prep_start = time.time()
        # We don't use torques for the free joint
        tau = state.tau

        q, dq = self._prepare_pinocchio(state)
        # self._visualise_system(q)

        # Don't forget to account for change in origin frame.
        # What frame is the command in?
        cmd_pos = cmd_pose.translation
        quat_rot = pin.Quaternion(cmd_pose.rotation)
        quat_rot = np.array([quat_rot.x, quat_rot.y, quat_rot.z, quat_rot.w])
        cmd_roll = quat_to_roll(quat_rot)
        cmd_pitch = quat_to_pitch(quat_rot)
        cmd_yaw = quat_to_yaw(quat_rot)

        x = cp.Variable(self.nu+self.nFc+self.nt)
        warm_start = self._wbc_prev_sol is not None
        if warm_start:
            x.value = self._wbc_prev_sol

        cmd_acc = (cmd_vel - self._prev_cmd_vel) / ctrl_dt

        cmd_lin_acc = self._eval_target_base_lin_acc(
            state, cmd_pos, cmd_vel.linear, cmd_acc.linear)
        cmd_roll_acc = self._eval_target_base_roll_acc(
            state, cmd_roll, cmd_vel.angular[0], cmd_acc.angular[0])
        cmd_pitch_acc = self._eval_target_base_pitch_acc(
            state, cmd_pitch, cmd_vel.angular[1], cmd_acc.angular[1])
        cmd_yaw_acc = self._eval_target_base_yaw_acc(
            state, cmd_yaw, cmd_vel.angular[2], cmd_acc.angular[2])

        oMn, Jnb, dJnb = self._calculate_N_components(ctrl_dt)
        oTcom, nJnpi, dnJnpi, I_opi, L_opi, mass = \
            self._calculate_lumped_body_components(oMn, ctrl_dt)

        self._display_frame("cmd_pose", cmd_pose)

        soft_tasks = [
            self._extract_wheel_track_task(oMn),
            self._extract_base_y_axis_task(Jnb, dJnb, dq, cmd_lin_acc),
            self._extract_torque_min_task()
        ]
        scales = [2., 10., 0.2]

        tasks = [
            self._extract_dynamics_model_task(dq, ctrl_dt),
            self._extract_body_com_match_task(Jnb, dJnb, nJnpi, dnJnpi, dq),
            self._extract_base_height_task(Jnb, dJnb, dq, cmd_lin_acc),
            self._extract_base_roll_task(Jnb, dJnb, dq, cmd_roll_acc),
            self._extract_lqr_balancing_task(
                oMn, oTcom, nJnpi, dnJnpi, mass, I_opi, L_opi, ctrl_dt, dq,
                cmd_pitch, cmd_vel.angular[1], cmd_vel.linear[0],
                self.lqr_Q_diag, self.lqr_R_scalar),
            self._extract_base_pitch_yaw_task(
                Jnb, dJnb, dq, cmd_yaw_acc, cmd_pitch_acc),
            self._extract_final_tasks(soft_tasks, scales),
        ]
        fixed_constraints = [
            self._extract_actuator_limit_constraint(),
            self._extract_contact_force_constraint(),
            self._extract_static_friction_constraint(),
        ]
        equalities = []
        inequalities = [C @ x <= d for C, d in fixed_constraints]
        start = time.time()
        if print_time:
            print(f"Preparing WBC took {start - prep_start:.4f}s")
        dt = 0
        for i, (Ai, bi) in enumerate(tasks):
            objective = cp.Minimize(cp.sum_squares(Ai @ x - bi))
            prob = cp.Problem(objective, equalities + inequalities)
            try:
                prob.solve(solver=cp.OSQP, warm_start=warm_start, verbose=False)
            except cp.error.SolverError as e:
                print(f"Task {i} solver error: {e}")
                # Skip this task
                continue
            if print_time:
                print(f"Task {i} solve time: {time.time() - start - dt:.4f}s")
                dt = time.time() - start
            if prob.status not in ["optimal", "optimal_inaccurate"]:
                raise RuntimeError(f"QP failed at task {i} with status {prob.status}")
            if print_time:
                print(f"Task {i} objective: {prob.objective.value}")
            # Subsequent tasks are warm-started with the previous solution
            warm_start = True
            # Now we add an equality constraint so that we maintian our best
            # solution to this task when soling subsequent tasks
            equalities.append(Ai @ x == Ai @ x.value)
        if print_time:
            print(f"Total WBC solve time: {time.time() - prep_start:.4f}s")
        self._wbc_prev_sol = x.value
        tau = x.value[-self.nt:]
        return tau, {}, {}

    def _prepare_pinocchio(self, state):
        # Update the free joint velocities as per control frame rotation
        # w.r.t o
        q = np.concatenate((state.base_pos, state.base_quat, state.q))
        dq = np.concatenate((state.base_lin_vel, state.base_ang_vel, state.dq))
        pin.computeAllTerms(self.model, self.data, q, dq)
        pin.computeJointJacobians(self.model, self.data, q)
        pin.updateFramePlacements(self.model, self.data)

        return q, dq

    def _extract_dynamics_model_task(self, u, ctrl_dt):
        """
        Ascento paper, eqn 32
        Remember, u is the same as dq
        A lot of terms (Jl, Fl etc.) are removed as we don't have loops
        s is removed as we don't have springs
        This means that the state space is x = [du, Fc, tau]
        """
        M = self.data.M
        b_and_g = self.data.nle
        Ja, Jf, W, V = self._calculate_Ja_Jf_Cf_W_V(u, ctrl_dt)
        A = np.vstack((np.hstack((M, Ja.T, -self.S.T)),
                       np.hstack((1. * W, np.zeros((self.nFc, self.nFc + self.nt))))))
        b = np.hstack((-b_and_g, 1. * -V @ u))
        return A, b

    def _extract_body_com_match_task(self, nJnb, dnJnb, nJnpi, dnJnpi, u):
        """
        Custom as we have additional DOFs that Ascento doesn't
        """
        idxs = [3, 5]
        n = len(idxs)
        A = np.hstack((nJnb[idxs, :] - nJnpi[idxs, :], np.zeros((n, self.nFc + self.nt), np.float32)))
        b = (dnJnpi[idxs, :] - dnJnb[idxs, :]) @ u
        return A, b

    def _extract_base_height_task(self, Jnb, dJnb, u, body_acc_target):
        """
        Ascento paper, eqn 33
        """
        A = np.hstack((Jnb[2, :].reshape(1, -1), np.zeros((1, self.nFc + self.nt), np.float32)))
        b = (body_acc_target[2] - dJnb[2, :] @ u).reshape(1, -1)
        return A, b

    def _extract_base_roll_task(self, Jnb, dJnb, u, ddpsi_target):
        """
        Ascento paper, eqn 35
        """
        A = np.hstack((Jnb[3, :].reshape(1, -1), np.zeros((1, self.nFc + self.nt), dtype=np.float32)))
        b = (ddpsi_target - dJnb[3, :] @ u).reshape(1, -1)
        return A, b

    def _extract_lqr_balancing_task(
            self, oMn, oTcom, nJnpi, dnJnpi, mass, I_opi, L_opi, ctrl_dt, u,
            theta_target, dtheta_target, v_target, Q_diag, R_scalar):
        """
        Ascento paper, eqn 36-40
        Added a term to regularise the lumped pendulum roll as well,
        rather than just base roll
            Parameters:
            - oMn: SE3 frame N in world frame (pin.SE3)
            - oWn: spatial velocity of N in world frame (pin.Motion)
            - u: current velocity vector (nv,)
            - theta_target, dtheta_target, v_target: desired pitch, pitch rate, and wheel velocity
            - Q_diag: list or array of length 3 for LQR state cost weights [q_theta, q_dtheta, q_v]
            - R_scalar: scalar LQR input cost
            - cmd_psi: target roll
            - cmd_dpsi: target roll vel
            - cmd_ddpsi: target roll acc
        """
        Tl = self.data.oMf[self.wheel_L_frm_id].translation
        Tr = self.data.oMf[self.wheel_R_frm_id].translation
        # Find the normal of the plane from the line-of-support center and lumped com
        los = Tl - Tr
        los /= np.linalg.norm(los)
        midpoint = 0.5 * (Tl + Tr)
        v_com = oTcom - midpoint
        n_pi = np.cross(los, v_com)
        n_pi /= np.linalg.norm(n_pi)
        uz = np.array([0., 0., 1.])
        # We compare the plane normal to the orthoganal vector to los and unit z
        orth = np.cross(los, uz)
        theta = -np.arctan2(np.dot(los, np.cross(n_pi, orth)), np.dot(n_pi, orth))

        # Spatial velocity of pi in world frame
        omega = np.linalg.solve(I_opi.inertia, L_opi)
        # Map to N
        omega = oMn.act(omega)
        dtheta = np.dot(omega, los)

        # Average wheel velocity
        vl = pin.getFrameVelocity(self.model, self.data, self.wheel_L_frm_id, pin.ReferenceFrame.LOCAL_WORLD_ALIGNED)
        vr = pin.getFrameVelocity(self.model, self.data, self.wheel_R_frm_id, pin.ReferenceFrame.LOCAL_WORLD_ALIGNED)
        # In N frame this can only act along the x axis
        v_avg = np.dot(oMn.inverse().act((0.5 * (vl + vr))).linear, np.array([1., 0., 0.]))

        # Not sure if these are correct, paper is very vague about what a31 a32 and b31 actually are
        l = np.linalg.norm(v_com)
        g = 9.81
        I_pitch = los.T @ oMn.act(I_opi).inertia @ los
        # Damping constant zeta
        zeta = 0.5
        b = 2 * zeta * np.sqrt(I_pitch * mass * g * l)
        ml_cos_theta = mass * l * np.cos(theta)
        # We pick a special ddtheta to linearise about to eliminate constant terms
        I_ddtheta_0 = -b * dtheta + mass * g * l * np.sin(theta)
        sec_tan_theta = np.tan(theta) / np.cos(theta)
        # Partial ddx / partial theta
        a31 = - I_ddtheta_0 * sec_tan_theta \
              - g / np.power(np.cos(theta), 2) \
              - b * sec_tan_theta * dtheta
        # Partial ddx / partial dtheta
        a32 = - b / ml_cos_theta
        # Partial ddx / partial ddtheta
        b31 = - I_pitch / ml_cos_theta

        # Solve DARE to find optimal K gains
        A_cont = np.array([[0., 1., 0.],
                           [0., 0., 0.],
                           [a31, a32, 0.]])
        B_cont = np.array([[0.], [1.], [b31]])
        sysd = cont2discrete((A_cont, B_cont, np.eye(3), np.zeros((3, 1))),
                             ctrl_dt, method='zoh')
        A_d, B_d = sysd[0], sysd[1]
        Q = np.diag(Q_diag)
        R = np.array([[R_scalar]])
        P = solve_discrete_are(A_d, B_d, Q, R)
        K = np.linalg.inv(B_d.T @ P @ B_d + R) @ (B_d.T @ P @ A_d)
        ddtheta_target = np.dot(K, np.array([
            [theta_target - theta],
            [dtheta_target - dtheta],
            [v_target - v_avg]
        ])).item()
        ddtheta_target = np.clip(ddtheta_target, -10., 10.)

        A = np.hstack((nJnpi[4, :].reshape(1, -1), np.zeros((1, self.nFc + self.nt), dtype=np.float32)))
        b = ddtheta_target - dnJnpi[4, :] @ u
        return A, b

    def _extract_base_pitch_yaw_task(
            self, Jnb, dJnb, u, ddphi_target, ddtheta_target):
        """
        Modified this task to include pitch (body stays up)
        as well as yaw (body faces correct dir)
        """
        # Un modify hehe
        # A = np.hstack((Jnb[5, :].reshape(1, -1), np.zeros((1, self.nFc + self.nt), dtype=np.float32)))
        # b = ddphi_target - dJnb[5, :] @ u
        A = np.hstack((Jnb[[4, 5], :].reshape(2, -1), np.zeros((2, self.nFc + self.nt), dtype=np.float32)))
        b = np.hstack((ddtheta_target, ddphi_target)) - dJnb[[4, 5], :] @ u
        return A, b

    def _extract_final_tasks(self, tasks, scales):
        A = []
        b = []
        for ((Ai, bi), s) in zip(tasks, scales):
            A.append(s * Ai)
            b.append(s * bi)
        return np.vstack(A), np.hstack(b)

    def _extract_wheel_track_task(self, oMn):
        """
        Custom - prevent wheels from drifting in x axis
        """
        oMl = self.data.oMf[self.wheel_L_frm_id]
        oMr = self.data.oMf[self.wheel_R_frm_id]
        nMo = oMn.inverse()
        nMl = nMo.act(oMl)
        nMr = nMo.act(oMr)
        nVl = nMo.act(pin.getFrameVelocity(
            self.model, self.data, self.wheel_L_frm_id, pin.ReferenceFrame.LOCAL_WORLD_ALIGNED))
        nVr = nMo.act(pin.getFrameVelocity(
            self.model, self.data, self.wheel_R_frm_id, pin.ReferenceFrame.LOCAL_WORLD_ALIGNED))

        dVlx_tgt = - self.Kp_vwheels * nMl.translation[0] \
                 - self.Kd_vwheels * nVl.linear[0]
        dVrx_tgt = - self.Kp_vwheels * nMr.translation[0] \
                 - self.Kd_vwheels * nVr.linear[0]

        oJol = pin.getFrameJacobian(self.model, self.data, self.wheel_L_frm_id, pin.ReferenceFrame.WORLD)
        oJor = pin.getFrameJacobian(self.model, self.data, self.wheel_R_frm_id, pin.ReferenceFrame.WORLD)
        nJnl = self._transform_jacobian(oJol, np.zeros(3), oMn)
        nJnr = self._transform_jacobian(oJor, np.zeros(3), oMn)

        A = np.hstack((np.vstack((nJnl[0, :], nJnr[0, :])), np.zeros((2, self.nFc + self.nt), dtype=np.float32)))
        b = np.hstack((dVlx_tgt, dVrx_tgt))
        return A, b

    def _extract_base_y_axis_task(self, Jnb, dJnb, u, body_acc_target):
        A = np.hstack((Jnb[1, :].reshape(1, -1), np.zeros((1, self.nFc + self.nt), np.float32)))
        b = body_acc_target[1] - dJnb[1, :] @ u
        return A, b

    def _extract_torque_min_task(self):
        A = np.hstack((np.zeros((self.nt, self.nx-self.nt), dtype=np.float32),
                       np.eye(self.nt, dtype=np.float32)))
        b = np.zeros((self.nt,))
        return A, b

    def _extract_actuator_limit_constraint(self):
        """
        Ascento paper, section C.1
        Matrix equation is not given in the paper, but can be derived:
        tau_min <= tau <= tau_max
        Therefore
        tau <= tau_max
        -tau <= -tau_min
        This can be written as:
        I @ tau <= tau_max
        -I @ tau <= -tau_min
        """
        eye = np.vstack((np.eye(self.nt, dtype=np.float32),
                        -np.eye(self.nt, dtype=np.float32)))
        C = np.hstack((np.zeros((2 * self.nt, self.nu + self.nFc), dtype=np.float32),
                       eye))
        d = np.hstack((self.model.effortLimit[-self.nt:],
                       self.model.effortLimit[-self.nt:]))
        return C, d

    def _extract_contact_force_constraint(self):
        """
        Ascento paper, section C.2
        Matrix equation is not given in the paper, but can be derived:
        Fc[1] <= 0
        Fc[3] <= 0
        n.b. Paper indexes from 1
        Therefore
        E @ Fc <= 0

        This prevents feet from pulling up from the ground
        """
        E = np.array([[0., 0., 1., 0., 0., 0.],
                      [0., 0., 0., 0., 0., 1.]], dtype=np.float32)
        C = np.hstack((np.zeros((2, self.nu), dtype=np.float32),
                       E,
                       np.zeros((2, self.nt), dtype=np.float32)))
        d = np.zeros((2,), dtype=np.float32)
        return C, d

    def _extract_static_friction_constraint(self):
        """
        Ascento paper, section C.3
        Matrix equation is not given in the paper, but can be derived:
        abs(Fc[0]) <= -mu Fc[1] (remember Fc[1] must be <= 0)
        etc.
        Therefore
        X @ Fc <= 0
        Where X @ Fc evaluates to:
        Fc[0] + mu * Fc[1] <= 0
        -Fc[0] + mu * Fc[1] <= 0

        This prevents the feet from slipping on the ground
        """
        X = np.array([[ 1., 0., self.mu, 0., 0., 0.],
                      [-1., 0., self.mu, 0., 0., 0.],
                      [0.,  1., self.mu, 0., 0., 0.],
                      [0., -1., self.mu, 0., 0., 0.],
                      [0., 0., 0.,  1., 0., self.mu],
                      [0., 0., 0., -1., 0., self.mu],
                      [0., 0., 0., 0.,  1., self.mu],
                      [0., 0., 0., 0., -1., self.mu]],
                     dtype=np.float32)
        C = np.hstack((np.zeros((8, self.nu), dtype=np.float32),
                       X,
                       np.zeros((8, self.nt), dtype=np.float32)))
        d = np.zeros((8,), dtype=np.float32)
        return C, d

    def _eval_target_base_lin_acc(self, state, cmd_pos, cmd_lin_vel, cmd_lin_acc):
        """
        Eqn 34 (lin)
        """
        target = self.Kp_lin * (cmd_pos - state.base_pos) \
               + self.Kd_lin * (cmd_lin_vel - state.base_lin_vel) \
               + cmd_lin_acc
        return target

    def _eval_target_base_roll_acc(self, state, cmd_psi, cmd_dpsi, cmd_ddpsi):
        """
        Eqn 36 / 37
        """
        psi = quat_to_roll(state.base_quat)
        dpsi = state.base_ang_vel[0]
        target = self.Kp_rll * (cmd_psi - psi) \
               + self.Kd_rll * (cmd_dpsi - dpsi) \
               + cmd_ddpsi
        return target

    def _eval_target_base_pitch_acc(self, state, cmd_theta, cmd_dtheta, cmd_ddtheta):
        """
        Eqn 34 (pitch)
        """
        theta = quat_to_pitch(state.base_quat)
        dtheta = state.base_ang_vel[2]
        target = self.Kp_pitch * (cmd_theta - theta) \
               + self.Kd_pitch * (cmd_dtheta - dtheta) \
               + cmd_ddtheta
        return target

    def _eval_target_base_yaw_acc(self, state, cmd_phi, cmd_dphi, cmd_ddphi):
        """
        Eqn 34 (yaw)
        """
        phi = quat_to_yaw(state.base_quat)
        dphi = state.base_ang_vel[2]
        target = self.Kp_yaw * (cmd_phi - phi) \
               + self.Kd_yaw * (cmd_dphi - dphi) \
               + cmd_ddphi
        return target

    def _calculate_S(self):
        tau_indices = []
        actuated_joint_names = [
            "abad_L_Joint",
            "hip_L_Joint",
            "knee_L_Joint",
            "wheel_L_Joint",
            "abad_R_Joint",
            "hip_R_Joint",
            "knee_R_Joint",
            "wheel_R_Joint",
        ]

        for name in actuated_joint_names:
            joint_id = self.model.getJointId(name)
            idx = self.model.joints[joint_id].idx_v
            dof = self.model.joints[joint_id].nv
            tau_indices.extend(range(idx, idx + dof))

        n_tau = len(tau_indices)
        S = np.zeros((n_tau, self.nv))
        for i, idx in enumerate(tau_indices):
            S[i, idx] = 1.0
        return S

    def _calculate_N_components(self, dt):
        # Frame N is flat and touching the ground, but with x axis aligned with the robot x axis
        oMl = self.data.oMi[self.wheel_L_jnt_id]
        oMr = self.data.oMi[self.wheel_R_jnt_id]
        oMb = self.data.oMi[self.base_jnt_id]
        self._display_frame("oMl", oMl)
        self._display_frame("oMr", oMr)
        self._display_frame("oMb", oMb)

        # Midpoint between feet
        p_n = (oMl.translation + oMr.translation) * 0.5
        # Force to be on ground
        p_n[2] = 0.
        # Robot heading
        x_B_world = oMb.rotation[:, 0]
        x_n = x_B_world.copy()
        x_n[2] = 0.
        x_n /= np.linalg.norm(x_n)
        z_n = np.array([0., 0., 1.])
        y_n = np.cross(z_n, x_n)
        y_n /= np.linalg.norm(y_n)
        R_n = np.column_stack((x_n, y_n, z_n))
        oMn = pin.SE3(R_n, p_n)
        # Jacobian of b evaluated at o, expressed in o coordinates
        oJob = pin.getFrameJacobian(
            self.model, self.data, self.base_frm_id, pin.ReferenceFrame.WORLD)
        # Jacobian of b evaluated at n, expressed in n coordinates
        nJnb = self._transform_jacobian(oJob, oMn.translation, oMn)

        oWb = pin.getFrameVelocity(
            self.model, self.data, self.base_frm_id, pin.ReferenceFrame.WORLD)
        # Velocity of N in world coordinates is the average of the wheel velocities
        # Note that this does not work properly for angular velocities,
        # but we force those anyway, as N is forced to align with the robot x
        # axis and global z axis
        oWn = 0.5 * (pin.getFrameVelocity(
            self.model, self.data, self.wheel_L_frm_id, pin.ReferenceFrame.WORLD)
                     + pin.getFrameVelocity(
            self.model, self.data, self.wheel_R_frm_id, pin.ReferenceFrame.WORLD))
        # Force N to only rotate about Z
        oWn.angular = np.array([0., 0., oWb.angular[2]])

        # d_oJob = pin.getFrameJacobianTimeVariation(
        #     self.model, self.data, self.base_frm_id, pin.ReferenceFrame.WORLD)
        # d_nJnb = self._transform_jacobian_derivative(
        #     d_oJob, oJob, oMn.translation, oMn, oWn)
        self._display_frame("oMn", oMn)

        if self._prev_nJ_nb is None:
            self._prev_nJ_nb = nJnb
        d_nJnb = (nJnb - self._prev_nJ_nb) / dt
        self._prev_nJ_nb = nJnb
        return oMn, nJnb, d_nJnb

    def _calculate_lumped_body_components(self, oMn, ctrl_dt):
        # Calculate lumped jacobian
        oJ_opi = np.zeros((6, self.nv))
        # d_oJ_opi = np.zeros_like(oJ_opi)
        # Calculate lumped inertia
        I_opi = pin.Inertia.Zero()
        L_opi = np.zeros(3)
        oTcom = np.zeros(3)
        mass = 0
        bodies = [frame for frame in self.model.frames if frame.type==pin.FrameType.BODY and frame.parentJoint != self.wheel_L_jnt_id and frame.parentJoint != self.wheel_R_jnt_id]
        for frame in bodies:
            id_frm = self.model.getFrameId(frame.name)
            id_jnt = frame.parentJoint
            # Inertias all seem to be relative to the joint rather than relative to the frame
            inertia = self.model.inertias[id_jnt]
            I = self.data.oMi[id_jnt].act(inertia)
            v_frame = pin.getFrameVelocity(self.model, self.data, id_frm, pin.ReferenceFrame.WORLD)
            L_opi += I.inertia @ v_frame.angular
            I_opi += I
            J_k = pin.getJointJacobian(
                self.model, self.data, id_jnt, pin.ReferenceFrame.WORLD)
            oJ_opi += I @ J_k
            mass += inertia.mass
            oTcom += inertia.mass * self.data.oMi[id_jnt].act(inertia.lever)

        oTcom /= mass

        # Find lumped jacobian
        # I_npi^-1 @ sum(...)
        oJ_opi = np.linalg.solve(I_opi, oJ_opi)
        # d_oJ_opi = np.linalg.solve(I_npi, d_oJ_opi)
        # Project jacobians into control frame N
        # N is (temporarily) fixed w.r.t o
        nJ_npi = self._transform_jacobian(oJ_opi, np.zeros(3), oMn)
        # d_nJ_npi = self._transform_jacobian_derivative(
        #     d_oJ_opi, oJ_opi, np.zeros(3), oMn, oWn)
        if self._prev_nJ_npi is None:
            self._prev_nJ_npi = nJ_npi
        d_nJ_npi = (nJ_npi - self._prev_nJ_npi) / ctrl_dt
        self._prev_nJ_npi = nJ_npi
        return oTcom, nJ_npi, d_nJ_npi, I_opi, L_opi, mass

    def _calculate_Ja_Jf_Cf_W_V(self, u, dt, ground_normal=np.array([0., 0., 1.])):
        """
        Ja is the combination of c_Joc
        (i.e. Jacobian of c evaluated at o, in the coordinates of c)
        where c is a contact frame, for each of the left and right wheels.
        Ja only contains the x and z components of the wheel jacobians
        Jf is the same, but only contains the y component of the wheel
        jacobians
        Note that the paper uses the frame 'I' for the inertial frame,
        but we use 'o' for the world frame. They're the same thing
        """
        oJol = pin.getFrameJacobian(self.model, self.data, self.wheel_L_frm_id, pin.ReferenceFrame.WORLD)
        oJor = pin.getFrameJacobian(self.model, self.data, self.wheel_R_frm_id, pin.ReferenceFrame.WORLD)
        oMl = self.data.oMf[self.wheel_L_frm_id]
        oMr = self.data.oMf[self.wheel_R_frm_id]
        oMcl = self._get_contact_transform(self.wheel_L_jnt_id, ground_normal)
        oMcr = self._get_contact_transform(self.wheel_R_jnt_id, ground_normal)
        self._display_frame("oMcl", oMcl)
        self._display_frame("oMcr", oMcr)
        rcl = oMcl.translation - oMl.translation
        rcr = oMcr.translation - oMr.translation
        # oJocl = np.vstack((oJol[:3, :] - pin.skew(rcl) @ oJol[3:, :], oJol[3:, :]))
        # oJocr = np.vstack((oJor[:3, :] - pin.skew(rcr) @ oJor[3:, :], oJor[3:, :]))
        # clJocl = oMcl.inverse().toActionMatrix() @ oJocl
        # crJocr = oMcr.inverse().toActionMatrix() @ oJocr
        clJocl = self._transform_jacobian(oJol, rcl, oMcl)
        crJocr = self._transform_jacobian(oJor, rcr, oMcr)

        Ja = np.vstack((clJocl[[0, 1, 2], :], crJocr[[0, 1, 2], :]))
        Jf = np.vstack((clJocl[1, :], crJocr[1, :]))
        if self._prev_Ja is None:
            self._prev_Ja = Ja
        dJa = (Ja - self._prev_Ja) / dt
        # Ignore Y, X as we do not have the kinematic loop
        W = Ja
        V = dJa
        return Ja, Jf, W, V

    def _get_contact_transform(self, joint_id, ground_normal) -> pin.SE3:
        # Wheel frame in world (inertial) coordinates
        oMw = self.data.oMi[joint_id]
        R_wheel = oMw.rotation
        p_wheel = oMw.translation

        # Contact frame axes
        cz_axis = ground_normal / np.linalg.norm(ground_normal)  # Z points into wheel
        y_axis = R_wheel[:, 1]  # wheel rolls along its local Y → global Y of contact is wheel Y
        cy_axis = y_axis - y_axis.dot(cz_axis) * cz_axis  # orthogonalize to z
        cy_axis /= np.linalg.norm(cy_axis)
        cx_axis = np.cross(cy_axis, cz_axis)

        # Rotation matrix from contact to world
        R_contact = np.column_stack((cx_axis, cy_axis, cz_axis))  # X Y Z columns

        # Contact point position
        contact_dir = -ground_normal + ground_normal.dot(y_axis) * y_axis
        contact_dir /= np.linalg.norm(contact_dir)
        p_contact = p_wheel + self.wheel_radius * contact_dir

        # Build SE3 transform
        oMc = pin.SE3(R_contact, p_contact)
        return oMc

    def _transform_jacobian(self, J, b_rac, Tbd):
        """
        Given a Jacobian J of a point aligned with frame a, expressed in frame b,
        transform it such that it differentiating a point aligned with frame c,
        and expressed in frame d.
        Parameters:
        - J: Jacobian (6, nv)
        - b_rac: vector from frame a to frame c, expressed in frame b (3,)
        - Tbd: SE3 transform from frame b to frame d (pin.SE3)
        """
        # J is (n, nv), dq is (nv,)
        # Pinocchio is LINEAR FIRST
        velocity_shift = self._get_velocity_shift_matrix(b_rac)
        frame_shift = Tbd.inverse().toActionMatrix()
        return frame_shift @ velocity_shift @ J

    def _transform_jacobian_derivative(self, dJ, J, b_rac, v_rac, Tbd, b_Va):
        """
        Given a derivative Jacobian dJ of a point aligned with frame a,
        expressed in frame b, transform it such that it differentiates
        a point aligned with frame c, and expressed in frame d.
        Parameters:
        - dJ: Jacobian derivative (6, nv)
        - J: Jacobian (6, nv)
        - b_rac: vector from frame a to frame c, expressed in frame b (3,)
        - v_rac: velocity of frame c wrt frame a, expressed in frame b (3,)
        - Tbd: SE3 transform from frame b to frame d (pin.SE3)
        - b_Va: spatial velocity of frame a in and wrt frame b (pin.Motion)
        """
        AdT = Tbd.toActionMatrix()
        # Note - this assumes we're in the world frame not local frame
        dAdT = self._get_ad_V(b_Va) @ AdT
        Y = self._get_velocity_shift_matrix(b_rac)
        dY = self._get_velocity_shift_matrix_derivative(v_rac)
        dJ_tf = dAdT @ Y @ J + AdT @ dY @ J + AdT @ Y @ dJ
        return dJ_tf

    def _get_velocity_shift_matrix(self, b_rac):
        """
        Get the velocity shift matrix for transforming a Jacobian
        from frame a to frame c, expressed in frame b.
        """
        return np.vstack((np.hstack((np.eye(3), -pin.skew(b_rac))),
                          np.hstack((np.zeros((3, 3)), np.eye(3)))))

    def _get_velocity_shift_matrix_derivative(self, b_vac):
        """
        Get the derivative of the velocity shift matrix for transforming
        a Jacobian from frame a to frame c, expressed in frame b.
        (acceleration shift matrix?)
        """
        return np.vstack((np.hstack((np.zeros((3, 3)), pin.skew(b_vac))),
                          np.hstack((np.zeros((3, 3)), np.zeros((3, 3))))))

    def _get_ad_V(self, v: pin.Motion):
        """
        Get the adjoint representation of a member of se3
        Pinocchio is linear-first
        """
        sk_w = pin.skew(v.angular)
        sk_v = pin.skew(v.linear)
        return np.vstack((np.hstack((sk_w, sk_v)),
                          np.hstack((np.zeros((3, 3)), sk_w))))

    def _visualise_system(self, q):
        from pinocchio.visualize import MeshcatVisualizer
        if not self.viz:
            self.viz = MeshcatVisualizer(self.model, self.col_model, self.vis_model)
            self.viz.initViewer(open=True)
            self.viz.loadViewerModel()
        self.viz.display(q)
        for frame in self.model.frames:
            id = self.model.getFrameId(frame.name)
            oMf = self.data.oMf[id]
            oWf = pin.getFrameVelocity(self.model, self.data, id, pin.ReferenceFrame.LOCAL_WORLD_ALIGNED)
            self._display_velocity(frame.name, oMf, oWf)
        self.viz.displayVisuals(True)

    def _display_frame(self, name, se3: pin.SE3, axis_length=0.3, axis_radius=0.015):
        """
        Display a custom frame at the given SE3 pose.

        Parameters:
        - visualizer: the meshcat visualizer
        - name: str, path under which to display the frame (e.g., "custom_frames/my_frame")
        - se3: pin.SE3, pose of the frame to draw (in world frame)
        - axis_length: float, length of the axes
        - axis_radius: float, radius of the cylinders
        """
        if not self.viz:
            return
        # Clear old frame if any
        import meshcat.geometry as g
        import meshcat.transformations as tf

        visualizer = self.viz.viewer
        visualizer[name].delete()

        # Axes geometry
        cyl = g.Cylinder(axis_length, axis_radius)
        colors = {
            "x": 0xff0000,  # red
            "y": 0x00ff00,  # green
            "z": 0x0000ff,  # blue
        }

        # SE3 → 4x4 numpy transform
        H = se3.homogeneous

        # Unit axis transforms (centered, then shifted to end)
        for axis, color, R in zip(
            ["x", "y", "z"],
            [colors["x"], colors["y"], colors["z"]],
            [
                tf.rotation_matrix(-np.pi/2, [0, 0, 1]),   # x
                np.eye(4),                                # y
                tf.rotation_matrix(np.pi/2, [1, 0, 0]),  # z
            ]
        ):
            T = H @ R @ tf.translation_matrix([0, axis_length / 2, 0])
            visualizer[f"{name}/{axis}"].set_object(cyl, g.MeshLambertMaterial(color=color))
            visualizer[f"{name}/{axis}"].set_transform(T)

    def _display_velocity(
            self, name, oMf: pin.SE3, oWf: pin.Motion, dt=0.1, timesteps=10,
            color=[1, 0, 0, 1]):
        """
        Visualise the predicted motion of a frame by integrating its twist (oWf) from pose oMf.
        Draws an arrow from the start to the predicted end pose in Meshcat.

        Parameters:
        - name: str, path under which to display the arrow (e.g., "predicted_motion/arrow")
        - oMf: pin.SE3, initial pose of the frame (in world frame)
        - oWf: pin.Motion, spatial velocity of the frame (in world frame)
        - dt: float, integration timestep
        - timesteps: int, number of integration steps
        - color: list, RGBA color for the arrow
        """
        if not self.viz:
            return
        import meshcat.geometry as g
        import meshcat.transformations as tf

        def rot_between(a, b):
            v = np.cross(a, b)
            c = np.dot(a, b)
            if np.linalg.norm(v) < 1e-8:
                return np.eye(3) if c > 0 else -np.eye(3)
            vx = pin.skew(v)
            R = np.eye(3) + vx + vx @ vx * (1 / (1 + c))
            return R
        # Integrate pose over timesteps
        p_pose = oMf.copy()
        pose = oMf.copy()
        for i in range(timesteps):
            # Integrate using exponential map: pose = pose * exp(dt * twist)
            pose = pose.act(pin.exp6(oWf.vector * dt))

            p_start = p_pose.translation
            p_end = pose.translation
            direction = p_end - p_start
            length = np.linalg.norm(direction)
            if length < 1e-8:
                return  # No visible arrow

            # Arrow geometry: cylinder for shaft, cone for head
            shaft_length = 0.8 * length
            shaft_radius = 0.01

            # Compute transform for arrow (align with direction)
            y_axis = direction / length
            # Find rotation matrix that aligns [0,0,1] to z_axis

            R = rot_between(np.array([0, 1, 0]), y_axis)
            T = np.eye(4)
            T[:3, :3] = R
            T[:3, 3] = p_start

            visualizer = self.viz.viewer
            # Draw shaft
            visualizer[f"{name}/shaft_{i}"].set_object(
                g.Cylinder(shaft_length, shaft_radius), g.MeshLambertMaterial(color=color)
            )
            shaft_T = T @ tf.translation_matrix([0, 0, shaft_length / 2])
            visualizer[f"{name}/shaft_{i}"].set_transform(shaft_T)
            p_pose = pose


def quat_to_roll(quat):
    R = pin.Quaternion(quat).toRotationMatrix()
    rpy = pin.rpy.matrixToRpy(R)
    return rpy[0]


def quat_to_pitch(quat):
    R = pin.Quaternion(quat).toRotationMatrix()
    rpy = pin.rpy.matrixToRpy(R)
    return rpy[1]


def quat_to_yaw(quat):
    R = pin.Quaternion(quat).toRotationMatrix()
    rpy = pin.rpy.matrixToRpy(R)
    return rpy[2]
