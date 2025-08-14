import pinocchio as pin
import numpy as np
import time

from .solve_qp import solve_problem


class QPController:
    def __init__(self, urdf_path):
        self.model = pin.buildModelFromUrdf(urdf_path)
        self.wheel_L_jnt_id = self.model.getJointId("wheel_L_Joint")
        self.wheel_R_jnt_id = self.model.getJointId("wheel_R_Joint")
        self.data = self.model.createData()
        self.nq, self.nv = self.model.nq, self.model.nv
        self.dt = 0.1
        self.x0 = np.zeros((self.nq + self.nv,))
        self.u0 = np.zeros((self.nv,))
        self.horizon = 10
        self.x_refs = [
            np.zeros_like(self.x0) for k in range(self.horizon)
        ]
        # -1 as we move from a 7D state to a 6D state for the free root
        Qdiag = np.zeros(self.x0.shape[0]-1, dtype=np.float32)
        # Base Position
        Qdiag[:3] = 2000
        # Base Orientation (tangent space coordinates)
        Qdiag[3:5] = 4000
        Qdiag[5] = 6000
        # Joint Positions
        Qdiag[6:self.nv] = 800
        Qdiag[6+self.wheel_L_jnt_id-2] = 0.
        Qdiag[6+self.wheel_R_jnt_id-2] = 0.
        # Base Linear Velocity
        Qdiag[self.nv:self.nv+3] = 100
        # Base Angular Velocity
        Qdiag[self.nv+3:self.nv+6] = 800
        # Joint Velocities
        Qdiag[self.nv+6:] = 500

        Rdiag = np.zeros(self.u0.shape[0], dtype=np.float32)
        # Base torques (must be 0)
        Rdiag[:6] = 100000
        # Joint torques
        Rdiag[6:] = 0
        # Penalise wheel torques
        Rdiag[6+self.wheel_L_jnt_id-2] = 0
        Rdiag[6+self.wheel_R_jnt_id-2] = 0
        print(f"Qdiag: {Qdiag}")
        print(f"Rdiag: {Rdiag}")

        self.Q = np.diag(Qdiag)
        self.R = np.diag(Rdiag)
        self.decay = 0.95

        for name in self.model.names:
            print(f"Joint {name} has id {self.model.getJointId(name)}")
        print(f"Model has {self.nq} positions and {self.nv} velocities.")

    def control(self, state, cmd_pose, cmd_vel, ctrl_dt, print_time=False):
        # Note, ctrl_dt is not used in this controller
        self._prepare(state, cmd_pose.translation, cmd_vel[:3])
        start = time.time()
        x_exp, u_opt = solve_problem(
            self.model, self.dt, self.x0, self.u0, self.x_refs, self.Q, self.R,
            self.horizon, decay=self.decay)
        if print_time:
            dur = time.time() - start
            print(f"QP solve time: {dur * 1000:.2f} ms")
        # Skip imaginary torques for the base
        return u_opt[0][6:], self.x_refs, x_exp

    def _prepare(self, state, cmd_pos, cmd_vel):
        # Update the initial state and command based on the current robot state
        self.x0[:7] = np.concatenate((state.base_pos, state.base_quat))
        self.x0[7:self.nq] = state.q
        self.x0[self.nq:self.nq+6] = np.concatenate(
            (state.base_lin_vel, state.base_ang_vel))
        self.x0[self.nq+6:] = state.dq
        self.u0[:6] = 0.
        self.u0[6:] = state.tau[:]

        # Update the reference trajectory
        # Cmd vel is a xy lin vel + angular vel in z 3-vector
        T_chassis = pin.SE3(pin.Quaternion(state.base_quat), state.base_pos)
        T_chassis.translation = cmd_pos
        vx, vy, omega = cmd_vel[:3]
        twist_body = np.array([vx, vy, 0, 0, 0, omega,])
        dT = pin.exp6(twist_body * self.dt)
        jnt_q0 = state.q
        for i in range(self.horizon):
            T_chassis = T_chassis.act(dT)
            r = T_chassis.translation
            yaw = np.arctan2(T_chassis.rotation[1, 0], T_chassis.rotation[0, 0])
            # Pinocchio expects xyzw quaternion
            q = np.array([0, 0, np.sin(yaw / 2), np.cos(yaw / 2)])
            jnt_q = self._compute_stable_foot_positions(state.q, T_chassis)
            full_q = np.concatenate((r, q, jnt_q))
            v_l, v_r = self._compute_wheel_velocities(full_q, twist_body)
            # -2 as first joint is a fixed joint, second is the base joint
            jnt_q[self.wheel_L_jnt_id-2] = jnt_q[self.wheel_L_jnt_id-2] + v_l * self.dt
            jnt_q[self.wheel_R_jnt_id-2] = jnt_q[self.wheel_R_jnt_id-2] + v_r * self.dt
            # Update the joint positions in the reference trajectory
            # djnt_q = (jnt_q - jnt_q0) / self.dt
            djnt_q = np.zeros_like(jnt_q)
            # djnt_q[self.wheel_L_jnt_id-2] = v_l
            # djnt_q[self.wheel_R_jnt_id-2] = v_r
            jnt_q0 = jnt_q
            self.x_refs[i][:7] = np.concatenate((r, q))
            self.x_refs[i][7:self.nq] = jnt_q
            self.x_refs[i][self.nq:self.nq+6] = twist_body
            self.x_refs[i][self.nq+6:] = djnt_q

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

            axis_local = self.data.joints[wheel_joint_id].S[:3]
            axis_world = R_world_joint @ axis_local

            rolling_dir_world = np.cross(axis_world, contact_normal)
            v_slip = rolling_dir_world @ v_wheel_world
            return v_slip / wheel_radius

        return get_wheel_velocity(self.wheel_L_jnt_id), \
            get_wheel_velocity(self.wheel_R_jnt_id)
