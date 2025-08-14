import mujoco
import mujoco.viewer
import numpy as np
import pinocchio as pin

from .robot_state import RobotState
from .simple_rate import Rate


class MjSimulator:
    def __init__(
            self, xml_path, controller, test_duration_s=20., headless=False,
            verbose_controller=False):

        mjcf = self._prepare_mujoco_xml(xml_path)
        self._mjmodel, self._mjdata = self._init_sim(mjcf)
        self._visualise = not headless
        self._test_duration = test_duration_s
        dt = self._mjmodel.opt.timestep
        self._fps = 1. / dt
        self._ctrl = controller
        self._callback = None
        self._ctrl_is_verbose = verbose_controller

        self._state = RobotState()
        self._command_vel = pin.Motion.Zero()
        # Global frame
        self._command_pose = pin.SE3.Identity()
        self._command_pose.translation[2] = 0.8
        self._ext_force = np.zeros(3, dtype=np.float32)

        self._base_id = self._mjmodel.body(name="base_Link").id

        if self._visualise:
            self._viewer = mujoco.viewer.launch_passive(
                self._mjmodel, self._mjdata, key_callback=self._key_callback,
                show_left_ui=True, show_right_ui=True
            )
            self._viewer.cam.distance = 10
            self._viewer.cam.elevation = -10
            self._viewer_update_frame = int(self._fps / 60.)

        self.paused = False
        self.done = False

        self._chassis_ref_sites = [
            self._mjmodel.site(name=f"chassis_ref_{i}").id for i in range(10)
        ]
        self._chassis_pred_sites = [
            self._mjmodel.site(name=f"chassis_pred_{i}").id for i in range(10)
        ]
        self._wheel_L_ref_sites = [
            self._mjmodel.site(name=f"l_wheel_ref_{i}").id for i in range(10)
        ]
        self._wheel_R_ref_sites = [
            self._mjmodel.site(name=f"r_wheel_ref_{i}").id for i in range(10)
        ]
        self._wheel_L_pred_sites = [
            self._mjmodel.site(name=f"l_wheel_pred_{i}").id for i in range(10)
        ]
        self._wheel_R_pred_sites = [
            self._mjmodel.site(name=f"r_wheel_pred_{i}").id for i in range(10)
        ]

    def _prepare_mujoco_xml(self, path):
        if 'urdf' in path:
            # Assume that a mirror path exists to xml files
            xml_path = path.replace('urdf', 'xml')
        else:
            xml_path = path
        with open(xml_path) as model_file:
            mjcf = model_file.read()
        if ".." in mjcf:
            # If the path contains relative paths, resolve them to absolute
            import os
            xml_dir = os.path.dirname(os.path.abspath(xml_path))
            mjcf = mjcf.replace('../', f'{os.path.dirname(xml_dir)}/')
        return mjcf

    def _init_sim(self, mjcf):
        model = mujoco.MjModel.from_xml_string(mjcf)
        data = mujoco.MjData(model)
        return model, data

    def set_command_pose(self, command_pose: pin.SE3):
        self._command_pose = command_pose

    def set_command_vel(self, command_vel: pin.Motion):
        self._command_vel = command_vel

    def register_callback(self, callback):
        self.callback = callback

    def _key_callback(self, keycode):
        # Space key to pause
        if keycode == 32:
            self.paused = not self.paused
        # Esc key to quit
        elif keycode == 256:
            self.done = True
        # UP to increase lin vel
        elif keycode == 265:
            self._command_vel.linear[0] += 0.1
            print(f"CMD: {self._command_vel}")
        # DOWN to decrease
        elif keycode == 264:
            self._command_vel.linear[0] -= 0.1
            print(f"CMD: {self._command_vel}")
        # LEFT
        elif keycode == 263:
            self._command_vel.angular[2] += 0.1
            print(f"CMD: {self._command_vel}")
        # RIGHT
        elif keycode == 262:
            self._command_vel.angular[2] -= 0.1
            print(f"CMD: {self._command_vel}")
        else:
            print(f"Keycode pressed: {keycode}")

    def run(self):
        # First step to fill data
        mujoco.mj_step(self._mjmodel, self._mjdata)
        if self._visualise:
            rate = Rate(60.)
            frame = 0
            while self._viewer.is_running() and not self.done:
                self.step()
                frame = (frame + 1) % self._viewer_update_frame
                frame = 0
                if frame == 0:
                    self._viewer.sync()
                    # rate.sleep()
        else:
            while not self.done:
                self.step()

    def step(self):
        if not self.paused:
            self._read_state()
            self._run_custom_callback()
            self._control(self._mjmodel.opt.timestep)
            self._apply_ext_forces()
            mujoco.mj_step(self._mjmodel, self._mjdata)

    def _read_state(self):
        for i in range(self._state.num_joints):
            self._state.q[i] = self._mjdata.qpos[i+7]
            self._state.dq[i] = self._mjdata.qvel[i+6]
            self._state.tau[i] = self._mjdata.ctrl[i]

        for i in range(self._state.num_compensators):
            raise NotImplementedError("VGCM modelling not yet implemented")

        self._state.base_pos = self._mjdata.xpos[self._base_id]
        quat_wxyz = self._mjdata.xquat[self._base_id]
        self._state.base_quat[:3] = quat_wxyz[1:]
        self._state.base_quat[3] = quat_wxyz[0]

        base_mat = self._mjdata.xmat[self._base_id].reshape(3, 3)
        # In global frame -> convert to local
        self._state.base_lin_vel = base_mat.transpose() @ self._mjdata.qvel[0:3]
        self._state.base_ang_vel = self._mjdata.qvel[3:6]
        self._state.projected_gravity = base_mat.transpose() @ self._mjmodel.opt.gravity

        imu_quat_id = mujoco.mj_name2id(self._mjmodel, mujoco.mjtObj.mjOBJ_SENSOR, "quat")
        imu_gyro_id = mujoco.mj_name2id(self._mjmodel, mujoco.mjtObj.mjOBJ_SENSOR, "gyro")
        imu_acc_id = mujoco.mj_name2id(self._mjmodel, mujoco.mjtObj.mjOBJ_SENSOR, "acc")
        # Mujoco stores the quat W X Y Z, we want X Y Z W
        self._state.imu_data_quat[3] = self._mjdata.sensordata[self._mjmodel.sensor_adr[imu_quat_id]]
        for i in range(3):
            # Mujoco stores the quat W X Y Z, we want X Y Z W
            self._state.imu_data_quat[i] = self._mjdata.sensordata[self._mjmodel.sensor_adr[imu_quat_id] + i+1]
            self._state.imu_data_gyro[i] = self._mjdata.sensordata[self._mjmodel.sensor_adr[imu_gyro_id] + i]
            self._state.imu_data_acc[i] = self._mjdata.sensordata[self._mjmodel.sensor_adr[imu_acc_id] + i]

        self._state.stamp = self._mjdata.time

    def _control(self, dt):
        pose = pin.SE3(pin.Quaternion(self._state.base_quat), self._state.base_pos)
        self._command_pose = pose.act(pin.exp6(self._command_vel * dt))
        control, ref, pred = self._ctrl.control(
            self._state, self._command_pose, self._command_vel,
            dt, print_time=self._ctrl_is_verbose)
        for i in range(self._state.num_joints):
            self._mjdata.ctrl[i] = control[i]

        if pred:
            self._visualise_predicted_trajectories(pred)
        if ref:
            self._visualise_reference_trajectories(ref)

    def _apply_ext_forces(self):
        self._mjdata.xfrc_applied[self._base_id, :3] = self._ext_force[:3]

    def _run_custom_callback(self):
        if self._callback is not None:
            self._callback()

    def _visualise_reference_trajectories(self, x_refs):
        if not self._visualise:
            return
        for i, x_ref in enumerate(x_refs):
            if i > len(self._chassis_ref_sites) - 1:
                # Skip if we have more points than sites
                break
            self._mjmodel.site(
                self._chassis_ref_sites[i]).pos = x_ref[:3]
            self._mjmodel.site(
                self._chassis_ref_sites[i]).quat = x_ref[3:7]

    def _visualise_predicted_trajectories(self, x_exp):
        if not self._visualise:
            return
        for i, x in enumerate(x_exp):
            if i > len(self._chassis_pred_sites) - 1:
                # Skip if we have more points than sites
                break
            self._mjmodel.site(
                self._chassis_pred_sites[i]).pos = x[:3]
            self._mjmodel.site(
                self._chassis_pred_sites[i]).quat = x[3:7]
            # TODO: Wheel pos
