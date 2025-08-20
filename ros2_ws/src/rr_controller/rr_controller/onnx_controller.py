import onnxruntime as ort
import os
import numpy as np


class ControlType:
    TORQUE = 0
    VELOCITY = 1
    POSITION = 2


class OnnxController:
    DEFAULT_CONFIG = {
        # base_ang_vel, g * 3, q * 6 (ignore wheels), dq * 8, cmd
        'obs_scale': np.concatenate([
            # base_ang_vel
            [0.25] * 3,
            # projected gravity
            [1./9.81] * 3,
            # q (no wheels)
            [1.] * 6,
            # dq
            [0.05] * 8,
            # cmd (lin_x, lin_y, ang_z)
            [2.0, 2.0, 0.25]], dtype=np.float32),
        'obs_clip': None,
        'act_scale': np.array(
            [1., 1., 1., 0.05, 1., 1., 1., 0.05], dtype=np.float32),
        'act_clip': None,
        'kp': np.array(
            [40., 40., 40., 40., 40., 40., 40., 40.], dtype=np.float32),
        'kd': np.array(
            [1.8, 1.8, 1.8, 0.5, 1.8, 1.8, 1.8, 0.5], dtype=np.float32),
        'default_pos': np.zeros((8,), dtype=np.float32),
        'default_vel': np.zeros((8,), dtype=np.float32),
        'default_eff': np.zeros((8,), dtype=np.float32),
    }

    def __init__(
            self, onnx_path: str, human_name: str,
            ctrl_type=ControlType.TORQUE,
            eff_lim=np.array(
                [80., 80., 80., 40., 80., 80., 80., 40.], dtype=np.float32),
            cfg={}):
        """
        Initialises the OnnxController.

        @param onnx_path (str): path to an onnx file containing the control
               model weights
        @param human_name (str): human-readable name for the controller
               (e.g. "walking controller")
        @param ctrl_type (ControlType): The control output OF THE MODEL
               - ControlType.TORQUE
               - ControlType.VELOCITY
               - ControlType.POSITION
               Note that the OnnxController itself always outputs torques
        @param eff_lim (np.array): Effort limit for joints
        @param cfg (Dict)
            Dictionary containing configuration parameters:
            obs_scale: Scaling factor for observation space
            obs_clib: Upper and lower bounds for obs (upper first)
            act_scale: Scaling factor for actions
            act_clip: Upper and lower bounds for actions (upper first)
                Note, clip is performed BEFORE action scaling
            kp: P value for PD control (POSITION controller only)
                defaults to [40., 40., 40., 40., 40., 40., 40., 40.]
            kd: D value for PD control (POSITION and VELOCITY controllers)
                defaults to [1.8, 1.8, 1.8, 0.5, 1.8, 1.8, 1.8, 0.5]
            default_pos: Default DoF positions (i.e. action average)
                defaults to 0
            default_vel: Default DoF velocities
                defaults to 0
            default_eff: Default DoF efforts
                defaults to 0

        @returns Control torques (np.array)
        """
        if not os.path.exists(onnx_path):
            raise FileNotFoundError(
                f"Onnx file {onnx_path} does not exist (Controller: "
                f"{human_name})")
        print(f"Loading ONNX for {human_name} from {onnx_path}...")
        self._session = ort.InferenceSession(onnx_path)
        self._n_actions = 8
        self._type = ctrl_type
        if self._type == ControlType.POSITION:
            self._eval_actions = self._eval_actions_pos_ctrl
        elif self._type == ControlType.VELOCITY:
            self._eval_actions = self._eval_actions_vel_ctrl
        elif self._type == ControlType.TORQUE:
            self._eval_actions = self._eval_actions_eff_ctrl
        self._torque_lims = eff_lim
        self._cfg = cfg
        for key in self.DEFAULT_CONFIG:
            if key not in cfg:
                default = self.DEFAULT_CONFIG[key]
                print(f"[{human_name}] {key} not in provided config. "
                      f"Using default: {default}")
                self._cfg[key] = default

        self._obs_scale = self._cfg['obs_scale']
        self._obs_clip = self._cfg['obs_clip']
        self._act_scale = self._cfg['act_scale']
        self._act_clip = self._cfg['act_clip']
        self._Kps = self._cfg['kp']
        self._Kds = self._cfg['kd']
        self._default_dof_pos = self._cfg['default_pos']
        self._default_dof_vel = self._cfg['default_vel']
        self._default_dof_eff = self._cfg['default_eff']

        self._wheel_dofs = [3, 7]
        self._pos_dofs = [0, 1, 2, 4, 5, 6]

        self._prev_actions = np.zeros((8,), dtype=np.float32)
        self._prev_actions_scaled = np.zeros((8,), dtype=np.float32)

        print(f"Loaded Controller: {human_name}")

    def control(self, state, cmd_input):
        """
        Control the robot with torques
        @param state (XXX) The current robot state
        @param cmd_input (YYY) The requested controller command
        @returns command joint torques to send to the robot joints
        """
        obs = self._extract_obs(state, cmd_input)
        inputs = {self._session.get_inputs()[0].name: obs}
        upper = self._cfg['act_clip'][0]
        lower = self._cfg['act_clip'][1]
        outputs = np.clip(self._session.run(None, inputs)[0], upper, lower)
        self._prev_actions = outputs
        torques = self._eval_actions(state, outputs[:8])
        return torques

    def _extract_obs(self, state, cmd_input):
        """
        Extracts and scales observations space given current robot state and
        command input
        @param state (XXX) The robot state
        @param cmd_input (XXX) The requested command to execute
        @returns obs (np.array) Observations ready for the model to act on
        """
        n_cmds = 3
        commands_scaled = np.clip(
            cmd_input[[0, 1, 5]] * self._obs_scale[-n_cmds:],
            self._obs_clip[1, -n_cmds:],
            self._obs_clip[0, -n_cmds:])
        obs_first = np.clip(
            np.concatenate([
                state.base_ang_vel,
                state.projected_gravity,
                # Ignore wheels
                (state.q - self._default_dof_pos)[self._pos_dofs],
                state.dq,
            ]) * self._obs_scale[:-n_cmds],
            self._obs_clip[1, :-n_cmds],
            self._obs_clip[0, :-n_cmds])
        obs = np.concatenate([
            obs_first,
            self._prev_actions,  # prev actions are not scaled
            commands_scaled,
        ])
        return obs

    def _eval_actions_pos_ctrl(self, state, outputs):
        """
        Calculates joint torques when in POSITION control mode
        """
        actions_scaled = self._act_scale * outputs + self._default_dof_pos
        actions_scaled[self._wheel_dofs] = \
            (self._act_scale * outputs
             + self._default_dof_vel)[self._wheel_dofs]
        self._prev_actions_scaled = actions_scaled
        torques = self._Kps * (actions_scaled - state.q) - self._Kds * state.dq
        # Wheels are still controlled via velocity control
        torques[self._wheel_dofs] = \
            (self._Kds * (actions_scaled - state.dq))[self._wheel_dofs]
        torques = np.clip(torques, -self._torque_lims, self._torque_lims)
        return torques

    def _eval_actions_vel_ctrl(self, state, outputs):
        """
        Calculates joint torques when in VELOCITY control mode
        """
        actions_scaled = self._act_scale * outputs + self._default_dof_vel
        self._prev_actions_scaled = actions_scaled
        torques = self._Kds * (actions_scaled - state.dq)
        torques = np.clip(torques, -self._torque_lims, self._torque_lims)
        return torques

    def _eval_actions_eff_ctrl(self, state, outputs):
        """
        Calculates joint torques when in POSITION control mode
        """
        actions_scaled = self._act_scale * outputs + self._default_dof_eff
        self._prev_actions_scaled = actions_scaled
        torques = np.clip(
            actions_scaled, -self._torque_lims, self._torque_lims)
        return torques
