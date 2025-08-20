from rr_controller.onnx_controller import OnnxController, ControlType
import os


class RRController:
    def __init__(self):
        CONTROLLER_PATH = ''
        self._walking_controller = OnnxController(
            os.path.join(CONTROLLER_PATH, 'WF_walking.onnx'),
            'Walking Controller',
            ctrl_type=ControlType.POSITION,
            cfg=OnnxController.DEFAULT_CONFIG
        )
        self._stair_controller = OnnxController(
            os.path.join(CONTROLLER_PATH, 'WF_stairs.onnx'),
            "Stair Controller",
            ctrl_type=ControlType.POSITION,
            cfg=OnnxController.DEFAULT_CONFIG
        )
        self._active_controller = self._walking_controller

    def control(self, state, raw_command):
        # Update active controller etc.
        ctrl_cmd = self._process_raw_commands(raw_command)
        torques = self._active_controller(state, ctrl_cmd)
        return torques

    def _process_raw_commands(self, raw_command):
        raise NotImplementedError('TODO: Process Raw Command Input')
