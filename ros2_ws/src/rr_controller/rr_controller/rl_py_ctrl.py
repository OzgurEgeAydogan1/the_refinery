from rr_controller.controller import RRController


current_command = None
current_state = None


def cmd_callback(command_type):
    global current_command
    current_command = command_type


def state_callback(state_type):
    global current_state
    current_state = state_type


def main():
    ctrl = RRController()
    running = True

    def send_control_signal(torques):
        print(f"Commanded torque: {torques}")

    # TODO: replace with ROS version / etc.
    import time
    while running:
        time.sleep(0.01)
        torques = ctrl.control(current_state, current_command)
        send_control_signal(torques)


if __name__ == '__main__':
    main()
