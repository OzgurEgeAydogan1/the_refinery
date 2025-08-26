# rr_tron_sim

ROS2 and Gazebo software for simulating and running Refined Robotics' version of [Tron](https://www.limxdynamics.com/en/tron1) (Wheeled-foot config).
This is just the sim software for now and will likely get refactored to support deployment on target.

## Building and running

We are using [ROS2 Jazzy](https://docs.ros.org/en/jazzy/Installation.html) and [Gazebo Harmonic](https://gazebosim.org/docs/harmonic/getstarted/). Please install before beginning.

### Local setup

To build, cd into the ros2_ws, e.g.
`cd $REPO_ROOT/ros2_ws`
and for initial setup, run:
`rosdep install --from-paths src --ignore-src -r -y`

Make sure to source the appropriate setup.sh script before working with ROS, you may want to add this to your .bashrc or whatever corresponding version you use for your shell:
`source /opt/ros/jazzy/setup.sh`

Then each time you make changes to the package, run
`colcon build --packages-select rr_tron_sim --symlink-install`

To run the Gazebo sim, source the appropriate setup.bash (or whatever shell you're using) file, e.g.
`source $REPO_ROOT/ros2_ws/install/setup.bash`
then launch with
`ros2 launch rr_tron_sim rr_tron_sim.launch.py`

### Docker + Rocker

First, install Docker (I recommend [Docker Engine](https://docs.docker.com/engine/install/ubuntu/) and following [these steps](https://docs.docker.com/engine/install/linux-postinstall/#manage-docker-as-a-non-root-user))
Then, install rocker (`pip install rocker` should work, you may need to use a [venv](https://docs.python.org/3/library/venv.html) which I also highly recommend)

From this directory, e.g.
`cd $REPO_ROOT/ros2_ws/src/rr_tron_sim`
run
`docker build -t rr_tron_sim_image .`
then
`rocker --x11 --nvidia=auto rr_tron_sim_image`
which will effectively do the same thing as the above instructions

### Sending torque commands to Tron

See `config/pointfoot_gazebo.yaml`. Make sure it's in `joint_group_effort` mode, and you will need to modify the xacro in `description/xacro/rr_tron_sim.xacro` as well.

Open a new terminal, and make sure the setup file is sourced. If you're using Docker you will need to run this first (skip otherwise):
```
docker exec -it [container_name] /bin/bash
source /opt/ros/jazzy/setup.bash
```

To read the IMU:
```
ros2 topic echo /imu_broadcaster/imu
```

For position control (default):
```
ros2 topic pub /position_forward_controller/commands std_msgs/msg/Float64MultiArray "data: [10.0, 10.0, 10.0, 10.0, 10.0, 10.0, 10.0, 10.0]"
```

For effort control:
```
ros2 topic pub /joint_group_effort_controller/commands std_msgs/msg/Float64MultiArray "data: [10.0, 10.0, 10.0, 10.0, 10.0, 10.0, 10.0, 10.0]"
```

## Running tests

```
source $REPO_ROOT/ros2_ws/install/setup.bash
cd $REPO_ROOT/ros2_ws/src/rr_tron_sim/test
pytest
```

From `$REPO_ROOT/ros2_ws`:
```
colcon test --packages-select rr_tron_sim
colcon test-result --verbose
```

If you are running into Flake8 errors (`pip install autopep8`):
```
autopep8 --in-place --recursive src/rr_tron_sim/
```

Note: I've disabled linting for now since it was throwing irrelevant errors. Uncomment in CMakeLists.txt when ready.