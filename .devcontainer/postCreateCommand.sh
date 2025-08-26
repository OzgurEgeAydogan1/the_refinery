#!/bin/bash
set -e
sudo chmod -R a+rw /home/$(whoami)/the_refinery/
cd /home/$(whoami)/the_refinery/ros2_ws/
rosdep update && rosdep install --from-paths src --ignore-src -y && sudo chown -R $(whoami) ./
./src/rr_tron_sim/external_libs/install_sdks.sh
echo "source /opt/ros/$ROS_DISTRO/setup.bash" >> ~/.bashrc
echo "source /home/$(whoami)/the_refinery/ros2_ws/install/setup.bash" >> ~/.bashrc
source /opt/ros/$ROS_DISTRO/setup.bash
colcon build --symlink-install
source ~/.bashrc
