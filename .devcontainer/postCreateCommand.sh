#!/bin/bash
chmod -R 600 ~/.ssh/
cd /home/$(whoami)/the_refinery/ros2_ws/
rosdep update && rosdep install --from-paths src --ignore-src -y && chown -R $(whoami) ./
./src/rr_tron_sim/external_libs/install_sdks.sh
echo "source /opt/ros/$ROS_DISTRO/setup.bash" >> /home/$(whoami)/.bashrc
echo "source /home/$(whoami)/the_refinery/ros2_ws/src/install/setup.bash" >> /home/$(whoami)/.bashrc
