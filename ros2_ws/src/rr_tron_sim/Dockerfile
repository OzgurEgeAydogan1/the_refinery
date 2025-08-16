FROM ubuntu:24.04

ENV DEBIAN_FRONTEND=noninteractive
ENV ROS_DISTRO=jazzy

RUN apt-get update && apt-get install -y \
    build-essential \
    cmake \
    curl \
    git \
    vim \
    nano \
    wget \
    && apt-get clean

# Install ONNX Runtime C++ libraries
RUN cd /tmp && \
    wget https://github.com/microsoft/onnxruntime/releases/download/v1.16.3/onnxruntime-linux-x64-1.16.3.tgz && \
    tar -xzf onnxruntime-linux-x64-1.16.3.tgz && \
    cp -r onnxruntime-linux-x64-1.16.3/include/* /usr/local/include/ && \
    cp -r onnxruntime-linux-x64-1.16.3/lib/* /usr/local/lib/ && \
    ldconfig && \
    rm -rf onnxruntime-linux-x64-1.16.3* && \
    cd /

RUN curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg && \
  echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $(. /etc/os-release && echo $UBUNTU_CODENAME) main" | tee /etc/apt/sources.list.d/ros2.list > /dev/null && \
  apt-get update && apt-get install -q -y --no-install-recommends \
    python3-colcon-ros \
    python3-colcon-common-extensions \
    python3-rosdep \
    ros-jazzy-desktop \
    && apt-get clean

RUN rosdep init && rosdep update

WORKDIR /ros2_ws
COPY . src/rr_tron_sim

RUN src/rr_tron_sim/external_libs/install_sdks.sh

RUN echo "source /opt/ros/jazzy/setup.bash" >> /root/.bashrc
RUN echo "source /ros2_ws/src/install/setup.bash" >> /root/.bashrc

RUN rosdep install --from-paths src --ignore-src -r -y

RUN . /opt/ros/jazzy/setup.sh && colcon build

CMD ["/bin/bash", "-c", "source /opt/ros/jazzy/setup.sh && source install/setup.bash && ros2 launch rr_tron_sim rr_tron_sim.launch.py"]

