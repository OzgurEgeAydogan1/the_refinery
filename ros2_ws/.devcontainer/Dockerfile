# Development Docker container
ARG USERNAME=USERNAME
ARG USER_UID=1000
ARG USER_GID=$USER_UID
ARG ROS_DISTRO=jazzy

FROM ros:$ROS_DISTRO

ENV DEBIAN_FRONTEND=noninteractive
ENV ROS_DISTRO=$ROS_DISTRO

# Delete user if it exists in container (e.g Ubuntu Noble: ubuntu)
RUN if id -u $USER_UID ; then userdel `id -un $USER_UID` ; fi

# Create the user
RUN groupadd --gid $USER_GID $USERNAME \
    && useradd --uid $USER_UID --gid $USER_GID -m $USERNAME \
    #
    # [Optional] Add sudo support. Omit if you don't need to install software after connecting.
    && apt-get update \
    && apt-get install -y sudo \
    && echo $USERNAME ALL=\(root\) NOPASSWD:ALL > /etc/sudoers.d/$USERNAME \
    && chmod 0440 /etc/sudoers.d/$USERNAME
RUN apt-get update && apt-get upgrade -y
RUN apt-get install -y python3-pip
ENV SHELL /bin/bash

# Install some basic useful packages / commands
RUN apt-get update && apt-get install -y \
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

RUN src/rr_tron_sim/external_libs/install_sdks.sh

RUN echo "source /home/ros2_ws/src/install/setup.bash" >> /root/.bashrc

RUN rosdep install --from-paths src --ignore-src -r -y

# Actively don't install on image creation in case dev is broken / etc.
# RUN . /opt/ros/jazzy/setup.sh && . /home/ros2_ws/src/install/setup.bash && colcon build

CMD ["/bin/bash"]

