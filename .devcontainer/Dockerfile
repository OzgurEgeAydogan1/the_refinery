# Development Docker container
ARG ROS_DISTRO=jazzy
FROM ros:${ROS_DISTRO}

ARG USERNAME=USERNAME
ARG USER_UID=1000
ARG USER_GID=1000

ENV DEBIAN_FRONTEND=noninteractive
ENV ROS_DISTRO=${ROS_DISTRO}

# Remove any existing user/group with those IDs
RUN if getent passwd ${USER_UID} >/dev/null; then \
      userdel -r -f "$(getent passwd ${USER_UID} | cut -d: -f1)"; \
    fi && \
    if getent group ${USER_GID} >/dev/null; then \
      groupdel "$(getent group ${USER_GID} | cut -d: -f1)"; \
    fi

# Create the user
RUN groupadd --gid ${USER_GID} ${USERNAME}
RUN useradd --uid ${USER_UID} --gid ${USER_GID} -m ${USERNAME}

# Add sudo support. Omit if you don't need to install software after connecting.
RUN apt-get update \
    && apt-get install -y sudo \
    && echo ${USERNAME} ALL=\(root\) NOPASSWD:ALL > /etc/sudoers.d/${USERNAME} \
    && chmod 0440 /etc/sudoers.d/${USERNAME}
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
    openssh-client \
    bash-completion \
    && apt-get clean

RUN apt-get install -y ros-${ROS_DISTRO}-desktop \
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

# Actively don't install on image creation in case dev is broken / etc.
# RUN . /opt/ros/jazzy/setup.sh && . /home/ros2_ws/src/install/setup.bash && colcon build

CMD ["/bin/bash"]

