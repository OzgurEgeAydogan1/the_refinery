FROM ubuntu:24.04

ENV DEBIAN_FRONTEND=noninteractive
ENV ROS_DISTRO=jazzy

SHELL ["/bin/bash", "-c"]

RUN apt-get update && apt-get install -y \
    build-essential \
    cmake \
    curl \
    git \
    vim \
    nano \
    python3 \
    python3-pip \
    python3-venv \
    python-is-python3 \
    && apt-get clean

WORKDIR /mujoco_ws
COPY . /mujoco_ws

RUN python -m venv ./env/dev
RUN source ./env/dev/bin/activate && pip3 install -r requirements.txt

CMD ["/bin/bash", "-c", "source ./env/dev/bin/activate && python -m run ./resources/WF_TRON1A/urdf/robot.urdf"]

