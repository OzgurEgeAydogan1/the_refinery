# The Refinery
### Where we refine our robots

Welcome to Refined Robotics' main software repo. There is a lot to do to fill this out

---

## Developing in Docker

In order to prevent any issues with dependencies / etc on your machine, we recommend developing and testing applications and software in [Docker](https://www.docker.com/). If this is your first time using Docker, here is a brief description:

Docker lets you run _containers_, which are small virtual machines that are _isolated_ from the rest of your machine. They have their own OS, their own installed packages, their own environment variables etc. This lets us share the same development environment no matter what machine, os, or other settings individual developers have installed.

### Installation and setup
First install Docker [_the correct way_](https://docs.docker.com/engine/install/ubuntu/). I also recommend [managing Docker as a non-root user](https://docs.docker.com/engine/install/linux-postinstall/#manage-docker-as-a-non-root-user)
Then, install VS-Code (or adjust instructions accordingly if you prefer a different editor).
```
sudo apt update
sudo apt install software-properties-common apt-transport-https wget -y
wget -q https://packages.microsoft.com/keys/microsoft.asc -O- | sudo apt-key add -
sudo add-apt-repository "deb [arch=amd64] https://packages.microsoft.com/repos/vscode stable main"
sudo apt install code
```
Install the [dev-containers extension](https://code.visualstudio.com/docs/devcontainers/tutorial). Note that you do not need to create a sample dockerfile etc., just verify that the installation works.
A `Dockerfile` and `devcontainer.json` are already provided in `ros2_ws/.devcontainer/`, so you do not need to create these yourself.

### Running with Rocker
We recommend using Rocker to run your Docker containers - this is a significantly easier way to setup e.g. X11 forwarding so that you can run Gazebo in Docker.

Then, install rocker (`pip install rocker` should work, you may need to use a [venv](https://docs.python.org/3/library/venv.html)  or [conda](https://www.anaconda.com/) etc.)
---

## Package Overview

TODO

---

## Testing

TODO