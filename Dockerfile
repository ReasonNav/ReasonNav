# syntax=docker/dockerfile-upstream:master-labs
#----------GPU PC DOCKERFILE-----------------
FROM rwthika/ros2-torch:humble-desktop-full-torch2.5.0 AS pc_base
LABEL maintainer="Bhargav Chandaka <bhargav9@illinois.edu>"
ENV USER_NAME="user"
ENV TERM="xterm-256color"
ARG UID=1000
ARG GID=1000
# Use local mirrors for faster deployment
RUN sed -i -e 's/http:\/\/archive\.ubuntu\.com\/ubuntu\//mirror:\/\/mirrors\.ubuntu\.com\/mirrors\.txt/' /etc/apt/sources.list

RUN apt-get update && apt-get install -y sudo

# Create ubuntu user with sudo privileges
RUN apt-get install sudo -y
RUN groupadd -g ${GID} ${USER_NAME} && \
    useradd -l -u ${UID} -g ${GID} -m -s /bin/bash ${USER_NAME}
# RUN useradd -ms /bin/bash $USER_NAME && \
RUN usermod -aG sudo $USER_NAME && \
    echo '%sudo ALL=(ALL) NOPASSWD:ALL' >> /etc/sudoers && \
    sed -i 's/required/sufficient/' /etc/pam.d/chsh && \
    touch /home/$USER_NAME/.sudo_as_admin_successful

USER $USER_NAME

# bash settings
COPY ./docker_settings/.bashrc /tmp/.bashrc
RUN cat /tmp/.bashrc >> /home/$USER_NAME/.bashrc
# Install tmux & tmuxinator
RUN sudo apt-get update && sudo apt install -y tmux
RUN mkdir $HOME/tmp && export TMPDIR=$HOME/tmp
RUN sudo apt-get install -y rubygems
RUN sudo gem install tmuxinator
WORKDIR /home/$USER_NAME
RUN git clone https://github.com/gpakosz/.tmux.git
RUN ln -s -f .tmux/.tmux.conf
COPY ./docker_settings/.tmux.conf.local /home/$USER_NAME/
RUN sudo chown $USER_NAME /home/$USER_NAME/.tmux.conf.local
RUN sudo apt install -y gdb htop
# Install ROS2/Additional dependencies
# Core Autonomy
RUN sudo apt-get update
RUN sudo apt install -y ros-humble-moveit
RUN sudo apt install -y ros-humble-navigation2
RUN sudo apt install -y ros-humble-nav2-bringup

# xarm dependencies
RUN sudo apt-get install -y ros-humble-ros2-control
RUN sudo apt-get install -y ros-humble-ros2-controllers
RUN sudo apt-get install -y ros-humble-control-*
# ranger mini v2 dependencies
RUN sudo apt install -y libasio-dev libboost-all-dev
RUN sudo apt install -y can-utils

RUN sudo apt-get install -y ros-${ROS_DISTRO}-turtle-nest
RUN sudo apt-get install -y ros-humble-rosbag2-storage-mcap
RUN sudo apt-get install -y ros-humble-diagnostic-updater
RUN sudo apt-get install -y ros-humble-laser-filters
RUN sudo apt-get update && sudo apt-get install -y ros-humble-foxglove-bridge
RUN sudo apt-get install -y ros-humble-teleop-twist-joy

# required for respeaker dependencies
RUN sudo apt-get install -y ros-humble-tf-transformations
RUN sudo apt-get install -y flac
RUN sudo apt-get install -y portaudio19-dev 

# Allows read/write for lidar device
# RUN sudo chmod 777 /dev/ttyUSB0 
# COPY ./src/jetson/hardware_drivers/sllidar_ros2/scripts/rplidar.rules  /etc/udev/rules.d/rplidar.rules
# COPY ./src/jetson/hardware_drivers/respeaker_ros2/config/60-respeaker.rules /etc/udev/rules.d/60-respeaker.rules
# RUN sudo mkdir -p /opt/realsense/
# COPY ./docker_settings/scripts/hotplug-realsense.sh /opt/realsense/hotplug-realsense.sh
# COPY ./docker_settings/udev_rules/99-realsense-libusb-custom.rules /etc/udev/rules.d/99-realsense-libusb-custom.rules
# RUN sudo apt-get update \
#  && sudo apt-get install -y \
#     ros-${ROS_DISTRO}-librealsense2* \
#     ros-${ROS_DISTRO}-realsense2-* \
#  && sudo rm -rf /var/lib/apt/lists/*

# # Install Python dependencies
# RUN sudo apt-get install -y python3-pip
# # these are large packages, install them separately for docker layer caching
# RUN pip3 install open3d==0.16.0 torch
# nanoowl dependencies
RUN pip install pillow --upgrade 
RUN pip install git+https://github.com/NVIDIA-AI-IOT/torch2trt.git
RUN pip install transformers timm accelerate
RUN pip install git+https://github.com/openai/CLIP.git
ARG NANOOWL_REPO=NVIDIA-AI-IOT/nanoowl \
    NANOOWL_BRANCH=main
ADD https://api.github.com/repos/${NANOOWL_REPO}/git/refs/heads/${NANOOWL_BRANCH} /tmp/nanoowl_version.json
WORKDIR /home/$USER_NAME/install
RUN git clone --branch=${NANOOWL_BRANCH} https://github.com/${NANOOWL_REPO} && \
    cd nanoowl && \
    git checkout main && \
    python3 setup.py develop --user
COPY ./requirements.txt /tmp

RUN pip3 install -r /tmp/requirements.txt
RUN sudo apt-get update
RUN sudo apt-get install -y ros-humble-gazebo-ros
RUN sudo apt-get install -y ros-humble-gazebo-ros-pkgs
RUN sudo apt-get install -y ros-humble-gazebo-ros2-control
RUN sudo apt install -y ros-humble-rmw-cyclonedds-cpp
ENV RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
RUN sudo apt-get install -y ros-humble-pointcloud-to-laserscan
RUN sudo apt-get install -y ros-humble-rqt-robot-steering 
RUN sudo mkdir -p /opt/hpcx/ompi/lib/x86_64-linux-gnu
RUN sudo ln -s /opt/hpcx/ompi /opt/hpcx/ompi/lib/x86_64-linux-gnu/openmpi
# Update remaining dependencies with rosdep
WORKDIR /home/$USER_NAME/colcon_ws
RUN sudo apt-get install -y python3-rosdep
RUN rosdep update
COPY --parents src/**/*.xml /tmp
COPY --parents src/**/COLCON_IGNORE /tmp
RUN sudo apt-get update && sudo apt-get install -y pulseaudio
RUN cd /tmp && rosdep install -i --from-path . --rosdistro humble -y
RUN export PATH="$HOME/.local/bin:$PATH"
ENV  RMW_IMPLEMENTATION=rmw_fastrtps_cpp
# RUN sudo apt-get install -y alsa-utils
WORKDIR /home/$USER_NAME/colcon_ws
USER root

CMD ["/usr/bin/bash"]
#----------SIMULATION DOCKERFILE-----------------
FROM osrf/ros:humble-desktop-full AS sim_base
LABEL maintainer="Bhargav Chandaka <bhargav9@illinois.edu>"
ENV USER_NAME="user"
ENV TERM="xterm-256color"

ARG UID=1000
ARG GID=1000

# Use local mirrors for faster deployment
RUN sed -i -e 's/http:\/\/archive\.ubuntu\.com\/ubuntu\//mirror:\/\/mirrors\.ubuntu\.com\/mirrors\.txt/' /etc/apt/sources.list

RUN sudo apt-get update
# Create ubuntu user with sudo privileges
RUN apt-get install sudo -y
RUN groupadd -g ${GID} ${USER_NAME} && \
    useradd -l -u ${UID} -g ${GID} -m -s /bin/bash ${USER_NAME}

# RUN useradd -ms /bin/bash $USER_NAME && \
RUN usermod -aG sudo $USER_NAME && \
    echo '%sudo ALL=(ALL) NOPASSWD:ALL' >> /etc/sudoers && \
    sed -i 's/required/sufficient/' /etc/pam.d/chsh && \
    touch /home/$USER_NAME/.sudo_as_admin_successful

USER $USER_NAME

# Install tmux & tmuxinator
RUN sudo apt install -y tmux
RUN mkdir $HOME/tmp && export TMPDIR=$HOME/tmp
RUN sudo gem install tmuxinator
WORKDIR /home/$USER_NAME
RUN git clone https://github.com/gpakosz/.tmux.git
RUN ln -s -f .tmux/.tmux.conf
COPY ./docker_settings/.tmux.conf.local /home/$USER_NAME/
RUN sudo chown $USER_NAME /home/$USER_NAME/.tmux.conf.local
# bash settings
COPY ./docker_settings/.bashrc /tmp/.bashrc
RUN cat /tmp/.bashrc >> /home/$USER_NAME/.bashrc

# Install ROS2/Additional dependencies
RUN sudo apt-get install -y htop
# Ranger Mini v2 Gazebo Dependencies
RUN sudo apt-get update
# RUN sudo apt-get install -y ros-humble-gazebo-*
RUN sudo apt-get install -y ros-humble-gazebo-ros
RUN sudo apt-get install -y ros-humble-gazebo-ros-pkgs
RUN sudo apt-get install -y ros-humble-gazebo-ros2-control
RUN sudo apt-get install -y ros-humble-joint-state-publisher ros-humble-joint-state-publisher-gui
RUN sudo apt-get install -y ros-humble-ros2-control
RUN sudo apt-get install -y ros-humble-ros2-controllers
RUN sudo apt-get install -y ros-humble-ackermann-steering-controller
# RUN sudo apt-get install -y ros-humble-control-*
RUN sudo apt-get install -y ros-humble-rqt-robot-steering 
# xarm dependencies
RUN sudo apt-get update
RUN sudo apt-get install -y ros-humble-moveit
RUN sudo apt-get install -y ros-humble-foxglove-bridge
RUN sudo apt-get install -y ros-humble-rqt-joint-trajectory-controller
RUN sudo apt-get install -y ros-humble-teleop-twist-joy
# get moveit_py
# RUN echo "deb [trusted=yes] https://raw.githubusercontent.com/moveit/moveit2_packages/jammy-humble/ ./" | sudo tee /etc/apt/sources.list.d/moveit_moveit2_packages.list
# RUN echo "yaml https://raw.githubusercontent.com/moveit/moveit2_packages/jammy-humble/local.yaml humble" | sudo tee /etc/ros/rosdep/sources.list.d/1-moveit_moveit2_packages.list
# RUN sudo apt-get update
# RUN sudo apt install ros-humble-moveit-py
# RUN sudo apt-get upgrade -y

# Speech Integration Pkgs
# Speech To Text whisper_ros dependencies
# WORKDIR /home/$USER_NAME/colcon_ws/src/thirdparty
# RUN git clone https://github.com/mgonzs13/audio_common.git
# RUN git clone https://github.com/mgonzs13/whisper_ros.git
# RUN sudo apt install -y portaudio19-dev
# RUN pip3 install -r audio_common/requirements.txt
# RUN pip3 install -r whisper_ros/requirements.txt
# Text To Speech tts_ros dependencies
# RUN git clone https://github.com/mgonzs13/tts_ros.git
# RUN pip3 install -r tts_ros/requirements.txt

# nav2 stuff
RUN sudo apt-get update
RUN sudo apt install -y ros-humble-navigation2
RUN sudo apt install -y ros-humble-nav2-bringup
# mcap 
RUN sudo apt install -y ros-humble-rosbag2-storage-mcap
# for vscode debugging
RUN sudo apt install -y gdb

# Install Python dependencies
RUN sudo apt-get install -y python3-pip
# these are large packages, install them separately for docker layer caching
RUN pip3 install open3d==0.16.0 torch
# required for respeaker dependencies
RUN sudo apt-get install -y ros-humble-tf-transformations
RUN sudo apt-get install -y flac
RUN sudo apt-get install -y portaudio19-dev 
COPY ./requirements.txt /tmp
RUN pip3 install -r /tmp/requirements.txt

# Update remaining dependencies with rosdep
RUN sudo apt-get install -y ros-humble-pointcloud-to-laserscan
RUN sudo apt-get update
WORKDIR /home/$USER_NAME/colcon_ws
RUN sudo apt-get install -y python3-rosdep
RUN rosdep update
COPY --parents src/**/*.xml /tmp
COPY --parents src/**/COLCON_IGNORE /tmp
RUN cd /tmp && rosdep install -i --from-path . --rosdistro humble -y

RUN export PATH="$HOME/.local/bin:$PATH"
WORKDIR /home/$USER_NAME/colcon_ws
USER root

CMD ["/usr/bin/bash"]

#----------JETSON DOCKERFILE-----------------
# FROM dustynv/ros:humble-desktop-l4t-r36.2.0 AS jetson_base
FROM bchandaka/jetson_realsense_isaac_base AS jetson_base
USER $USER_NAME

# Install tmux & tmuxinator
RUN sudo apt install -y tmux
RUN mkdir $HOME/tmp && export TMPDIR=$HOME/tmp
RUN sudo apt-get update
RUN sudo apt-get install -y rubygems
RUN sudo gem install tmuxinator
WORKDIR /home/$USER_NAME
RUN git clone https://github.com/gpakosz/.tmux.git
RUN ln -s -f .tmux/.tmux.conf
COPY ./docker_settings/.tmux.conf.local /home/$USER_NAME/
RUN sudo chown $USER_NAME /home/$USER_NAME/.tmux.conf.local
# bash settings
COPY ./docker_settings/.bashrc /tmp/.bashrc
RUN cat /tmp/.bashrc >> /home/$USER_NAME/.bashrc

# Install ROS2/Additional dependencies
RUN sudo apt-get install -y htop
# Ranger Mini v2 Gazebo Dependencies
RUN sudo apt-get update

# RUN sudo apt-get install -y ros-humble-gazebo-*
# RUN sudo apt-get install -y ros-humble-gazebo-ros
# RUN sudo apt-get install -y ros-humble-gazebo-ros-pkgs
# RUN sudo apt-get install -y ros-humble-gazebo-ros2-control
# RUN sudo apt-get install -y ros-humble-joint-state-publisher ros-humble-joint-state-publisher-gui

# RUN sudo apt-get install -y ros-humble-ackermann-steering-controller

# RUN sudo apt-get install ros-humble-rqt-robot-steering 
RUN sudo apt-get update && sudo apt-get install -y ros-humble-foxglove-bridge
RUN sudo apt-get install -y ros-humble-teleop-twist-joy
# xarm dependencies
RUN sudo apt install -y ros-humble-moveit
RUN sudo apt-get install -y ros-humble-ros2-control
RUN sudo apt-get install -y ros-humble-ros2-controllers
RUN sudo apt-get install -y ros-humble-control-*
# ranger mini v2 dependencies
RUN sudo apt install -y libasio-dev libboost-all-dev
RUN sudo apt install -y can-utils

RUN sudo apt-get install -y ros-${ROS_DISTRO}-turtle-nest
RUN sudo apt-get install -y ros-humble-rosbag2-storage-mcap
RUN sudo apt-get install -y ros-humble-diagnostic-updater
RUN sudo apt-get install -y ros-humble-laser-filters
# Allows read/write for lidar device
# RUN sudo chmod 777 /dev/ttyUSB0 
COPY ./src/jetson/hardware_drivers/sllidar_ros2/scripts/rplidar.rules  /etc/udev/rules.d
COPY ./src/jetson/hardware_drivers/respeaker_ros2/config/60-respeaker.rules /etc/udev/rules.d

# # moveit_py install

# RUN echo "deb [trusted=yes] https://raw.githubusercontent.com/moveit/moveit2_packages/jammy-humble/ ./" | sudo tee /etc/apt/sources.list.d/moveit_moveit2_packages.list
# RUN echo "yaml https://raw.githubusercontent.com/moveit/moveit2_packages/jammy-humble/local.yaml humble" | sudo tee /etc/ros/rosdep/sources.list.d/1-moveit_moveit2_packages.list
# RUN sudo apt-get update
# RUN sudo apt install -y ros-humble-moveit-py
# RUN sudo apt-get upgrade -y

# Install Python dependencies
RUN sudo apt-get install -y python3-pip
# install large python packages separaretly for now
RUN pip3 install open3d==0.16.0 torch
# required for respeaker
RUN sudo apt-get install -y ros-humble-tf-transformations
RUN sudo apt-get install -y flac
RUN sudo apt-get install -y portaudio19-dev 
COPY ./requirements.txt /tmp
RUN pip3 install -r /tmp/requirements.txt
RUN sudo pip3 install -U jetson-stats
RUN export PATH="$HOME/.local/bin:$PATH"

# Update remaining dependencies with rosdep
WORKDIR /home/$USER_NAME/colcon_ws
RUN rosdep update
COPY --parents src/**/*.xml /tmp
COPY --parents src/**/COLCON_IGNORE /tmp
RUN sudo apt-get update && cd /tmp && rosdep install -i --from-path . \
    --rosdistro humble -y --skip-keys librealsense2 


WORKDIR /home/$USER_NAME/colcon_ws
USER root
RUN source /home/$USER_NAME/.bashrc
CMD ["/usr/bin/bash"]
