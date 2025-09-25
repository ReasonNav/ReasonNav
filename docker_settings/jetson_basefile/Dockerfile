FROM dustynv/ros:humble-desktop-l4t-r36.2.0 AS jetson_base
LABEL maintainer="Bhargav Chandaka <bhargav9@illinois.edu>"
ENV USER_NAME="user"
ENV TERM="xterm-256color"

# Use local mirrors for faster deployment
RUN sed -i -e 's/http:\/\/archive\.ubuntu\.com\/ubuntu\//mirror:\/\/mirrors\.ubuntu\.com\/mirrors\.txt/' /etc/apt/sources.list

RUN sudo apt-get update
# Create ubuntu user with sudo privileges
RUN useradd -ms /bin/bash $USER_NAME && \
    usermod -aG sudo $USER_NAME && \
    echo '%sudo ALL=(ALL) NOPASSWD:ALL' >> /etc/sudoers && \
    sed -i 's/required/sufficient/' /etc/pam.d/chsh && \
    touch /home/$USER_NAME/.sudo_as_admin_successful

USER $USER_NAME

# Realsense Install
ARG LIBREALSENSE_SOURCE_VERSION=v2.55.1

COPY ./scripts/build-librealsense.sh /opt/realsense/build-librealsense.sh
COPY ./scripts/install-realsense-dependencies.sh /opt/realsense/install-realsense-dependencies.sh

RUN sudo chmod +x /opt/realsense/install-realsense-dependencies.sh && \
    sudo /opt/realsense/install-realsense-dependencies.sh; \
    sudo chmod +x /opt/realsense/build-librealsense.sh && /opt/realsense/build-librealsense.sh -v ${LIBREALSENSE_SOURCE_VERSION};

# Copy hotplug script for udev rules/hotplug for RealSense
RUN mkdir -p /opt/realsense/
COPY ./scripts/hotplug-realsense.sh /opt/realsense/hotplug-realsense.sh
COPY ./udev_rules/99-realsense-libusb-custom.rules /etc/udev/rules.d/99-realsense-libusb-custom.rules

# # Nav2 install
RUN sudo apt-get purge -y '*opencv*'
RUN sudo apt-get install -y libopencv-dev=4.5.4+dfsg-9ubuntu4 python3-opencv=4.5.4+dfsg-9ubuntu4 
RUN sudo apt install -y ros-humble-navigation2
RUN sudo apt install -y ros-humble-nav2-bringup

# ISAAC ROS Dependencies
# Add Isaac apt repository
RUN --mount=type=cache,target=/var/cache/apt \
    wget -qO - https://isaac.download.nvidia.com/isaac-ros/repos.key | sudo apt-key add - && \
    grep -qxF "deb https://isaac.download.nvidia.com/isaac-ros/release-3 $(lsb_release -cs) release-3.0" /etc/apt/sources.list || \
    echo "deb https://isaac.download.nvidia.com/isaac-ros/release-3 $(lsb_release -cs) release-3.0" | sudo tee -a /etc/apt/sources.list \
    && sudo apt-get update

# # Setup Jetson debian repositories
RUN --mount=type=cache,target=/var/cache/apt \
    sudo apt-key adv --fetch-keys https://repo.download.nvidia.com/jetson/jetson-ota-public.asc \
    && sudo apt-key adv --fetch-keys http://l4t-repo.nvidia.com/jetson-ota-internal.key \
    && echo 'deb https://repo.download.nvidia.com/jetson/common r36.3 main' | sudo tee /etc/apt/sources.list.d/nvidia-l4t-apt-source.list \
    && echo 'deb https://repo.download.nvidia.com/jetson/t234 r36.3 main' | sudo tee -a /etc/apt/sources.list.d/nvidia-l4t-apt-source.list \
    && sudo apt-get update
# Install TensorRT and VPI
RUN --mount=type=cache,target=/var/cache/apt \
mkdir -p /lib/firmware && \
sudo apt-get update && sudo apt-get install -y \
    libnvvpi3 \
    tensorrt \
    vpi3-dev
# Setup rosdep
COPY ./rosdep/extra_rosdeps.yaml /etc/ros/rosdep/sources.list.d/nvidia-isaac.yaml
RUN --mount=type=cache,target=/var/cache/apt \
    echo "yaml file:///etc/ros/rosdep/sources.list.d/nvidia-isaac.yaml" | sudo tee /etc/ros/rosdep/sources.list.d/00-nvidia-isaac.list \
    && rosdep update
# Install nvBlox Dependencies
# RUN sudo apt-get update
# RUN sudo apt update && sudo apt-get install -y ros-humble-isaac-ros-nvblox && \
#     rosdep update && \
#     rosdep install -y isaac_ros_nvblox
    
WORKDIR /home/$USER_NAME/colcon_ws
USER root

CMD ["/usr/bin/bash"]
    