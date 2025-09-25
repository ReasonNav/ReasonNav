#!/bin/bash

### Ranger Mini v2 CAN setup

# enable kernel module: gs_usb
sudo modprobe gs_usb

# bring up can interface
sudo ip link set can0 up type can bitrate 500000

# install can utils
sudo apt install -y can-utils

### Lidar udev rules docker does this already
echo "remap the device serial port(ttyUSBX) to  rplidar"
echo "rplidar usb connection as /dev/rplidar , check it using the command : ls -l /dev|grep ttyUSB"
echo "start copy rplidar.rules to  /etc/udev/rules.d/"
sudo cp ../src/jetson/hardware_drivers/sllidar_ros2/scripts/rplidar.rules  /etc/udev/rules.d
echo " "
echo "Restarting udev"
echo ""
sudo service udev reload
sudo service udev restart
echo "finish "
