#!/bin/bash

# bring up ranger mini can interface
sudo ip link set can0 up type can bitrate 500000
sudo chmod 777 /dev/ttyUSB0 # lidar permissions
