#!/usr/bin/env bash

# NOTE: uncomment the line below or export in terminal before running this script 
export isaac_sim_package_path=$HOME/Programs/isaac-sim-standalone@4.5.0-rc.36+release.19112.f59b3005.gl.linux-x86_64.release/
export asset_root=/home/haozhechen/Projects/mm-system/src/simulation/isaacsim_env

# export ROS_DOMAIN_ID=${ROS_DOMAIN_ID} # do not set this, using the global config
# export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp # our latest ros env docker setups are switch to cyclone dds

# Can only be set once per terminal.
# Setting this command multiple times will append the internal library path again potentially leading to conflicts
export LD_LIBRARY_PATH=$LD_LIBRARY_PATH:$isaac_sim_package_path/exts/isaacsim.ros2.bridge/humble/lib

# Check if streaming mode is requested
USE_STREAMING=false
for arg in "$@"; do
    if [ "$arg" = "-s" ] || [ "$arg" = "--streaming" ]; then
        USE_STREAMING=true
        break
    fi
done

# Remove -s and --streaming from arguments if present
args=()
for arg in "$@"; do
    if [ "$arg" != "-s" ] && [ "$arg" != "--streaming" ]; then
        args+=("$arg")
    fi
done

# Run Isaac Sim with appropriate executable
if [ "$USE_STREAMING" = true ]; then
    $isaac_sim_package_path/isaac-sim.streaming.sh --ext-folder ${asset_root}/ext --enable gennav "${args[@]}"
else
    $isaac_sim_package_path/isaac-sim.sh --ext-folder ${asset_root}/ext --enable gennav "${args[@]}"
fi