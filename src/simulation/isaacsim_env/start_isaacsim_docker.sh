export isaac_sim_package_path=/isaac-sim

# you should copy the scene files to the mounted folder, `Documents` is recommenad 
export asset_root=/root/Documents/isaacsim_env

# export ROS_DOMAIN_ID=${ROS_DOMAIN_ID} # do not set this, using the global config
# export ROS_LOCALHOST_ONLY=1
# export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp # our latest ros env docker setups are switch to cyclone dds

# Can only be set once per terminal.
# Setting this command multiple times will append the internal library path again potentially leading to conflicts
export LD_LIBRARY_PATH=$LD_LIBRARY_PATH:$isaac_sim_package_path/exts/isaacsim.ros2.bridge/humble/lib

# Run Isaac Sim
$isaac_sim_package_path/runheadless.sh -v --ext-folder ${asset_root}/ext --enable gennav
