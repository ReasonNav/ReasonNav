# make output folder a variable
OUTPUT_FOLDER=/home/user/colcon_ws/data/results/rebuttal_10_no_json_all
# ros2 bag record -s mcap --all -x "(.*)theora(.*)|(.*)compressed(.*)" -o $OUTPUT_FOLDER
# ask if folder exists if to delte
ros2 bag record -s mcap -o $OUTPUT_FOLDER \
    /object_detector/output_image \
    /frontier_image \
    /vlm_text \
    /goal_marker \
    /landmark_json \
    /odom /tf /tf_static \
    /camera/color/image_raw /camera/color/camera_info \
    # /map /global_costmap/costmap \
    # /third_cam