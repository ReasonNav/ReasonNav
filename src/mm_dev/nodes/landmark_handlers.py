#!/usr/bin/env python3
"""Landmark behavior handlers for VLM navigation system."""

import time
import numpy as np
from geometry_msgs.msg import Pose
from std_msgs.msg import String, Float32MultiArray
from mm_dev.common.tf_utils import pose_msg_to_xyyaw, yaw_to_quaternion
from mm_dev.common.vis_utils import xyyaw_to_marker
from geometry_msgs.msg import TransformStamped
from tf2_geometry_msgs import do_transform_pose
from mm_dev.common.nav_utils import goToPose, spin_wait
from mm_dev.common.camera_utils import pan_to_target, relative_pan
from mm_dev.common.geometry_utils import get_cardinal_direction, update_sign_directions
import rclpy


class LandmarkHandlers:
    """Handle different landmark types (door, sign, person, frontier)."""

    def __init__(self, node):
        """Initialize landmark handlers.

        Args:
            node: VLMNav node instance with all necessary attributes
        """
        self.node = node

    def handle_door_landmark(self, navigator, next_landmark, landmark_pose, max_attempts, vlm_sign_dir):
        """Handle door landmark: approach, detect room label, and OCR.

        Args:
            navigator: BasicNavigator instance
            next_landmark: Landmark dictionary with 'name' key
            landmark_pose: Initial landmark pose (can be None)
            max_attempts: Maximum repositioning attempts
            vlm_sign_dir: Use VLM for sign direction conversion

        Returns:
            bool: True if target door found, False otherwise
        """
        if 'a room label' in self.node.landmark_db.landmark_db:
            del self.node.landmark_db.landmark_db['a room label']

        door_number = -1
        attempts = 0
        approach_dist = -2.0

        while attempts <= max_attempts and door_number < 0:
            landmark_pose, approach_pose = self.get_landmark_approach_pose(next_landmark['name'], approach_dist)
            approach_x, approach_y, approach_yaw = pose_msg_to_xyyaw(approach_pose)
            approach_marker = xyyaw_to_marker(rclpy.time.Time(), "Approach", approach_x, approach_y, approach_yaw)
            self.node.goal_marker_pub.publish(approach_marker)

            nav_result = goToPose(navigator, approach_pose)
            if nav_result == False:
                attempts += 1
                continue

            pan_to_target(self.node, landmark_pose)

            door_number = self._detect_and_read_room_label(landmark_pose)
            attempts += 1
            relative_pan(self.node, 'center')

        self._reset_detection_to_default()
        relative_pan(self.node, 'center')

        if door_number >= 0:
            self.node.get_logger().info(f"Saw room {door_number}")
            relative_pan(self.node, 'center')
            self.node.landmark_db.update_det("a door", landmark_pose, 0.0, update_label=True, obj_label=door_number)
            if door_number == self.node.goal:
                self.node.get_logger().info(f"Room {self.node.goal} found!")
                return True
        else:
            _, obj_class, obj_idx = next_landmark['name'].split('_')
            obj_idx = int(obj_idx)
            self.node.landmark_db.update_det("a door", landmark_pose, 0.0, update_label=True, obj_label=obj_idx)

        return False

    def _detect_and_read_room_label(self, landmark_pose):
        """Detect room label and perform OCR."""
        room_label_query = String()
        room_label_query.data = "a room label"
        self.node.det_query_pub.publish(room_label_query)
        room_label_thresh = Float32MultiArray()
        room_label_thresh.data = [0.04]
        self.node.det_thresh_pub.publish(room_label_thresh)

        time.sleep(2.0)
        t = 0
        while 'a room label' not in self.node.landmark_db.landmark_db and t < 3:
            if t == 0:
                pan_to_target(self.node, landmark_pose)
            if t == 1:
                relative_pan(self.node, "diag_left")
            if t == 2:
                self.node.relative_pan("center")
                time.sleep(1.0)
                relative_pan(self.node, "diag_right")
            t += 1
            time.sleep(4.0)
        time.sleep(4.0)

        if 'a room label' not in self.node.landmark_db.landmark_db:
            self.node.get_logger().info("No room label detected")
            return -1

        label_pos = np.array(self.node.landmark_db.landmark_db['a room label']['positions'])
        label_orientation = np.array(self.node.landmark_db.landmark_db['a room label']['orientations'])
        label_pose = Pose()
        label_pose.position.x = label_pos[-1][0]
        label_pose.position.y = label_pos[-1][1]
        label_pose.position.z = label_pos[-1][2]
        label_pose.orientation.x = label_orientation[-1][0]
        label_pose.orientation.y = label_orientation[-1][1]
        label_pose.orientation.z = label_orientation[-1][2]
        label_pose.orientation.w = label_orientation[-1][3]

        pan_to_target(label_pose)
        time.sleep(2.0)

        self.node.get_logger().info("VLM OCR")
        door_number, confidence = self.node.vlm_read_door_cur_image()
        self.node.get_logger().info(f"OCR Reading: {door_number}, Confidence: {confidence}")

        return door_number

    def _reset_detection_to_default(self):
        """Reset detection query and threshold to default values."""
        default_query = String()
        default_query.data = self.node.default_det_query
        default_thresh = Float32MultiArray()
        default_thresh.data = self.node.default_det_thresh
        self.node.det_query_pub.publish(default_query)
        self.node.det_thresh_pub.publish(default_thresh)

    def handle_frontier_landmark(self, navigator, next_landmark, frontier_dict):
        """Handle frontier landmark: approach and spin to explore.

        Args:
            navigator: BasicNavigator instance
            next_landmark: Landmark dictionary with 'name' key
            frontier_dict: Dictionary of frontier positions

        Returns:
            bool: True if navigation succeeded, False otherwise
        """
        approach_pose = Pose()
        approach_pose.position.x = frontier_dict[next_landmark['name']]['position_xy'][0]
        approach_pose.position.y = frontier_dict[next_landmark['name']]['position_xy'][1]
        approach_pose.position.z = 0.0

        robot_x, robot_y, robot_yaw = pose_msg_to_xyyaw(self.node.robot_pose)
        approach_x, approach_y, approach_yaw = pose_msg_to_xyyaw(approach_pose)
        approach_yaw = np.arctan2(approach_y - robot_y, approach_x - robot_x)
        quat = yaw_to_quaternion(approach_yaw)
        approach_pose.orientation.x = quat[0]
        approach_pose.orientation.y = quat[1]
        approach_pose.orientation.z = quat[2]
        approach_pose.orientation.w = quat[3]

        approach_marker = xyyaw_to_marker(rclpy.time.Time(), "Approach", approach_x, approach_y, approach_yaw)
        self.node.goal_marker_pub.publish(approach_marker)
        self.node.get_logger().info(f"Approaching {next_landmark['name']}")

        nav_result = goToPose(navigator, approach_pose)
        if nav_result == False:
            return False

        self.node.get_logger().info(f"Spin to look around")
        spin_wait(navigator, 6.28)
        time.sleep(1.0)
        return True

    def handle_sign_landmark(self, navigator, next_landmark, landmark_pose, costmap_image, vlm_sign_dir):
        """Handle sign landmark: approach, read sign, and extract directions.

        Args:
            navigator: BasicNavigator instance
            next_landmark: Landmark dictionary with 'name' key
            landmark_pose: Landmark pose
            costmap_image: Costmap image for VLM processing
            vlm_sign_dir: Use VLM for sign direction conversion
        """
        approach_dist = -1.5
        landmark_pose, approach_pose = self.get_landmark_approach_pose(next_landmark['name'], approach_dist)
        approach_x, approach_y, approach_yaw = pose_msg_to_xyyaw(approach_pose)
        approach_marker = xyyaw_to_marker(rclpy.time.Time(), "Approach", approach_x, approach_y, approach_yaw)
        self.node.goal_marker_pub.publish(approach_marker)

        self.node.get_logger().info(f"Approaching {next_landmark['name']}")
        nav_result = goToPose(navigator, approach_pose)

        _, sign_class, sign_idx = next_landmark['name'].split('_')
        sign_idx = int(sign_idx)

        if nav_result != False:
            pan_to_target(self.node, landmark_pose)
            time.sleep(1.0)

            self.node.get_logger().info("VLM OCR")
            sign_dict = self.node.vlm_read_sign_curr_image()
            self.node.get_logger().info(f"OCR Reading: {sign_dict}")

            dirs = {}
            if vlm_sign_dir == True:
                dirs = self.node.vlm_update_sign_directions(sign_dict, costmap_image)
            else:
                dirs = update_sign_directions(sign_dict, self.node.tf_buffer, self.node)

            self.node.landmark_db.landmark_db['a directional sign']['directions'][sign_idx] = dirs
            self.node.get_logger().info(f"Saw directions: {self.node.landmark_db.landmark_db['a directional sign']['directions'][sign_idx]}")

        relative_pan(self.node, 'center')
        self.node.landmark_db.update_det("a directional sign", landmark_pose, 0.0, update_label=True, obj_label=f"{sign_idx}")

    def handle_person_landmark(self, navigator, next_landmark, landmark_pose, costmap_image):
        """Handle person landmark: approach and conduct HRI dialogue.

        Args:
            navigator: BasicNavigator instance
            next_landmark: Landmark dictionary with 'name' key
            landmark_pose: Landmark pose
            costmap_image: Costmap image for HRI context
        """
        approach_dist = -2.5
        landmark_pose, approach_pose = self.get_landmark_approach_pose(next_landmark['name'], approach_dist)
        approach_x, approach_y, approach_yaw = pose_msg_to_xyyaw(approach_pose)
        approach_marker = xyyaw_to_marker(rclpy.time.Time(), "Approach", approach_x, approach_y, approach_yaw)
        self.node.goal_marker_pub.publish(approach_marker)

        self.node.get_logger().info(f"Approaching {next_landmark['name']}")
        nav_result = goToPose(navigator, approach_pose)

        if nav_result == False:
            _, obj_class, obj_idx = next_landmark['name'].split('_')
            obj_idx = int(obj_idx)
            self.node.landmark_db.update_det("a person", landmark_pose, 0.0, update_label=True, obj_label=f"{obj_idx}")
            return

        self.node.get_logger().info("Pan Camera")
        pan_to_target(self.node, landmark_pose)
        time.sleep(1.0)

        robot_x, robot_y, robot_yaw = pose_msg_to_xyyaw(self.node.robot_pose)
        robot_facing = get_cardinal_direction(robot_yaw)
        self.node.hri_agent.initiate(costmap_image, robot_facing)
        new_info = self.node.hri_agent.get_new_info()

        _, obj_class, obj_idx = next_landmark['name'].split('_')
        obj_idx = int(obj_idx)
        self.node.landmark_db.landmark_db['a person']['info'][obj_idx] = new_info
        self.node.get_logger().info(f"Spoke with human, got new info: {self.node.landmark_db.landmark_db['a person']['info'][obj_idx]}")
        relative_pan(self.node, 'center')
        self.node.landmark_db.update_det("a person", landmark_pose, 0.0, update_label=True, obj_label=f"{obj_idx}")

    def get_landmark_approach_pose(self, landmark_name, x=-2):
        """Get the approach pose for a landmark.

        Computes a pose at distance x in the landmark's local frame,
        then transforms to map frame.

        Args:
            landmark_name: Name of landmark (e.g., "Unvisited_door_0")
            x: Distance from landmark (negative means behind)

        Returns:
            tuple: (landmark_pose, approach_pose_map)
        """
        visited_status = landmark_name.split('_')[0]
        landmark_class, landmark_index = landmark_name.split('_')[1:]
        landmark_class = "a " + landmark_class

        if 'Visited' in visited_status:
            landmark_index = [i for i in range(len(self.node.landmark_db.landmark_db[landmark_class]['labels']))
                            if self.node.landmark_db.landmark_db[landmark_class]['labels'][i] == landmark_name]
            print(self.node.landmark_db.landmark_db[landmark_class]['labels'])
            if len(landmark_index) > 0:
                landmark_index = int(landmark_index[0])
            else:
                landmark_index = 0
        else:
            landmark_index = int(landmark_index)

        landmark_position = self.node.landmark_db.landmark_db[landmark_class]['positions'][landmark_index]
        landmark_orientation = self.node.landmark_db.landmark_db[landmark_class]['orientations'][landmark_index]

        landmark_tf = TransformStamped()
        landmark_tf.header.frame_id = 'map'
        landmark_tf.child_frame_id = landmark_name
        landmark_tf.transform.translation.x = landmark_position[0]
        landmark_tf.transform.translation.y = landmark_position[1]
        landmark_tf.transform.translation.z = landmark_position[2]
        landmark_tf.transform.rotation.x = landmark_orientation[0]
        landmark_tf.transform.rotation.y = landmark_orientation[1]
        landmark_tf.transform.rotation.z = landmark_orientation[2]
        landmark_tf.transform.rotation.w = landmark_orientation[3]

        # get landmark pose
        landmark_pose = Pose()
        landmark_pose.position.x = landmark_position[0]
        landmark_pose.position.y = landmark_position[1]
        landmark_pose.position.z = landmark_position[2]
        landmark_pose.orientation.w = 1.0

        # get the approach pose in the landmark frame
        approach_pose = Pose()
        approach_pose.position.x = x
        approach_pose.position.y = 0.0
        approach_pose.position.z = 0.0
        approach_pose.orientation.w = 1.0
        approach_pose_map = do_transform_pose(approach_pose, landmark_tf)

        # get yaw angle between current robot pose and landmark approach pose
        robot_x, robot_y, _ = pose_msg_to_xyyaw(self.node.robot_pose)
        approach_x, approach_y, approach_yaw = pose_msg_to_xyyaw(approach_pose_map)
        approach_yaw = np.arctan2(approach_y - robot_y, approach_x - robot_x)
        quat = yaw_to_quaternion(approach_yaw)
        approach_pose_map.orientation.x = quat[0]
        approach_pose_map.orientation.y = quat[1]
        approach_pose_map.orientation.z = quat[2]
        approach_pose_map.orientation.w = quat[3]

        self.node.publish_tf(approach_pose_map, "goal")
        return landmark_pose, approach_pose_map