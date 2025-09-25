#!/usr/bin/env python3
"""Landmark database management for VLM navigation system."""

import numpy as np
from geometry_msgs.msg import Pose
from tf2_msgs.msg import TFMessage
from geometry_msgs.msg import TransformStamped


class LandmarkDatabase:
    """Manage landmark detections and database operations."""

    def __init__(self, node):
        """Initialize landmark database.

        Args:
            node: ROS2 node instance for logging and publishing
        """
        self.node = node
        self.landmark_db = {}
        self.update_threshold = 1.5  # Default, can be overridden

    def add_det(self, obj_class: str, obj_pose: Pose, det_score: float, obj_label=None):
        """Add new detection to landmark database.

        Args:
            obj_class: Object class (e.g., "a door", "a person")
            obj_pose: Object pose in map frame
            det_score: Detection confidence score
            obj_label: Optional label for the landmark
        """
        if obj_class not in self.landmark_db:
            self.landmark_db[obj_class] = {
                'labels': [],
                'positions': [],
                'orientations': [],
                'detection_scores': []
            }
            # Add directions field for directional signs
            if obj_class == "a directional sign":
                self.landmark_db[obj_class]['directions'] = []
            if obj_class == "a person":
                self.landmark_db[obj_class]['info'] = []

        self.landmark_db[obj_class]['labels'].append(obj_label)
        self.landmark_db[obj_class]['positions'].append([obj_pose.position.x, obj_pose.position.y, obj_pose.position.z])
        self.landmark_db[obj_class]['orientations'].append([obj_pose.orientation.x, obj_pose.orientation.y, obj_pose.orientation.z, obj_pose.orientation.w])
        self.landmark_db[obj_class]['detection_scores'].append(det_score)

        # Initialize directions as empty for directional signs
        if obj_class == "a directional sign" and 'directions' in self.landmark_db[obj_class]:
            self.landmark_db[obj_class]['directions'].append({})
        if obj_class == "a person" and 'info' in self.landmark_db[obj_class]:
            self.landmark_db[obj_class]['info'].append("")

    def update_det(self, obj_class: str, obj_pose: Pose, det_score: float, update_label=False, obj_label=None, person_update_distance=4.0):
        """Update existing detection or add new one.

        Args:
            obj_class: Object class
            obj_pose: Object pose in map frame
            det_score: Detection confidence score
            update_label: Whether to update the label
            obj_label: Optional new label
            person_update_distance: Special update distance for people

        Returns:
            int: Index of the updated/added landmark
        """
        update_dist = self.update_threshold
        if 'person' in obj_class:
            update_dist = max(person_update_distance, self.update_threshold)

        existing_pos = np.array(self.landmark_db[obj_class]['positions'])
        landmark_index = len(existing_pos)
        obj_position = np.array([obj_pose.position.x, obj_pose.position.y, obj_pose.position.z])

        if len(existing_pos) > 0:
            dist = np.linalg.norm(existing_pos[:, :2] - obj_position[:2], axis=1)
            min_idx = np.argmin(dist)
            min_dist = dist[min_idx]

            if min_dist < update_dist:
                if det_score >= self.landmark_db[obj_class]['detection_scores'][min_idx]:
                    self.landmark_db[obj_class]['positions'][min_idx] = [obj_pose.position.x, obj_pose.position.y, obj_pose.position.z]
                    self.landmark_db[obj_class]['orientations'][min_idx] = [obj_pose.orientation.x, obj_pose.orientation.y, obj_pose.orientation.z, obj_pose.orientation.w]
                    self.landmark_db[obj_class]['detection_scores'][min_idx] = det_score
                if update_label:
                    self.landmark_db[obj_class]['labels'][min_idx] = obj_label
                landmark_index = min_idx

        if landmark_index == len(existing_pos):
            self.add_det(obj_class, obj_pose, det_score, obj_label)

        return landmark_index

    def get_landmark_pose(self, landmark_name: str) -> Pose:
        """Get pose of landmark from database.

        Args:
            landmark_name: Name of landmark (e.g., "Unvisited_door_0")

        Returns:
            Pose: Landmark pose in map frame
        """
        landmark_class, landmark_index = landmark_name.split('_')[1:]
        landmark_class = "a " + landmark_class
        landmark_index = int(landmark_index)
        landmark_position = self.landmark_db[landmark_class]['positions'][landmark_index]
        landmark_orientation = self.landmark_db[landmark_class]['orientations'][landmark_index]

        pose_msg = Pose()
        pose_msg.position.x = landmark_position[0]
        pose_msg.position.y = landmark_position[1]
        pose_msg.position.z = landmark_position[2]
        pose_msg.orientation.x = landmark_orientation[0]
        pose_msg.orientation.y = landmark_orientation[1]
        pose_msg.orientation.z = landmark_orientation[2]
        pose_msg.orientation.w = landmark_orientation[3]
        return pose_msg

    def get_landmarks_dict(self) -> dict:
        """Convert landmark database to dict format for visualization.

        Returns:
            dict: Landmark data with positions and metadata
        """
        output = {}
        for obj_class, obj_data in self.landmark_db.items():
            if obj_class.startswith("a "):
                obj_class_name = obj_class[2:]
            else:
                obj_class_name = obj_class

            for landmark_index in range(len(obj_data['positions'])):
                if obj_data['labels'][landmark_index] is not None:
                    name = f"Visited_{obj_class_name}_{obj_data['labels'][landmark_index]}"
                else:
                    name = f"Unvisited_{obj_class_name}_{landmark_index}"

                position = obj_data['positions'][landmark_index]

                output_entry = {
                    'position_xy': position[:2],
                }

                # Add directional information for signs
                if obj_class_name == "directional sign":
                    try:
                        directions = self.landmark_db[f"a {obj_class_name}"]["directions"][landmark_index]
                        if directions:
                            output_entry['directions'] = directions
                    except:
                        self.node.get_logger().info(f"no directions for sign {name}")

                if obj_class_name == "person":
                    try:
                        info = self.landmark_db[f"a {obj_class_name}"]["info"][landmark_index]
                        if info:
                            output_entry['info'] = info
                    except:
                        self.node.get_logger().info(f"no info for person {name}")

                output[name] = output_entry
        return output

    def pub_landmark(self, obj_class: str, landmark_index: int, landmark_vis_pub):
        """Publish landmark transform for RViz visualization.

        Args:
            obj_class: Object class
            landmark_index: Index of landmark in database
            landmark_vis_pub: ROS publisher for TF messages
        """
        position = self.landmark_db[obj_class]['positions'][landmark_index]
        orientation = self.landmark_db[obj_class]['orientations'][landmark_index]
        label = self.landmark_db[obj_class]['labels'][landmark_index]

        if label is None:
            name = f"Unvisited_{obj_class}_{landmark_index}"
        else:
            name = f"Visited_{obj_class}_{label}"

        transform = TransformStamped()
        transform.header.stamp = self.node.get_clock().now().to_msg()
        transform.header.frame_id = "map"
        transform.child_frame_id = name

        transform.transform.translation.x = position[0]
        transform.transform.translation.y = position[1]
        transform.transform.translation.z = position[2]
        transform.transform.rotation.x = orientation[0]
        transform.transform.rotation.y = orientation[1]
        transform.transform.rotation.z = orientation[2]
        transform.transform.rotation.w = orientation[3]

        tf_message = TFMessage(transforms=[transform])
        landmark_vis_pub.publish(tf_message)