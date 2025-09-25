#!/usr/bin/env python3

import os
import threading
import time

import cv2
import ast
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import Pose, Polygon, Point32
from mm_dev.common.tf_utils import *
from mm_dev.common.vlm_utils import VLMClient
from mm_dev.common.vis_utils import vis_landmarks
from mm_dev.common.vlm_prompts import VLMPrompts
from mm_dev.common.config_loader import VLMNavConfig
from mm_dev.common.nav_utils import spin_wait
from mm_dev.common.landmark_database import LandmarkDatabase
from mm_dev.common.frontier_utils import get_frontiers_with_filtering
from landmark_handlers import LandmarkHandlers
from mm_dev.common.ablation_utils import choose_landmark_with_ablation, prepare_landmarks_dict_for_vlm
from nav2_msgs.msg import Costmap
from nav2_simple_commander.robot_navigator import BasicNavigator
from rclpy.node import Node
from rclpy.qos import QoSReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Image, JointState
from std_msgs.msg import String, Float32MultiArray
from tf2_ros import Buffer, TransformListener
from tf2_msgs.msg import TFMessage
from visualization_msgs.msg import Marker, MarkerArray
from vision_msgs.msg import Detection2DArray, ObjectHypothesisWithPose
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from hri import HRIAgent
from nav_msgs.msg import OccupancyGrid 

# Load configuration
config = VLMNavConfig()

FREQ_10HZ = 0.1
pts = config.get('navigation.footprint')
FOOTPRINT_POLYGON = Polygon(points=[Point32(x=pt[0], y=pt[1]) for pt in pts])
UPDATE_THRESHOLD = config.get('navigation.update_threshold')
ROBOT_LENGTH = config.get('navigation.robot_length')
MAX_REPOSITION_ATTEMPTS = config.get('navigation.max_reposition_attempts')

# Ablation mode configuration
ABLATION = config.get('ablation.mode')
if ABLATION == 2:
    DEFAULT_DET_QUERY = config.get('ablation.no_info_detection.query')
    DEFAULT_DET_THRESH = config.get('ablation.no_info_detection.threshold')
else:
    DEFAULT_DET_QUERY = config.get('detection.default_query')
    DEFAULT_DET_THRESH = config.get('detection.default_threshold')

VLM_SIGN_DIR = config.get('vlm.use_vlm_for_sign_direction')
GOAL = config.get('task.goal')


class VLMNav(Node):
    """VLM-based navigation node for indoor wayfinding.

    Uses vision-language models to reason about navigation strategy,
    combining object detection, frontier exploration, and human interaction
    to find target rooms in indoor environments.
    """

    def __init__(self):
        super().__init__('VLMNav_node')

        # Initialize Nav2 Simple Commander
        self.get_logger().info("Nav2 Commander Node is running...")
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_timer(FREQ_10HZ, self.pose_update)
        self.robot_pose:Pose = None # in map frame
        while self.robot_pose is None:
            rclpy.spin_once(self)
            time.sleep(0.1)
        self.get_logger().info("Robot pose initialized")
        self.exclusive_group = MutuallyExclusiveCallbackGroup()
        self.detection_sub = self.create_subscription(
            Detection2DArray, 
            '/object_detector/output_detections',
            self.detection_callback,
            qos_profile=10,
            callback_group=self.exclusive_group
        )
        self.det_query_pub = self.create_publisher(String, '/object_detector/input_query', 10)
        self.det_thresh_pub = self.create_publisher(Float32MultiArray, '/object_detector/threshold', 10)
        # Set up QoS profile
        modified_qos = qos_profile_sensor_data
        modified_qos.reliability = QoSReliabilityPolicy.BEST_EFFORT

        self.cv_bridge = CvBridge()
        self.realsense_sub = self.create_subscription(
            Image,
            '/camera/color/image_raw',
            self.realsense_callback,
            qos_profile=modified_qos
        )
        self.realsense_img = None

        self.global_costmap_sub = self.create_subscription(
            OccupancyGrid,
            '/global_costmap/costmap',
            self.costmap_callback,
            10
        )
        
        self.pan_tilt_pub = self.create_publisher(JointState, '/pan_tilt/joint_command', 10)
        self.joint_state_sub = self.create_subscription(JointState, '/joint_states', self.joint_state_callback, 10)
        self.pan_joint_state = None
        self.vlm_text_pub = self.create_publisher(String, 'vlm_text', 10)
        self.landmark_vis_pub = self.create_publisher(TFMessage, '/tf', 10)
        self.goal_marker_pub = self.create_publisher(Marker, 'goal_marker', 10)
        self.marker_pub = self.create_publisher(MarkerArray, 'frontiers', 10)
        self.frontier_image_pub = self.create_publisher(Image, 'frontier_image', 10)
        self.costmap = None

        self.vlm_text_pub = self.create_publisher(String, '/vlm_text', 10)
        self.landmark_json_pub = self.create_publisher(String, '/landmark_json', 10)

        # Memory Data Structures
        self.goal = None
        self.landmark_db = LandmarkDatabase(self)
        self.frontiers = []

        # Detection defaults for landmark_handlers
        self.default_det_query = DEFAULT_DET_QUERY
        self.default_det_thresh = DEFAULT_DET_THRESH

        # Agents
        self.vlm_client = VLMClient(model=config.get('vlm.model'))
        self.hri_agent = HRIAgent()
        self.landmark_handlers = LandmarkHandlers(self)

    def costmap_callback(self, msg: Costmap):
        self.costmap = msg

    def pose_update(self):
        to_frame_rel = 'map'
        from_frame_rel = 'base_link'
        robot_tf = get_tf(to_frame_rel, from_frame_rel, rclpy.time.Time(), self.tf_buffer)
        if robot_tf is None:
            return
        self.robot_pose = transform_msg_to_pose_msg(robot_tf)

    def joint_state_callback(self, msg: JointState):
        if "pan_joint" in msg.name:
            index = msg.name.index("pan_joint")
            self.pan_joint_state = msg.position[index]

    def publish_tf(self, world_pose, label):
        """Publish arbitrary transform for RViz visualization."""
        transform = TransformStamped()
        transform.header.stamp = self.get_clock().now().to_msg()
        transform.header.frame_id = "map"
        transform.child_frame_id = label
        
        transform.transform.translation.x = world_pose.position.x
        transform.transform.translation.y = world_pose.position.y
        transform.transform.translation.z = world_pose.position.z
        transform.transform.rotation = world_pose.orientation
        
        tf_message = TFMessage(transforms=[transform])
        self.landmark_vis_pub.publish(tf_message)

    def detection_callback(self, msg: Detection2DArray):
        for detection in msg.detections:
            for hypothesis in detection.results:
                hypothesis:ObjectHypothesisWithPose
                obj_class = hypothesis.hypothesis.class_id
                obj_pose = hypothesis.pose.pose
                score = hypothesis.hypothesis.score
                if obj_class in self.landmark_db.landmark_db:
                    landmark_index = self.landmark_db.update_det(obj_class, obj_pose, score)
                else: # never seen this class before
                    landmark_index = 0
                    self.landmark_db.add_det(obj_class, obj_pose, score)

                self.landmark_db.pub_landmark(obj_class, landmark_index, self.landmark_vis_pub)
    
    def realsense_callback(self, msg: Image):
        # Convert to OpenCV image and call the image query function of vlm client asking what's in the image, publish the result to a ros topic
        self.realsense_img = self.cv_bridge.imgmsg_to_cv2(msg, 'rgb8')

    def pub_frontier_img(self, costmap_image):
        costmap_image_msg = self.cv_bridge.cv2_to_imgmsg(costmap_image, encoding="bgr8")
        costmap_image_msg.header.frame_id = 'map'
        costmap_image_msg.header.stamp = self.get_clock().now().to_msg()
        self.frontier_image_pub.publish(costmap_image_msg)

    def vlm_web_search(self):
        prompt = VLMPrompts.web_search_decision_prompt(self.goal)
        vlm_result = self.vlm_client.text_query_vlm(prompt)
        self.get_logger().info(f"Web search VLM result: {vlm_result}")
        vlm_result = vlm_result.split(';')
        do_search, keywords = vlm_result[0].lower(), vlm_result[1]
        if "yes" in do_search:
            # search
            search_result = self.vlm_client.search(keywords)
            # update goal
            self.goal = search_result
        return do_search
    
    def vlm_describe_cur_image(self):
        prompt = VLMPrompts.describe_scene_prompt()
        vlm_result = self.vlm_client.image_text_query_vlm(self.realsense_img, prompt)
        return vlm_result

    def vlm_read_door_cur_image(self):
        """Use VLM to read door number from current image."""
        prompt = VLMPrompts.read_door_number_prompt()
        vlm_result = self.vlm_client.image_text_query_vlm(self.realsense_img, prompt)
        self.get_logger().info(f"Door number VLM result: {vlm_result}")
        try:
            numbers = vlm_result.split(';')
            door_num, confidence = int(numbers[0]), float(numbers[1])
            return door_num, confidence
        except ValueError:
            return -1, -1

    def vlm_read_sign_curr_image(self):
        """Use VLM to read directional sign from current image."""
        prompt = VLMPrompts.read_sign_directions_prompt()
        vlm_result = self.vlm_client.image_text_query_vlm(self.realsense_img, prompt)
        self.get_logger().info(f"Sign directions VLM result: {vlm_result}")
        try:
            sign_dict = ast.literal_eval(vlm_result)
            return sign_dict
        except ValueError:
            return {}

    def vlm_update_sign_directions(self, sign_dict, costmap_image):
        prompt = VLMPrompts.convert_sign_directions_prompt(sign_dict)

        vlm_result = self.vlm_client.images_text_query_vlm([costmap_image], prompt)
        self.get_logger().info(f"Sign directions conversion VLM result: {vlm_result}")
        try:
            sign_dict = ast.literal_eval(vlm_result)
            return sign_dict
        except ValueError:
            return {}

    def vlm_choose_next_pose(self, target:str, costmap_image, keypoints_dict):
        vlm_keypt_dict = prepare_landmarks_dict_for_vlm(keypoints_dict, ABLATION)
        prompt = VLMPrompts.choose_next_landmark_prompt(target, vlm_keypt_dict)
        if ABLATION == 1: # ablation for no map
            vlm_result = self.vlm_client.text_query_vlm(prompt)
        else:
            vlm_result = self.vlm_client.image_text_query_vlm(costmap_image, prompt)
        # list the frontiers and landmarks in the prompt as well, just using json string
        landmark_names = [(i, keypoints_dict[i]['name']) for i in range(len(keypoints_dict))]
        self.get_logger().info(f"VLM Choice: {vlm_result}")

        landmark_index = int(vlm_result.split('[')[-1].split(']')[0])
        self.get_logger().info(f"VLM Picked Landmark {landmark_names[landmark_index]}, with reason {vlm_result}")
        
        vlm_result_msg = String()
        vlm_result_msg.data = vlm_result
        self.vlm_text_pub.publish(vlm_result_msg)
        json_msg = String()
        json_msg.data = str(keypoints_dict)
        self.landmark_json_pub.publish(json_msg)
        return vlm_result, keypoints_dict[landmark_index]


def main():
    rclpy.init()
    node = VLMNav()
    node.get_logger().info("Start...")
    node.goal = GOAL
    node.hri_agent.goal = GOAL
    node.get_logger().info(f"HRI Goal: {node.hri_agent.get_goal()}")
    navigator = BasicNavigator()
    executor = rclpy.executors.MultiThreadedExecutor()
    executor.add_node(node)
    executor.add_node(navigator)
    # Run ROS 2 spinning in a separate thread
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()
    # change detection back to default query
    default_query = String()
    default_query.data = DEFAULT_DET_QUERY
    default_thresh = Float32MultiArray()
    default_thresh.data = DEFAULT_DET_THRESH
    node.det_query_pub.publish(default_query)
    node.det_thresh_pub.publish(default_thresh)
    time.sleep(2)
    node.get_logger().info("Sending manual navigation goal from main thread...")
    spin_wait(navigator, 6.28)
    time.sleep(6.0)

    while(node.robot_pose is None):
        time.sleep(1.0)

    # try:
    while rclpy.ok():
        costmap:Costmap = navigator.getGlobalCostmap()

        while node.goal is None:
            while "a person" not in node.landmark_db.landmark_db:
                time.sleep(1.0)
            node.hri_agent.initiate(None, None)
            node.goal = node.hri_agent.get_goal()
            # decide if web search
            if node.goal:
                did_search = node.vlm_web_search()
                if "true" in did_search.lower():
                    # get room # from "bldg room#""
                    goal_tmp = node.goal.split()
                    node.goal = goal_tmp[-1]

        frontier_results = get_frontiers_with_filtering(
            costmap, node.robot_pose, node.tf_buffer, FOOTPRINT_POLYGON,
            config, node, node.marker_pub
        )

        frontier_dict = {} # name -> position_xy
        if frontier_results[1] is not None:
            _, f_world_pose = frontier_results
            for i, pose in enumerate(f_world_pose):
                frontier_dict[f"Frontier_{i}"] = {
                    'position_xy': [pose.position.x, pose.position.y]
                }
        landmarks_dict = node.landmark_db.get_landmarks_dict()
        costmap_image, keypoints_dict = vis_landmarks(costmap, frontier_dict, landmarks_dict, node.robot_pose)
        node.pub_frontier_img(costmap_image)
        # node.get_logger().info(f"Keypoints Dict: {keypoints_dict}")

        nav_goal = ""
        try:
            room_number = any(char.isdigit() for char in node.goal) # in case of 50A
            nav_goal = f"Room {room_number}"
        except:
            nav_goal = node.goal
        node.get_logger().info(f"Keypoints Dict: {keypoints_dict}")

        # Choose next landmark using ablation utilities
        _, next_landmark = choose_landmark_with_ablation(
            node, ABLATION, keypoints_dict, nav_goal, costmap_image
        )
        node.get_logger().info(f"Chosen landmark {next_landmark['name']}")

        landmark_pose = None
        if 'door' in next_landmark['name']:
            found = node.landmark_handlers.handle_door_landmark(navigator, next_landmark, landmark_pose, MAX_REPOSITION_ATTEMPTS, VLM_SIGN_DIR)
            if found:
                break

        elif 'frontier' in next_landmark['name'].lower():
            node.landmark_handlers.handle_frontier_landmark(navigator, next_landmark, frontier_dict)

        elif 'sign' in next_landmark['name'].lower():
            landmark_pose = node.landmark_db.get_landmark_pose(next_landmark['name']) if landmark_pose is None else landmark_pose
            node.landmark_handlers.handle_sign_landmark(navigator, next_landmark, landmark_pose, costmap_image, VLM_SIGN_DIR)

        elif 'person' in next_landmark['name'].lower():
            landmark_pose = node.landmark_db.get_landmark_pose(next_landmark['name']) if landmark_pose is None else landmark_pose
            node.landmark_handlers.handle_person_landmark(navigator, next_landmark, landmark_pose, costmap_image)


    # Cleanup
    node.destroy_node()
    navigator.destroy_node()
    rclpy.shutdown()
    spin_thread.join()

if __name__ == '__main__':
    main()