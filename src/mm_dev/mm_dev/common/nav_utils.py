#!/usr/bin/env python3
"""Navigation utility functions for VLM navigation system."""

import time
import numpy as np
from geometry_msgs.msg import Pose, PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from rclpy.duration import Duration
from action_msgs.msg import GoalStatus


def goToPose(navigator: BasicNavigator, pose: Pose, midpt_dist=None):
    """Navigate to a pose using Nav2.

    Args:
        navigator: BasicNavigator instance
        pose: Target pose in map frame
        midpt_dist: Optional distance threshold to stop early

    Returns:
        bool: True if navigation succeeded, False otherwise
    """
    goal_pose = PoseStamped()
    goal_pose.header.frame_id = 'map'
    goal_pose.header.stamp = navigator.get_clock().now().to_msg()
    goal_pose.pose = pose
    navigator.goToPose(goal_pose)
    i = 0
    last_dist = -1

    while not navigator.isTaskComplete():
        i = i + 1
        feedback = navigator.getFeedback()

        if feedback and i % 10 == 0:
            curr_dist = feedback.distance_remaining
            navigator.get_logger().info(f"Distance remaining: {curr_dist:.2f}")

            # Check if we're close enough to goal (within robot length)
            robot_length = 0.8  # TODO: Get from config
            if np.abs(curr_dist - last_dist) < robot_length and feedback.distance_remaining <= robot_length:
                print('Close enough to goal, considering navigation successful')
                navigator.cancelTask()
                return True

            # Midpoint flag
            if midpt_dist and feedback.distance_remaining <= midpt_dist:
                print('Midpoint reached, stopping navigation')
                navigator.cancelTask()
                return True

            # Navigation timeout
            if Duration.from_msg(feedback.navigation_time) > Duration(seconds=240.0):
                print('Navigation timeout exceeded')
                navigator.cancelTask()
                return False

            last_dist = curr_dist

        # Check navigation status directly
        if GoalStatus and hasattr(navigator, 'getGoalStatus'):
            status = navigator.getGoalStatus()
            if status in [GoalStatus.ABORTED, GoalStatus.REJECTED]:
                print(f'Navigation goal failed with status: {status}')
                return False

        time.sleep(1.0)

    # Process final result
    result = navigator.getResult()
    if result == TaskResult.SUCCEEDED:
        print('Goal succeeded!')
        return True
    elif result == TaskResult.CANCELED:
        print('Goal was canceled!')
        return False
    elif result == TaskResult.FAILED:
        print('Goal failed!')
        return False
    else:
        print('Goal has an invalid return status!')
        return False


def spin_wait(navigator: BasicNavigator, radians: float):
    """Spin the robot by a given angle.

    Args:
        navigator: BasicNavigator instance
        radians: Angle to spin in radians
    """
    navigator.spin(radians, time_allowance=30)
    while not navigator.isTaskComplete():
        time.sleep(1.0)
    result = navigator.getResult()
    if result == TaskResult.SUCCEEDED:
        print('Goal succeeded!')
    elif result == TaskResult.CANCELED:
        print('Goal was canceled!')
    elif result == TaskResult.FAILED:
        print('Goal failed!')
    else:
        print('Goal has an invalid return status!')