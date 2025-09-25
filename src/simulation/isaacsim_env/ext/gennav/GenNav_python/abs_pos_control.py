import math
import carb
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist

from omni.isaac.dynamic_control import _dynamic_control
from isaacsim.core.utils.numpy.rotations import quats_to_euler_angles
import numpy as np

class VelCmdControllerNode(Node):
    def __init__(self, prim_path: str|None=None):
        super().__init__('sim_vel_cmd_ctrl')
        self.cmd_vel_sub = self.create_subscription(
            Twist,
            'cmd_vel',
            self.cmd_vel_callback,
            10
        )
        self.cmd_vel_sub

        # Initialize the dynamic control interface
        self._dc = _dynamic_control.acquire_dynamic_control_interface()
        
        # Get the object handle in Isaac Sim
        self.prim_path = prim_path
        self.articulation_handle = None
        self.body_handle = None
        
        if prim_path is not None:
            self._setup_dynamic_control(prim_path)
            
        # Initialize linear velocity (x, y) and angular velocity (around z-axis)
        self.linear = [0.0, 0.0, 0.0]
        self.angular = 0.0

    def _setup_dynamic_control(self, prim_path):
        """Set up the dynamic control interface"""
        self.prim_path = prim_path
        self.articulation_handle = self._dc.get_articulation(prim_path)
        if self.articulation_handle:
            # Get the body handle of the root joint
            root = self._dc.get_articulation_root_body(self.articulation_handle)
            if root:
                self.body_handle = root
            else:
                carb.log_error("Unable to get the body handle of the root joint")
        else:
            carb.log_error(f"Unable to get the articulation handle: {prim_path}")

    def reset(self, prim_path=None, pose=None):
        if prim_path is not None:
            self._setup_dynamic_control(prim_path)
            
        if pose is not None and self.body_handle:
            position, orientation = pose
            self._dc.set_rigid_body_pose(self.body_handle, position, orientation)

    def cmd_vel_callback(self, msg: Twist):
        # Update the received velocity data
        self.linear[0] = msg.linear.x
        self.linear[1] = msg.linear.y
        self.angular = msg.angular.z
        # print(f"Received velocity command: linear=({self.linear[0]}, {self.linear[1]}), angular={self.angular}")

    def update(self, dt: float):
        if not self.body_handle:
            carb.log_warn("No valid body handle, unable to update velocity")
            return

        # Get the current pose of the object (only take the rotation part)
        pose = self._dc.get_rigid_body_pose(self.body_handle)
        if not pose:
            carb.log_warn("Unable to get rigid body pose")
            return
            
        position, orientation = pose.p, pose.r
        current_yaw = quats_to_euler_angles(np.array(orientation))[0]

        # Convert velocity from local coordinate system to world coordinate system
        vx_world = self.linear[0] * math.cos(current_yaw) - self.linear[1] * math.sin(current_yaw)
        vy_world = self.linear[0] * math.sin(current_yaw) + self.linear[1] * math.cos(current_yaw)
        
        # Set the linear and angular velocity of the object (the physics engine will update the pose based on these velocities)
        self._dc.set_rigid_body_linear_velocity(self.body_handle, [vx_world, vy_world, 0.0])
        self._dc.set_rigid_body_angular_velocity(self.body_handle, [0.0, 0.0, self.angular])

    def destroy_node(self):
        self.cmd_vel_sub.destroy()
        return super().destroy_node()
