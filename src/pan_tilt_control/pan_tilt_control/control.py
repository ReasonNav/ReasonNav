#!/usr/bin/env python3
import rclpy
from rclpy.node import Node

from std_msgs.msg import String, Bool
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from geometry_msgs.msg import Twist
from std_msgs.msg import Int32MultiArray, Float64MultiArray
from pan_tilt_control.lerobot_feetech_lib.feetech import FeetechMotorsBus, convert_steps_to_degrees, convert_degrees_to_steps
import numpy as np

class Control(Node):
    def __init__(self):
        super().__init__("control")
        self.get_logger().info("Pan Tilt Control Node Started")
        # Note: pan_tilt_control/config/pan_tilt_control_params.yaml will ovveride the default values
        port_param = self.declare_parameter("port", "/dev/ttyACM0").value
        brand_param = self.declare_parameter("brand", "feetech").value
        model_param = self.declare_parameter("model", "sts3215").value
        self.motor_zero = self.declare_parameter("motor_step_zero", [2126, 2026]).value
        self.motor_dir = self.declare_parameter("motor_direction", [-1, 1]).value
        self.motor_min = self.declare_parameter("motor_step_min", [1600, 0]).value
        self.motor_max = self.declare_parameter("motor_step_max", [3200, 4095]).value
        self.both_motor_acceleration = self.declare_parameter("both_motor_acceleration", 160).value
        self.get_logger().info(f"Motor zero: {self.motor_zero}")
        self.motors_bus = FeetechMotorsBus(
            port=port_param,
            motors={"tilt": (1, model_param),
                    "pan": (2, model_param)},
        )

        self.motors_bus.connect()
        self.command_subscriber = self.create_subscription(JointState, '/pan_tilt/joint_command', self.command_callback, 10)
        self.teleop_subscriber = self.create_subscription(Twist, '/pan_tilt_position_controller/teleop', self.teleop_callback, 10)
        self.joint_publisher = self.create_publisher(JointState, '/joint_states', 10)
        self.step_publisher = self.create_publisher(Int32MultiArray, '/pan_tilt/steps', 10)
        self.is_moving_publisher = self.create_publisher(Bool, '/pan_tilt/is_moving', 10)
        timer_period = 1/30  # seconds
        self.timer = self.create_timer(timer_period, self.update_motor_joint_state)
        self.motors_bus.write("Acceleration", self.both_motor_acceleration)
        self.motors_bus.write("Torque_Enable", 1)
        self.cur_position_rad = self.steps2angles(self.motors_bus.read("Present_Position"), return_radians=True)
        self.last_teleop_time = self.get_clock().now()
    def steps2angles(self, steps:list[int], return_radians=False) -> list[float]:
        """ Convert motor steps to angles in degrees or radians"""
        angles = []
        for c, step in enumerate(steps):
            angle = self.motor_dir[c]*(step - self.motor_zero[c]) * 360 / 4095
            if return_radians:
                angle = np.deg2rad(angle)
            angles.append(angle)
        return angles

    def angles2steps(self, angles:list[float], is_radians=True) -> list[int]:
        """ Convert angles in degrees or radians to motor steps"""
        steps = []
        for c, angle in enumerate(angles):
            if is_radians:
                angle = np.rad2deg(angle)
            step = (self.motor_dir[c]*angle * 4095 / 360) + self.motor_zero[c]
            steps.append(step)
        # clip the steps to the range [0, 4095]
        steps = [max(0, min(4095, step)) for step in steps]
        steps = [int(step) for step in steps]
        return steps
    
    def steps2angles_velocity(self, step_vels:list[int], return_radians=False) -> list[float]:
        """ Convert motor speed(steps/sec) to angular velocity in degrees/sec or radians/sec"""
        angles = []
        for c, step_vel in enumerate(step_vels):
            angle = self.motor_dir[c]*step_vel * 360 / 4095
            if return_radians:
                angle = np.deg2rad(angle)
            angles.append(angle)
        return angles
    def angles2steps_velocity(self, angles:list[float], is_radians=True) -> list[int]:
        """ Convert angular velocity in degrees/sec or radians/sec to motor speed(steps/sec)"""
        steps = []
        for c, angle in enumerate(angles):
            if is_radians:
                angle = np.rad2deg(angle)
            step = (self.motor_dir[c]*angle * 4095 / 360)
            steps.append(step)
        return steps
    def teleop_callback(self, msg: Twist):
        """ Command goal positions to motors given a twist message"""
        # self.get_logger().info
        self.last_teleop_time = self.get_clock().now()
        self.get_logger().info(f"Teleop: {msg}")
        cur_steps = self.position
        x = msg.linear.x
        y = msg.linear.y
        if x > 0:
             cur_steps[0] -= 30
        elif x < 0:
            cur_steps[0] += 30
        if y > 0:
            cur_steps[1] += 30
        elif y < 0:
            cur_steps[1] -= 30
        # alert if out of bounds
        for i, step in enumerate(cur_steps):
            if step < self.motor_min[i] or step > self.motor_max[i]:
                self.get_logger().warn(f"Motor {i} is out of bounds")
            cur_steps[i] = max(self.motor_min[i], min(self.motor_max[i], step))
        self.motors_bus.write("Goal_Position", cur_steps)

    def command_callback(self, msg: JointState):
        """ Command goal positions to motors given a trajectory with a single point"""
        if len(msg.name) != 2:
            self.get_logger().warn("Invalid number of joints in the pan tilt control joint cmd")
            return
        target_rad = self.cur_position_rad
        for i in range(len(msg.name)):
            target_joint = msg.name[i]
            if target_joint == "pan_joint":
                target_rad[1] = msg.position[i]
            elif target_joint == "tilt_joint":
                target_rad[0] = msg.position[i]
        steps = self.angles2steps(target_rad, is_radians=True)
        # alert if out of bounds
        for i, step in enumerate(steps):
            if step < self.motor_min[i] or step > self.motor_max[i]:
                self.get_logger().warn(f"Motor {i} is out of bounds")
            steps[i] = max(self.motor_min[i], min(self.motor_max[i], step))
        self.motors_bus.write("Goal_Position", steps)

        # if len(msg.points) > 1:
        #     self.get_logger().warn("More than one goal point is not supported yet for pan tilt control")
        #     return
        # for pt in msg.points:
        #     point: JointTrajectoryPoint = pt
        #     target_rad:list[float] = point.positions
        #     steps = self.angles2steps(target_rad, is_radians=True)
        #     # alert if out of bounds
        #     for i, step in enumerate(steps):
        #         if step < self.motor_min[i] or step > self.motor_max[i]:
        #             self.get_logger().warn(f"Motor {i} is out of bounds")
        #         steps[i] = max(self.motor_min[i], min(self.motor_max[i], step))
        #     self.motors_bus.write("Goal_Position", steps)
            
        # self.get_logger().info(f"Command: {angles}")

    def update_motor_joint_state(self):
        self.position = self.motors_bus.read("Present_Position")
        velocity = self.motors_bus.read("Present_Speed")
        is_moving = self.motors_bus.read("Moving")
        is_moving_msg = Bool()
        is_moving_msg.data = any(is_moving)
        self.is_moving_publisher.publish(is_moving_msg)

        # self.get_logger().info(f"Position: {position}")
        steps_msg = Int32MultiArray()
        steps_msg.data = self.position .tolist()
        self.step_publisher.publish(steps_msg)

        self.cur_position_rad = self.steps2angles(self.position , return_radians=True)
        velocity_rad = self.steps2angles_velocity(velocity, return_radians=True)
        joint_msg = JointState()
        joint_msg.header.stamp = self.get_clock().now().to_msg()
        joint_msg.name = ["tilt_joint", "pan_joint"]
        joint_msg.position = self.cur_position_rad
        joint_msg.velocity = velocity_rad
        self.joint_publisher.publish(joint_msg)

    def disconnect_servo(self):
        self.motors_bus.write("Torque_Enable", 0)
        self.motors_bus.disconnect()
        
def main(args=None):
    rclpy.init(args=args)

    control = Control()

    try:
        rclpy.spin(control)
    except KeyboardInterrupt:
        pass
    
    control.disconnect_servo()
    control.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
