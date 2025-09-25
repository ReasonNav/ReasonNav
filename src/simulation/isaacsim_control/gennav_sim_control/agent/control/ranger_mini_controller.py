#!/usr/bin/python3
import math
import threading
import numpy as np

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray
from geometry_msgs.msg import Twist
from gennav_sim_control.common.topic import CHASSIS_VEL_TOPIC


from sensor_msgs.msg import Joy

vel_msg = Twist()
msg_vel = Twist()
mode_selection = 0 # 0:opposite phase, 1:in-phase, 2:pivot turn(merged to 0) 3: none


class Commander(Node):
    """Convert cmd_vel to wheel velocity and steering angle
    """
    def __init__(self):
        super().__init__('commander')
        self.get_logger().info('Commander node is running')
        timer_period = 0.02
        self.wheel_seperation = 0.494
        self.wheel_base = 0.364
        self.wheel_radius = 0.1
        self.wheel_steering_y_offset = 0.05
        self.steering_track = self.wheel_seperation - 2*self.wheel_steering_y_offset

        self.pos = np.array([0,0,0,0], float)
        self.vel = np.array([0,0,0,0], float) #left_front, right_front, left_rear, right_rear

        self.pub_pos = self.create_publisher(Float64MultiArray, '/forward_position_controller/commands', 10)
        self.pub_vel = self.create_publisher(Float64MultiArray, '/forward_velocity_controller/commands', 10)
        self.timer = self.create_timer(timer_period, self.timer_callback)

    def timer_callback(self):
        global vel_msg, mode_selection
        # vel_cmd = msg_vel
        # -------------------------------------------------------------------- #
        #                            opposite phase                            #
        # -------------------------------------------------------------------- #
        if(mode_selection == 0):
            
            vel_steerring_offset = vel_msg.angular.z * self.wheel_steering_y_offset
            sign = np.sign(vel_msg.linear.x)

            self.vel[0] = sign*math.hypot(vel_msg.linear.x - vel_msg.angular.z*self.steering_track/2, vel_msg.angular.z*self.wheel_base/2) - vel_steerring_offset
            self.vel[1] = sign*math.hypot(vel_msg.linear.x + vel_msg.angular.z*self.steering_track/2, vel_msg.angular.z*self.wheel_base/2) + vel_steerring_offset
            self.vel[2] = sign*math.hypot(vel_msg.linear.x - vel_msg.angular.z*self.steering_track/2, vel_msg.angular.z*self.wheel_base/2) - vel_steerring_offset
            self.vel[3] = sign*math.hypot(vel_msg.linear.x + vel_msg.angular.z*self.steering_track/2, vel_msg.angular.z*self.wheel_base/2) + vel_steerring_offset

            if vel_msg.angular.z != 0:
                self.pos[0] = math.atan(vel_msg.angular.z*self.wheel_base/(2*vel_msg.linear.x + vel_msg.angular.z*self.steering_track))
                self.pos[1] = math.atan(vel_msg.angular.z*self.wheel_base/(2*vel_msg.linear.x - vel_msg.angular.z*self.steering_track))
                self.pos[2] = -self.pos[0]
                self.pos[3] = -self.pos[1]
            else:
                self.pos[:] = 0

        # -------------------------------------------------------------------- #
        #                               in-phase                               #
        # -------------------------------------------------------------------- #
        elif(mode_selection == 1):

            V = math.hypot(vel_msg.linear.x, vel_msg.linear.y)
            sign = np.sign(vel_msg.linear.x)
            
            if vel_msg.linear.x != 0:
                ang = vel_msg.linear.y / vel_msg.linear.x
            elif vel_msg.linear.y != 0:
                sign = np.sign(vel_msg.linear.y)
                ang = float('inf')
            else:
                ang = 0
            
            self.pos[0] = math.atan(ang)
            self.pos[1] = math.atan(ang)
            self.pos[2] = self.pos[0]
            self.pos[3] = self.pos[1]
            
            self.vel[:] = sign*V
            
        # -------------------------------------------------------------------- #
        #                              pivot turn                              #
        # -------------------------------------------------------------------- #
        elif(mode_selection == 2):

            self.pos[0] = -math.atan(self.wheel_base/self.steering_track)
            self.pos[1] = math.atan(self.wheel_base/self.steering_track)
            self.pos[2] = math.atan(self.wheel_base/self.steering_track)
            self.pos[3] = -math.atan(self.wheel_base/self.steering_track)
            
            self.vel[0] = -vel_msg.angular.z
            self.vel[1] = vel_msg.angular.z
            self.vel[2] = self.vel[0]
            self.vel[3] = self.vel[1]

        else:

            self.pos[:] = 0
            self.vel[:] = 0

        pos_array = Float64MultiArray(data=self.pos) 
        vel_array = Float64MultiArray(data=self.vel) 

        self.pub_pos.publish(pos_array)
        self.pub_vel.publish(vel_array)
        self.pos[:] = 0
        self.vel[:] = 0

class Teleop_sub(Node):
    """Subscribe cmd_vel topic and set the velocity of the robot
    """
    def __init__(self):
        super().__init__('teleop_sub')
        self.get_logger().info('Teleop_sub node is running\n'
                                f'Subscribing to {CHASSIS_VEL_TOPIC}, type: Twist\n'
                                'Mode selection: Twist.linear.z:\n'
                                '0: opposite phase: linear.x + angular.z, \n'
                                '1: in-phase:       linear.x + linear.y, \n'
                                '2: pivot turn, angular.z'
                                )
        self.topic_name = CHASSIS_VEL_TOPIC
        self.subscription = self.create_subscription(Twist, self.topic_name, self.cmd_callback,10)
        self.subscription

    def cmd_callback(self,msg):
        global vel_msg, mode_selection
        self.get_logger().debug(f'I heard: {msg}')

        if int(msg.linear.z) == 0: 
            # opposite phase
            mode_selection = 0
        elif int(msg.linear.z) == 1:
            # in-phase
            mode_selection = 1
        elif int(msg.linear.z) == 2:
            # pivot turn
            mode_selection = 2
        else:
            self.get_logger().warning(f'Invalid mode selection: {msg.linear.z:.2f}, mode should be set at {self.topic_name}.linear.z')
            
        vel_msg.linear.x = msg.linear.x
        vel_msg.linear.y = msg.linear.y
        vel_msg.angular.z = msg.angular.z

def main():
    rclpy.init(args=None)
    
    commander = Commander()
    teleop_sub = Teleop_sub()

    executor = rclpy.executors.MultiThreadedExecutor()
    executor.add_node(commander)
    executor.add_node(teleop_sub)

    executor_thread = threading.Thread(target=executor.spin, daemon=True)
    executor_thread.start()
    rate = commander.create_rate(2)
    try:
        while rclpy.ok():
            rate.sleep()
    except KeyboardInterrupt:
        pass
    
    rclpy.shutdown()
    executor_thread.join()

if __name__ == '__main__':
    main()