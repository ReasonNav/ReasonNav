import time

import numpy as np
from sensor_msgs.msg import Joy

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import JointState

from gennav_sim_control.common.teleop import *
from gennav_sim_control.common.topic import XARM_EE_VEL_TOPIC, CHASSIS_VEL_TOPIC, XARM_JOINT_TOPIC

np.set_printoptions(precision=2,suppress=True)

class JoystickTeleop(Node):
    def __init__(self) -> None:
        super().__init__("joystick_teleop")
        timer_period = 0.01

        # joystick states
        self.joy_states = {
            "axis":{
                "left_stick_x":0,
                "left_stick_y":0,
                "right_stick_x":0,
                "right_stick_y":0,
                "left_trigger":0,
                "right_trigger":0,
            },
            "button":{
                "a":False,
                "b":False,
                "x":False,
                "y":False,
                "lb":False,
                "rb":False,
                "back":False,
                "start":False,
                "guide":False,
                "left_stick":False,
                "right_stick":False,
                "dpad_up":False,
                "dpad_down":False,
                "dpad_left":False,
                "dpad_right":False,
            }
        }

        # xarm joint position
        self.xarm_joint_pos = {
            "xarm_joint1":0.0,
            "xarm_joint2":0.0,
            "xarm_joint3":0.0,
            "xarm_joint4":0.0,
            "xarm_joint5":0.0,
            "xarm_joint6":0.0,
            "xarm_joint7":0.0,
            "xarm_left_finger_joint":0.0,
            "xarm_right_finger_joint":0.0,
            "xarm_drive_joint":0.0,
            "xarm_left_inner_knuckle_joint":0.0,
            "xarm_right_outer_knuckle_joint":0.0,
            "xarm_right_inner_knuckle_joint":0.0,
        }
        self.xarm_joint_idx = {i:k for i,k in enumerate(self.xarm_joint_pos.keys())}
        self.cur_xarm_joint = 0

        # teleop status
        self.initialized = False
        self.pause = False
        self._chassis_vel = Twist()
        self._chassis_vel.linear.z = 0. # default mode: opposite phase
        self._eef_vel = Twist()
        self._xarm_joint_state_position = None # JointState(), always initialzed to current in loop 
        
        # Subscribe to joystick input
        self.joy_sub = self.create_subscription(Joy, 'joy', self.joy_callback, 10)

        # Publisher
        self.chassis_vel_pub = self.create_publisher(Twist, CHASSIS_VEL_TOPIC, 10)
        self.xarm_ee_vel_pub = self.create_publisher(Twist, XARM_EE_VEL_TOPIC, 10)
        self.xarm_joint_pub = self.create_publisher(JointState, XARM_JOINT_TOPIC, 10)
        
        # Timer callback
        self.timer = self.create_timer(timer_period, self.timer_callback)
        

    def set_chassis_cmd(self,x,y,yaw,mode):
        self._chassis_vel.linear.x = float(x)
        self._chassis_vel.linear.y = float(y)
        self._chassis_vel.angular.z = float(yaw)
        self._chassis_vel.linear.z = float(mode)

    def set_eef_cmd(self,x,y,z,roll,pitch,yaw):
        self._eef_vel.linear.x = float(x)
        self._eef_vel.linear.y = float(y)
        self._eef_vel.linear.z = float(z)
        self._eef_vel.angular.x = float(roll)
        self._eef_vel.angular.y = float(pitch)
        self._eef_vel.angular.z = float(yaw)

    def joy_callback(self, msg):
        self.joy_states["axis"] = {k:v for k,v in zip(self.joy_states["axis"].keys(), msg.axes)}
        self.joy_states["button"] = {k:v for k,v in zip(self.joy_states["button"].keys(), msg.buttons)}


    def timer_callback(self):
        raise NotImplementedError("Joystick teleop not implemented!") # TODO: follow is keyboard teleop
        if not self.initialized:
            if True:
                # API to initialize the teleop, in joystick, both triggers need to be pressed here
                self.initialized = True
                self.log("keyboard teleop start!")
            else:
                return
        
        # ----------------------- teleop status control ---------------------- #
        if self.key_states["space"]:
            self.pause = not self.pause
            self.log(f"keyboard teleop pause: {self.pause}")
            time.sleep(DEBOUNCE_TIME) # debounce
            return
        if self.key_states["alt"]:
            #TODO: reset position
            self.log("NOT IMPLEMENTED: keyboard teleop reset!", level="warn")
            return
            
        # ----------------------------- deco key ----------------------------- #
        _shift = self.key_states["shift"]
        _ctrl = self.key_states["ctrl"]
        _alt = self.key_states["alt"]
        chassis_vel = CHASSIS_VEL_SLOW if _ctrl else CHASSIS_VEL
        chassis_ang_vel = CHASSIS_ANG_VEL_SLOW if _ctrl else CHASSIS_ANG_VEL
        eef_vel = EEF_VEL_SLOW if _ctrl else EEF_VEL
        eef_ang_vel = EEF_ANG_VEL_SLOW if _ctrl else EEF_ANG_VEL
        xarm_joint_vel = XARM_JOINT_VEL_SLOW if _ctrl else XARM_JOINT_VEL

        # ----------------------- chassis move control ----------------------- #
        chassis_mode = int(self._chassis_vel.linear.z)
        # mode 3 merged to chassis mode 0 (opposite phase)
        chassis_mode = 0 if chassis_mode == 2 else chassis_mode 
        
        if self.key_states["0"]: # opposite phase: linear.x & angular.z
            chassis_mode = 0.
        elif self.key_states["1"]: # in-phase: linear.x & linear.y
            chassis_mode = 1.
        elif self.key_states["2"]: # pivot turn: angular.z
            chassis_mode = 2.
        if chassis_mode not in [0,1,2]:
            self.log("Invalid chassis mode!",level="warn")
        
        x,y,yaw = 0.,0.,0.
        if chassis_mode == 0: # x, yaw only
            if self.key_states["w"]:
                x = chassis_vel
            if self.key_states["s"]:
                x = -chassis_vel

            if self.key_states["q"]: # w+a
                x = chassis_vel
                yaw = chassis_ang_vel
            if self.key_states["e"]: # w+d
                x = chassis_vel
                yaw = -chassis_ang_vel
            if self.key_states["z"]: # s+a
                x = -chassis_vel
                yaw = -chassis_ang_vel
            if self.key_states["c"]: # s+d
                x = -chassis_vel
                yaw = chassis_ang_vel
            
            # mode overwrite if a/d is pressed
            if self.key_states["a"]:
                yaw = chassis_ang_vel
                chassis_mode = 2
            if self.key_states["d"]:
                yaw = -chassis_ang_vel
                chassis_mode = 2

        elif chassis_mode == 1: # x, y only
            if self.key_states["w"]:
                x = chassis_vel
            if self.key_states["s"]:
                x = -chassis_vel
            if self.key_states["a"]:
                y = chassis_vel
            if self.key_states["d"]:
                y = -chassis_vel

            if self.key_states["q"]: # w+a
                x = chassis_vel
                y = chassis_vel
            if self.key_states["e"]: # w+d
                x = chassis_vel
                y = -chassis_vel
            if self.key_states["z"]: # s+a
                x = -chassis_vel
                y = chassis_vel
            if self.key_states["c"]: # s+d
                x = -chassis_vel
                y = -chassis_vel

        # elif chassis_mode == 3: # merged to chassis mode 1 (opposite phase)
        #     if self.key_states["a"]:
        #         yaw = chassis_ang_vel
        #     if self.key_states["d"]:
        #         yaw = -chassis_ang_vel

        
        self.set_chassis_cmd(x,y,yaw,chassis_mode)

        # ------------------------- eef move control ------------------------- #
        x, y, z, roll, pitch, yaw = 0.,0.,0.,0.,0.,0.
        # left hand rotation on middle 6 keys
        if self.key_states["f"]:
            roll = eef_ang_vel
        if self.key_states["h"]:
            roll = -eef_ang_vel
        if self.key_states["g"]:
            pitch = eef_ang_vel
        if self.key_states["t"]:
            pitch = -eef_ang_vel
        if self.key_states["r"]:
            yaw = eef_ang_vel
        if self.key_states["y"]:
            yaw = -eef_ang_vel
        
        # right hand translation/rotation on ijkl keys
        if not _shift:
            if self.key_states["i"]:
                x = eef_vel
            if self.key_states["k"]:
                x = -eef_vel
            if self.key_states["j"]:
                y = eef_vel
            if self.key_states["l"]:
                y = -eef_vel
        else:
            if self.key_states["i"]:
                roll = eef_ang_vel
            if self.key_states["k"]:
                roll = -eef_ang_vel
            if self.key_states["j"]:
                pitch = eef_ang_vel
            if self.key_states["l"]:
                pitch = -eef_ang_vel

        # p/; for z translation
        if self.key_states["p"]:
            z = eef_vel
        if self.key_states[";"]:
            z = -eef_vel
        
        # u/o for yaw rotation
        if self.key_states["u"]:
            yaw = eef_ang_vel
        if self.key_states["o"]:
            yaw = -eef_ang_vel
        
        self.set_eef_cmd(x,y,z,roll,pitch,yaw)

        # -------------------- directly control xarm joint ------------------- #
        
        self._xarm_joint_state_position = JointState()
        if self.key_states["-"]:
            self.cur_xarm_joint = (self.cur_xarm_joint-1)%len(self.xarm_joint_pos)
            self.log(f"current xarm joint: {self.xarm_joint_idx[self.cur_xarm_joint]}")
            time.sleep(DEBOUNCE_TIME)
            return
        if self.key_states["="]:
            self.cur_xarm_joint = (self.cur_xarm_joint+1)%len(self.xarm_joint_pos)
            self.log(f"current xarm joint: {self.xarm_joint_idx[self.cur_xarm_joint]}")
            time.sleep(DEBOUNCE_TIME)
            return
        if self.key_states["["]:
            self.xarm_joint_pos[self.xarm_joint_idx[self.cur_xarm_joint]] -= xarm_joint_vel
        if self.key_states["]"]:
            self.xarm_joint_pos[self.xarm_joint_idx[self.cur_xarm_joint]] += xarm_joint_vel
        
        self._xarm_joint_state_position.name = list(self.xarm_joint_pos.keys())
        self._xarm_joint_state_position.position = list(self.xarm_joint_pos.values())

        # self.log(f"chassis: {self._chassis_cmd}")
        # self.log(f"eef: {self._eef_cmd}")
        # self.log(f"{self.key_states}")

        self.pub_chassis.publish(self._chassis_vel)
        self.pub_eef.publish(self._eef_vel)
        self.pub_xarm_joint.publish(self._xarm_joint_state_position)

        self.log(f"xarm_joint_state_position: {self.xarm_joint_pos}")

        # Publish messages
        self.chassis_vel_pub.publish(self.chassis_vel)
        self.xarm_ee_vel_pub.publish(self.xarm_ee_vel) 
        self.xarm_joint_pub.publish(self.xarm_joint_state)

    def destroy_node(self):
        print("joystick teleop exit!")
        super().destroy_node()

    def log(self, msg,level="info"):
        # This is a simple wrapper for self.get_logger.
        if level == "info":
            self.get_logger().info(msg)
        elif level == "warn":
            self.get_logger().warn(msg)
        elif level == "error":
            self.get_logger().error(msg)
        elif level == "debug":
            self.get_logger().debug(msg)
        else:
            self.get_logger().warn(f"Invalid log level: {level}")
            self.get_logger().info(msg)

    

def main():
    rclpy.init()
    node = JoystickTeleop()
    rclpy.spin(node)
    rclpy.shutdown()

if __name__ == '__main__':
    main()




# import threading
# import multiprocessing as mp
# import time

# import numpy as np
# import pygame

# np.set_printoptions(precision=2,suppress=True)

# class XboxTeleop(mp.Process):
    
#     XYZ_STEP = 5
#     XYZ_STEP_STOW = 1
#     ANGLE_STEP = 1
#     ANGLE_STEP_STOW = 0.2
#     GRIPPER_STEP = 100
#     GRIPPER_STEP_STOW = 20

#     DEADZONE=0.3
    
#     name="xbox_teleop"

#     def __init__(self, 
#                  start_time, 
#                  gripper_enable=False,
#                  ) -> None:
#         super().__init__()
#         self.start_time = start_time
#         self.gripper_enable = gripper_enable

#         self.init = True
#         self.pause = False
#         self.cur_position = None

#         self.command = []
#         self._alive = mp.Value('b', True)

#         self.xarm_state_receiver = None # udpReceiver(ports={'xarm_state':XARM_STATE_PORT})
#         self.command_sender = None # udpSender(port=XARM_CONTROL_PORT)

#         self.axis_states = {
#             "left_stick_x": 0,
#             "left_stick_y": 0,
#             "right_stick_x": 0,
#             "right_stick_y": 0,
#             "left_trigger": 0,
#             "right_trigger": 0,
#         }

#         self.button_states = {
#             "a": False,
#             "b": False,
#             "x": False,
#             "y": False,
#             "lb": False,
#             "rb": False,
#             "back": False,
#             "start": False,
#             "guide": False,
#             "left_stick": False,
#             "right_stick": False,
#             "dpad_up": False,
#             "dpad_down": False,
#             "dpad_left": False,
#             "dpad_right": False,
#         }

#     @staticmethod
#     def log(msg):
#         print(f"\033[94m{msg}\033[0m")

#     def handle_events(self):
#         for event in pygame.event.get():
#             if event.type == pygame.JOYAXISMOTION:
#                 self.update_axis_states(event.axis, event.value)
#             elif event.type == pygame.JOYBUTTONDOWN:
#                 self.update_button(event.button, True)
#             elif event.type == pygame.JOYBUTTONUP:
#                 self.update_button(event.button, False)
#             elif event.type == pygame.JOYHATMOTION:
#                 self.update_dpad(event.hat, event.value)

#     def update_axis_states(self, axis, value):
#         if axis == 0:
#             self.axis_states["left_stick_x"] = value if value>self.DEADZONE or value<-self.DEADZONE else 0
#         elif axis == 1:
#             self.axis_states["left_stick_y"] = value if value>self.DEADZONE or value<-self.DEADZONE else 0
#         elif axis == 2:
#             self.axis_states["left_trigger"] = 1 if value>0 else 0
#         elif axis == 3:
#             self.axis_states["right_stick_y"] = value if value>self.DEADZONE or value<-self.DEADZONE else 0
#         elif axis == 4:
#             self.axis_states["right_stick_x"] = value if value>self.DEADZONE or value<-self.DEADZONE else 0
#         elif axis == 5:
#             self.axis_states["right_trigger"] = 1 if value>0 else 0

#     def update_button(self, button, pressed):
#         if button == 0:
#             self.button_states["a"] = pressed
#         elif button == 1:
#             self.button_states["b"] = pressed
#         elif button == 2:
#             self.button_states["x"] = pressed
#         elif button == 3:
#             self.button_states["y"] = pressed
#         elif button == 4:
#             self.button_states["lb"] = pressed
#         elif button == 5:
#             self.button_states["rb"] = pressed
#         elif button == 6:
#             self.button_states["back"] = pressed
#         elif button == 7:
#             self.button_states["start"] = pressed
#         elif button == 8:
#             self.button_states["left_stick"] = pressed
#         elif button == 9:
#             self.button_states["right_stick"] = pressed

#     def update_dpad(self, hat, value):
#         self.button_states["dpad_up"] = (value[1] == 1)
#         self.button_states["dpad_down"] = (value[1] == -1)
#         self.button_states["dpad_left"] = (value[0] == -1)
#         self.button_states["dpad_right"] = (value[0] == 1)
    
#     def update_xarm_pos(self):
#         self.xarm_state_receiver = Subscriber(get_topic_ports(['xarm_state']),re_use_address=True)
#         self.xarm_state_receiver.start()
        
#         while self.alive:
#             xarm_state = self.xarm_state_receiver.get("xarm_state")
#             # print(xarm_state)
#             # xarm_state = self.xarm_state_receiver.get("xarm_state",pop=True)
#             if xarm_state is not None:
#                 if self.gripper_enable:
#                     self.cur_gripper_pos = xarm_state["gripper"]
#                 # self.fk_trans_mat = xarm_state["eef2base_mat"]
#                 self.cur_position = xarm_state["pos"]
#                 # self.cur_qpos = xarm_state["qpos"]
#             time.sleep(POSITION_UPDATE_INTERVAL/10)

#         self.xarm_state_receiver.stop()
#         self.log(f"update_xarm_pos exit!")

#     def get_command(self):
#         if self.cur_position is None:
#             return
        
#         if self.gripper_enable:
#             gripper_pos = self.cur_gripper_pos
#         else:
#             gripper_pos = 0
            
#         x, y, z, roll, pitch, yaw = self.cur_position
        
#         if self.button_states["start"]:
#             self.log("xbox pause botton pressed, waiting...")
#             self.pause = not self.pause
#             # sleep for debounce
#             time.sleep(1)
#             self.log(f"xbox teleop pause: {self.pause}")

#         if self.pause:
#             self.command = []
#             return
#         else:
#             xyz_step = self.XYZ_STEP_STOW if self.button_states["a"] else self.XYZ_STEP
#             angle_step = self.ANGLE_STEP_STOW if self.button_states["a"] else self.ANGLE_STEP
#             gripper_step = self.GRIPPER_STEP_STOW if self.button_states["a"] else self.GRIPPER_STEP
#             gripper_changed = False
            

#             # Moving in XYZ axes
#             x -= xyz_step * self.axis_states["left_stick_y"]
#             y -= xyz_step * self.axis_states["left_stick_x"]
#             if self.button_states["rb"]:
#                 z -= xyz_step 
#             if self.button_states["lb"]:
#                 z += xyz_step

#             # Adjusting the camera orientation
#             roll -= angle_step * self.axis_states["right_stick_y"]
#             pitch += angle_step * self.axis_states["right_stick_x"]
#             if self.axis_states["left_trigger"] != 0:
#                 yaw += angle_step
#             if self.axis_states["right_trigger"] != 0:
#                 yaw -= angle_step 
#             # yaw += angle_step * (self.axis_states["left_trigger"]-self.axis_states["right_trigger"])

#             if self.button_states['dpad_left']:
#                 roll, pitch, yaw = -90.07, -8.34, -85.01
#             if self.button_states['dpad_right']:
#                 roll, pitch, yaw = -95.54, -88.01, 4.56

#             if self.button_states["x"]:
#                 gripper_pos = GRIPPER_OPEN_MIN
#                 gripper_changed = True

#             if self.button_states["y"]:
#                 gripper_pos = GRIPPER_OPEN_MAX
#                 gripper_changed = True
            
#             if self.button_states["b"]:
#                 if self.button_states["dpad_down"]:
#                     self.command = ['reset_to_this_pose']
#                 else:
#                     self.command = ["reset"]
#                 return

#             if self.button_states["back"]:
#                 if self.button_states["a"]:
#                     self.stop(stop_controller=True)
#                     return
#                 self.stop(stop_controller=False)
#                 return


#             if self.gripper_enable and gripper_changed:
#                 next_position = [x, y, z, roll, pitch, yaw, gripper_pos]
#             else:
#                 next_position = [x, y, z, roll, pitch, yaw]

#             if any([abs(self.axis_states[x]) != 0 for x in ["left_stick_x", "left_stick_y", 
#                                                        "right_stick_x", "right_stick_y", 
#                                                        "left_trigger", "right_trigger"]] +
#                    [self.button_states[x] for x in ["a", "b", 
#                                                     "x", "y", 
#                                                     "lb", "rb", 
#                                                     "dpad_up", "dpad_down", "dpad_left", "dpad_right", 
#                                                     "start", "back"]]):
#                 self.command = [next_position]
#             else:
#                 self.command = []

#     def run(self) -> None:

#         pygame.init()
#         pygame.joystick.init()
#         self.joystick = pygame.joystick.Joystick(0)
#         self.joystick.init()
        
#         self.update_pos_t = threading.Thread(name="get_pos_from_XarmController", target=self.update_xarm_pos)
#         self.update_pos_t.start()
#         self.log("waiting for real pose update threading...")
#         time.sleep(1)

#         self.command_sender = Publisher(get_port("xarm_control"))

#         self.pause = True
#         self.log("xbox teleop start! waiting for 'start' button ...")
#         while self.alive:
#             # print(self.button_states)
#             self.handle_events()
#             self.get_command()
#             if self.pause:
#                 continue
#             if len(self.command)==0:
#                 self.log(f"empty cmd at {time.time()}")
#             else:
#                 self.log(self.command)
#             self.command_sender.send(self.command)
#             time.sleep(COMMAND_CHECK_INTERVAL/2)

#         self.command_sender.close()
#         self.update_pos_t.join()
#         self.joystick.quit()
#         self.log(f"{'=' * 20} xbox teleop exit!")

#     @property
#     def alive(self):
#         alive = self._alive.value
#         self._alive.value = alive
#         return alive

#     def stop(self,stop_controller=False):
#         if stop_controller:
#             self.log("xbox teleop stop controller")
#             self.command_sender.send(["quit"])
#             time.sleep(1)
#         self.log("xbox teleop stop")
#         self._alive.value = False
        
    
    

# if __name__ == "__main__":
#     import argparse
#     parser = argparse.ArgumentParser()
#     parser.add_argument("--gripper_enable",
#                         "-g", 
#                         action="store_true", 
#                         default=False,
#                         help="Enable gripper control")
#     args = parser.parse_args()
#     print(f"args.gripper_enable: {args.gripper_enable}")
#     time.sleep(3)
#     start_time = time.time()
#     xbox_teleop = XboxTeleop(start_time, gripper_enable=args.gripper_enable)
#     xbox_teleop.start()
#     xbox_teleop.join()