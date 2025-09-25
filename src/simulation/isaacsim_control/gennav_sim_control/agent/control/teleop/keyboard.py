import time

import numpy as np
from pynput import keyboard

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import JointState

from gennav_sim_control.common.teleop import *
from gennav_sim_control.common.topic import XARM_EE_VEL_TOPIC, CHASSIS_VEL_TOPIC, XARM_JOINT_TOPIC, PAN_TILT_JOINT_TOPIC

np.set_printoptions(precision=2,suppress=True)

class KeyboardTeleop(Node):
    def __init__(self) -> None:
        super().__init__("keyboard_teleop")

        timer_period = 0.01
        
        # ----------------------------- key state ---------------------------- #
        self.key_states = {}

        # chassis 
        self.key_states.update({x:False for x in "0123"}) # chassis move mode
        self.key_states.update({x:False for x in "wasd"}) # chassis move direction
        self.key_states.update({x:False for x in "qezxc"}) # omni-chassis extra move direction

        # xarm
        self.key_states.update({x:False for x in "ijkl;p"}) # eef translation
        self.key_states.update({x:False for x in ["u","o","shift"]}) # eef rotation
        self.key_states.update({x:False for x in "rtyfgh"}) # redundant eef rotation
        self.key_states.update({x:False for x in ["[","]","-","="]}) # per-joint pos control

        # pan-tilt
        self.key_states.update({x:False for x in ["up","down","left","right"]}) # pan-tilt
        
        # control keys
        self.key_states.update({x:False for x in ["ctrl"]} ) # slow mode
        self.key_states.update({x:False for x in ["space"]}) # reset position, pause
        self.key_states.update({x:False for x in ["alt"]}) # redundant keys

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

        self.pan_tilt_pos = {
            "pan_joint":0.0,
            "tilt_joint":0.0,
        }

        # teleop status
        self.initialized = False
        self.pause = False
        self._chassis_vel = Twist()
        self._chassis_vel.linear.z = 0. # default mode: opposite phase
        self._eef_vel = Twist()
        self._xarm_joint_state_position = None # JointState(), always initialzed to current in loop 
        self._pan_tile_state_position = None # JointState(), always initialzed to current in loop

        # keyboard listener
        self.keyboard_listener = keyboard.Listener(on_press=self.on_press, on_release=self.on_release)
        self.keyboard_listener.start()

        # publisher
        self.pub_chassis = self.create_publisher(Twist, CHASSIS_VEL_TOPIC, 10)
        self.pub_eef = self.create_publisher(Twist, XARM_EE_VEL_TOPIC, 10)
        self.pub_xarm_joint = self.create_publisher(JointState, XARM_JOINT_TOPIC, 10)
        self.pub_pan_tilt = self.create_publisher(JointState, PAN_TILT_JOINT_TOPIC, 10)

        self.timer = self.create_timer(timer_period, self.timer_callback)

    def destroy_node(self):
        self.keyboard_listener.stop()
        print("keyboard teleop exit!")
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

    def on_press(self,key):
        try:
            key_char = key.char.lower() if key.char else key.char
            if key_char in self.key_states:
                self.key_states[key_char] = True
        except AttributeError:

            if key == keyboard.Key.up:
                self.key_states["up"] = True
            elif key == keyboard.Key.down:
                self.key_states["down"] = True
            elif key == keyboard.Key.left:
                self.key_states["left"] = True
            elif key == keyboard.Key.right:
                self.key_states["right"] = True

            elif key == keyboard.Key.space:
                self.key_states["space"] = True
            elif key == keyboard.Key.shift:
                self.key_states["shift"] = True
            elif key == keyboard.Key.ctrl:
                self.key_states["ctrl"] = True
            elif key == keyboard.Key.alt:
                self.key_states["alt"] = True

    def on_release(self,key):
        try:
            key_char = key.char.lower() if key.char else key.char
            if key_char in self.key_states:
                self.key_states[key_char] = False
        except AttributeError:
            if key == keyboard.Key.up:
                self.key_states["up"] = False
            elif key == keyboard.Key.down:
                self.key_states["down"] = False
            elif key == keyboard.Key.left:
                self.key_states["left"] = False
            elif key == keyboard.Key.right:
                self.key_states["right"] = False
            elif key == keyboard.Key.space:
                self.key_states["space"] = False
            elif key == keyboard.Key.shift:
                self.key_states["shift"] = False
            elif key == keyboard.Key.ctrl:
                self.key_states["ctrl"] = False
            elif key == keyboard.Key.alt:
                self.key_states["alt"] = False
            
            # if key == keyboard.Key.esc:
            #     self.log("ESC pressed, keyboard teleop exit!")
            #     return False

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

    def timer_callback(self):
        if not self.initialized:
            if True:
                # API to initialize the teleop, in joystick, both triggers need to be pressed here
                self.initialized = True
                self.log(
"""
Keyboard teleop start!
This node takes keypresses from the keyboard and publishes them as Twist messages.
It works best with a US keyboard layout.

------ Moving around -------
number key 0/1/3 change mode
[0]opposite phase:     [1]in-phase:      [3]in-phase:            
q    w    e             q    w    e       q*   w    e*            
a*   s    d*            a    s    d       a    s    d           
z         c             z         c       
* a/d for pivot turn                      * q/e for pivot turn      

------ XArm EEF control ---- (NOT IMPLEMENTED YET)
Left rotation:         Right translation/rotation:
r    t    y          u    i*   o        p (up)
f    g    h          j*   k*   l*       ; (down)
                    * default is translation, 
                        holding `shift` make * keys control rotation

------ XArm joint control ----
[ ]: switch joint
-/+: decrease/increase joint position

------ Pan-Tilt control ----
Arrow keys: pan-tilt control

------ Control keys -------
space: pause
ctrl: slow mode

CTRL-C to quit
"""
                )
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
        pan_tilt_vel = PAN_TILT_VEL_SLOW if _ctrl else PAN_TILT_VEL

        # ----------------------- chassis move control ----------------------- #
        chassis_mode = int(self._chassis_vel.linear.z)
        # mode 2 (pivit turn) is merged to mode 0 (opposite phase)
        chassis_mode = 0 if chassis_mode == 2 else chassis_mode 
        
        if self.key_states["0"]: # opposite phase: linear.x & angular.z
            chassis_mode = 0.
        elif self.key_states["1"]: # in-phase: linear.x & linear.y
            chassis_mode = 1.
        elif self.key_states["2"]: # (deprecated) pivot turn: angular.z
            chassis_mode = 2.
        elif self.key_states["3"]: # (deprecated) pivot turn: angular.z
            chassis_mode = 3.
        if chassis_mode not in [0,1,2,3]:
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
        #     if self.key_states["w"]:
        #         x = chassis_vel
        #     if self.key_states["s"]:
        #         x = -chassis_vel
        #     if self.key_states["a"]:
        #         y = chassis_vel
        #     if self.key_states["d"]:
        #         y = -chassis_vel
        #     if self.key_states["q"]:
        #         yaw = chassis_ang_vel
        #     if self.key_states["e"]:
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

        # ------------------------- pan tilt control ------------------------- #
        self._pan_tile_state_position = JointState()
        if self.key_states["up"]:
            self.pan_tilt_pos["tilt_joint"] += pan_tilt_vel
        if self.key_states["down"]:
            self.pan_tilt_pos["tilt_joint"] -= pan_tilt_vel
        if self.key_states["left"]:
            self.pan_tilt_pos["pan_joint"] -= pan_tilt_vel
        if self.key_states["right"]:
            self.pan_tilt_pos["pan_joint"] += pan_tilt_vel
        
        self._pan_tile_state_position.name = list(self.pan_tilt_pos.keys())
        self._pan_tile_state_position.position = list(self.pan_tilt_pos.values())


        # ----------------------------- publish ----------------------------- #
        # self.log(f"chassis: {self._chassis_cmd}")
        # self.log(f"eef: {self._eef_cmd}")
        # self.log(f"{self.key_states}")

        self.pub_chassis.publish(self._chassis_vel)
        self.pub_eef.publish(self._eef_vel)
        self.pub_xarm_joint.publish(self._xarm_joint_state_position)
        self.pub_pan_tilt.publish(self._pan_tile_state_position)

def main():
    rclpy.init()
    teleop = KeyboardTeleop()
    rclpy.spin(teleop)
    teleop.destroy_node()
    rclpy.shutdown()

if __name__ == "__main__":
    main()