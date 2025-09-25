import asyncio
import omni.kit.app
import omni.client
from omni.kit.async_engine import run_coroutine
import asyncio
import omni
from omni.isaac.dynamic_control import _dynamic_control
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from isaacsim.core.utils.extensions import enable_extension
import omni
omni.timeline.get_timeline_interface().play()
from pxr import UsdPhysics
stage = omni.usd.get_context().get_stage()
# for prim in stage.TraverseAll():
#     prim_type = prim.GetTypeName()
#     if prim_type in ["PhysicsRevoluteJoint" , "PhysicsPrismaticJoint"]:
#         if prim_type == "PhysicsRevoluteJoint":
#             drive = UsdPhysics.DriveAPI.Get(prim, "angular")
#         else:
#             drive = UsdPhysics.DriveAPI.Get(prim, "linear")
#         if drive:
#             drive.GetStiffnessAttr().Set(0)
from omni.isaac.dynamic_control import _dynamic_control
import numpy as np
dc = _dynamic_control.acquire_dynamic_control_interface()
#Note: getting the articulation has to happen after changing the drive stiffness
articulation = dc.get_articulation("/World/mm_robot")
rigid_body = dc.get_articulation_root_body(articulation)
dc.wake_up_rigid_body(rigid_body)
print("Position", dc.get_rigid_body_pose(rigid_body).p)
dc.set_rigid_body_linear_velocity(rigid_body, (10,0,0))
# dc.set_articulation_dof_velocity_targets(articulation, joint_vels)
# # async def my_task():
# # 	print(f"my task begin")

# # 	# Wait few updates:
# # 	for i in range(5):
# # 		e = await omni.kit.app.get_app().next_update_async()
# # 		print(f"{i}: {e}")

# # 	# Native asyncio.sleep
# # 	await asyncio.sleep(2)

# # 	# Async List using Client Library
# # 	LIST_PATH = "omniverse://ov-sandbox/Users/"
# # 	(result, entries) = await omni.client.list_async(LIST_PATH)
# # 	for e in entries:
# # 		print(e)

# # 	print(f"my task end")


# # # Start task
# # run_coroutine(my_task())

# class RospyCubeHandler(Node):
#     def __init__(self):
#         super().__init__('isaac_sim_test_cmd')
#         self.dc = _dynamic_control.acquire_dynamic_control_interface()
#         self.sub = self.create_subscription(Twist, "/cmd_vel", self.msg_callback, 10)
#         self.cube_handle = self.dc.get_rigid_body("/World/Cube")
#         self.meters_per_unit = UsdGeom.GetStageMetersPerUnit(omni.usd.get_context().get_stage())
#         self.message = None

#     def shutdown(self):
#         self.destroy_subscription(self.sub)
#         self.sub = None

#     def msg_callback(self, data):
#         self.message = data
        
#     def update(self):
#         if self.message is not None:
#             lin = self.message.linear
#             ang = self.message.angular
#             self.dc.wake_up_rigid_body(self.cube_handle)
#             self.dc.set_rigid_body_linear_velocity(self.cube_handle, (lin.x/self.meters_per_unit,lin.y/self.meters_per_unit,lin.z/self.meters_per_unit))
#             self.dc.set_rigid_body_angular_velocity(self.cube_handle, (ang.x,ang.y,ang.z))

# async def my_task():
#     # await omni.kit.app.get_app().next_update_async()
#     print(f"my task begin")
#     await rclpy.init()
#     # handler = RospyCubeHandler()
    
#     print("RUN")
    
#     # try:
#     #     rclpy.spin(handler)
#     # except KeyboardInterrupt:
#     #     pass
#     # finally:
#     #     handler.shutdown()
#     #     rclpy.shutdown()

# # Start task
# run_coroutine(my_task())