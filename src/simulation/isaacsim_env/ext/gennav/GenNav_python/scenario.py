# Copyright (c) 2022-2024, NVIDIA CORPORATION. All rights reserved.
#
# NVIDIA CORPORATION and its licensors retain all intellectual property
# and proprietary rights in and to this software, related documentation
# and any modifications thereto. Any use, reproduction, disclosure or
# distribution of this software and related documentation without an express
# license agreement from NVIDIA CORPORATION is strictly prohibited.
#

import numpy as np
from datetime import datetime
from pathlib import Path
import rclpy
from rclpy.executors import SingleThreadedExecutor
import threading
import os
import time
import uuid

from isaacsim.core.api.objects import DynamicCuboid, FixedCuboid, GroundPlane, FixedCylinder, VisualCylinder
from isaacsim.core.prims import SingleArticulation, SingleXFormPrim
from isaacsim.core.api.robots import Robot, RobotView
from isaacsim.core.utils import distance_metrics
from isaacsim.core.utils.numpy.rotations import euler_angles_to_quats, quats_to_rot_matrices, quats_to_euler_angles
from isaacsim.core.utils.stage import add_reference_to_stage
from isaacsim.core.utils.types import ArticulationAction
from isaacsim.core.utils.viewports import set_camera_view
from isaacsim.robot_motion.motion_generation import ArticulationMotionPolicy, RmpFlow
from isaacsim.robot_motion.motion_generation.interface_config_loader import load_supported_motion_policy_config
from isaacsim.storage.native import get_assets_root_path
from isaacsim.core.cloner import Cloner
import omni
import omni.graph.core as og
import carb

from .abs_pos_control import VelCmdControllerNode
from .task_ros_bridge import TaskRosBridge, TaskState
from .global_variables import DONE_THRESH, NUM_OF_ROBOTS


class GenNavScenario:
    _start_indicator_prim_path="/World/start"
    _goal_indicator_prim_path="/World/goal"
    def __init__(self, clone_robot_num=NUM_OF_ROBOTS, 
                        chassis_cmd_vel_direct_control=False,
                        debug_info=False,
                        indicator_vis=True,
                        record_trajectory=False,
                        auto_eval=False,):
        # self._rmpflow = None
        # self._articulation_rmpflow = None

        # communication with ROS2
        self.task_ros_bridge = TaskRosBridge()
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.task_ros_bridge)
        self.executor_thread = threading.Thread(target=self.executor.spin, daemon=True)
        self.executor_thread.start()

        # robot
        self._articulation = None
        # self._target = None
        # self._script_generator = None
        self.clone_robot_num = clone_robot_num
        self.chs_controller = None
        self.chassis_cmd_vel_direct_control = chassis_cmd_vel_direct_control
        
        # metrics
        self._metric_config_path = None
        self.debug_info = debug_info
        self.indiactors = []
        self.indicator_vis = indicator_vis

        # evaluation
        self.record_trajectory = record_trajectory
        self.trajectory = []
        self.auto_eval = auto_eval
        self.task_id = "dummy_task_id"
        
        # task
        self.state = {}
        self.state["start"] = {"position":np.array([1, 0, 0.005]), 
                               "orientation": euler_angles_to_quats([0, 0, 0]), 
                               "scale": np.array([0.5, 0.5, 0.01])}
        self.state["goal"] = {"position":np.array([0, 1, 0.005]),
                              "orientation": euler_angles_to_quats([0, 0, 0]), 
                              "scale": np.array([0.5, 0.5, 0.01])}
        
        # npc
        self.agent_sim_manager = None

    # ---------------------------- UI config flags --------------------------- #
    @property
    def indicator_vis(self):
        return self._indicator_vis
    @indicator_vis.setter
    def indicator_vis(self, value):
        print(f"Setting indicator_visibility to {value}")
        self._indicator_vis = value
        for indicator in self.indiactors:
            indicator.set_visibility(value)
    
    @property
    def debug_info(self):
        return self._debug_info
    @debug_info.setter
    def debug_info(self, value):
        print(f"Setting print_state to {value}")
        self._debug_info = value

    @property
    def chassis_cmd_vel_direct_control(self):
        return self._chassis_cmd_vel_direct_control
    @chassis_cmd_vel_direct_control.setter
    def chassis_cmd_vel_direct_control(self, value):
        print(f"Setting chassis_cmd_vel_direct_control to {value}")
        self._chassis_cmd_vel_direct_control = value
        if value:
            self.chs_controller = VelCmdControllerNode(self._articulation.prim_path)
            self.chs_controller.reset(self._articulation.prim_path, None)
            self.executor.add_node(self.chs_controller)

        else:
            if self.chs_controller is not None:
                self.executor.remove_node(self.chs_controller)
                self.chs_controller.destroy_node()
                self.chs_controller = None
        # NOTE: the action_graph will still affect the robot even if it is not activated
        # just disable the steer/wheel teleop control topics 
        # (don't start the chassis_control node in gennav_sim_control ros2 package)
        # print(f"mm_robot articulation root {self._articulation.prim_path}")
        # chassis_control_action_graph = self._articulation.prim.GetParent().GetParent().GetChild("action_graph").GetChild("chassis_controller")
        # chassis_control_action_graph.SetActive(not self._chassis_abs_pos_control)

    @property
    def metrics_config_path(self):
        return self._metric_config_path
    @metrics_config_path.setter
    def metrics_config_path(self, value):
        self._metric_config_path = value
        self._metrics = self.parse_yaml(value)

    @property
    def record_trajectory(self):
        return self._record_trajectory
    @record_trajectory.setter
    def record_trajectory(self, value:bool):
        self._record_trajectory = value
        print(f"Setting record trajectory to {self._record_trajectory}")

    @property
    def auto_eval(self):
        return self._auto_eval
    @auto_eval.setter
    def auto_eval(self, value:bool):
        print(f"Setting auto_eval to {value}")
        self._auto_eval = value

    # -------------------------- Scenario lifecycle -------------------------- #
    def load_example_assets(self,
                            path_to_scene_usd=None,
                            path_to_robot_usd=None,
                            path_to_agent_config=None,
                            path_to_task_config=None,
                            clone_num_int=0):
        """Load assets onto the stage and return them so they can be registered with the
        core.World.

        This function is called from ui_builder._setup_scene()

        The position in which things are loaded is also the position to which
        they will be returned on reset.
        """

        self.path_to_scene_usd = path_to_scene_usd
        self.path_to_robot_usd = path_to_robot_usd
        self.path_to_agent_config = path_to_agent_config
        self.path_to_task_config = path_to_task_config

        # task
        self.load_task(path_to_task_config)
        self._start = VisualCylinder(
            name="start",
            prim_path=self._start_indicator_prim_path,
            position=self.state["start"]["position"],
            orientation=self.state["start"]["orientation"],
            scale=self.state["start"]["scale"],
            # radius=0.5,
            # height=0.01,
            visible=self._indicator_vis,
            color=np.array([0.0, 1.0, 0.0]),
        )

        self._goal = VisualCylinder(
            name="goal",
            prim_path=self._goal_indicator_prim_path,
            position=self.state["goal"]["position"],
            orientation=self.state["goal"]["orientation"],
            scale=self.state["goal"]["scale"],
            # radius=0.5,
            # height=0.01,
            visible=self._indicator_vis,
            color=np.array([1.0, 0.0, 0.0]),
        )
        self.indiactors = [self._start, self._goal]

        # robot
        self.source_robot_prim_path = "/robots/mm_robot"
        add_reference_to_stage(path_to_robot_usd, self.source_robot_prim_path)
        self._articulation = Robot(self.source_robot_prim_path)
        start_pos, start_rot = self._start.get_world_pose()
        start_pos[2] += 0.5
        self._articulation.set_world_pose(start_pos, start_rot)
        # self.robots = {-1:self._articulation} # -1 is the source
        self.clone_robot_num = clone_num_int

        # scene
        scene_prim_path = "/scene"
        add_reference_to_stage(path_to_scene_usd, scene_prim_path)
        self._scene = SingleXFormPrim(scene_prim_path)

        # # agent
        # agent_prim_path = "/agent"
        # add_reference_to_stage(path_to_agent_usd, agent_prim_path)
        # self._agent = SingleXFormPrim(agent_prim_path)
        
        # Return assets that were added to the stage so that they can be registered with the core.World
        return self._articulation, self._scene,  *self.indiactors

    def setup(self):
        """
        This function is called after assets have been loaded from ui_builder._setup_scenario().
        """
        # The spin is blocking, so we need to run it in a separate thread.
        # NOTE: call spin_once in update() does not work
        # chs_controller should only be created once

        # Set a camera view that looks good
        set_camera_view(eye=[7, -2, 2], target=[0, 1, 0], camera_prim_path="/OmniverseKit_Persp")
        self._characters = self.reload_agent(self.path_to_agent_config)

        self.cloner = Cloner()
        target_paths = self.cloner.generate_paths(self.source_robot_prim_path, self.clone_robot_num)
        # self.cloner.define_base_env("/robots")
        self.cloner.clone(
            source_prim_path=self.source_robot_prim_path, #self._articulation.prim_path,
            prim_paths=target_paths,
            # replicate_physics=True,
            # replicate_physics=False,
            )
        self.cloner.filter_collisions(
            physicsscene_path="/physicsScene",
            collision_root_path="/robots",
            prim_paths=target_paths+[self.source_robot_prim_path],
            global_paths=["/scene","/World"]
        )

        # Loading RMPflow can be done quickly for supported robots
        # rmp_config = load_supported_motion_policy_config("Franka", "RMPflow")

        # Initialize an RmpFlow object
        # self._rmpflow = RmpFlow(**rmp_config)

        # for obstacle in self._obstacles:
            # self._rmpflow.add_obstacle(obstacle)

        # Use the ArticulationMotionPolicy wrapper object to connect rmpflow to the Franka robot articulation.
        # self._articulation_rmpflow = ArticulationMotionPolicy(self._articulation, self._rmpflow)

        # Create a script generator to execute my_script().
        # self._script_generator = self.my_script()

    def reset(self):
        """
        This function is called when the reset button is pressed.
        In this example the core.World takes care of all necessary resetting
        by putting everything back in the position it was in when loaded.

        In more complicated scripts, e.g. scripts that modify or create USD properties
        or attributes at runtime, the user will need to implement necessary resetting
        behavior to ensure their script runs deterministically.
        """
        # Start the script over by recreating the generator.
        # self._script_generator = self.my_script()
        
        self._start.set_world_pose(self.state["start"]["position"], self.state["start"]["orientation"])
        self._start.set_local_scale(self.state["start"]["scale"])
        self._goal.set_world_pose(self.state["goal"]["position"], self.state["goal"]["orientation"])
        self._goal.set_local_scale(self.state["goal"]["scale"])
        start_pos, start_rot = self._start.get_world_pose()
        start_pos[2] += 0.5
        self._articulation.set_world_pose(start_pos, start_rot)
        self.trajectory = []
        
        target_paths = self.cloner.generate_paths(self.source_robot_prim_path, self.clone_robot_num)
        stage = omni.usd.get_context().get_stage()
        
        for idx,robot_prim_path in enumerate(target_paths):
            ns = f"mm_robot_{idx:02d}"
            ns_act_graph_prim = stage.GetPrimAtPath(f"{robot_prim_path}/mm_robot/namespace_action_graph")
            ns_act_graph_prim.GetAttribute("isaac:namespace").Set(ns)
            cam_pub_graph = {
                "pan_tilt_controller": ["head_cam_rgb", "head_cam_info", "head_cam_depth"],
                "ROS_LidarRTX": ["LaserScanPublish"],
                "hesai_lidar_pointcloud": ["DepthPclPublish","CameraInfoPublish"],
                "pub_tf_odom": ["ros2_publish_transform_tree", 
                                "ros2_publish_odometry",
                                "ros2_publish_raw_transform_tree",
                                "ros2_publish_raw_transform_tree_01"],
            }
            for graph_name, node_names in cam_pub_graph.items():
                for node_name in node_names:
                    attr_path = f"{robot_prim_path}/mm_robot/namespace_action_graph/{graph_name}/{node_name}.inputs:nodeNamespace"
                    # current_ns = og.Controller.attribute(attr_path).get()
                    print(f"Setting {attr_path} to {ns}")
                    og.Controller.attribute(attr_path).set(ns)

        self.task_ros_bridge.publish_task_state(self.task_id, TaskState.INITING)
        
    def cleanup(self):
        if self.chs_controller is not None:
            self.executor.remove_node(self.chs_controller)
        self.executor.remove_node(self.task_ros_bridge)
        
        self.executor.shutdown()

        self.task_ros_bridge.destroy_node()
        if self.chs_controller is not None:
            self.chs_controller.destroy_node()
        
        self.executor_thread.join()

    # ------------------------------------------------------------------------ #
    #                           main update function                           #
    # ------------------------------------------------------------------------ #
    def update(self, step: float):
        # return Done, if Done is True, the simulation will be 
        if self._debug_info:
            print(self._articulation.get_world_pose())
        if self._chassis_cmd_vel_direct_control:
            self.chs_controller.update(step)
        if self._record_trajectory:
            self.update_traj()
        done = self.check_done()
        if done:
            self.task_ros_bridge.publish_task_state(self.task_id, TaskState.COMPLETED)
            self.task_ros_bridge.wait_for_closed(self.task_id)
            if self._record_trajectory:
                self.save_traj()
            if self._auto_eval:
                self.next_task()
                self.reset()
                # wait for nav and vlm  to be ready 
                # self.task_ros_bridge.wait.....()
                self.task_ros_bridge.wait_for_inited(self.task_id)
                self.task_ros_bridge.publish_task_state(self.task_id, TaskState.RUNNING)
        return done

    # ----------------------------- Agent config ----------------------------- #
    def reload_agent(self, path_to_agent_config):
        """
        This function is modified from isaacsim.replicator.agent.core.simulation.
                SimulationManager.load_assets_from_config_file
        Main change: 
            The initial agent position can be set in the command file with 
            `Spawn Character_Name x y z rot`, if not speicified, the agent will 
            be spawned at random position as default.
        """
        print(f"Loading {path_to_agent_config}")
        from isaacsim.replicator.agent.core.simulation import SimulationManager, CharacterUtil, PrimPaths, NavSchema, asyncio, carb, nav


        if self.agent_sim_manager is None:
            self.agent_sim_manager = SimulationManager()
        
        # always delete all characters before loading new ones
        CharacterUtil.delete_character_prims()
        self.agent_sim_manager.load_config_file(path_to_agent_config)
        commands = self.agent_sim_manager.load_commands()

        # parse spawn commands for init pos/rot
        init_pos_rot = {}
        for command in commands:
            command = command.split("#")[0].strip() # remove comments
            if not command:
                continue
            command = command.split()
            if command[0] == "Spawn":
                init_pos_rot[command[1]] = (float(command[2]), float(command[3]), float(command[4])), float(command[5])

        def load_characters_from_config_file():
            """
            Load to enough characters by config file.
            Load default biped character when needed.
            """
            seed = self.agent_sim_manager.get_config_file_valid_value("global", "seed")
            if not seed:
                carb.log_error("Unable to load character due to invalid seed in config file.")
                return
            character_count = self.agent_sim_manager.get_config_file_valid_value("character", "num")
            if character_count is None:
                carb.log_error("Unable to load character due to invalid character count in config file.")
                return
            # Make sure skeleton and animation loaded
            # Set up agent randomizer
            agents_pos = self.agent_sim_manager._get_all_agents_positions()
            self.agent_sim_manager._character_randomizer.update_agent_positions(agents_pos)
            # Make sure all required characters exist
            stage = omni.usd.get_context().get_stage()
            parent_path = PrimPaths.characters_parent_path()
            character_pos_list = [self.agent_sim_manager._character_randomizer.get_random_position(i) for i in range(character_count)]
            for i in range(character_count):
                character_name = CharacterUtil.get_character_name_by_index(i)
                character_path = f"{parent_path}/{character_name}"
                character_prim = stage.GetPrimAtPath(character_path)
                if not character_prim.IsValid():
                    # -------------------- modified start -------------------- #
                    if character_name in init_pos_rot:
                        pos = init_pos_rot[character_name][0]
                        rot = init_pos_rot[character_name][1]
                    else:
                        pos = character_pos_list[i]
                        rot = 0
                    character_prim = self.agent_sim_manager.spawn_character_by_idx(pos, rot, i)
                    # --------------------- modified end --------------------- #
                    if not character_prim:
                        carb.log_error(f"Unable to spawn {character_name}.")
                omni.kit.commands.execute(
                    "ApplyNavMeshAPICommand", prim_path=character_path, api=NavSchema.NavMeshExcludeAPI
                )

        async def nav_mesh_callback(event):
            if event.type == nav.EVENT_TYPE_NAVMESH_UPDATED:
                await omni.kit.app.get_app().next_update_async()
                # Release event handle
                self.agent_sim_manager._nav_mesh_event_handle = None
                if self.agent_sim_manager.get_config_file_section("character"):
                    self.agent_sim_manager.setup_anim_people_command_from_config_file()
                    # -------------------- modified start -------------------- #
                    # sim.load_characters_from_config_file()
                    load_characters_from_config_file()
                    # --------------------- modified end --------------------- #
                    self.agent_sim_manager.setup_all_characters()
                # Mark complete
                self.agent_sim_manager._bus.push(SimulationManager.SET_UP_SIMULATION_DONE_EVENT)

        _inav = nav.acquire_interface()
        can_build = _inav.start_navmesh_baking()
        if not can_build:
            carb.log_error(
                "NavMesh building failed. Please check whether the stage has a valid NavmeshVolume. Will not load assets to scene."
            )
            return
        self.agent_sim_manager._nav_mesh_event_handle = _inav.get_navmesh_event_stream().create_subscription_to_pop(
            lambda e: asyncio.ensure_future(nav_mesh_callback(e))
        )

        return CharacterUtil.get_characters_in_stage()

    # ------------------------------ Task config ----------------------------- #
    """ self._start/_goal: objects in the scene (real_time, always update)
        self.state: state cache for start/goal, to fetch state after reset (update when needed)
        task_config: only used in load/save task file
    """
    def load_task(self, path_to_task_config):
        task_config = self.parse_yaml(path_to_task_config)
        self.task_id = f"{int(time.time())}-{Path(path_to_task_config).stem}-{uuid.uuid1()}"
        for tgt in ["start", "goal"]:
            for key in ["position", "orientation", "scale"]:
                if key in task_config[tgt]:
                    if key == "orientation":
                        self.state[tgt][key] = euler_angles_to_quats(task_config[tgt][key])
                        continue
                    self.state[tgt][key] = np.array(task_config[tgt][key])
 
    def save_task(self, path_to_task_config):
        import yaml
        from omni.kit.window.popup_dialog import FormDialog
        self.indicators_to_state()
        task_config = self.parse_yaml(path_to_task_config)
        def ok_handler(dialog):
            nonlocal path_to_task_config
            print(f"Form accepted: '{dialog.get_values()}'")
            task_config['taskname'] = dialog.get_value("task_name")
            task_config['command'] = dialog.get_value("command")
            task_config['description'] = dialog.get_value("description")
            task_config['start']['orientation'] = quats_to_euler_angles(self.state['start']['orientation']).tolist()
            task_config['start']['position'] = self.state['start']['position'].tolist()
            task_config['start']['scale'] = self.state['start']['scale'].tolist()
            task_config['goal']['orientation'] = quats_to_euler_angles(self.state['goal']['orientation']).tolist()
            task_config['goal']['position'] = self.state['goal']['position'].tolist()
            task_config['goal']['scale'] = self.state['goal']['scale'].tolist()
            save_as_new = dialog.get_value("save_as_new")
            dialog.hide()
            if save_as_new:
                config_root = Path(path_to_task_config).parent
                max_task_id = config_root.glob("nav_task_*.yaml")
                max_task_id = max([int(f.stem.split("_")[-1]) for f in max_task_id])
                new_task_id = max_task_id + 1
                path_to_task_config = config_root / f"nav_task_{new_task_id}.yaml"
            print(f"Saving to {path_to_task_config}")
            with open(path_to_task_config, 'w') as f:
                yaml.dump(task_config, f)
            
        def cancel_handler(dialog):
            print(f"cancel")
            dialog.hide()
        
        config_input = FormDialog(message="Please input the task name", 
                   field_defs=[FormDialog.FieldDef("task_name", "Task Name: ", omni.ui.StringField, task_config['taskname']),
                               FormDialog.FieldDef("command", "Command: ", omni.ui.StringField, task_config['command']),
                               FormDialog.FieldDef("description", "Description: ", omni.ui.StringField, task_config['description']), 
                               FormDialog.FieldDef("save_as_new", "Save as new task: ", omni.ui.CheckBox, False)], 

                   ok_handler=ok_handler,
                   cancel_handler=cancel_handler,
                   title="Save config",
        )
        config_input.show()

    def indicators_to_state(self):
        start_pose = self._start.get_world_pose()
        goal_pose = self._goal.get_world_pose()
        self.state['start']['position'] = start_pose[0]
        self.state['start']['orientation'] = start_pose[1]
        self.state['start']['scale'] = self._start.get_local_scale()
        self.state['goal']['position'] = goal_pose[0]
        self.state['goal']['orientation'] = goal_pose[1]
        self.state['goal']['scale'] = self._goal.get_local_scale()

    def task_to_indicator(self, path_to_task_config):
        self.load_task(path_to_task_config)

        self._start.set_world_pose(self.state['start']['position'], self.state['start']['orientation'])
        self._start.set_local_scale(self.state['start']['scale'])

        self._goal.set_world_pose(self.state['goal']['position'], self.state['goal']['orientation'])
        self._goal.set_local_scale(self.state['goal']['scale'])

    def next_task(self):
        """
        Load the next task from the task config file.
        The task config file should be in the same directory as the current script.
        The task config file should be named "task_config.yaml".
        """
        # Get the path to the current script
        available_task_configs = list(Path(self.path_to_task_config).parent.glob("nav_task_*.yaml"))
        # Get the path to the task config file
        task_config_files = sorted(available_task_configs, key=lambda x: int(x.stem.split("_")[-1]))
        # Get the index of the current task config file
        next_task_idx = task_config_files.index(Path(self.path_to_task_config))
        self.path_to_task_config = task_config_files[(next_task_idx + 1) % len(task_config_files)]
        print(f"Loading next task config: {self.path_to_task_config.stem}")
        self.task_to_indicator(self.path_to_task_config)

    # ----------------------------- task running ----------------------------- #
    def update_traj(self):
        self.trajectory.append(np.hstack(self._articulation.get_world_pose()))

    def save_traj(self):
        timestamp = datetime.now().strftime("%m%d-%H%M%S")
        file_path = Path(__file__).parent.parent.parent.parent / "data" / "trajectory" / f"trajectory_{timestamp}.npy"
        os.makedirs(file_path.parent, exist_ok=True)
        np.save(file_path, np.array(self.trajectory))
        self.trajectory = []

    def check_done(self):
        """
        Check if the robot has reached the goal.
        """
        if not self._goal.prim.IsValid():
            self._goal = VisualCylinder("/World/goal")
        robot_pos, robot_quad = self._articulation.get_world_pose()
        goal_pos, goal_quad = self._goal.get_world_pose()
        goal_scale = self._goal.get_local_scale()

        # not at the same floor (z axis)
        if abs(robot_pos[2] - goal_pos[2])>1:
            return False
        # robot_2d_pose = np.array([robot_pos[0], robot_pos[1], quats_to_euler_angles(robot_quad)[2]])
        # goal_2d_pose = np.array([goal_pos[0], goal_pos[1], quats_to_euler_angles(goal_quad)[2]])
        xy_dist = np.linalg.norm(robot_pos - goal_pos) - abs(goal_scale[0] / 2)
        theta_dist = np.arccos(
                    np.clip(
                    abs((robot_quad/np.linalg.norm(robot_quad))@(goal_quad/np.linalg.norm(goal_quad)))
                    ,0,1
                    ))
        nav_score = max(xy_dist,0) #+abs(theta_dist)

        # Check if the robot is close enough to the goal
        return nav_score < DONE_THRESH


    # ---------------------------- Help functions ---------------------------- #
    def parse_yaml(self, path_to_yaml):
        import os
        if not os.path.exists(path_to_yaml):
            carb.log_error(f"YAML file {path_to_yaml} does not exist.")
            return None
        import yaml
        with open(path_to_yaml, 'r') as f:
            yaml_data = yaml.safe_load(f)
        return yaml_data
    