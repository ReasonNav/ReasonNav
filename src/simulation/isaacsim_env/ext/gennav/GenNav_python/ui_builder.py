# Copyright (c) 2022-2024, NVIDIA CORPORATION. All rights reserved.
#
# NVIDIA CORPORATION and its licensors retain all intellectual property
# and proprietary rights in and to this software, related documentation
# and any modifications thereto. Any use, reproduction, disclosure or
# distribution of this software and related documentation without an express
# license agreement from NVIDIA CORPORATION is strictly prohibited.
#

import omni.timeline
import omni.ui as ui
from isaacsim.core.api.world import World
from isaacsim.core.prims import SingleXFormPrim
from isaacsim.core.utils.stage import create_new_stage, get_current_stage
from isaacsim.examples.extension.core_connectors import LoadButton, ResetButton
from isaacsim.gui.components.element_wrappers import CollapsableFrame, StateButton, TextBlock, DropDown
from isaacsim.gui.components.ui_utils import btn_builder, get_style, setup_ui_headers, str_builder, cb_builder, dropdown_builder, int_builder
from omni.usd import StageEventType
from pxr import Sdf, UsdLux

from .scenario import GenNavScenario
from .global_variables import AVAILABLE_SCENE, PHYSICS_DT, RENDERING_DT, NUM_OF_ROBOTS

import os
from pathlib import Path

class UIBuilder:
    def __init__(self):
        # Frames are sub-windows that can contain multiple UI elements
        self.frames = []
        # UI elements created using a UIElementWrapper instance
        self.wrapped_ui_elements = []

        # Get access to the timeline to control stop/pause/play programmatically
        self._timeline = omni.timeline.get_timeline_interface()

        # self._scenario = None
        # Run initialization for the provided example
        self._on_init()

    ###################################################################################
    #           The Functions Below Are Called Automatically By extension.py
    ###################################################################################

    def on_menu_callback(self):
        """Callback for when the UI is opened from the toolbar.
        This is called directly after build_ui().
        """
        pass

    def on_timeline_event(self, event):
        """Callback for Timeline events (Play, Pause, Stop)

        Args:
            event (omni.timeline.TimelineEventType): Event Type
        """
        if event.type == int(omni.timeline.TimelineEventType.STOP):
            # When the user hits the stop button through the UI, they will inevitably discover edge cases where things break
            # For complete robustness, the user should resolve those edge cases here
            # In general, for extensions based off this template, there is no value to having the user click the play/stop
            # button instead of using the Load/Reset/Run buttons provided.
            self._scenario_state_btn.reset()
            self._scenario_state_btn.enabled = False

    def on_physics_step(self, step: float):
        """Callback for Physics Step.
        Physics steps only occur when the timeline is playing

        Args:
            step (float): Size of physics step
        """
        pass

    def on_stage_event(self, event):
        """Callback for Stage Events

        Args:
            event (omni.usd.StageEventType): Event Type
        """
        if event.type == int(StageEventType.OPENED):
            # If the user opens a new stage, the extension should completely reset
            self._reset_extension()

    def cleanup(self):
        """
        Called when the stage is closed or the extension is hot reloaded.
        Perform any necessary cleanup such as removing active callback functions
        Buttons imported from isaacsim.gui.components.element_wrappers implement a cleanup function that should be called
        """
        self._scenario.cleanup()
        for ui_elem in self.wrapped_ui_elements:
            ui_elem.cleanup()

    def _reset_extension(self):
        """This is called when the user opens a new stage from self.on_stage_event().
        All state should be reset.
        """
        self._on_init()
        self._reset_ui()

    def _reset_ui(self):
        self._scenario_state_btn.reset()
        self._scenario_state_btn.enabled = False
        self._reset_btn.enabled = False

    # ------------------------------------------------------------------------ #
    #                                UI builder                                #
    # ------------------------------------------------------------------------ #
    def build_ui(self):
        """
        Build a custom UI tool to run your extension.
        This function will be called any time the UI window is closed and reopened.
        """
        self.build_hints_frame()
        self.build_render_frame()
        self.build_metric_frame()
        self.build_scene_frame()
        self.build_run_scenario_frame()

    def build_hints_frame(self):
        hints_frame = CollapsableFrame("Hints", collapsed=True)
        with hints_frame:
            with ui.VStack(style=get_style(), spacing=5, height=0):
                self._hints_field = TextBlock(
                    label="Usage Hint",
                    text="1. Set path of scene, robot, agent and task config\n"
                         "2. Click 'Load' to setup the simulation.\n"
                         "3. Click 'Reset' to perpare for running.\n"
                         "4. Click 'Run' to start simulation.\n"
                         "5. Always 'Reset' before 'Run'\n"
                         "6. Avoid re-open the extension window, value will be lost.\n",
                    num_lines=6,
                    tooltip="Usage hint for Gennav extension",
                    # include_copy_button=True,
                )
        return hints_frame

    def build_render_frame(self):
        render_frame = CollapsableFrame("Render Controls", collapsed=False)
        with render_frame:
            with ui.VStack(style=get_style(), spacing=5, height=0):
                dict = {
                    "label": "Auto Exposure",
                    "type": "checkbox",
                    "default_val": True,
                    "tooltip": "set auto exposure for post render processing",
                    "on_clicked_fn":self._auto_exp
                }
                self._auto_exp_cb = cb_builder(**dict)
        return render_frame

    def build_metric_frame(self):
        metric_frame = CollapsableFrame("Metric", collapsed=False)
        with metric_frame:
            with ui.VStack(style=get_style(), spacing=5, height=0):
                dict = {
                    "label": "Metric Filepath",
                    "type": "stringfield",
                    "default_val": f"{self.default_assets_root}/{AVAILABLE_SCENE[0]}/config/metrics.yaml",
                    "tooltip": "The metric file path",
                    "use_folder_picker": True,
                }
                self._path_to_metrics = str_builder(**dict)

                dict = {
                    "label": "Print Debug Info",
                    "type": "checkbox",
                    "default_val": self._scenario.debug_info,
                    "tooltip": "print debug information",
                    "on_clicked_fn":self._set_debug_info
                }
                self._debug_info_cb = cb_builder(**dict)

                dict = {
                    "label": "Auto Eval",
                    "type": "checkbox",
                    "default_val": self._scenario.auto_eval,
                    "tooltip": "automatically evaluate the next task if current done or timeout",
                    "on_clicked_fn":self._set_auto_eval
                }
                self._auto_eval_cb = cb_builder(**dict)

                dict = {
                    "label": "Show Start/End",
                    "type": "checkbox",
                    "default_val": self._scenario.indicator_vis,
                    "tooltip": "show the indicator of start and end point",
                    "on_clicked_fn":self._set_indicator_visibility
                }
                self._indicator_visibility_cb = cb_builder(**dict)

                dict = {
                    "label": "Record Trajectory",
                    "type": "checkbox",
                    "default_val": self._scenario.record_trajectory,
                    "tooltip": "Record Trajectory",
                    "on_clicked_fn":self._set_record_trajectory
                }
                self._record_traj_cb = cb_builder(**dict)
                # dict = {
                #     "label": "Publish Metric",
                #     "type": "checkbox",
                #     "default_val": self._scenario.pub_metric,
                #     "tooltip": "publish metric topic",
                #     "on_clicked_fn":self._set_pub_metric
                # }
                # self._pub_metric_cb = cb_builder(**dict)

    def build_scene_frame(self):


        agent_control_frame = CollapsableFrame("Agent Controls", collapsed=False)
        with agent_control_frame:
            with ui.VStack(style=get_style(), spacing=5, height=0):
                self._path_to_agent_config = str_builder(
                    label="Agent Filepath",
                    type="stringfield",
                    default_val=f"{self.default_assets_root}/{AVAILABLE_SCENE[0]}/config/agent_config.yaml",
                    tooltip="The agent config filepath",
                    use_folder_picker=True
                )
                self._reload_agent_btn = btn_builder(
                    label="Reload Agent",
                    type="button",
                    text="RELOAD AGENT",
                    tooltip="Load the agent config file",
                    on_clicked_fn=self._reload_agent
                )

        task_control_frame = CollapsableFrame("Task Controls", collapsed=False)
        with task_control_frame:
            with ui.VStack(style=get_style(), spacing=5, height=0):
                self._task_dropdown = DropDown(
                    "Nav Task",
                    tooltip=" Select navigation task",
                    populate_fn=lambda: self._available_nav_tasks,
                    on_selection_fn=self._select_nav_task,
                )
                self.wrapped_ui_elements.append(self._task_dropdown)
                self._path_to_task_config = str_builder(
                    label="Nav Task Filepath",
                    type="stringfield",
                    default_val=f"{self.default_assets_root}/{AVAILABLE_SCENE[0]}/config/nav_task_0.yaml",
                    tooltip="The navigation task filepath",
                    use_folder_picker=True
                )
                self._save_task_btn = btn_builder(
                    label="Save Task",
                    type="button",
                    text="SAVE TASK",
                    tooltip="Save current start/goal to the task config file",
                    on_clicked_fn=self._save_task
                )
                self._reload_task_btn = btn_builder(
                    label="Reload Task",
                    type="button",
                    text="RELOAD TASK",
                    tooltip="Reload the task config file",
                    on_clicked_fn=self._reload_task
                )


        scene_control_frame = CollapsableFrame("Scene Controls", collapsed=False)
        with scene_control_frame:
            with ui.VStack(style=get_style(), spacing=5, height=0):
                # robot
                self._path_to_robot_usd = str_builder(
                    label="Robot Filepath",
                    type="stringfield",
                    default_val=f"{self.default_assets_root}/mm_robot_simple/mm_robot.usdc",
                    tooltip="The robot usd file path",
                    use_folder_picker=True
                )

                self.clone_num_int = int_builder(
                    label="Clone Robot Num",
                    type="intfield",
                    default_val=self._scenario.clone_robot_num if self._scenario is not None else NUM_OF_ROBOTS,
                    tooltip="The number of cloned robot, default is 0",
                    min=0
                )

                # scene
                self._scene_dropdown = DropDown(
                    "Scene",
                    tooltip=" Select scene",
                    populate_fn=lambda: self._available_scene,
                    on_selection_fn=self._select_scene,
                )
                self.wrapped_ui_elements.append(self._scene_dropdown)
                self._path_to_scene_usd = str_builder(
                    label="Scene Filepath",
                    type="stringfield",
                    default_val=f"{self.default_assets_root}/{AVAILABLE_SCENE[0]}/{AVAILABLE_SCENE[0]}_env.usd",
                    tooltip="The scene usd file path",
                    use_folder_picker=True
                )

                # scene control
                self._load_scene_btn = LoadButton(
                    "Load Scene",
                    "LOAD",
                    setup_scene_fn=self._setup_scene,
                    setup_post_load_fn=self._setup_scenario
                )
                self._load_scene_btn.set_world_settings(physics_dt=PHYSICS_DT, 
                                                        # rendering_dt=RENDERING_DT
                                                        )
                self.wrapped_ui_elements.append(self._load_scene_btn)

                self._reset_btn = ResetButton(
                    "Reset Scene",
                    "RESET",
                    pre_reset_fn=self._on_pre_reset_btn,
                    post_reset_fn=self._on_post_reset_btn
                )
                self._reset_btn.enabled = False
                self.wrapped_ui_elements.append(self._reset_btn)

        # dropdown repopulate
        self._scene_dropdown.repopulate()  # This does not happen automatically, and it triggers the on_selection_fn
        self._task_dropdown.repopulate()  # This does not happen automatically, and it triggers the on_selection_fn
    
    def build_run_scenario_frame(self):
        run_scenario_frame = CollapsableFrame("Run Scenario", collapsed=False)
        with run_scenario_frame:
            with ui.VStack(style=get_style(), spacing=5, height=0):
                dict = {
                    "label": "cmd_vel direct control",
                    "type": "checkbox",
                    "default_val": self._scenario.chassis_cmd_vel_direct_control,
                    "tooltip": "Enable cmd_vel topic control velocity of articulation root. "
                                "This is conflict with steering_wheel control topic /forward_position_controller/* . "
                                "You may need to disable the ranger_mini_controller.py node in gennav_sim_control",
                    "on_clicked_fn":self._set_cmd_val_direct_control
                }
                self._cmd_ctrl_cb = cb_builder(**dict)

                self._scenario_state_btn = StateButton(
                    label="Run Scenario",
                    a_text="RUN",
                    b_text="STOP",
                    tooltip="Run or stop the scenario",
                    on_a_click_fn=self._on_run_scenario_a_text,
                    on_b_click_fn=self._on_run_scenario_b_text,
                    physics_callback_fn=self._update_scenario)
                self._scenario_state_btn.enabled = False



    # ------------------------------------------------------------------------ #
    #                               ui functions                               #
    # ------------------------------------------------------------------------ #
    def _on_init(self):
        self._articulation = None
        self._cuboid = None
        self._auto_exp(True)
        if hasattr(self, "_scenario") and self._scenario is not None:
            # click load button and create a new stage
            self._scenario = GenNavScenario(
                clone_robot_num=self.clone_num_int.as_int,
                chassis_cmd_vel_direct_control=self._cmd_ctrl_cb.get_value_as_bool(),
                debug_info=self._debug_info_cb.get_value_as_bool(),
                auto_eval=self._auto_eval_cb.get_value_as_bool(),
                indicator_vis=self._indicator_visibility_cb.get_value_as_bool(),
                record_trajectory=self._record_traj_cb.get_value_as_bool(),
            )
        else:
            # first time load, after UIBuilder.__init__() is called
            self._scenario = GenNavScenario()
        self.default_assets_root = Path(__file__).parent.parent.parent.parent
        self._available_scene = AVAILABLE_SCENE
        self._available_nav_tasks=[]

    # def _add_light_to_stage(self):
    #     """
    #     A new stage does not have a light by default.  This function creates a spherical light
    #     """
    #     sphereLight = UsdLux.SphereLight.Define(get_current_stage(), Sdf.Path("/World/SphereLight"))
    #     sphereLight.CreateRadiusAttr(2)
    #     sphereLight.CreateIntensityAttr(100000)
    #     SingleXFormPrim(str(sphereLight.GetPath())).set_world_pose([6.5, 0, 12])

    def _setup_scene(self):
        """
        This function is attached to the Load Button as the setup_scene_fn callback.
        On pressing the Load Button, a new instance of World() is created and then this function is called.
        The user should now load their assets onto the stage and add them to the World Scene.
        """
        self._timeline.stop()
        create_new_stage()
        # self._add_light_to_stage()

        loaded_objects = self._scenario.load_example_assets(
            self._path_to_scene_usd.as_string,
            self._path_to_robot_usd.as_string,
            self._path_to_agent_config.as_string,
            self._path_to_task_config.as_string,
            self.clone_num_int.as_int,
        )

        # Add user-loaded objects to the World
        world = World.instance()
        for loaded_object in loaded_objects:
            world.scene.add(loaded_object)

    def _setup_scenario(self):
        """
        This function is attached to the Load Button as the setup_post_load_fn callback.
        The user may assume that their assets have been loaded by their setup_scene_fn callback, that
        their objects are properly initialized, and that the timeline is paused on timestep 0.
        """
        self._timeline.stop()
        self._scenario.setup()
        # self._timeline.pause()

        # UI management
        self._scenario_state_btn.reset()
        self._scenario_state_btn.enabled = True
        self._reset_btn.enabled = True

    def _on_pre_reset_btn(self):
        self._scenario.indicators_to_state()
        self._debug_info_cb.set_value(self._scenario.debug_info)

    def _on_post_reset_btn(self):
        """
        This function is attached to the Reset Button as the post_reset_fn callback.
        The user may assume that their objects are properly initialized, and that the timeline is paused on timestep 0.

        They may also assume that objects that were added to the World.Scene have been moved to their default positions.
        I.e. the cube prim will move back to the position it was in when it was created in self._setup_scene().
        """
        self._scenario.reset()

        # # UI management
        self._scenario_state_btn.reset()
        self._scenario_state_btn.enabled = True

        # self._timeline.pause()

    def _update_scenario(self, step: float):
        """This function is attached to the Run Scenario StateButton.
        This function was passed in as the physics_callback_fn argument.
        This means that when the a_text "RUN" is pressed, a subscription is made to call this function on every physics step.
        When the b_text "STOP" is pressed, the physics callback is removed.

        This function will repeatedly advance the script in scenario.py until it is finished.

        Args:
            step (float): The dt of the current physics step
        """
        done = self._scenario.update(step)
        if done and not self._scenario.auto_eval:
            self._scenario_state_btn.enabled = False
            self._timeline.stop()
            # require reset

    def _on_run_scenario_a_text(self):
        """
        This function is attached to the Run Scenario StateButton.
        This function was passed in as the on_a_click_fn argument.
        It is called when the StateButton is clicked while saying a_text "RUN".

        This function simply plays the timeline, which means that physics steps will start happening.  After the world is loaded or reset,
        the timeline is paused, which means that no physics steps will occur until the user makes it play either programmatically or
        through the left-hand UI toolbar.
        """
        self._scenario.metrics_config_path = self._path_to_metrics.as_string
        self._timeline.play()

    def _on_run_scenario_b_text(self):
        """
        This function is attached to the Run Scenario StateButton.
        This function was passed in as the on_b_click_fn argument.
        It is called when the StateButton is clicked while saying a_text "STOP"

        Pausing the timeline on b_text is not strictly necessary for this example to run.
        Clicking "STOP" will cancel the physics subscription that updates the scenario, which means that
        the robot will stop getting new commands and the cube will stop updating without needing to
        pause at all.  The reason that the timeline is paused here is to prevent the robot being carried
        forward by momentum for a few frames after the physics subscription is canceled.  Pausing here makes
        this example prettier, but if curious, the user should observe what happens when this line is removed.
        """
        self._timeline.pause()

    def _auto_exp(self,enable):
        import carb
        carb.settings.acquire_settings_interface().set_bool("/rtx/post/histogram/enabled", enable)
        carb.settings.acquire_settings_interface().set_bool("/rtx/post/histogram/useExposureClamping", not enable)

    def _reload_agent(self):
        if self._timeline.is_playing():
            self._timeline.stop()
        self._scenario.reload_agent(self._path_to_agent_config.as_string)

    def _set_debug_info(self, value):
        self._scenario.debug_info = value

    def _set_cmd_val_direct_control(self, value):
        # Avoid re-load the scene when an ros node is running
        # NOTE: if other buttons will also create a new ros node, use a variable to check ros clean
        self._load_scene_btn.enabled = not value
        self._scenario.chassis_cmd_vel_direct_control = value

    def _set_indicator_visibility(self, value):
        self._scenario.indicator_vis = value

    def _set_record_trajectory(self, value):
        self._scenario.record_trajectory = value

    def _set_auto_eval(self, value):
        self._scenario.auto_eval = value

    def _select_scene(self, value):
        # print(f"Selected scene: {value}")
        self.scene_folder = Path(self.default_assets_root) / value
        self._path_to_scene_usd.set_value(str(self.scene_folder / f"{value}_env.usd"))
        self._path_to_agent_config.set_value(str(self.scene_folder / "config/agent_config.yaml"))
        self._available_nav_tasks = [f.name for f in (self.scene_folder / "config").glob("nav_task_*.yaml")]
        self._path_to_task_config.set_value(str(self.scene_folder / "config/nav_task_0.yaml"))
        self._path_to_metrics.set_value(str(self.scene_folder / "config/metrics.yaml"))
        self._task_dropdown.repopulate()

    def _select_nav_task(self, value):
        self._path_to_task_config.set_value(str(self.scene_folder / "config" / value))

    def _reload_task(self):
        self._scenario.task_to_indicator(self._path_to_task_config.as_string)

    def _save_task(self):
        self._scenario.save_task(self._path_to_task_config.as_string)
        # update the task dropdown, incase the user added a new task
        self._available_nav_tasks = [f.name for f in (self.scene_folder / "config").glob("nav_task_*.yaml")]
        self._task_dropdown.repopulate()