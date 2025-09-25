import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from rclpy.duration import Duration
import subprocess
import signal
import os
import time
import psutil
import datetime

# Enum class copied from task_ros_bridge.py, must be aligned
from enum import Enum
class TaskState(Enum):
    INITING = 0
    INITED = 1
    RUNNING = 2
    COMPLETED = 3
    CLOSED = 4
    FAILED = -1

class ProcessManager:
    """Helper class to manage processes"""

    def __init__(self, logger):
        self.logger = logger
        
    def launch_process(self, cmd, log_path=None):
        """Launch a process and return its object and PID"""
        self.logger.info(f"Launching command: {cmd}")
        
        # Create log file if path provided, otherwise redirect to /dev/null
        if log_path:
            logfile = open(log_path, "w")
        else:
            logfile = open(os.devnull, "w")
            
        # Launch the process
        process = subprocess.Popen(
            cmd.split(), 
            stdout=logfile,
            stderr=logfile,
            text=True,
            bufsize=1
        )
        
        # Record the process ID
        pid = process.pid
        self.logger.info(f"Launched process with PID: {pid}")
        
        return process, pid
        
    def terminate_process(self, process, pid, name="Process", timeout=20):
        """Terminate a process with escalating signals"""
        if process is None or pid is None:
            self.logger.warn(f"{name} process not found or already terminated")
            return True
            
        # First try SIGINT (Ctrl+C equivalent)
        self.logger.info(f"Sending SIGINT to {name} with PID: {pid}")
        process.send_signal(signal.SIGINT)
        
        # Wait with a timeout
        try:
            process.wait(timeout=timeout/2)
            self.logger.info(f"{name} with PID {pid} terminated gracefully")
            return True
        except subprocess.TimeoutExpired:
            self.logger.warn(f"{name} with PID {pid} didn't terminate with SIGINT, sending SIGTERM")
            
            # Try SIGTERM next
            process.send_signal(signal.SIGTERM)
            try:
                process.wait(timeout=timeout/4)
                self.logger.info(f"{name} with PID {pid} terminated with SIGTERM")
                return True
            except subprocess.TimeoutExpired:
                # Finally resort to SIGKILL
                self.logger.warn(f"{name} with PID {pid} resisting SIGTERM, sending SIGKILL")
                process.kill()  # This is equivalent to SIGKILL
                
                try:
                    process.wait(timeout=timeout/4)
                    self.logger.info(f"{name} with PID {pid} killed with SIGKILL")
                    return True
                except subprocess.TimeoutExpired:
                    self.logger.error(f"Failed to kill {name} process with PID {pid}!")
                    
                    # As a last resort, use the system kill
                    self.logger.warn(f"Using pkill ros as last resort")
                    os.system(f"pkill ros")
                    time.sleep(1)
                    
                    # Check if process still exists
                    if psutil.pid_exists(pid):
                        self.logger.error(f"{name} process with PID {pid} still exists after pkill ros")
                        return False
                    else:
                        self.logger.info(f"{name} process with PID {pid} successfully terminated")
                        return True
    
    def kill_child_processes(self, parent_pid, name="Parent"):
        """Kill all child processes spawned by the parent process"""
        try:
            parent = psutil.Process(parent_pid)
            children = parent.children(recursive=True)
            
            for child in children:
                self.logger.info(f"Killing child process of {name} with PID: {child.pid}")
                child.kill()
                
            # Wait for all children to be gone
            _, alive = psutil.wait_procs(children, timeout=3)
            for child in alive:
                self.logger.warn(f"Child {child.pid} still alive, sending SIGKILL")
                os.system(f"sudo kill {child.pid}")
                
        except psutil.NoSuchProcess:
            self.logger.info(f"{name} process with PID {parent_pid} no longer exists")
        except Exception as e:
            self.logger.error(f"Error killing child processes of {name}: {e}")


class TaskManager(Node):
    def __init__(self):
        super().__init__('task_manager')
        self.task_state_sub = self.create_subscription(
            String,
            'task_state',
            self.task_state_callback,
            10
        )
        self.task_state_pub = self.create_publisher(
            String,
            'task_state',
            10
        )
        
        # Dictionary to track all task processes
        self.tasks = {} # {task_id: {"state": str, "processes": {}}
        
        # Process manager helper
        self.process_manager = ProcessManager(self.get_logger())
        
        # Directory structure
        self.workspace_dir = "/home/user/colcon_ws"
        self.log_dir = f"{self.workspace_dir}/logs"
        self.rosbag_dir = f"{self.workspace_dir}/bags"
        
        # Create directories
        os.makedirs(self.log_dir, exist_ok=True)
        os.makedirs(self.rosbag_dir, exist_ok=True)
        
        # Setup log handler for capturing ROS2 logs
        self.setup_log_handler()

    def setup_log_handler(self):
        """Set up a log handler to capture ROS2 logs"""
        # For this, we'll use ros2 run to redirect logger output to a file
        # This will be done when starting rosbag recording

    def task_state_callback(self, msg):
        data = msg.data
        if data.startswith("task_state:"):
            task_id, task_state = data.split(";")
            task_id = task_id.split(":")[1].strip()
            task_state = task_state.strip().lower()
            
            # Initialize task if not exists
            if task_id not in self.tasks:
                self.tasks[task_id] = {
                    "state": None, 
                    "processes": {
                        "nav2": {"process": None, "pid": None},
                        "vlm_nav": {"process": None, "pid": None},
                        "npc_chat": {"process": None, "pid": None},
                        "rosbag": {"process": None, "pid": None},
                        "logger": {"process": None, "pid": None}
                    }
                }
            
            self.tasks[task_id]["state"] = task_state
            self.get_logger().info(f"{task_id} | state: {task_state}")

            if not task_state.upper() in TaskState.__members__:
                self.get_logger().error(f"{task_id} | Invalid task state: {task_state}")
                return
            
            # finished
            if task_state == TaskState.COMPLETED.name.lower() or task_state == TaskState.FAILED.name.lower():
                self.stop_all_processes(task_id)
                self.tasks[task_id]["state"] = TaskState.CLOSED.name.lower()
                msg = String()
                msg.data = f"task_state: {task_id}; {TaskState.CLOSED.name.lower()}"
                self.task_state_pub.publish(msg)
                self.get_logger().info(f"{task_id} | All processes stopped.")
            
            # initing
            elif task_state == TaskState.INITING.name.lower():
                self.launch_all_processes(task_id)
                msg = String()
                msg.data = f"task_state: {task_id}; {TaskState.INITED.name.lower()}"
                self.task_state_pub.publish(msg)
                self.tasks[task_id]["state"] = TaskState.INITED.name.lower()

            # inited, running
            elif task_state == TaskState.RUNNING.name.lower():
                # Start rosbag recording when task is running
                self.start_rosbag_recording(task_id)
        return
    
    def launch_all_processes(self, task_id):
        """Launch all required processes for the task with proper sequencing"""
        # start ros
        self.get_logger().warn(f"ros2 daemon start")
        os.system(f"ros2 daemon start")
        self.get_clock().sleep_for(Duration(seconds=5))
        
        # First launch Nav2 and wait for it to initialize
        self.prepare_nav2(task_id)
        self.get_clock().sleep_for(Duration(seconds=5))  # Give Nav2 time to start up
        
        # Then launch VLM Nav and wait for it
        self.prepare_vlm_nav(task_id)
        self.get_clock().sleep_for(Duration(seconds=3))  # Give VLM Nav time to start
        
        # Finally launch NPC Chat
        self.prepare_npc_chat(task_id)
        
        # Start logger capture
        self.start_logger_capture(task_id)
        
        # Check if all processes started successfully
        self.check_process_status(task_id)
    
    def check_process_status(self, task_id):
        """Check if all processes are running and log any issues"""
        processes = self.tasks[task_id]["processes"]
        all_good = True
        
        for proc_name, proc_data in processes.items():
            if proc_name == "rosbag":  # Skip rosbag check as it starts only when task is in RUNNING state
                continue
                
            if proc_data["process"] is None or proc_data["pid"] is None:
                self.get_logger().error(f"{task_id} | {proc_name} not initialized!")
                all_good = False
            else:
                # Check if process is actually running
                if proc_data["process"].poll() is not None:
                    self.get_logger().error(f"{task_id} | {proc_name} started but exited with code {proc_data['process'].poll()}")
                    all_good = False
                else:
                    self.get_logger().info(f"{task_id} | {proc_name} running with PID {proc_data['pid']}")
        
        return all_good
    
    def stop_all_processes(self, task_id):
        """Stop all processes for the task"""
        # First stop rosbag recording to ensure data is saved
        self.stop_rosbag_recording(task_id)
        
        # Then stop logger capture
        self.stop_logger_capture(task_id)
        
        # Finally stop all the ROS nodes
        self.stop_npc_chat(task_id)
        self.stop_vlm_nav(task_id)
        self.stop_nav2(task_id)

        # stop ros
        self.get_logger().warn(f"ros2 daemon stop")
        os.system(f"ros2 daemon stop")
        
        # Give a little time for everything to clean up
        self.get_clock().sleep_for(Duration(seconds=5))
    
    def prepare_nav2(self, task_id):
        """Prepare Nav2 by launching the nav_isaacsim.launch.py file"""
        self.get_logger().info(f"{task_id} | Launching Nav2")
        
        log_path = f"{self.log_dir}/{task_id}_nav2.log"
        cmd = "ros2 launch mm_bringup nav_isaacsim_3d.launch.py"
        
        process, pid = self.process_manager.launch_process(cmd, log_path)
        
        self.tasks[task_id]["processes"]["nav2"]["process"] = process
        self.tasks[task_id]["processes"]["nav2"]["pid"] = pid
    
    def prepare_vlm_nav(self, task_id):
        """Launch VLM Nav process"""
        self.get_logger().info(f"{task_id} | Launching VLM Nav")
        
        log_path = f"{self.log_dir}/{task_id}_vlm_nav.log"
        cmd = "ros2 launch mm_dev vlm_nav.launch.py"
        
        process, pid = self.process_manager.launch_process(cmd, log_path)
        
        self.tasks[task_id]["processes"]["vlm_nav"]["process"] = process
        self.tasks[task_id]["processes"]["vlm_nav"]["pid"] = pid
    
    def prepare_npc_chat(self, task_id):
        """Launch NPC Chat process with proper error handling"""
        self.get_logger().info(f"{task_id} | Launching NPC Chat")
        
        # Check if Nav2 and VLM Nav are running first
        if (self.tasks[task_id]["processes"]["nav2"]["process"] is None or
            self.tasks[task_id]["processes"]["vlm_nav"]["process"] is None):
            self.get_logger().error(f"{task_id} | Cannot start NPC Chat because Nav2 or VLM Nav is not running")
            return
        
        log_path = f"{self.log_dir}/{task_id}_npc_chat.log"
        
        # Add any required parameters or namespaces
        cmd = "ros2 launch gennav_sim_control npc_chat.launch.py"
        
        try:
            process, pid = self.process_manager.launch_process(cmd, log_path)
            
            # Check if process started successfully
            if process.poll() is not None:
                self.get_logger().error(f"{task_id} | NPC Chat failed to start! Exit code: {process.poll()}")
                # Check log file for errors
                if os.path.exists(log_path):
                    with open(log_path, 'r') as f:
                        last_lines = ''.join(f.readlines()[-20:])  # Get last 20 lines
                        self.get_logger().error(f"NPC Chat error log: {last_lines}")
                return
            
            self.tasks[task_id]["processes"]["npc_chat"]["process"] = process
            self.tasks[task_id]["processes"]["npc_chat"]["pid"] = pid
            
            # Wait a moment to ensure process is stable
            time.sleep(1)
            
            # Check again if still running
            if process.poll() is not None:
                self.get_logger().error(f"{task_id} | NPC Chat started but immediately crashed! Exit code: {process.poll()}")
                # Check log file for errors
                if os.path.exists(log_path):
                    with open(log_path, 'r') as f:
                        last_lines = ''.join(f.readlines()[-20:])  # Get last 20 lines
                        self.get_logger().error(f"NPC Chat error log: {last_lines}")
            else:
                self.get_logger().info(f"{task_id} | NPC Chat started successfully")
                
        except Exception as e:
            self.get_logger().error(f"{task_id} | Error launching NPC Chat: {str(e)}")
    
    def start_logger_capture(self, task_id):
        """Start capturing ROS2 logs to a file"""
        self.get_logger().info(f"{task_id} | Starting ROS2 logger capture")
        
        # Create log file path
        log_file = f"{self.log_dir}/{task_id}_ros_logs.log"
        
        # Use ros2 run logger to capture all logs
        cmd = f"ros2 run rcl_logging_interface logger --log-level info --output-file {log_file}"
        
        try:
            process, pid = self.process_manager.launch_process(cmd)
            
            self.tasks[task_id]["processes"]["logger"]["process"] = process
            self.tasks[task_id]["processes"]["logger"]["pid"] = pid
            
            self.get_logger().info(f"{task_id} | Logger capture started, saving to {log_file}")
        except Exception as e:
            self.get_logger().error(f"{task_id} | Error starting logger capture: {str(e)}")
    
    def stop_logger_capture(self, task_id):
        """Stop the ROS2 logger capture process"""
        if task_id in self.tasks:
            process = self.tasks[task_id]["processes"]["logger"]["process"]
            pid = self.tasks[task_id]["processes"]["logger"]["pid"]
            
            if self.process_manager.terminate_process(process, pid, "Logger Capture", timeout=5):
                self.tasks[task_id]["processes"]["logger"]["process"] = None
                self.tasks[task_id]["processes"]["logger"]["pid"] = None
    
    def start_rosbag_recording(self, task_id):
        """Start recording a rosbag with specific topics"""
        self.get_logger().info(f"{task_id} | Starting rosbag recording")
        
        # Get current timestamp for the bag name
        timestamp = datetime.datetime.now().strftime("%Y-%m-%d-%H-%M-%S")
        bag_path = f"{self.rosbag_dir}/{task_id}_{timestamp}"
        
        # Create the ros2 bag record command with the specified topics
        cmd = f"ros2 bag record -o {bag_path} /frontier_image /tf"
        
        try:
            process, pid = self.process_manager.launch_process(cmd)
            
            self.tasks[task_id]["processes"]["rosbag"]["process"] = process
            self.tasks[task_id]["processes"]["rosbag"]["pid"] = pid
            
            self.get_logger().info(f"{task_id} | Rosbag recording started, saving to {bag_path}")
        except Exception as e:
            self.get_logger().error(f"{task_id} | Error starting rosbag recording: {str(e)}")
    
    def stop_rosbag_recording(self, task_id):
        """Stop the rosbag recording process"""
        if task_id in self.tasks:
            process = self.tasks[task_id]["processes"]["rosbag"]["process"]
            pid = self.tasks[task_id]["processes"]["rosbag"]["pid"]
            
            if process is not None and pid is not None:
                self.get_logger().info(f"{task_id} | Stopping rosbag recording")
                
                # Rosbag needs a gentle SIGINT to properly close the bag file
                if self.process_manager.terminate_process(process, pid, "Rosbag Recording", timeout=10):
                    self.tasks[task_id]["processes"]["rosbag"]["process"] = None
                    self.tasks[task_id]["processes"]["rosbag"]["pid"] = None
                    self.get_logger().info(f"{task_id} | Rosbag recording stopped")
    
    def stop_nav2(self, task_id, timeout=20):
        """Stop Nav2 process"""
        if task_id in self.tasks:
            process = self.tasks[task_id]["processes"]["nav2"]["process"]
            pid = self.tasks[task_id]["processes"]["nav2"]["pid"]
            
            if self.process_manager.terminate_process(process, pid, "Nav2", timeout):
                # Kill any child processes
                self.process_manager.kill_child_processes(pid, "Nav2")
                # Reset process tracking
                self.tasks[task_id]["processes"]["nav2"]["process"] = None
                self.tasks[task_id]["processes"]["nav2"]["pid"] = None
        else:
            self.get_logger().error(f"Task {task_id} not found.")
    
    def stop_vlm_nav(self, task_id, timeout=20):
        """Stop VLM Nav process"""
        if task_id in self.tasks:
            process = self.tasks[task_id]["processes"]["vlm_nav"]["process"]
            pid = self.tasks[task_id]["processes"]["vlm_nav"]["pid"]
            
            if self.process_manager.terminate_process(process, pid, "VLM Nav", timeout):
                # Kill any child processes
                self.process_manager.kill_child_processes(pid, "VLM Nav")
                # Reset process tracking
                self.tasks[task_id]["processes"]["vlm_nav"]["process"] = None
                self.tasks[task_id]["processes"]["vlm_nav"]["pid"] = None
        else:
            self.get_logger().error(f"Task {task_id} not found.")
    
    def stop_npc_chat(self, task_id, timeout=20):
        """Stop NPC Chat process"""
        if task_id in self.tasks:
            process = self.tasks[task_id]["processes"]["npc_chat"]["process"]
            pid = self.tasks[task_id]["processes"]["npc_chat"]["pid"]
            
            if self.process_manager.terminate_process(process, pid, "NPC Chat", timeout):
                # Kill any child processes
                self.process_manager.kill_child_processes(pid, "NPC Chat")
                # Reset process tracking
                self.tasks[task_id]["processes"]["npc_chat"]["process"] = None
                self.tasks[task_id]["processes"]["npc_chat"]["pid"] = None
        else:
            self.get_logger().error(f"Task {task_id} not found.")
    
    def destroy_node(self):
        """Clean up all processes when the node is destroyed"""
        for task_id in self.tasks:
            self.stop_all_processes(task_id)
        super().destroy_node()

def main():
    rclpy.init()
    task_manager = TaskManager()
    rclpy.spin(task_manager)
    task_manager.destroy_node()
    rclpy.shutdown()

if __name__ == "__main__":
    main()