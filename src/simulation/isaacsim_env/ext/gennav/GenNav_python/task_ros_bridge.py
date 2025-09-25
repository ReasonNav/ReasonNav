from rclpy.node import Node
from std_msgs.msg import String
from rclpy.duration import Duration

from enum import Enum

class TaskState(Enum):
    INITING = 0
    INITED = 1
    RUNNING = 2
    COMPLETED = 3
    CLOSED = 4
    FAILED = -1

class TaskRosBridge(Node):
    def __init__(self, prim_path: str|None=None):
        super().__init__('task_ros_bridge')
        self.task_state_pub = self.create_publisher(
            String,
            'task_state',
            10
        )

        self.task_state_sub = self.create_subscription(
            String,
            'task_state',
            self.task_state_callback,
            10
        )
        self.tasks = {}  # {task_id: {"state": str, "process": subprocess.Popen, "pid": int}}

    def publish_task_state(self, task_id, task_state: TaskState | str):
        msg = String()

        if isinstance(task_state, TaskState):
            task_state = task_state.name.lower()
        elif isinstance(task_state, str):
            assert task_state.lower() in TaskState.__members__, f"Invalid task state: {task_state}"
            task_state = task_state.lower()
        msg.data = f"task_state: {task_id}; {task_state}"
        self.task_state_pub.publish(msg)
    
    def task_state_callback(self, msg):
        data = msg.data
        if data.startswith("task_state:"):
            task_id, task_state = data.split(";")
            task_id = task_id.split(":")[1].strip()
            task_state = task_state.strip().lower()
            self.tasks[task_id] = task_state
    
    def wait_for_inited(self, task_id: str):
        while True:
            if task_id in self.tasks and self.tasks[task_id] == TaskState.INITED.name.lower():
                break
            print(f"Waiting for {task_id} to be inited...")
            self.get_clock().sleep_for(Duration(seconds=1))
        self.get_clock().sleep_for(Duration(seconds=3)) # wait for 2 seconds to make sure the nav2 slam map is ready

    def wait_for_closed(self, task_id: str):
        while True:
            if task_id in self.tasks and self.tasks[task_id] == TaskState.CLOSED.name.lower():
                break
            print(f"Waiting for {task_id} to be closed...")
            self.get_clock().sleep_for(Duration(seconds=1))
        self.get_clock().sleep_for(Duration(seconds=3)) # wait for 2 seconds to make sure the nav2 slam map is ready