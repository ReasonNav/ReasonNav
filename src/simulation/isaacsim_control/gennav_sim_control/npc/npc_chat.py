import rclpy
from rclpy.lifecycle import LifecycleNode
from std_msgs.msg import String
import os
import tf2_ros
from mm_dev.common.tf_utils import transform_msg_to_pose_msg, get_tf
from simulation_interface.srv import NpcChat
import random

MAX_RESPONSE_NPC_NUM = 1
TRIGGER_DISTANCE = 5 # unit m
NO_NPC_AROUND_ANSWER = "No valid npc found."

class NpcChatNode(LifecycleNode):
    def __init__(self, node_name, config_file=None, *, enable_communication_interface = True, **kwargs):
        super().__init__(node_name, enable_communication_interface=enable_communication_interface, **kwargs)
        self.get_logger().info(f"NpcChatNode initialized with name: {node_name}")
        self.npc_dict = {}
        self.role_dict = {}
        if config_file is not None:
            self.load_config(config_file)
        # self.answer_pub = self.create_publisher(String, 'npc_chat/answer', 10)
        # self.question_sub = self.create_subscription(String, 'npc_chat/question', self.question_callback, 10)
        self.npc_chat_srv = self.create_service(NpcChat, 'npc_chat', self.question_callback)
        # -- add TF2 listener to keep robot_pose updated from /tf --
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.robot_pose = {}
        self.task_ids = ["id_1"]

        # TODO: parallel pipeline
        # listen to task manager, register/unregister robot_id
    
    def load_config(self, config_file):
        if not os.path.exists(config_file):
            self.get_logger().error(f"Config file {config_file} does not exist.")
            return
        with open(config_file, 'r') as file:
            config_data = file.readlines()
        
        for line in config_data:
            line = line.strip().split()
            if len(line) < 2:
                continue
            if line[0] == 'Spawn':
                npc_id = line[1]
                x,y,z,yaw = map(float, line[2:6])
                self.npc_dict[npc_id] = {
                    'position': (x, y, z),
                    'yaw': yaw,
                    'description': " ".join(line[6:])
                }
        line_idx = 0
        while line_idx < len(config_data):
            line = config_data[line_idx].strip().split()
            if len(line) != 2:
                line_idx += 1
                continue
            if line[0] == '#Known':
                role = line[1]
                if role not in self.role_dict:
                    self.role_dict[role] = []
                line_idx += 1
                while line_idx < len(config_data):
                    line = config_data[line_idx].strip()
                    line_idx += 1
                    if len(line)>0 and line[0] == '-': 
                        self.role_dict[role].append(line[2:])
                    else:
                        line_idx -= 1
                        break
                    

        for line in config_data:
            line = line.strip().split()
            if len(line) < 2:
                continue
            if line[0] == '#Role':
                npc_id = line[1]
                roles = line[2:]
                for role in roles:
                    if role not in self.role_dict:
                        self.get_logger().error(f"Role {role} not found in the config file.")
                        continue
                if npc_id in self.npc_dict:
                    self.npc_dict[npc_id]['roles'] = roles
                else:
                    self.get_logger().error(f"Npc ID {npc_id} not found in the config file.")

    
    def ask(self, pose, question):
        # choose vaild npc, based on robot_pose/npc_pose distance or id
        # npc_dists = {npc_id: (dx,dy)}
        npc_dists = {npc_id:(npc_info['position'][0]-pose.position.x, 
                            npc_info['position'][1]-pose.position.y)
                    for npc_id,npc_info in self.npc_dict.items()}

        valid_npc_ids = [npc_id for npc_id, dist in npc_dists.items() if 
                            dist[0]**2+dist[1]**2 < TRIGGER_DISTANCE**2]
        
        if len(valid_npc_ids) == 0:
            self.get_logger().info(f"No valid npc found within {TRIGGER_DISTANCE}m.")
            return NO_NPC_AROUND_ANSWER
        valid_npc_ids = valid_npc_ids[:MAX_RESPONSE_NPC_NUM]

        for npc_id in valid_npc_ids:
            valid_answer = [npc_id]
            for role in self.npc_dict[npc_id]['roles']:
                valid_answer = valid_answer + [self.role_dict[role]]
        
        # choose an answer
        answer = self.think(question, valid_answer)

        return answer
    
    def think(self, question, answers):
        """
        Process a question and select the most appropriate answer from available responses.
        
        Args:
            question (str): The question asked by the user
            answers (list): List containing NPC ID as first element followed by lists of possible responses
                        Format: [npc_id, [response1, response2, ...], ...]
        
        Returns:
            str: The selected answer or an empty string if no suitable answer is found
        """
        # Initialize variables
        npc_id = answers[0] if answers else ""
        potential_answers = ["The room is on your left. Yes.", "The room is on your right. Yes.", "The room is straight ahead. Yes.", "The room is behind you. Yes."]
        self.get_logger().info(f"NPC: {npc_id}")
        
        # Extract all answer strings from the nested structure
        for item in answers[1:]:
            if isinstance(item, list):
                potential_answers.extend(item)
        
        # If no potential answers, return default message
        if not potential_answers:
            return "Sorry, I don't know the answer to that question."
        
        # Normalize the question for easier matching
        question_lower = question.lower()
        
        # Extract room numbers if present
        import re
        room_match = re.search(r'(\d{4})', question)
        room_number = room_match.group(1) if room_match else None
        
        # Check for doctor-related questions
        if "dr" in question_lower or "doctor" in question_lower:
            doctors = {
                "emily": [],
                "michael": [],
                "sarah": []
            }
            
            default_answer = None
            
            # Categorize answers by doctor name
            for answer in potential_answers:
                answer_lower = answer.lower()
                if "sorry, i don't know" in answer_lower:
                    default_answer = answer
                elif "emily" in answer_lower:
                    doctors["emily"].append(answer)
                elif "michael" in answer_lower:
                    doctors["michael"].append(answer)
                elif "sarah" in answer_lower:
                    doctors["sarah"].append(answer)
            
            # Select the appropriate answer based on the doctor mentioned
            for doctor in doctors:
                if doctor in question_lower and doctors[doctor]:
                    return random.choice(doctors[doctor])
            
            # Return default answer if no matching doctor is found
            return default_answer if default_answer else "Sorry, I don't know about that doctor."
        
        # Check for room-related questions
        elif "room" in question_lower or room_number:
            # Define direction-based answers for each NPC and room
            room_directions = {
                "3037": {
                    "right": ["Character_01", "Character_10", "Character_09"],
                    "behind": ["Character"]
                },
                "3018": {
                    "right": ["Character_09", "Character_02", "Character_03"],
                    "left": ["Character_01"]
                },
                "3023": {
                    "right": ["Character_02", "Character_05", "Character_03"],
                    "behind": ["Character_09"],
                    "left": ["Character_01"]
                },
                "3005": {
                    "straight": ["Character_03"],
                    "left": ["Character_05", "Character_09", "Character_01"]
                },
                "3015": {
                    "right": ["Character_02", "Character_03"],
                    "left": ["Character_09", "Character_01"]
                }
            }
            
            # Get the room configuration if it exists
            room_config = room_directions.get(room_number, {})
            
            # Match answers by direction and NPC ID
            for direction, characters in room_config.items():
                self.get_logger().info(f"Characters: {characters}")
                if npc_id in characters:
                    matching_answers = [ans for ans in potential_answers if direction in ans.lower()]
                    self.get_logger().info(f"Potential answers: {matching_answers}")
                    if matching_answers:
                        return random.choice(matching_answers)
            
            # Find default "I don't know" answer
            for answer in potential_answers:
                if "sorry, i don't know" in answer.lower():
                    return answer
                    
            return f"Sorry, I don't know how to get to room {room_number}."
        
        # For other questions, return a default answer
        else:
            for answer in potential_answers:
                if "sorry, i don't know" in answer.lower():
                    return answer
            
            # If no default answer is found, return the first answer or a generic response
            return "Sorry, I don't know the answer to that question."

    # topic callback
    # def question_callback(self, msg):
    #     question = msg.data
    #     question = question.strip().split()
    #     task_id = question[0]
    #     question = " ".join(question[1:])

    #     to_frame_rel = 'map'
    #     from_frame_rel = 'base_link' # task_id
    #     robot_tf = get_tf(to_frame_rel, from_frame_rel, rclpy.time.Time(), self.tf_buffer)
    #     if robot_tf is None:
    #         self.get_logger().error("Failed to get robot pose.")
    #         return
    #     pose = transform_msg_to_pose_msg(robot_tf)
    #     answer = self.ask(pose=pose, question=question)
    #     answer_msg = String()
    #     answer_msg.data = answer
    #     self.answer_pub.publish(answer_msg)
    #     self.get_logger().info(f"Received question: {question}, Answer: {answer}")

    # service callback
    def question_callback(self, request, response):
        question = request.question
        question = question.strip().split()
        task_id = question[0]
        question = " ".join(question[1:])

        to_frame_rel = 'map'
        from_frame_rel = 'base_link' # task_id
        robot_tf = get_tf(to_frame_rel, from_frame_rel, rclpy.time.Time(), self.tf_buffer)
        if robot_tf is None:
            self.get_logger().error("Failed to get robot pose.")
            return False
        pose = transform_msg_to_pose_msg(robot_tf)
        answer = self.ask(pose=pose, question=question)
        response.answer = str(answer)
        self.get_logger().info(f"Task: {task_id}, \nReceived question: {question}, \nAnswer: {answer}")
        return response

def main(args=None):
    from pathlib import Path
    rclpy.init(args=args)
    node = NpcChatNode("npc_chat_node")
    node.load_config(Path("/home/user/colcon_ws/src/simulation/isaacsim_env/debug_scene/config/agent_command.txt"))
    rclpy.spin(node)
    rclpy.shutdown()

if __name__ == "__main__":
    main()