from visualization_msgs.msg import Marker, MarkerArray
from rclpy.time import Time
import numpy as np
from nav2_msgs.msg import Costmap
from mm_dev.common.costmap_2d import PyCostmap2D
import cv2
from geometry_msgs.msg import Pose
from mm_dev.common.tf_utils import pose_msg_to_xyyaw
import pickle
from enum import Enum
from PIL import Image, ImageDraw, ImageFont

class Color(Enum):
    RED = (0, 0, 255)
    GREEN = (0, 255, 0)
    BLUE = (255, 0, 0)
    YELLOW = (0, 255, 255)
    CYAN = (255, 255, 0)
    MAGENTA = (255, 0, 255)
    WHITE = (255, 255, 255)
    BLACK = (0, 0, 0)
    GRAY = (128, 128, 128)

class GrayColor(Enum):
    BLACK = 0
    WHITE = 255

def xyyaw_to_marker(t:Time, name, x, y, yaw):
    marker = Marker()
    marker.header.frame_id = 'map'
    marker.header.stamp = t.to_msg()
    marker.ns = name
    marker.id = 0
    marker.type = Marker.ARROW
    marker.action = Marker.ADD
    marker.pose.position.x = x
    marker.pose.position.y = y
    marker.pose.position.z = 0.0
    marker.pose.orientation.x = 0.0
    marker.pose.orientation.y = 0.0
    marker.pose.orientation.z = np.sin(yaw / 2)
    marker.pose.orientation.w = np.cos(yaw / 2)
    marker.scale.x = 0.5
    marker.scale.y = 0.1
    marker.scale.z = 0.1
    marker.color.a = 1.0
    marker.color.r = 1.0
    marker.color.g = 0.0
    marker.color.b = 0.0
    return marker

def insert_image(base_image, overlay_image_path, position=(0, 0), size=(100, 100),
                 label_text=None, label_font=cv2.FONT_HERSHEY_SIMPLEX, label_size=0.8, 
                 label_color=(255, 255, 255), label_thickness=2, label_bg_color=(0, 0, 0)):
    # Read the overlay image (PNG or JPG) using PIL to handle transparency if it's a PNG
    overlay_image = Image.open(overlay_image_path)

    # Resize the overlay image to the specified size
    overlay_image = overlay_image.resize(size)
    
    # Convert the overlay image to RGBA (if it's a PNG)
    overlay_image = overlay_image.convert('RGBA')
    # Convert the base image to BGRA (if not already in BGRA format)
    base_image = cv2.cvtColor(base_image, cv2.COLOR_BGR2RGBA)
    
    # Get the size of the overlay image
    overlay_width, overlay_height = overlay_image.size
    
    # Specify the position to insert the overlay image
    x_offset, y_offset = position
    # subtract half overlay width and height from the position to center the overlay
    x_offset -= overlay_width // 2
    y_offset -= overlay_height // 2
    # Ensure the position is within the bounds of the base image
    x_offset = max(0, min(x_offset, base_image.shape[1] - overlay_width))
    y_offset = max(0, min(y_offset, base_image.shape[0] - overlay_height))
    # Extract the alpha channel and the RGB channels of the overlay image
    overlay_rgb = np.array(overlay_image)[:, :, :3]
    overlay_alpha = np.array(overlay_image)[:, :, 3] / 255.0  # Normalize alpha to [0, 1]
    
    # Make sure the overlay fits within the base image
    if x_offset + overlay_width > base_image.shape[1]:
        overlay_width = base_image.shape[1] - x_offset
    if y_offset + overlay_height > base_image.shape[0]:
        overlay_height = base_image.shape[0] - y_offset
    
    # Place the overlay image on the base image, considering the transparency
    for c in range(0, 3):  # Loop through RGB channels
        base_image[y_offset:y_offset + overlay_height, x_offset:x_offset + overlay_width, c] = (
            overlay_rgb[:overlay_height, :overlay_width, c] * overlay_alpha[:overlay_height, :overlay_width] +
            base_image[y_offset:y_offset + overlay_height, x_offset:x_offset + overlay_width, c] *
            (1 - overlay_alpha[:overlay_height, :overlay_width])
        )
    if label_text:
        # Get the size of the label text
        text_size, _ = cv2.getTextSize(label_text, label_font, label_size, label_thickness)
        text_width, text_height = text_size
        
        # Calculate the position to center the text above the icon
        label_x = x_offset + (overlay_width - text_width) // 2  # Center horizontally
        label_y = y_offset - 10  # Position the text above the icon (10 pixels above)

        # if the label goes out of bounds, place it below the icon
        if label_y < 0:
            label_y = y_offset + overlay_height + 10
        
        # Draw a black background rectangle for the label text
        cv2.rectangle(base_image, (label_x - 5, label_y - text_height - 5), (label_x + text_width + 5, label_y + 5), label_bg_color, -1)
        
        # Add the text on top of the black rectangle
        cv2.putText(base_image, label_text, (label_x, label_y), label_font, label_size, label_color, label_thickness, cv2.LINE_AA)
    
    # Convert back to BGR format for saving or displaying
    base_image_bgr = cv2.cvtColor(base_image, cv2.COLOR_RGBA2BGR)
    
    return base_image_bgr

def vis_landmarks(costmap:Costmap, frontier_dict, landmark_dict, robot_pose:Pose):
    SCALE = 2
    FONT_SIZE = 0.5
    THICKNESS = 1
    MARKER_SIZE = 20
    BORDER_WIDTH = 30  # Width of the border for cardinal directions
    
    costmap_indexer = PyCostmap2D(costmap)
    # costmap_image = costmap_indexer.costmap.copy()
    costmap_image = costmap_indexer.get_costmap_as_image().copy()

    # # filter out inflation layer
    mask = (costmap_image > GrayColor.BLACK.value) & (costmap_image < GrayColor.WHITE.value - 50)
    costmap_image[mask] = np.where(costmap_image[mask] > GrayColor.BLACK.value + 100, 200, GrayColor.BLACK.value)
    # cv2.imwrite('global_costmap_landmarks_init.jpg', costmap_image)
    
    # costmap_image = costmap_image.reshape(costmap_indexer.size_y, costmap_indexer.size_x)
    # cv2.imwrite('global_costmap_landmarks_reshape.jpg', costmap_image)
    # Add robot position
    robot_x, robot_y, robot_yaw = pose_msg_to_xyyaw(robot_pose)
    
    # flip the image to match the orientation of the costmap
    costmap_image_gray = costmap_image.copy()
    costmap_image = cv2.cvtColor(costmap_image, cv2.COLOR_GRAY2BGR).astype(np.uint8)
    costmap_image[np.where(costmap_image_gray == GrayColor.BLACK.value)] = Color.GREEN.value
    costmap_image[np.where(costmap_image_gray == GrayColor.WHITE.value)] = Color.GRAY.value
    
    # for values between 1 and 254 in costmap_image_gray, use a gradient colormap of red and assign the new color
    # to the costmap_image
    print(costmap_image[np.where((costmap_image_gray > GrayColor.BLACK.value) & (costmap_image_gray < GrayColor.WHITE.value))].shape)
    costmap_image[np.where((costmap_image_gray > GrayColor.BLACK.value) & (costmap_image_gray < GrayColor.WHITE.value))] = cv2.applyColorMap(
        255-costmap_image_gray[np.where((costmap_image_gray > GrayColor.BLACK.value) & (costmap_image_gray < GrayColor.WHITE.value))]//8, cv2.COLORMAP_JET).reshape(-1, 3)
    
    costmap_image = cv2.resize(costmap_image, (costmap_indexer.size_y*SCALE, costmap_indexer.size_x*SCALE), interpolation=cv2.INTER_NEAREST)
    # cv2.imwrite('global_costmap_landmarks_colored.jpg', costmap_image)

    keypoints_dict = {}
    index = 0

    # Place robot icon
    robot_icon = '/home/user/colcon_ws/assets/robot_icon.png'
    img_x, img_y = costmap_indexer.worldToMapValidated(wx=robot_x, wy=robot_y, scale=SCALE)
    if (img_x, img_y) != (None, None):
        costmap_image = insert_image(costmap_image, robot_icon, position=(img_x, img_y), size=(50, 50))
        keypoints_dict[index] = {'name': "you, the robot"}
        index += 1
    
    # Place frontiers
    star_icon = '/home/user/colcon_ws/assets/star_icon.png'
    
    for name, value in frontier_dict.items():
        frontier_x, frontier_y = value['position_xy']
        img_x, img_y = costmap_indexer.worldToMapValidated(wx=frontier_x, wy=frontier_y, scale=SCALE)
        if (img_x, img_y) == (None, None):
            continue
        costmap_image = insert_image(costmap_image, star_icon, 
                                     position=(img_x, img_y), size=(30, 30), 
                                     label_text=str(index))
        keypoints_dict[index] = {'name': name, 'position': (frontier_x, frontier_y)}
        # keypoints_dict[index] = {'name': name}
        index += 1

    # Place landmarks
    door_icon = '/home/user/colcon_ws/assets/door_icon.png'
    compass_icon = '/home/user/colcon_ws/assets/compass_icon.png'
    human_icon = '/home/user/colcon_ws/assets/human_icon.png'
    
    for name, value in landmark_dict.items():
        icon = None
        dirs = None
        info = None
        if 'door' in name:
            icon = door_icon
        elif 'sign' in name:
            icon = compass_icon
            if 'Visited' in name:
                try:
                    dirs = value['directions']
                except:
                    print("No directions found")
        elif 'person' in name:  # Add handling for person icons
            icon = human_icon
            if 'Visited' in name:
                try:
                    info = value['info']
                except:
                    print("No information found")
            
        if icon == None:
            continue
            
        landmark_x, landmark_y = value['position_xy']
        img_x, img_y = costmap_indexer.worldToMapValidated(wx=landmark_x, wy=landmark_y, scale=SCALE)
        if (img_x, img_y) != (None, None):
            costmap_image = insert_image(costmap_image, icon, 
                                    position=(img_x, img_y), size=(50, 50), 
                                    label_text=str(index))
        if dirs:
            keypoints_dict[index] = {'name': name, 'position': (round(landmark_x, 2), round(landmark_y, 2)), 'directions': dirs}
        elif info:
            keypoints_dict[index] = {'name': name, 'position': (round(landmark_x, 2), round(landmark_y, 2)), 'info': info}
        else:
            keypoints_dict[index] = {'name': name, 'position': (round(landmark_x, 2), round(landmark_y, 2)), }
        index += 1
    
    # Add border with cardinal directions
    # Instead of overlapping the map, create a new larger image
    height, width = costmap_image.shape[:2]
    bordered_image = np.ones((height + 2*BORDER_WIDTH, width + 2*BORDER_WIDTH, 3), dtype=np.uint8) * 200  # Light gray border
    
    # Place the original image in the center
    bordered_image[BORDER_WIDTH:BORDER_WIDTH+height, BORDER_WIDTH:BORDER_WIDTH+width] = costmap_image
    
    # Add cardinal directions
    font = cv2.FONT_HERSHEY_SIMPLEX
    font_scale = 1.0
    font_thickness = 2
    font_color = (0, 0, 0)  # Black text
    
    # North
    text = "N"
    text_size = cv2.getTextSize(text, font, font_scale, font_thickness)[0]
    text_x = (width + 2*BORDER_WIDTH) // 2 - text_size[0] // 2
    text_y = BORDER_WIDTH // 2 + text_size[1] // 2
    cv2.putText(bordered_image, text, (text_x, text_y), font, font_scale, font_color, font_thickness)
    
    # South
    text = "S"
    text_size = cv2.getTextSize(text, font, font_scale, font_thickness)[0]
    text_x = (width + 2*BORDER_WIDTH) // 2 - text_size[0] // 2
    text_y = height + BORDER_WIDTH + BORDER_WIDTH // 2 + text_size[1] // 2
    cv2.putText(bordered_image, text, (text_x, text_y), font, font_scale, font_color, font_thickness)
    
    # East
    text = "E"
    text_size = cv2.getTextSize(text, font, font_scale, font_thickness)[0]
    text_x = width + BORDER_WIDTH + BORDER_WIDTH // 2 - text_size[0] // 2
    text_y = (height + 2*BORDER_WIDTH) // 2 + text_size[1] // 2
    cv2.putText(bordered_image, text, (text_x, text_y), font, font_scale, font_color, font_thickness)
    
    # West
    text = "W"
    text_size = cv2.getTextSize(text, font, font_scale, font_thickness)[0]
    text_x = BORDER_WIDTH // 2 - text_size[0] // 2
    text_y = (height + 2*BORDER_WIDTH) // 2 + text_size[1] // 2
    cv2.putText(bordered_image, text, (text_x, text_y), font, font_scale, font_color, font_thickness)
    
    # Add a border line to separate the map from the border area
    # Top border
    cv2.line(bordered_image, (BORDER_WIDTH-1, BORDER_WIDTH-1), (width+BORDER_WIDTH+1, BORDER_WIDTH-1), (100, 100, 100), 2)
    # Bottom border
    cv2.line(bordered_image, (BORDER_WIDTH-1, height+BORDER_WIDTH+1), (width+BORDER_WIDTH+1, height+BORDER_WIDTH+1), (100, 100, 100), 2)
    # Left border
    cv2.line(bordered_image, (BORDER_WIDTH-1, BORDER_WIDTH-1), (BORDER_WIDTH-1, height+BORDER_WIDTH+1), (100, 100, 100), 2)
    # Right border
    cv2.line(bordered_image, (width+BORDER_WIDTH+1, BORDER_WIDTH-1), (width+BORDER_WIDTH+1, height+BORDER_WIDTH+1), (100, 100, 100), 2)
    
    return bordered_image, keypoints_dict

if __name__ == '__main__':
    with open('/home/user/colcon_ws/data/frontier_detection/vis_inputs.pkl', 'rb') as f:
        costmap, frontier_dict, landmark_dict, robot_pose = pickle.load(f)
    costmap_image, keypoints_dict = vis_landmarks(costmap, frontier_dict, landmark_dict, robot_pose)
    # show the image in matplotlib
    import matplotlib.pyplot as plt
    plt.imshow(cv2.cvtColor(costmap_image, cv2.COLOR_BGR2RGB))
    plt.show()