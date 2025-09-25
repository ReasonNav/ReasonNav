#!/usr/bin/env python3

import numpy as np
from PIL import Image
import pyrealsense2 as rs2
from nanoowl.owl_predictor import OwlPredictor
from nanoowl.owl_drawing import draw_owl_output
from scipy.spatial.transform import Rotation as R
# from transformers import AutoProcessor, Owlv2ForObjectDetection
# import torch


class ObjectDetector:
    def __init__(self, model_name='google/owlvit-base-patch32', image_encoder_engine=None):
        """Initialize the NanoOwl detector.
        
        Args:
            model_name (str): Name of the OWL-ViT model to use
            image_encoder_engine (str): Path to the image encoder engine file
        """
        self.predictor = OwlPredictor(
            model_name,
            image_encoder_engine=image_encoder_engine
        )
        self.intrinsics = None

    def set_camera_intrinsics(self, width, height, ppx, ppy, fx, fy, distortion_model, coeffs):
        """Set camera intrinsics for 3D projection.
        
        Args:
            width (int): Image width
            height (int): Image height
            ppx (float): Principal point X
            ppy (float): Principal point Y
            fx (float): Focal length X
            fy (float): Focal length Y
            distortion_model (str): Distortion model name
            coeffs (list): Distortion coefficients
        """
        self.intrinsics = rs2.intrinsics()
        self.intrinsics.width = width
        self.intrinsics.height = height
        self.intrinsics.ppx = ppx
        self.intrinsics.ppy = ppy
        self.intrinsics.fx = fx
        self.intrinsics.fy = fy
        
        if distortion_model == 'plumb_bob':
            self.intrinsics.model = rs2.distortion.brown_conrady
        elif distortion_model == 'equidistant':
            self.intrinsics.model = rs2.distortion.kannala_brandt4
            
        self.intrinsics.coeffs = coeffs

    def process_query(self, query_text):
        """Process text query into a list of search terms.
        
        Args:
            query_text (str): Raw query text
            
        Returns:
            list: List of search terms
        """
        query_text = query_text.strip("][()")
        return query_text.split(',')

    def detect_objects(self, rgb_image, depth_image, query_text, thresholds, depth_units=1000):
        """Detect objects in the image based on the query.
        
        Args:
            rgb_image: RGB image as numpy array
            depth_image: Depth image as numpy array
            query_text (str): Text query for object detection
            thresholds (float list): Detection confidence thresholds
            depth_units (float): Depth units in meters (e.g., 1000 for mm)
        Returns:
            tuple: (detections, visualization_image)
                detections: list of dicts containing detection info
                visualization_image: RGB image with detections drawn
        """
        if not self.intrinsics:
            raise RuntimeError("Camera intrinsics not set")

        # Convert numpy array to PIL Image
        pil_image = Image.fromarray(rgb_image)
        
        # Process text query
        text_queries = self.process_query(query_text)
        
        # Encode text queries
        text_encodings = self.predictor.encode_text(text_queries)
        
        # Run detection
        output = self.predictor.predict(
            image=pil_image,
            text=text_queries,
            text_encodings=text_encodings,
            threshold=thresholds,
            pad_square=False
        )

        # inputs = self.predictor(text=text_queries, images=pil_image, return_tensors="pt", threshold=thresholds)
        # with torch.no_grad():
        #     output = self.model(**inputs)
        

        detections = []
        for i in range(len(output.labels)):
            box = []
            w, h = pil_image.size
            for x in output.boxes[i]:
                val = float(x)
                # clip by image size
                val = max(0, min(val, w-1 if len(box) % 2 == 0 else h-1))       
                box.append(val)
            label_index = int(output.labels[i])
            
            # Calculate center point
            center_x = (box[0] + box[2]) / 2.0
            center_y = (box[1] + box[3]) / 2.0
            
            # Get depth for center point
            center_depth = depth_image[int(center_y), int(center_x)]
            
            # Project to 3D point
            point_3d = rs2.rs2_deproject_pixel_to_point(
                self.intrinsics,
                [int(center_x), int(center_y)],
                center_depth
            )
            # Convert to meters and ROS coordinate system
            point_3d = [p / depth_units for p in point_3d]  # mm to meters
            point_3d = [point_3d[2], -point_3d[0], -point_3d[1]]  # RealSense to ROS coordinates
            
            bbox_corners = [
                [box[0], box[1]],
                [box[2], box[1]],
                [box[2], box[3]],
                [box[0], box[3]]
            ]
            bbox_corners_3d = []
            for corner in bbox_corners:
                corner_depth = depth_image[int(corner[1]), int(corner[0])]
                corner_3d = rs2.rs2_deproject_pixel_to_point(
                    self.intrinsics,
                    [int(corner[0]), int(corner[1])],
                    corner_depth
                )
                corner_3d = [p / depth_units for p in corner_3d]
                corner_3d = np.array([corner_3d[2], -corner_3d[0], -corner_3d[1]])
                bbox_corners_3d.append(corner_3d)

            # get normal vector of 3d bounding box
            u = np.array(bbox_corners_3d[1]) - np.array(bbox_corners_3d[0])
            v = np.array(bbox_corners_3d[3]) - np.array(bbox_corners_3d[0])
            normal = np.cross(u, v)
            normal = normal / np.linalg.norm(normal)
            # obj_to_cam_vec = np.array(point_3d)
            # if np.dot(normal, obj_to_cam_vec) < 0: # obtuse angle, switch sign
            #     normal = -normal
            yaw = np.arctan2(normal[1], normal[0])
            r = R.from_euler('z', yaw, degrees=False)
            quat = r.as_quat()

            # use doorframe (bbox corners) to get center pt of door in case door is open
            if 'door' in text_queries[label_index] or 'sign' in text_queries[label_index]:
                point_3d = np.mean(np.array(bbox_corners_3d), axis=0)
            # if 'sign' in text_queries[label_index]:
                # # orientation use center point
                # x_pt = center_x - 50
                # y_pt = center_y - 50
                # x_depth = depth_image[int(center_y), int(x_pt)]
                # y_depth = depth_image[int(y_pt), int(center_x)]
                # # Project to 3D point
                # x_3d = rs2.rs2_deproject_pixel_to_point(
                #     self.intrinsics,
                #     [int(x_pt), int(center_y)],
                #     x_depth
                # )
                # y_3d = rs2.rs2_deproject_pixel_to_point(
                #     self.intrinsics,
                #     [int(center_x), int(y_pt)],
                #     y_depth
                # )
                # # Convert to meters and ROS coordinate system
                # x_3d = [p / depth_units for p in x_3d]  # mm to meters
                # x_3d = [x_3d[2], -x_3d[0], -x_3d[1]]  # RealSense to ROS coordinates
                # y_3d = [p / depth_units for p in y_3d]  # mm to meters
                # y_3d = [y_3d[2], -y_3d[0], -y_3d[1]]  # RealSense to ROS coordinates
                # # get normal vector of 3d bounding box
                # u = np.array(x_3d) - np.array(point_3d)
                # v = np.array(y_3d) - np.array(point_3d)
                # normal = np.cross(u, v)
                # normal = normal / np.linalg.norm(normal)
                # yaw = np.arctan2(normal[1], normal[0])
                # r = R.from_euler('z', yaw, degrees=False)
                # quat = r.as_quat()
            # if 'label' in text_queries[label_index]:
            #     # orientation use center point
            #     x_pt = center_x - 20
            #     y_pt = center_y - 20
            #     x_depth = depth_image[int(center_y), int(x_pt)]
            #     y_depth = depth_image[int(y_pt), int(center_x)]
            #     # Project to 3D point
            #     x_3d = rs2.rs2_deproject_pixel_to_point(
            #         self.intrinsics,
            #         [int(x_pt), int(center_y)],
            #         x_depth
            #     )
            #     y_3d = rs2.rs2_deproject_pixel_to_point(
            #         self.intrinsics,
            #         [int(center_x), int(y_pt)],
            #         y_depth
            #     )
            #     # Convert to meters and ROS coordinate system
            #     x_3d = [p / depth_units for p in x_3d]  # mm to meters
            #     x_3d = [x_3d[2], -x_3d[0], -x_3d[1]]  # RealSense to ROS coordinates
            #     y_3d = [p / depth_units for p in y_3d]  # mm to meters
            #     y_3d = [y_3d[2], -y_3d[0], -y_3d[1]]  # RealSense to ROS coordinates
            #     # get normal vector of 3d bounding box
            #     u = np.array(x_3d) - np.array(point_3d)
            #     v = np.array(y_3d) - np.array(point_3d)
            #     normal = np.cross(u, v)
            #     normal = normal / np.linalg.norm(normal)
            #     yaw = np.arctan2(normal[1], normal[0])
            #     r = R.from_euler('z', yaw, degrees=False)
            #     quat = r.as_quat()
            if 'person' in text_queries[label_index]:
                x_pt = center_x - 5
                y_pt = center_y - 5
                x_depth = depth_image[int(center_y), int(x_pt)]
                y_depth = depth_image[int(y_pt), int(center_x)]
                # Project to 3D point
                x_3d = rs2.rs2_deproject_pixel_to_point(
                    self.intrinsics,
                    [int(x_pt), int(center_y)],
                    x_depth
                )
                y_3d = rs2.rs2_deproject_pixel_to_point(
                    self.intrinsics,
                    [int(center_x), int(y_pt)],
                    y_depth
                )
                # Convert to meters and ROS coordinate system
                x_3d = [p / depth_units for p in x_3d]  # mm to meters
                x_3d = [x_3d[2], -x_3d[0], -x_3d[1]]  # RealSense to ROS coordinates
                y_3d = [p / depth_units for p in y_3d]  # mm to meters
                y_3d = [y_3d[2], -y_3d[0], -y_3d[1]]  # RealSense to ROS coordinates
                # get normal vector of 3d bounding box
                u = np.array(x_3d) - np.array(point_3d)
                v = np.array(y_3d) - np.array(point_3d)
                normal = np.cross(u, v)
                normal = normal / np.linalg.norm(normal)
                yaw = np.arctan2(normal[1], normal[0])
                r = R.from_euler('z', yaw, degrees=False)
                quat = r.as_quat()

            detection = {
                'bbox': box,
                'label_index': label_index,
                'label': text_queries[label_index].strip(),
                'center_2d': (center_x, center_y),
                'point_3d': point_3d,
                'bbox_corners_3d': bbox_corners_3d,
                'orientation': quat,
                'score': output.scores[i],
                'size_x': abs(box[2] - box[0]),
                'size_y': abs(box[3] - box[1])
            }
            detections.append(detection)

        # Create visualization
        vis_image = draw_owl_output(pil_image, output, text=text_queries, draw_text=True)
        vis_image = np.array(vis_image)
        
        return detections, vis_image

    def has_intrinsics(self):
        """Check if camera intrinsics are set.
        
        Returns:
            bool: True if intrinsics are set, False otherwise
        """
        return self.intrinsics is not None