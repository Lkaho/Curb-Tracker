#!/usr/bin/env python3

import rospy
from sensor_msgs.msg import Image
from sensor_msgs.msg import PointCloud2


import sys
sys.path.append('/home/kaho/dev_ws/curb_detection/src/curb_detection_ros/script/Grounded-Segment-Anything/sam_tensorrt')
 
import cv2
from cv_bridge import CvBridge, CvBridgeError

import numpy as np
import supervision as sv

import torch
import torchvision

from groundingdino.util.inference import Model
from sam_tensorrt.core.sam_segmentor import SAMSegmentor 

import matplotlib.pyplot as plt 

import time
from collections import deque

# GroundingDINO config and checkpoint
GROUNDING_DINO_CONFIG_PATH = "/home/kaho/dev_ws/curb_detection/src/curb_detection_ros/script/Grounded-Segment-Anything/GroundingDINO/groundingdino/config/GroundingDINO_SwinT_OGC.py"
GROUNDING_DINO_CHECKPOINT_PATH = "/home/kaho/dev_ws/curb_detection/src/curb_detection_ros/script/Grounded-Segment-Anything/groundingdino_swint_ogc.pth"

CLASSES = ["Person"]
BOX_THRESHOLD = 0.5
TEXT_THRESHOLD = 0.5
NMS_THRESHOLD = 0.8

class CurbDetector():
        def __init__(self):
            self.SamSegmentor = SAMSegmentor()
            self.grounding_dino_model = Model(model_config_path=GROUNDING_DINO_CONFIG_PATH, model_checkpoint_path=GROUNDING_DINO_CHECKPOINT_PATH)

            self.image_topic = rospy.get_param("~image_topic", "/camera/color/image_raw")
            self.curb_topic = rospy.get_param("~curb_topic", "/curb_detection/curb")
            self.fixed_frame = rospy.get_param("~fixed_frame", "camera_link")

            self.image_sub = rospy.Subscriber(self.image_topic, Image, self.image_callback, queue_size=1)
            self.curb_pub = rospy.Publisher(self.curb_topic, PointCloud2, queue_size=1)
            self.detec_result_pub = rospy.Publisher(self.curb_topic + "_detec_result", Image, queue_size=1)
            self.curb_mask_pub = rospy.Publisher(self.curb_topic + "_mask", Image, queue_size=1)
            # self.timer = rospy.Timer(rospy.Duration(0.5), self.timer_callback)

            self.image = None
            self.header = None
            self.bridge = CvBridge()
       
        def image_callback(self, img_msg):
            # load image
            try:
                image = self.bridge.imgmsg_to_cv2(img_msg, "bgr8")  # Convert ROS Image message to OpenCV image
            except CvBridgeError as e:
                rospy.logerr("CvBridge Error: {0}".format(e))
                return
            self.image = image
            self.header = img_msg.header
            bboxes = self.detection()
            if len(bboxes) == 0:
                print("No detectiong curb")
                return
            masks = self.segment(bboxes)
            self.publish_picture_masks(masks, bboxes)
                
        # def timer_callback(self, event):
        #     if self.image is None:
        #         print("No image")
        #         return
        #     bboxes = self.detection()
        #     if len(bboxes) == 0:
        #         print("No detectiong curb")
        #         return
            
        #     # segment
        #     masks = self.segment(bboxes)

        #     # publish detection result
        #     self.publish_picture_masks(masks, bboxes)
        
        def detection(self):
            # detect objects
            detections = self.grounding_dino_model.predict_with_classes(
                image=self.image,
                classes=CLASSES,
                box_threshold=BOX_THRESHOLD,
                text_threshold=BOX_THRESHOLD
            )

            # annotate image with detections
            box_annotator = sv.BoxAnnotator()
            labels = [
                f"{CLASSES[class_id]} {confidence:0.2f}" 
                for _, _, confidence, class_id, _ 
                in detections]
            annotated_frame = box_annotator.annotate(scene=self.image.copy(), detections=detections, labels=labels)

            # cv2.imwrite("/home/kaho/dev_ws/curb_detection/src/curb_detection_ros/annotated_curb_image.jpg", annotated_frame)
            # NMS post process
            print(f"Before NMS: {len(detections.xyxy)} boxes")
            nms_idx = torchvision.ops.nms(
                torch.from_numpy(detections.xyxy), 
                torch.from_numpy(detections.confidence), 
                NMS_THRESHOLD
            ).numpy().tolist()

            detections.xyxy = detections.xyxy[nms_idx]
            detections.confidence = detections.confidence[nms_idx]
            detections.class_id = detections.class_id[nms_idx]

            print(f"After NMS: {len(detections.xyxy)} boxes")

            cv2.imwrite("/home/kaho/dev_ws/curb_detection/src/curb_detection_ros/annotated_curb_image.jpg", annotated_frame)

            return detections.xyxy
        
        def segment(self, bbox):

            box = bbox[0]
            x1, y1, x2, y2 = map(int, box)
            pt = np.array([[(x1+x2)/2, (y1+y2)/2]])
            print("bbox len: ", len(bbox))
            upscaled_mask = self.SamSegmentor.bbox_prompt_segment(self.image, bbox)
            # upscaled_mask = self.SamSegmentor.points_prompt_segment(self.image, pt)
            return upscaled_mask


        def publish_picture_masks(self, masks, bboxes):
        
            alpha = 0.5  # 表示叠加的透明度
            h, w, _ = self.image.shape
            overlay_image = self.image.copy()
            masks_image  = np.zeros((h, w, 3), dtype=np.uint8)
            # overlay_image = self.image * (1 - alpha) + mask_image_rgb * alpha
            # overlay_image = overlay_image.astype(np.uint8)
            print(f"masks len: {len(masks)}")
            for masks_temp in masks:
                color = np.array([255, 0, 0, 0.6])
                h, w = masks_temp.shape[-2:]
                mask_image = masks_temp.reshape(h, w, 1) * color.reshape(1, 1, -1)
                mask_image_rgb = mask_image[:, :, :3]
                mask_image_rgb = cv2.convertScaleAbs(mask_image_rgb, alpha=(255.0))

                # 叠加图像
                overlay_image = overlay_image * (1 - alpha) + mask_image_rgb * alpha
                masks_image += mask_image_rgb

            overlay_image = overlay_image.astype(np.uint8)

            if bboxes is not None:
                for box in bboxes:
                    x1, y1, x2, y2 = map(int, box)  
                    cv2.rectangle(overlay_image, (x1, y1), (x2, y2), (0, 255, 0), 2)  


            ros_img = self.bridge.cv2_to_imgmsg(overlay_image, "bgr8")
            ros_img.header = self.header

            masks_image_ros = self.bridge.cv2_to_imgmsg(masks_image, "bgr8")
            masks_image_ros.header = self.header
            self.detec_result_pub.publish(ros_img)
            self.curb_mask_pub.publish(masks_image_ros)
        
        def unit_test(self, image):
            self.image = image
            # detect curb
            detection_start = time.time()
            bboxes = self.detection()
            detection_end = time.time()
            print(f"detection time: {detection_end - detection_start}")
            if bboxes is None:
                print("No detectiong curb")
                return
            #segment curb
            segment_start = time.time()
            masks = self.segment(bboxes)
            segment_end = time.time()
            print(f"segment time: {segment_end - segment_start}")
            self.publish_picture_masks(masks, bboxes)
        
             
if __name__ == "__main__":
        rospy.init_node("curb_detection")
        curb_detector = CurbDetector()
        rospy.spin()
