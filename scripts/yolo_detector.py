#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rospy
import cv2
import tf
import numpy as np
from ultralytics import YOLO
from sensor_msgs.msg import Image, CameraInfo
from cv_bridge import CvBridge
from geometry_msgs.msg import PoseStamped

class YOLOLocalizer:
    def __init__(self):
        rospy.init_node('yolo_detector')
        self.bridge = CvBridge()
        self.tf_listener = tf.TransformListener()
        
        
        self.model = YOLO('yolov8n.pt').to('cpu') 
        
        
        self.image_sub = rospy.Subscriber("/camera/color/image_raw", Image, self.image_callback)
        self.depth_sub = rospy.Subscriber("/camera/aligned_depth_to_color/image_raw", Image, self.depth_callback)
        self.info_sub = rospy.Subscriber("/camera/color/camera_info", CameraInfo, self.info_callback)
        
        
        self.target_pub = rospy.Publisher("/detected_object_pose", PoseStamped, queue_size=10)

        self.cv_depth_image = None
        self.camera_intrinsics = None
        
        self.target_classes = ['bottle', 'backpack', 'cup', 'handbag',"person","cube","block","laptop"]

    def info_callback(self, msg):
        self.camera_intrinsics = msg.K

    def depth_callback(self, msg):
        self.cv_depth_image = self.bridge.imgmsg_to_cv2(msg, "passthrough")

    def image_callback(self, msg):
        if self.cv_depth_image is None or self.camera_intrinsics is None:
            return

        cv_image = self.bridge.imgmsg_to_cv2(msg, "bgr8")
        
        results = self.model(cv_image, conf=0.3, verbose=False)

        for r in results[0].boxes:
            cls_id = int(r.cls[0])
            label = self.model.names[cls_id]
            
            if label in self.target_classes:
                box = r.xyxy[0].cpu().numpy()
                u, v = int((box[0]+box[2])/2), int((box[1]+box[3])/2)
                conf = r.conf[0]

                
                try:
                    d_region = self.cv_depth_image[v-2:v+2, u-2:u+2]
                    depth = np.nanmean(d_region) / 1000.0 # mm to m
                except:
                    depth = 0

                if 0.3 < depth < 4.0:
                    
                    rospy.loginfo(f"[Detection] Object \"{label}\" detected at pixel ({u}, {v}), confidence: {conf:.2f}")
                    self.project_to_map(u, v, depth, label, msg.header.stamp)

    def project_to_map(self, u, v, d, label,stamp):
        fx, fy = self.camera_intrinsics[0], self.camera_intrinsics[4]
        cx, cy = self.camera_intrinsics[2], self.camera_intrinsics[5]
        
        z = d
        x = (u - cx) * z / fx
        y = (v - cy) * z / fy

        p = PoseStamped()
        p.header.frame_id = "camera_rgb_optical_frame"
        p.header.stamp = stamp
        p.pose.position.x = x
        p.pose.position.y = y
        p.pose.position.z = z
        p.pose.orientation.w = 1.0

        try:
            
            map_pose = self.tf_listener.transformPose("map", p)
            map_pose.header.frame_id = label 
            self.target_pub.publish(map_pose)
            
            
            mx, my, mz = map_pose.pose.position.x, map_pose.pose.position.y, map_pose.pose.position.z
            rospy.loginfo(f"[Transform] World coordinate: ({mx:.2f}, {my:.2f}, {mz:.2f}), marked on map.")
        except Exception as e: 
            rospy.logerr(f"[ERROR] TF Transform failed for {label}: {e}")
            return

if __name__ == '__main__':
    try:
        YOLOLocalizer()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass