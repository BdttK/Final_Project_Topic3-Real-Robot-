#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rospy
import os
import cv2
import dashscope
import numpy as np
from nav_manager import NavigationManager
from geometry_msgs.msg import PoseStamped, Twist
from sensor_msgs.msg import Image
from cv_bridge import CvBridge


dashscope.api_key = "Your API Key" 

class PatrolBrain:
    def __init__(self):
        rospy.init_node('patrol_brain', anonymous=True)
        self.nav = NavigationManager()
        self.bridge = CvBridge()
        
        
        self.patrol_points = [
            (-1.0, 0.1, 2.62, "Area A"),
            (-0.28, 1.43, 2.64, "Area B"),
            (1.41, 0.48, -0.65, "Area C"),
            (0.22, -1.00, -0.59, "Area D")
        ]
        
        self.found_targets = [] 
        self.area_descriptions = {} 
        self.latest_image = None
        self.target_id_counter = 1
        
        rospy.Subscriber("/detected_object_pose", PoseStamped, self.obj_callback)
        rospy.Subscriber("/camera/color/image_raw", Image, self.img_callback)
        self.cmd_pub = rospy.Publisher('/cmd_vel', Twist, queue_size=1)

    def img_callback(self, msg):
        self.latest_image = self.bridge.imgmsg_to_cv2(msg, "bgr8")

    def obj_callback(self, msg):
        label = msg.header.frame_id
        nx, ny = msg.pose.position.x, msg.pose.position.y
        
        
        is_duplicate = False
        min_dist = 999.0
        duplicate_id = -1
        
        for t in self.found_targets:
            dist = np.sqrt((nx - t['x'])**2 + (ny - t['y'])**2)
            if dist < 1.0: 
                is_duplicate = True
                min_dist = dist
                duplicate_id = t['id']
                break
        
        if is_duplicate:
            rospy.loginfo(f"[INFO] Spatial distance check: Distance to Id:{duplicate_id} is only {min_dist:.2f}m, determined as the same entity! Deduplicated.")
        else:
            rospy.loginfo(f"[INFO] Spatial distance check: New entity! Recorded in system (Id: {self.target_id_counter})")
            self.found_targets.append({'id': self.target_id_counter, 'label': label, 'x': nx, 'y': ny})
            self.target_id_counter += 1

    def call_ai_vision(self, area_name):
        
        if self.latest_image is None: return "No image"
        
        img_path = f"/tmp/{area_name.replace(' ', '_')}.jpg"
        cv2.imwrite(img_path, self.latest_image)
        
        prompt = f"You are a patrol robot at {area_name}. Describe the environment and any objects (bottles, bags, furniture and so on) you see. Be concise (under 40 words"
        try:
            messages = [{"role": "user", "content": [{"image": f"file://{img_path}"}, {"text": prompt}]}]
            response = dashscope.MultiModalConversation.call(model='qwen-vl-plus', messages=messages)
            if response.status_code == 200:
                return response.output.choices[0].message.content[0]['text']
            return "AI failed to respond."
        except Exception as e:
            return str(e)

    def run(self):
        rospy.loginfo("[INFO] === Patrol Task Started ===")
        
        for x, y, yaw, name in self.patrol_points:
            rospy.loginfo(f"[INFO] Heading to {name}...")
            
            if self.nav.goto(x, y, yaw):
                rospy.loginfo(f"[INFO] Arrived at {name}. Calling AI Vision Extension...")
                
                desc = self.call_ai_vision(name)
                self.area_descriptions[name] = desc
                rospy.loginfo(f"[AI Extension] {name} Analysis: {desc}")
                
                
                rospy.loginfo(f"[INFO] Scanning {name} for targets...")
                rotate_msg = Twist(); rotate_msg.angular.z = 0.5
                for _ in range(80):
                    self.cmd_pub.publish(rotate_msg)
                    rospy.sleep(0.1)
                self.cmd_pub.publish(Twist())
            else:
                rospy.logwarn(f"[INFO] Failed to reach {name}")

        
        rospy.loginfo("[INFO] Returning to starting point...")
        self.nav.goto(0, 0, 0)
        
        
        self.print_final_report()

    def print_final_report(self):
        rospy.loginfo("\n" + "="*40)
        rospy.loginfo("[INFO] === Patrol Report ===")
        rospy.loginfo(f"[INFO] Total unique targets after deduplication: {len(self.found_targets)}")
        rospy.loginfo("[INFO] Target position list:")
        for t in self.found_targets:
            rospy.loginfo(f"[INFO]   {t['id']}. {t['label']} at ({t['x']:.2f}, {t['y']:.2f}, 0.10)")
        
        rospy.loginfo("-" * 40)
        rospy.loginfo("[INFO] AI Area Summary:")
        for area, desc in self.area_descriptions.items():
            rospy.loginfo(f"[INFO]   * {area}: {desc[:100]}...")
        rospy.loginfo("="*40)
        rospy.loginfo("[INFO] Mission complete.")

if __name__ == '__main__':
    try:
        brain = PatrolBrain()
        brain.run()
    except rospy.ROSInterruptException:
        pass