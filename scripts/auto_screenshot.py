#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2
import os
import time

class AutoScreenshot(Node):
    def __init__(self):
        super().__init__('auto_screenshot')
        self.bridge = CvBridge()
        self.create_subscription(Image, '/rgb_camera1', self.image_callback, 10)
        
        # Create a folder to save images
        self.save_dir = "gazebo_human_dataset"
        os.makedirs(self.save_dir, exist_ok=True)
        
        self.image_count = 0
        self.timer = self.create_timer(2.0, self.save_image_flag) # 2.0 seconds
        self.take_picture = False
        
        self.get_logger().info(f"Saving images to ./{self.save_dir} every 2 seconds...")

    def save_image_flag(self):
        self.take_picture = True

    def image_callback(self, msg):
        if self.take_picture:
            frame = self.bridge.imgmsg_to_cv2(msg, "bgr8")
            filename = os.path.join(self.save_dir, f"human_{int(time.time() * 1000)}.jpg")
            cv2.imwrite(filename, frame)
            self.get_logger().info(f"Saved: {filename}")
            
            self.image_count += 1
            self.take_picture = False

            if self.image_count >= 150:
                self.get_logger().info("Collected 150 images! Shutting down...")
                rclpy.shutdown()

def main(args=None):
    rclpy.init(args=args)
    node = AutoScreenshot()
    try:
        rclpy.spin(node)
    except SystemExit:
        pass
    node.destroy_node()

if __name__ == '__main__':
    main()