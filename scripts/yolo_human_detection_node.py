#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import Image
from std_msgs.msg import Int32, Float32
from geometry_msgs.msg import PointStamped
import tf2_ros
import tf2_geometry_msgs 
from cv_bridge import CvBridge
import cv2
import numpy as np
import math
import time
from ultralytics import YOLO

class YoloHumanDetection(Node):
    def __init__(self):
        super().__init__('yolo_human_detection')
        self.bridge = CvBridge()
        self.model = YOLO("best_openvino_model", task="detect")

        self.create_subscription(Image, '/rgb_camera1', self.image_callback, 10)
        self.create_subscription(Image, '/camera1', self.depth_callback, 10)
        self.safety_pub = self.create_publisher(Int32, '/safety_state', 10)
        self.dist_pub = self.create_publisher(Float32, '/human_distance', 10)

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.depth_frame = None
        self.depth_header = None
        self.last_distance = None

        # Corrected Gazebo Camera Intrinsics
        self.fx, self.fy = 467.74, 467.74
        self.cx, self.cy = 320.0, 240.0
        
        # Human Radius Compensation (Camera sees surface, TF sees center)
        self.human_radius_compensation = 0.3

        # --- LATENCY TRACKING VARIABLES ---
        self.frame_count = 0
        self.total_capture_time = 0.0
        self.total_yolo_time = 0.0
        self.total_dist_time = 0.0
        self.total_safety_time = 0.0 

        self.get_logger().info("YOLO Human Detection Node Started (With Latency Profiler!)")

    def depth_callback(self, msg):
        self.depth_frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding="32FC1")
        self.depth_header = msg.header

    def image_callback(self, msg):
        if self.depth_frame is None or self.depth_header is None:
            return

        # STEP 1: IMAGE CAPTURE LATENCY
        # ---------------------------------------------------------
        t_start = time.time()
        frame = self.bridge.imgmsg_to_cv2(msg, "bgr8")
        t_capture_end = time.time()

        # STEP 2: YOLO INFERENCE LATENCY
        # ---------------------------------------------------------
        results = self.model(frame, imgsz=640, conf=0.5, classes=[0], verbose=False)
        t_yolo_end = time.time()
        
        safety_state = 0
        distance = -1.0
        x1, y1, x2, y2, cx_pixel, cy_pixel = 0, 0, 0, 0, 0, 0

        # Step 3: DISTANCE CALCULATION LATENCY
        # ---------------------------------------------------------

        for r in results:
            if r.boxes is None:
                continue

            for box in r.boxes:
                if int(box.cls.item()) != 0:
                    continue

                x1, y1, x2, y2 = map(int, box.xyxy[0])
                
                # RESTORED: Exact center of the bounding box
                cx_pixel = int((x1 + x2) / 2)
                cy_pixel = int((y1 + y2) / 2)

                patch_size = 5
                y_min = max(0, cy_pixel - patch_size)
                y_max = min(self.depth_frame.shape[0], cy_pixel + patch_size)
                x_min = max(0, cx_pixel - patch_size)
                x_max = min(self.depth_frame.shape[1], cx_pixel + patch_size)

                roi = self.depth_frame[y_min:y_max, x_min:x_max]
                if roi.size == 0:
                    continue

                depth = np.nanmedian(roi)
                # KEEPS the crash-prevention for Gazebo Infinity values
                if np.isnan(depth) or np.isinf(depth) or depth <= 0:
                    continue

                Z = float(depth) + self.human_radius_compensation
                X = float((cx_pixel - self.cx) * Z / self.fx)
                Y = float((cy_pixel - self.cy) * Z / self.fy)

                try:
                    pt_cam = PointStamped()
                    pt_cam.header = self.depth_header
                    pt_cam.point.x = Z
                    pt_cam.point.y = -X
                    pt_cam.point.z = -Y

                    pt_world = self.tf_buffer.transform(pt_cam, "world", timeout=rclpy.duration.Duration(seconds=0.1))
                    human_x = pt_world.point.x
                    human_y = pt_world.point.y
                    human_z = pt_world.point.z

                    robot_tf = self.tf_buffer.lookup_transform("world", "base_link", Time())
                    rx = robot_tf.transform.translation.x
                    ry = robot_tf.transform.translation.y
                    rz = robot_tf.transform.translation.z

                    dx, dy, dz = human_x - rx, human_y - ry, human_z - rz
                    raw_distance = math.sqrt(dx*dx + dy*dy + dz*dz)

                    # RESTORED: Fast, snappy distance calculation! (No artificial lag)
                    if self.last_distance is not None:
                        distance = 0.7 * raw_distance + 0.3 * self.last_distance
                    else:
                        distance = raw_distance

                    self.last_distance = distance
                                
                except Exception as e:
                    pass

       
        t_dist_end = time.time()

        # STEP 4: SAFETY DECISION AND PUBLISHING LATENCY
        # ---------------------------------------------------------
        if distance > 0:
            dist_msg = Float32()
            dist_msg.data = float(distance)
            self.dist_pub.publish(dist_msg)

            # --- 3-LAYER PROTECTION LOGIC ---
            if distance <= 1.5:
                safety_state = max(safety_state, 2)
                color = (0, 0, 255)  # Red
                text = "DANGER: STOP"
            elif distance <= 2.5:
                safety_state = max(safety_state, 1)
                color = (0, 255, 255)  # Yellow
                text = "WARN: SLOW"
            else:
                safety_state = max(safety_state, 0)
                color = (0, 255, 0)  # Green
                text = "SAFE: NORMAL"

            # REMOVED the blue dot entirely
            cv2.rectangle(frame, (x1, y1), (x2, y2), color, 2)
            cv2.putText(frame, f"{text} | {distance:.2f} m", (x1, y1 - 10),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, color, 2)   

        msg_out = Int32()
        msg_out.data = safety_state
        self.safety_pub.publish(msg_out)

        cv2.imshow("YOLO Detection", frame)
        cv2.waitKey(1)
        t_safety_end = time.time()

        # --- LATENCY PROFILING ---
        # ---------------------------------------------------------
        if distance > 0: # Only count frames where a human is successfully tracked
            self.frame_count += 1
            self.total_capture_time += (t_capture_end - t_start)
            self.total_yolo_time += (t_yolo_end - t_capture_end)
            self.total_dist_time += (t_dist_end - t_yolo_end)
            self.total_safety_time += (t_safety_end - t_dist_end)

            # Print the average every 30 frames (approx every 1-2 seconds)
            if self.frame_count % 30 == 0:
                avg_cap = (self.total_capture_time / self.frame_count) * 1000
                avg_yolo = (self.total_yolo_time / self.frame_count) * 1000
                avg_dist = (self.total_dist_time / self.frame_count) * 1000
                avg_safe = (self.total_safety_time / self.frame_count) * 1000
                avg_total = avg_cap + avg_yolo + avg_dist + avg_safe

                print("\n" + "="*50)
                print(f"LATENCY AVERAGES (Over {self.frame_count} Frames):")
                print(f"1. Image Capture:     {avg_cap:.2f} ms")
                print(f"2. YOLO Inference:    {avg_yolo:.2f} ms")
                print(f"3. Distance Est:      {avg_dist:.2f} ms")
                print(f"4. Safety Decision:   {avg_safe:.2f} ms")
                print("-" * 50)
                print(f"TOTAL SYSTEM LATENCY: {avg_total:.2f} ms")
                print("="*50 + "\n")
        

def main(args=None):
    rclpy.init(args=args)
    node = YoloHumanDetection()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        cv2.destroyAllWindows()
        rclpy.shutdown()

if __name__ == '__main__':
    main()