#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import Int32, Float32
from sensor_msgs.msg import JointState
import tf2_ros
import csv
import time
import os
import math

class PerformanceLogger(Node):
    def __init__(self):
        super().__init__('performance_logger')

        self.estimated_distance = -1.0
        self.true_distance = -1.0
        self.current_state = 0
        self.current_robot_speed = 0.0
        self.start_time = time.time()

        # Subscribers
        self.create_subscription(Float32, '/human_distance', self.dist_callback, 10)
        self.create_subscription(Int32, '/safety_state', self.state_callback, 10)
        self.create_subscription(JointState, '/joint_states', self.joint_callback, 10)

        # --- PROFESSIONAL ROS 2 TF2 LISTENER ---
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        # Setup CSV
        log_dir = os.path.expanduser('~/ur3_ws/src/ur3_safety_monitor/log')
        os.makedirs(log_dir, exist_ok=True)
        self.csv_filename = os.path.join(log_dir, 'master_performance_log.csv')
        
        self.file = open(self.csv_filename, 'w', newline='')
        self.writer = csv.writer(self.file)
        self.writer.writerow(['Time_Seconds', 'True_Distance_m', 'Estimated_Distance_m', 'Error_m', 'Safety_State', 'Max_Joint_Velocity_rad_s'])

        self.timer = self.create_timer(0.1, self.log_data)
        self.get_logger().info("Professional TF2 Ground-Truth Tracker Initialized!")

    def dist_callback(self, msg):
        self.estimated_distance = msg.data

    def state_callback(self, msg):
        self.current_state = msg.data

    def joint_callback(self, msg):
        if msg.velocity:
            self.current_robot_speed = max([abs(v) for v in msg.velocity])

    def log_data(self):
        # Fetch absolute ground truth directly from the TF Tree!
        try:
            # We ask ROS 2 for the exact physical distance between the robot base and the human
            t = self.tf_buffer.lookup_transform('base_link', 'human', rclpy.time.Time())
            
            dx = t.transform.translation.x
            dy = t.transform.translation.y
            dz = t.transform.translation.z
            
            # Exact 3D Euclidean Distance
            self.true_distance = math.sqrt(dx*dx + dy*dy + dz*dz)

        except tf2_ros.TransformException as ex:
            # If the human isn't broadcasting its location, this will tell us what IS broadcasting!
            self.get_logger().warn(
                f"Waiting for Ground Truth TF... Available frames:\n{self.tf_buffer.all_frames_as_yaml()}", 
                throttle_duration_sec=3.0
            )
            return  # Skip logging until TF is established

        if self.estimated_distance > 0 and self.true_distance > 0:
            elapsed_time = round(time.time() - self.start_time, 2)
            error = abs(self.true_distance - self.estimated_distance)
            
            self.writer.writerow([
                elapsed_time, 
                round(self.true_distance, 3), 
                round(self.estimated_distance, 3),
                round(error, 3),
                self.current_state,
                round(self.current_robot_speed, 4)
            ])
            self.file.flush()
            
            self.get_logger().info(
                f"YOLO Est: {self.estimated_distance:.2f}m | TF True: {self.true_distance:.2f}m | Error: {error:.2f}m", 
                throttle_duration_sec=1.0
            )

def main(args=None):
    rclpy.init(args=args)
    node = PerformanceLogger()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("Saving log and shutting down...")
    finally:
        node.file.close()
        node.destroy_node()
        try:
            rclpy.shutdown()
        except Exception:
            pass

if __name__ == '__main__':
    main()