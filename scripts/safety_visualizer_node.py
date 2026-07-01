#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from visualization_msgs.msg import Marker, MarkerArray

class SafetyVisualizer(Node):
    def __init__(self):
        super().__init__('safety_visualizer')
        # Publisher for the RViz markers
        self.publisher_ = self.create_publisher(MarkerArray, '/safety_markers', 10)
        
        # Publish the bubbles at 10Hz so they stay active in RViz
        self.timer = self.create_timer(0.1, self.publish_markers)
        self.get_logger().info("Publishing 3D Safety Bubbles to RViz...")

    def publish_markers(self):
        marker_array = MarkerArray()

        # --- 1. YELLOW WARNING ZONE (2.5m Radius = 5.0m Diameter) ---
        warn_marker = Marker()
        warn_marker.header.frame_id = "base_link"  # Centers the bubble on the UR3 base
        warn_marker.header.stamp = self.get_clock().now().to_msg()
        warn_marker.ns = "safety_zones"
        warn_marker.id = 0
        warn_marker.type = Marker.SPHERE
        warn_marker.action = Marker.ADD
        warn_marker.pose.position.x = 0.0
        warn_marker.pose.position.y = 0.0
        warn_marker.pose.position.z = 0.0
        # Scale in RViz is the diameter (so radius * 2)
        warn_marker.scale.x = 5.0
        warn_marker.scale.y = 5.0
        warn_marker.scale.z = 5.0
        # Color: Yellow (Red + Green), completely transparent (Alpha = 0.2)
        warn_marker.color.r = 1.0
        warn_marker.color.g = 1.0
        warn_marker.color.b = 0.0
        warn_marker.color.a = 0.2 

        # --- 2. RED DANGER ZONE (1.5m Radius = 3.0m Diameter) ---
        danger_marker = Marker()
        danger_marker.header.frame_id = "base_link"
        danger_marker.header.stamp = self.get_clock().now().to_msg()
        danger_marker.ns = "safety_zones"
        danger_marker.id = 1
        danger_marker.type = Marker.SPHERE
        danger_marker.action = Marker.ADD
        danger_marker.pose.position.x = 0.0
        danger_marker.pose.position.y = 0.0
        danger_marker.pose.position.z = 0.0
        danger_marker.scale.x = 3.0
        danger_marker.scale.y = 3.0
        danger_marker.scale.z = 3.0
        # Color: Red, slightly less transparent so it stands out (Alpha = 0.3)
        danger_marker.color.r = 1.0
        danger_marker.color.g = 0.0
        danger_marker.color.b = 0.0
        danger_marker.color.a = 0.3 

        # Add both to the array and publish
        marker_array.markers.append(warn_marker)
        marker_array.markers.append(danger_marker)
        self.publisher_.publish(marker_array)

def main(args=None):
    rclpy.init(args=args)
    node = SafetyVisualizer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()