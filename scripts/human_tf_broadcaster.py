#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TransformStamped, Pose
import tf2_ros

class PerfectHumanTFBroadcaster(Node):
    def __init__(self):
        super().__init__('perfect_human_tf_broadcaster')
        
        self.tf_broadcaster = tf2_ros.TransformBroadcaster(self)
        
        # Subscribe directly to the bridged topic from Modern Gazebo
        self.create_subscription(Pose, '/model/human_shadow/pose', self.pose_callback, 10)
        self.get_logger().info("Perfect Ground-Truth TF Broadcaster Started! Listening to shadow pose...")

    def pose_callback(self, msg):
        try:
            # Create the transform message
            t = TransformStamped()
            
            # Timestamp and frame names
            t.header.stamp = self.get_clock().now().to_msg()
            t.header.frame_id = 'world'
            t.child_frame_id = 'human'

            # Copy translation coordinates directly from the Pose message
            t.transform.translation.x = msg.position.x
            t.transform.translation.y = msg.position.y
            t.transform.translation.z = msg.position.z
            
            # Copy rotation directly
            t.transform.rotation = msg.orientation

            # Broadcast it to the TF Tree
            self.tf_broadcaster.sendTransform(t)

        except Exception as e:
            self.get_logger().warn(f"Error broadcasting TF: {e}")

def main(args=None):
    rclpy.init(args=args)
    node = PerfectHumanTFBroadcaster()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()