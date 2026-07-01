#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import Int32
from controller_manager_msgs.srv import SwitchController
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

class UR3Motion(Node):
    def __init__(self):
        super().__init__('ur3_motion_node')

        self.publisher = self.create_publisher(
            JointTrajectory,
            '/scaled_joint_trajectory_controller/joint_trajectory',
            10
        )
        
        self.create_subscription(
            Int32,
            '/safety_state',
            self.safety_callback,
            10
        )
        
        self.switch_client = self.create_client(SwitchController, '/controller_manager/switch_controller')
        while not self.switch_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('Waiting for controller switch service...')
        
        self.timer = self.create_timer(4.0, self.send_trajectory)

        self.state = 0
        self.safety_state = 0

    def safety_callback(self, msg):
        new_state = msg.data
        if new_state == self.safety_state:
            return  
        
        old_state = self.safety_state
        self.safety_state = new_state

        request = SwitchController.Request()
        request.strictness = SwitchController.Request.STRICT

        if new_state == 2:
            self.get_logger().error("Emergency stop ACTIVATED!")
            request.deactivate_controllers = ['scaled_joint_trajectory_controller']
            request.activate_controllers = []
        elif old_state == 2 and new_state < 2:
            self.get_logger().info("Safety cleared, restarting controller...")
            request.deactivate_controllers = []
            request.activate_controllers = ['scaled_joint_trajectory_controller']

        self.switch_client.call_async(request)

    def send_trajectory(self):
        if self.safety_state == 2:
            self.get_logger().warn("Cannot send trajectory: Safety stop is ACTIVE!")
            return

        duration = 1 if self.safety_state == 0 else 3

        msg = JointTrajectory()
        msg.joint_names = [
            'shoulder_pan_joint',
            'shoulder_lift_joint',
            'elbow_joint',
            'wrist_1_joint',
            'wrist_2_joint',
            'wrist_3_joint'
        ]

        point = JointTrajectoryPoint()

        if self.state == 0:
            point.positions = [1.5, -1.8, 1.8, -1.5, 1.5, 1.5]
            self.state = 1
        else:
            point.positions = [-1.5, -1.0, 1.0, -1.0, -1.5, -1.5]
            self.state = 0

        # ROS 2 strict duration assignment
        point.time_from_start.sec = int(duration)
        point.time_from_start.nanosec = 0

        msg.points.append(point)
        self.publisher.publish(msg)

        if self.safety_state == 0:
            self.get_logger().info("SAFE: Fast Motion")
        elif self.safety_state == 1:
            self.get_logger().info("WARNING: Slow Motion")

def main(args=None):
    rclpy.init(args=args)
    node = UR3Motion()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()