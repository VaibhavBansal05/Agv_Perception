#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PointStamped, PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
import tf2_ros
import tf2_geometry_msgs

class TargetPursuit(Node):
    def __init__(self):
        super().__init__('target_pursuit')
        
        # 1. Boot up the Nav2 API
        self.navigator = BasicNavigator()
        
        # 2. Setup TF2 to translate Camera Coordinates into Map Coordinates
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        
        # 3. Listen to the Visual Cortex
        self.subscription = self.create_subscription(
            PointStamped, '/perception/target_location', self.target_callback, 10)
        
        self.hunting = False
        self.get_logger().info("Commander Online. Waiting for visual target lock...")

    def target_callback(self, msg):
        # If we are already driving to a target, ignore new frames
        if self.hunting:
            return 

        self.get_logger().info("Target Acquired! Calculating global intercept coordinates...")
        self.hunting = True

        try:
            # Ask TF2 where the camera is located on the global map
            transform = self.tf_buffer.lookup_transform(
                'map', 
                msg.header.frame_id, 
                rclpy.time.Time(), 
                rclpy.duration.Duration(seconds=1.0))
            
            # Translate the "2 meters in front of me" into "Map Coordinate X, Y"
            global_target = tf2_geometry_msgs.do_transform_point(msg, transform)
            
            # Create the official Nav2 Driving Goal
            goal_pose = PoseStamped()
            goal_pose.header.frame_id = 'map'
            goal_pose.header.stamp = self.navigator.get_clock().now().to_msg()
            
            # Set the destination (We drive exactly to the box's coordinates)
            # (Nav2's obstacle avoidance will naturally stop us right in front of it)
            goal_pose.pose.position.x = global_target.point.x
            goal_pose.pose.position.y = global_target.point.y
            goal_pose.pose.orientation.w = 1.0 # Face forward
            
            self.get_logger().info(f"Intercept Course Set -> Map X: {goal_pose.pose.position.x:.2f}, Y: {goal_pose.pose.position.y:.2f}")
            self.get_logger().info("Engaging Autopilot...")
            
            # Send the order to the Nav2 Brain!
            self.navigator.goToPose(goal_pose)

        except Exception as e:
            self.get_logger().error(f"Failed to calculate intercept: {e}")
            self.hunting = False

def main(args=None):
    rclpy.init(args=args)
    node = TargetPursuit()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
