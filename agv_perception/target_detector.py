#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, CameraInfo
from geometry_msgs.msg import PointStamped
from cv_bridge import CvBridge
import cv2
import numpy as np
import message_filters

class TargetDetector(Node):
    def __init__(self):
        super().__init__('target_detector')
        self.bridge = CvBridge()

        # 1. Subscribe to RGB, Depth, and Camera Info simultaneously
        self.image_sub = message_filters.Subscriber(self, Image, '/rgbd_camera/image')
        self.depth_sub = message_filters.Subscriber(self, Image, '/rgbd_camera/depth_image')
        self.info_sub = message_filters.Subscriber(self, CameraInfo, '/rgbd_camera/camera_info')

        # 2. Synchronize the feeds (wait for frames that have matching timestamps)
        self.ts = message_filters.ApproximateTimeSynchronizer(
            [self.image_sub, self.depth_sub, self.info_sub], queue_size=10, slop=0.1)
        self.ts.registerCallback(self.sync_callback)

        # 3. Publishers
        self.image_pub = self.create_publisher(Image, '/perception/annotated_image', 10)
        self.target_pub = self.create_publisher(PointStamped, '/perception/target_location', 10)
        
        self.get_logger().info("3D Visual Cortex Online: Hunting for Red Targets...")

    def sync_callback(self, rgb_msg, depth_msg, info_msg):
        try:
            # Convert ROS images to OpenCV formats
            frame = self.bridge.imgmsg_to_cv2(rgb_msg, "bgr8")
            depth_image = self.bridge.imgmsg_to_cv2(depth_msg, "32FC1") # 32-bit float (meters)

            # Isolate Red
            hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
            mask1 = cv2.inRange(hsv, np.array([0, 120, 70]), np.array([10, 255, 255]))
            mask2 = cv2.inRange(hsv, np.array([170, 120, 70]), np.array([180, 255, 255]))
            mask = mask1 + mask2

            contours, _ = cv2.findContours(mask, cv2.RETR_TREE, cv2.CHAIN_APPROX_SIMPLE)

            if contours:
                largest_contour = max(contours, key=cv2.contourArea)
                if cv2.contourArea(largest_contour) > 500:
                    x, y, w, h = cv2.boundingRect(largest_contour)
                    cx, cy = x + (w//2), y + (h//2)

                    # --- THE 3D MATH ---
                    z = float(depth_image[cy, cx])

                    if not np.isnan(z) and z > 0.0:
                        # Extract camera lens parameters
                        fx = info_msg.k[0]
                        fy = info_msg.k[4]
                        px = info_msg.k[2]
                        py = info_msg.k[5]

                        # Deproject pixel to 3D space (OpenCV Optical Frame)
                        real_x = (cx - px) * z / fx
                        real_y = (cy - py) * z / fy
                        real_z = z

                        # Draw the targeting UI
                        cv2.rectangle(frame, (x, y), (x+w, y+h), (0, 255, 0), 2)
                        cv2.circle(frame, (cx, cy), 5, (255, 0, 0), -1)
                        cv2.putText(frame, f"DIST: {z:.2f}m", (x, y-10), 
                                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)

                        # Publish the physical 3D coordinate to the ROS network
                        target_msg = PointStamped()
                        target_msg.header.stamp = rgb_msg.header.stamp
                        target_msg.header.frame_id = 'camera_depth_frame'
                        
                        # --- THE CRITICAL MATH SWAP ---
                        # Map OpenCV Optical Axes to ROS Kinematic Axes
                        target_msg.point.x = real_z        # ROS X is Forward (Depth)
                        target_msg.point.y = -real_x       # ROS Y is Left
                        target_msg.point.z = -real_y       # ROS Z is Up
                        
                        self.target_pub.publish(target_msg)
                        
                        self.get_logger().info(f"Target Locked -> FORWARD: {target_msg.point.x:.2f}m, LEFT: {target_msg.point.y:.2f}m")

            # Publish the annotated video stream
            annotated_msg = self.bridge.cv2_to_imgmsg(frame, "bgr8")
            self.image_pub.publish(annotated_msg)

        except Exception as e:
            pass # Keep terminal clean if a frame drops

def main(args=None):
    rclpy.init(args=args)
    node = TargetDetector()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
