import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Float32
from cv_bridge import CvBridge
import cv2
import numpy as np

class FusionNode(Node):
    def __init__(self):
        super().__init__('fusion_node')
        self.bridge = CvBridge()
        
        self.fx, self.fy = 554.25, 554.25
        self.cx, self.cy = 320.0, 240.0
        self.latest_depth = None
        
        self.create_subscription(Image, '/rgbd_camera/depth_image', self.depth_callback, 10)
        self.create_subscription(Image, '/rgbd_camera/image', self.rgb_callback, 10)
        
        self.obstacle_pub = self.create_publisher(Float32, '/perception/closest_obstacle', 10)
        self.debug_pub = self.create_publisher(Image, '/perception/debug_image', 10)
        
        self.get_logger().info('Ultra-Fast OpenCV Fusion Node Started!')

    def depth_callback(self, msg):
        self.latest_depth = self.bridge.imgmsg_to_cv2(msg, desired_encoding='32FC1')

    def rgb_callback(self, msg):
        if self.latest_depth is None:
            return

        cv_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        
        # 1. Convert BGR to HSV for reliable color tracking
        hsv = cv2.cvtColor(cv_image, cv2.COLOR_BGR2HSV)
        
        # 2. Define the color RED in HSV space (Red wraps around the HSV spectrum)
        lower_red1 = np.array([0, 100, 100])
        upper_red1 = np.array([10, 255, 255])
        lower_red2 = np.array([160, 100, 100])
        upper_red2 = np.array([180, 255, 255])
        
        mask1 = cv2.inRange(hsv, lower_red1, upper_red1)
        mask2 = cv2.inRange(hsv, lower_red2, upper_red2)
        full_mask = mask1 + mask2
        
        # 3. Find the blobs of red pixels
        contours, _ = cv2.findContours(full_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        
        if contours:
            # Assume the largest red blob is our target box
            largest_contour = max(contours, key=cv2.contourArea)
            area = cv2.contourArea(largest_contour)
            
            # Ignore tiny specks of noise
            if area > 500:
                x, y, w, h = cv2.boundingRect(largest_contour)
                
                # Calculate the exact center pixel (u, v) of the bounding box
                u = int(x + w / 2)
                v = int(y + h / 2)
                
                # Draw a green box and a blue center dot on the debug image
                cv2.rectangle(cv_image, (x, y), (x + w, y + h), (0, 255, 0), 2)
                cv2.circle(cv_image, (u, v), 5, (255, 0, 0), -1)
                
                # 4. Sensor Fusion: Grab the 3D depth at that specific pixel
                Z = self.latest_depth[v, u]
                
                if not np.isnan(Z) and not np.isinf(Z) and Z > 0.0:
                    distance = float(Z)
                    self.get_logger().info(f'Tracking RED BOX at {distance:.2f}m')
                    
                    dist_msg = Float32()
                    dist_msg.data = distance
                    self.obstacle_pub.publish(dist_msg)
                else:
                    self.get_logger().warn("Red box found, but depth reading is invalid.")
        else:
            self.get_logger().info('No red detected.', throttle_duration_sec=1.0)

        # 5. Publish the debug image stream
        debug_msg = self.bridge.cv2_to_imgmsg(cv_image, encoding="bgr8")
        self.debug_pub.publish(debug_msg)

def main(args=None):
    rclpy.init(args=args)
    node = FusionNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
