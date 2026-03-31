import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
from ultralytics import YOLO
import numpy as np

class FusionNode(Node):
    def __init__(self):
        super().__init__('fusion_node')
        self.bridge = CvBridge()
        self.model = YOLO('yolov8n.pt') 
        
        # Camera Intrinsics (Calculated from our Gazebo SDF FOV and Resolution)
        self.fx = 554.25
        self.fy = 554.25
        self.cx = 320.0
        self.cy = 240.0
        
        # Store the latest depth image in memory
        self.latest_depth = None
        
        # Subscribe to the Depth topic
        self.create_subscription(Image, '/rgbd_camera/depth_image', self.depth_callback, 10)
        
        # Subscribe to the RGB Camera topic
        self.create_subscription(Image, '/rgbd_camera/image', self.rgb_callback, 10)
        
        self.get_logger().info('3D Sensor Fusion Node Started! Awaiting objects...')

    def depth_callback(self, msg):
        # Convert ROS depth image to Numpy array (32-bit floats representing meters)
        self.latest_depth = self.bridge.imgmsg_to_cv2(msg, desired_encoding='32FC1')

    def rgb_callback(self, msg):
        # Ensure we have depth data before processing images
        if self.latest_depth is None:
            return

        # Run YOLO on the RGB image
        cv_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        results = self.model(cv_image, verbose=False)
        
        for r in results:
            for box in r.boxes:
                # 1. Get 2D Bounding Box Coordinates
                x1, y1, x2, y2 = box.xyxy[0].tolist()
                cls_name = self.model.names[int(box.cls[0])]
                
                # 2. Calculate the center pixel (u, v) of the detected object
                u = int((x1 + x2) / 2)
                v = int((y1 + y2) / 2)
                
                # 3. Ensure the pixel is within the 640x480 screen bounds
                if 0 <= u < 640 and 0 <= v < 480:
                    # Lookup the exact depth (Z) at that pixel
                    Z = self.latest_depth[v, u]
                    
                    # Ignore invalid depth readings (infinity or NaN)
                    if np.isnan(Z) or np.isinf(Z) or Z <= 0.0:
                        continue
                        
                    # 4. Math: Convert 2D pixel to 3D Space (Pinhole Model)
                    X_vis = (u - self.cx) * Z / self.fx
                    Y_vis = (v - self.cy) * Z / self.fy
                    
                    # 5. Translate Vision frame to Standard Robotics frame (X is forward)
                    X_rob = Z
                    Y_rob = -X_vis
                    Z_rob = -Y_vis
                    
                    # Output the data!
                    self.get_logger().info(f'\n--- Object Detected: {cls_name.upper()} ---')
                    self.get_logger().info(f'Distance (Forward): {X_rob:.2f} meters')
                    self.get_logger().info(f'Lateral (Left/Right): {Y_rob:.2f} meters')
                    self.get_logger().info(f'Vertical (Up/Down):   {Z_rob:.2f} meters')

def main(args=None):
    rclpy.init(args=args)
    node = FusionNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
