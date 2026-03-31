import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
from ultralytics import YOLO

class YoloNode(Node):
    def __init__(self):
        super().__init__('yolo_node')
        self.bridge = CvBridge()
        
        # Download and load the lightweight YOLOv8 nano model
        self.get_logger().info('Loading YOLOv8 model...')
        self.model = YOLO('yolov8n.pt') 
        
        # Subscribe to the Ignition camera topic
        self.subscription = self.create_subscription(
            Image,
            '/camera',
            self.image_callback,
            10)
            
        # Publish the AI-annotated video stream
        self.publisher = self.create_publisher(Image, '/perception/yolo_image', 10)
        self.get_logger().info('YOLOv8 Perception Node is running and waiting for images!')

    def image_callback(self, msg):
        # 1. Convert ROS Image message to OpenCV format
        cv_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        
        # 2. Run YOLOv8 inference (detect objects)
        results = self.model(cv_image, verbose=False)
        
        # 3. Draw bounding boxes and labels directly on the image
        annotated_frame = results[0].plot()
        
        # 4. Convert the annotated image back to ROS format and publish
        img_msg = self.bridge.cv2_to_imgmsg(annotated_frame, encoding='bgr8')
        self.publisher.publish(img_msg)

def main(args=None):
    rclpy.init(args=args)
    node = YoloNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
