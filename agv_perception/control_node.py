import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32
from geometry_msgs.msg import Twist

class ControlNode(Node):
    def __init__(self):
        super().__init__('control_node')
        
        self.subscription = self.create_subscription(
            Float32, '/perception/closest_obstacle', self.obstacle_callback, 10)
            
        # UPGRADE: Publish directly to the target_box to simulate relative motion!
        self.cmd_pub = self.create_publisher(Twist, '/target_box/cmd_vel', 10)
        
        self.safe_distance = 3.5 # Brake if anything gets closer than this
        self.latest_distance = 999.0
        
        self.timer = self.create_timer(0.1, self.control_loop)
        
        self.get_logger().info('Autonomous Control System Active. System nominal.')

    def obstacle_callback(self, msg):
        self.latest_distance = msg.data

    def control_loop(self):
        twist = Twist()
        
        if self.latest_distance < self.safe_distance:
            # EMERGENCY BRAKE! (Stop the relative motion)
            twist.linear.x = 0.0
            self.get_logger().warn(f'OBSTACLE AT {self.latest_distance:.2f}m! BRAKING ENGAGED!')
        else:
            # PATH CLEAR: Bring box closer (Simulate driving forward)
            twist.linear.x = -0.3
            self.get_logger().info('Path clear. Driving forward...')
            
        self.cmd_pub.publish(twist)

def main(args=None):
    rclpy.init(args=args)
    node = ControlNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
