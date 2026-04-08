import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist

class BoxMover(Node):
    def __init__(self):
        super().__init__('box_mover')
        # We publish to the topic the bridge is listening to
        self.publisher_ = self.create_publisher(Twist, '/target_box/cmd_vel', 10)
        timer_period = 0.1  # 10Hz
        self.timer = self.create_timer(timer_period, self.timer_callback)
        self.get_logger().info('Sending continuous move commands to the red box...')

    def timer_callback(self):
        msg = Twist()
        msg.linear.x = -0.3  # Move towards camera at 0.3 m/s
        self.publisher_.publish(msg)

def main(args=None):
    rclpy.init(args=args)
    box_mover = BoxMover()
    rclpy.spin(box_mover)
    box_mover.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
