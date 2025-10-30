import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from rclpy.qos import QoSProfile

class TranslateTeleopNode(Node):
    def __init__(self):
        super().__init__('translate_teleop_node')
        
        # ---- State ----
        self.px = 0.0  # mm
        self.py = 0.0  # mm
        self.pz = 0.0  # mm (no conversion needed for z)
        

        # ---- Pub/Sub ----
        qos = QoSProfile(depth=10)
        
        self.create_subscription(Twist, 'cmd_vel', self._desired_pos_callback_stm, qos)
        
        self.publisher_type_twist = self.create_publisher(Twist, 'desired_pos', qos)
    

    def _desired_pos_callback_stm(self, msg: Twist):
            """
            Callback for desired position topic
            """
            self.px = msg.linear.x
            self.py = msg.angular.z
            self.pz = msg.linear.z

            self.get_logger().debug(f'Received desired position: x={self.px:.2f}mm, y={self.py:.2f}mm, z={self.pz:.2f}mm')

            # Create and publish Twist message
            tw = Twist()
            tw.linear.x = self.px
            tw.linear.y = self.py
            tw.linear.z = self.pz
            
            self.publisher_type_twist.publish(tw)           

def main(args=None):
    rclpy.init(args=args)
    node = TranslateTeleopNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()