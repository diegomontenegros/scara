import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from geometry_msgs.msg import PoseStamped
from rclpy.qos import QoSProfile
import math
import numpy as np
from sensor_msgs.msg import JointState # referencia


class TranslateNode(Node):
    def __init__(self):
        super().__init__('translate_node')
        
        # ---- State ----
        self.px = 0.0  # mm
        self.py = 0.0  # mm
        self.pz = 0.0  # mm (no conversion needed for z)
        

        # ---- Pub/Sub ----
        qos = QoSProfile(depth=10)
        
        self.create_subscription(PoseStamped, 'goal_pose', self._desired_pos_callback_stm, qos)
        
        self.publisher_type_twist = self.create_publisher(Twist, 'goal_pose_twist', qos)
    

    def _desired_pos_callback_stm(self, msg: PoseStamped):
            """
            Callback for desired position topic
            """
            self.px = msg.pose.position.x * 1000.0  # m to mm
            self.py = msg.pose.position.y * 1000.0  # m to mm
            self.pz = msg.pose.position.z * 1000.0

            self.get_logger().debug(f'Received desired position: x={self.px:.2f}mm, y={self.py:.2f}mm, z={self.pz:.2f}mm')

            # Create and publish Twist message
            tw = Twist()
            tw.linear.x = self.px
            tw.linear.y = self.py
            tw.linear.z = self.pz
            
            self.publisher_type_twist.publish(tw)           

def main(args=None):
    rclpy.init(args=args)
    node = TranslateNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()