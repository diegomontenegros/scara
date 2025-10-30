import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from rclpy.qos import QoSProfile
import math
import numpy as np
from sensor_msgs.msg import JointState # referencia
from nav_msgs.msg import Path
from geometry_msgs.msg import PoseStamped


class ScaraInverseKinematics(Node):
    def __init__(self):
        super().__init__('scara_inverse_kinematics')
        
        # ---- Parameters (declare + get) ----
        self.declare_parameter('r1', 155)                 # Length of first arm (mm)
        self.declare_parameter('r2', 130)                 # Length of second arm (mm)

        self.l1 = float(self.get_parameter('r1').value)
        self.l2 = float(self.get_parameter('r2').value)
        
        # ---- State ----
        # Desired position (initially in mm, converted to cm for calculations)
        self.px = 0.0  # mm
        self.py = 285  # mm
        self.pz = 0.0  # mm (no conversion needed for z)
        
        # Output joint configuration
        self.th1 = 0.0  # rad
        self.th2 = 0.0  # rad
        self.flag = False 

        # ---- Pub/Sub ----
        qos = QoSProfile(depth=10)
        self.create_subscription(Twist, 'desired_points', self._desired_pos_callback, qos)
        
        
        self.publisher_inv_kin = self.create_publisher(Twist, 'inv_kin', qos)
        self.joint_state_pub = self.create_publisher(
            msg_type=JointState,
            topic="joint_states",
            qos_profile=qos
        )
        self.joint_state_msg = JointState()
        self.joint_state_msg.header.frame_id = "base_link"
        self.joint_state_msg.name = ["brazo1_joint", "brazo2_joint", "prismatic_joint"]
        self.path_pub = self.create_publisher(Path, "scara_path", qos)
        self.path_msg = Path()
        self.path_msg.header.frame_id = "base_link"   # o "world", según tu TF
        
        
        # ---- Timer ----
        self.last_time = None
        self.dt = 0.025
        self.timer = self.create_timer(self.dt, self.publish_inverse_kinematics)
        
        self.get_logger().info(f'SCARA Inverse Kinematics node started')
        self.get_logger().info(f'Robot parameters: r1={self.l1}cm, r2={self.l2}cm')

    def _2r_inverse_kinematics(self):
        """
        Inverse kinematics for a 2R robot manipulator
        px, py are the desired end-effector positions (in cm)
        th1, th2 are the resulting joint variables (angles in rad)
        """
        d = (np.power(self.px,2) + np.power(self.py,2) - np.power(self.l1,2) - np.power(self.l2,2))/(2*self.l1*self.l2)
        d = np.clip(d, -1.0, 1.0)
        theta_2 = np.arctan2(np.sqrt(1 - np.power(d,2)),d)
        theta_1 = np.arctan2(self.py,self.px) - np.arctan2(np.sin(theta_2)*self.l2,(self.l1 + np.cos(theta_2)*self.l2))


        # now = self.get_clock().now()
        # js = JointState()
        # js.header.stamp = now.to_msg()
        # js.name = ["brazo1_joint", "brazo2_joint", "prismatic_joint"]
        # js.position = [theta_1, theta_2, 0.]
        # # js.velocity = [w_l, w_r]
        # self.pub_js.publish(js)

        self.th1 = theta_1
        self.th2 = theta_2
        
    def _desired_pos_callback(self, msg: Twist):
        """
        Callback for desired position topic
        Converts input from mm to cm for x,y and keeps z in mm
        """
        # Convert from mm to cm for x and y coordinates
        self.px = msg.linear.x # recibe del Twist el dato en mm
        self.py = msg.linear.y # recibe del Twist el dato en mm
        self.pz = msg.linear.z # recibe del Twist el dato en mm
        
        self.get_logger().debug(f'Received desired position: x={self.px:.2f}mm, y={self.py:.2f}mm, z={self.pz:.2f}mm')
        
        if not self.flag:
            self.flag = True


    def publish_inverse_kinematics(self):
        """
        Timer callback to compute and publish inverse kinematics
        """
        now = self.get_clock().now()
        if self.last_time is None:
            self.last_time = now
            return

        dt = (now - self.last_time).nanoseconds * 1e-9
        self.last_time = now
        if dt <= 0.0:
            return

        # Calculate inverse kinematics
        self._2r_inverse_kinematics()
        
        # Create and publish Twist message
        tw = Twist()
        tw.linear.x = self.th1
        tw.linear.y = self.th2
        tw.linear.z = self.pz/1000  # Convert mm to meters for prismatic joint
        
        self.publisher_inv_kin.publish(tw)

        # Pose del efector final
        pose = PoseStamped()
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.header.frame_id = "base_link"  # debe coincidir con tu TF principal
        pose.pose.position.x = self.px / 1000.0   # convertir mm → m
        pose.pose.position.y = self.py / 1000.0
        pose.pose.position.z = self.pz / 1000.0
        pose.pose.orientation.w = 1.0  # sin rotación (identidad)

        # Añadir al Path y publicar
        self.path_msg.poses.append(pose)
        if len(self.path_msg.poses) > 1000:
            self.path_msg.poses.pop(0)
        self.path_msg.header.stamp = pose.header.stamp
        self.path_pub.publish(self.path_msg)
        
        self.get_logger().debug(f'Published joint angles: th1={math.degrees(self.th1):.2f}°, th2={math.degrees(self.th2):.2f}°, z={self.pz:.2f}mm')
        self.joint_state_publisher()

    def joint_state_publisher(self):
        
        # header
        now = self.get_clock().now()

        self.joint_state_msg.header.stamp = now.to_msg()

        # position
        self.joint_state_msg.position = [self.th1, self.th2, self.pz/1000.]  # Convert mm to meters for prismatic joint
        self.joint_state_msg.velocity = [0.0, 0.0, 0.0] # Placeholder, set to zero or actual velocity if available
        self.joint_state_msg.effort = [0.0, 0.0, 0.0] # Placeholder, set to zero or actual effort if available
        
        # publish the message
        self.joint_state_pub.publish(self.joint_state_msg)


def main(args=None):
    rclpy.init(args=args)
    node = ScaraInverseKinematics()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()