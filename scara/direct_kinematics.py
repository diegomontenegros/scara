import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from geometry_msgs.msg import Twist
from rclpy.qos import QoSProfile
import math
import numpy as np
from nav_msgs.msg import Path
from geometry_msgs.msg import PoseStamped


class ScaraDirectKinematics(Node):
    def __init__(self):
        super().__init__('direct_kinematics')
        
        # ---- State ----
        self.pj1 = 0.0
        self.vj1 = 0.0 
        self.pj2 = 0.0
        self.vj2 = 0.0
        self.pj3 = 0.0

        # desired position
        self.ideal_x = 0.0
        self.ideal_y = 0.0
        self.ideal_z = 0.0

        # ---- Transformations ----
        self.endEffector_x = 0.0
        self.endEffector_y = 0.0
        self.endEffector_z = 0.0
   
        self.dh_matrix = np.array([[0, 0, 0.195, 0], [0.155, 0, 0, 0], [0.13, math.pi, 0.044, 0], [0, 0, 0.080, 0]], dtype=float) # [a, alpha, Sj, thetaj]    

        # ---- Pub/Sub ----
        qos = QoSProfile(depth=10)
        self.create_subscription(Twist, 'actual_pos', self._scara_configuration, qos)
        self.create_subscription(Twist, 'twist_mux_out', self.ideal_position_callback, qos)
        self.publisher_joint_states = self.create_publisher(JointState, 'joint_states', qos)
        self.publisher_final_pos = self.create_publisher(Twist, 'final_pos', qos)
        
        # ---- Timer ----
        self.last_time_final_pos = None
        self.dt_final_pos = 0.05
        self.timer_final_pos = self.create_timer(self.dt_final_pos, self.publish_final_pos)

        self.final_pos = Twist()
        self.js = JointState()
        self.js.name = ['brazo1_joint', 'brazo2_joint', 'prismatic_joint']
        self.path_pub = self.create_publisher(Path, "scara_path", qos)
        self.path_msg = Path()
        self.path_msg.header.frame_id = "base_link"   
        self.ideal_path_pub = self.create_publisher(Path, "ideal_path", qos)
        self.ideal_path_msg = Path()
        self.ideal_path_msg.header.frame_id = "base_link"  


    def _T_DH(self, a_ij, alpha_ij, s_i, theta_i):
        cos_theta = math.cos(theta_i)
        sin_theta = math.sin(theta_i)
        cos_alpha = math.cos(alpha_ij)
        sin_alpha = math.sin(alpha_ij)
        T_ij = np.array([
            [cos_theta, -sin_theta, 0, a_ij],
            [cos_alpha * sin_theta, cos_alpha * cos_theta, -sin_alpha, -s_i * sin_alpha],
            [sin_alpha * sin_theta, sin_alpha * cos_theta, cos_alpha, s_i * cos_alpha],
            [0, 0, 0, 1]
        ], dtype=float)
        return T_ij
    

    def _scara_forward_kinematics(self):
        # Update DH matrix with new joint values
        self.dh_matrix[0][3] = self.pj1
        self.dh_matrix[1][3] = self.pj2
        self.dh_matrix[3][2] = self.pj3

        DoF = self.dh_matrix.shape[0]
        T_ij = np.zeros((4, 4, DoF))
        for j in range(DoF):
            T_ij[:, :, j] = self._T_DH(self.dh_matrix[j, 0], self.dh_matrix[j, 1], self.dh_matrix[j, 2], self.dh_matrix[j, 3])

        # Cumulative transformation matrices
        T = np.zeros((4, 4, DoF))
        T[:, :, 0] = T_ij[:, :, 0]
        for i in range(1, DoF):
            T[:, :, i] = T[:, :, i-1] @ T_ij[:, :, i]

        # End-effector pose is T[:, :, -1]
        final_pos_pose = T[:, :, -1]
        
        self.endEffector_x = final_pos_pose[0, 3]
        self.endEffector_y = final_pos_pose[1, 3]
        self.endEffector_z = final_pos_pose[2, 3]

        # Log computed positions for each joint and end effector
        for idx, label in enumerate(["Joint 1", "Joint 2", "Joint 3", "End Effector"]):
            pos = T[:, 3, idx]  # last column, first 3 rows
            self.get_logger().info(f"{label} position: x={pos[0]:.4f} m, y={pos[1]:.4f} m, z={pos[2]:.4f} m")
            
            
    def _scara_configuration(self, msg: Twist):
        # The message sends angular velocity in deg/s. We convert it to rad/s
        # Angular position in deg, we convert it to rad
        # Linear position in mm, we convert it to m
        self.pj1 = msg.linear.x # Joint 1 position (rad)
        self.pj2 = msg.linear.y # Joint 2 position (rad)
        self.pj3 = msg.linear.z
        self.vj1 = msg.angular.x # Joint 1 velocity (rad/s)
        self.vj2 = msg.angular.y # Joint 2 velocity (rad/s)
        # Joint 3 velocity is assumed always 0 (prismatic joint)  

    def ideal_position_callback(self, msg: Twist):
        self.ideal_x = msg.linear.x /1000.0 # en m
        self.ideal_y = msg.linear.y /1000.0
        self.ideal_z = msg.linear.z /1000.0
        
    def publish_final_pos(self):

        self._scara_forward_kinematics()
        
        tw = Twist()
        tw.linear.x = self.endEffector_x * 1000.0 # en mm
        tw.linear.y = self.endEffector_y * 1000.0 # en mm
        tw.linear.z = self.endEffector_z * 1000.0 # en mm
        self.publisher_final_pos.publish(tw)

        # Pose del efector final
        pose = PoseStamped()
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.header.frame_id = "base_link"  
        pose.pose.position.x = self.endEffector_x
        pose.pose.position.y = self.endEffector_y
        pose.pose.position.z = -self.endEffector_z/1000.0
        pose.pose.orientation.w = 1.0  # sin rotación (identidad)

        # Añadir al Path y publicar
        self.path_msg.poses.append(pose)
        if len(self.path_msg.poses) > 1000:
            self.path_msg.poses.pop(0)
        self.path_msg.header.stamp = pose.header.stamp
        self.path_pub.publish(self.path_msg)

        # Pose del efector ideal
        ideal_pose = PoseStamped()
        ideal_pose.header.stamp = self.get_clock().now().to_msg()
        ideal_pose.header.frame_id = "base_link" 
        ideal_pose.pose.position.x = self.ideal_x
        ideal_pose.pose.position.y = self.ideal_y
        ideal_pose.pose.position.z = self.ideal_z
        ideal_pose.pose.orientation.w = 1.0  # sin rotación (identidad

        # Añadir al Path ideal y publicar
        self.ideal_path_msg.poses.append(ideal_pose)
        if len(self.ideal_path_msg.poses) > 1000:
            self.ideal_path_msg.poses.pop(0)
        self.ideal_path_msg.header.stamp = ideal_pose.header.stamp
        self.ideal_path_pub.publish(self.ideal_path_msg)

        self.publish_joint_states()


    def publish_joint_states(self):
        now = self.get_clock().now()

        # Publish joint_states 
        
        self.js.header.stamp = now.to_msg()
        self.js.position = [self.pj1, self.pj2, self.pj3/1000.0]
        self.js.velocity = [self.vj1, self.vj2, 0.0]
        self.publisher_joint_states.publish(self.js)

def main(args=None):
    rclpy.init(args=args)
    node = ScaraDirectKinematics()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()