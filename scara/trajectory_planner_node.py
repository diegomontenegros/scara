import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile
from geometry_msgs.msg import Twist
import numpy as np
import pandas as pd
from scipy.interpolate import CubicSpline

class TrajPlanNode(Node): # Redefine node class
    def __init__(self):
        super().__init__("trajectory_planner_node") # Redefine node name

        # Leer CSV
        csv_path = '/home/diego/ros2_ws_2502/src/scara/csv/dxf_waypoints.csv'
        df = pd.read_csv(csv_path)
        # Suponiendo que el CSV tiene columnas 'x' y 'y'
        self.x_points = df['x'].values
        self.y_points = df['y'].values
        self.t_points = np.linspace(0.0, 1.0, len(self.x_points))
        
        self.traj_duration = 8.0  # segundos totales de la trayectoria

        # Interpolación cúbica
        self.spline_x = CubicSpline(self.t_points, self.x_points)
        self.spline_y = CubicSpline(self.t_points, self.y_points)

        # Parámetros de publicación
        self.delta_t = 0.05  # segundos entre puntos
        self.t_actual = 0.0

        qos = QoSProfile(depth=10)
        self.publisher = self.create_publisher(Twist, 'desired_points', qos)
        self.timer = self.create_timer(self.delta_t, self.publish_next_point)

    def publish_next_point(self):
        if self.t_actual > self.traj_duration:
            self.get_logger().info("Trayectoria completada.")
            self.timer.cancel()
            return
        
        # Convertir tiempo real a normalizado
        t_norm = self.t_actual / self.traj_duration

        x = float(self.spline_x(t_norm))
        y = float(self.spline_y(t_norm))
        msg = Twist()
        msg.linear.x = x
        msg.linear.y = y
        msg.linear.z = 0.0
        self.publisher.publish(msg)
        self.t_actual += self.delta_t 

def main(args=None):
    rclpy.init(args=args)
    node = TrajPlanNode() # object definition (creation)

    rclpy.spin(node)
    rclpy.shutdown()

if __name__ == "__main__":
    main()