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

        self.error_m1 = 0.0
        self.error_m2 = 0.0
        self.wait_cont = 0

        # Leer CSV
        csv_path = '/home/diego/ros2_ws_2502/src/scara/csv/dxf_waypoints.csv'
        df = pd.read_csv(csv_path)
        # Suponiendo que el CSV tiene columnas 'x' y 'y'
        self.x_points = df['x'].values
        self.y_points = df['y'].values
        self.t_points = np.linspace(0.0, 1.0, len(self.x_points))
        self.id_points = df['entity_id'].values
        self.unique_ids = np.unique(self.id_points)
        self.splines = {}

        # Parámetros de publicación
        self.delta_t = 0.005  # segundos entre puntos
        self.t_actual = 0.0
        self.id_actual = 0

        # Dividir los puntos X y Y en segmentos dependiendo de entity_id
        for entity_id in self.unique_ids:
            mask = self.id_points == entity_id
            x_segment = self.x_points[mask]
            y_segment = self.y_points[mask]
            t_segment = np.linspace(float(entity_id), float(entity_id + 1 - self.delta_t), len(x_segment))
            # Crear splines cúbicas para cada segmento en un diccionario
            self.splines[entity_id] = {
                "spline_x": CubicSpline(t_segment, x_segment),
                "spline_y": CubicSpline(t_segment, y_segment)
            }

        qos = QoSProfile(depth=10)
        self.publisher = self.create_publisher(Twist, 'desired_points', qos)
        self.subscriber = self.create_subscription(Twist, 'error_control',self.error_callback, qos)
    
    def publish_point(self, z: float):
        x = float(self.splines[self.id_actual]["spline_x"](self.t_actual))
        y = float(self.splines[self.id_actual]["spline_y"](self.t_actual))
        msg = Twist()
        msg.linear.x = x
        msg.linear.y = y
        msg.linear.z = z
        self.publisher.publish(msg)

    def error_callback(self, msg: Twist):
        self.error_m1 = msg.linear.z
        self.error_m2 = msg.angular.x
        # Dejar de publicar si se ha llegado al final del trayecto (si t_actual supera el último entity_id + 0.95)
        if self.t_actual > self.unique_ids[-1] + 1 - self.delta_t:
            self.t_actual = self.unique_ids[-1] + 1 - self.delta_t
            self.publish_point(30.0)  # Levantar z al final
            self.get_logger().info('Trayectoria completada.')
            self.get_logger().info(f'Tiempo final: {self.t_actual}')
            self.destroy_node()  # Cierra el nodo
            rclpy.shutdown()  
            return
        #obtener id actual
        self.id_actual = int(self.t_actual)
        # Publicar siguiente punto si el la bandera de error es 1 en ambos motores
        if self.error_m1 == 1.0 and self.error_m2 == 1.0:
            if self.t_actual != 0.0: # No incrementar en la primera iteracion
                self.t_actual += self.delta_t
            # Cambio de id en la proxima iteracion
            if self.t_actual == 0.0 and self.wait_cont == 0:
                self.publish_point(30.0)
                self.get_logger().info(f'Primer punto en x: {self.splines[self.id_actual]["spline_x"](self.t_actual)}, y: {self.splines[self.id_actual]["spline_x"](self.t_actual)}')
                self.wait_cont = 22
            elif int(self.t_actual) > self.id_actual and self.wait_cont <= 20: # Si va a cambiar en la proxima iteracion
                self.t_actual = float(self.id_actual + 1 - self.delta_t) # se mantiene en el ultimo punto del segmento actual
                self.publish_point(30.0)
                self.get_logger().info(f'Levantando z en id {self.id_actual}')
                self.wait_cont += 1 # hasta 20 iteraciones (0.05s * 20 = 1s de espera)
            # Si ya esperó 1s, entonces cambia de id (se mueve al siguiente punto)
            elif int(self.t_actual) > self.id_actual and self.wait_cont > 20 and self.wait_cont < 22:
                self.id_actual = int(self.t_actual)
                self.publish_point(30.0)
                self.wait_cont += 1
            # Cuando llego al primer punto del segmento bajar z a 0 y esperar 1s
            elif int(self.t_actual) == self.id_actual and self.wait_cont >= 22 and self.wait_cont <= 32:
                self.t_actual = float(self.id_actual)
                self.publish_point(0.0)
                self.get_logger().info(f'Bajando z en id {self.id_actual}')
                self.wait_cont += 1
            # Publicar normalmente la trayectoria
            else:
                if self.t_actual == 0.0:
                    self.t_actual += self.delta_t # evitar quedarse en el primer punto
                self.publish_point(0.0)
                self.wait_cont = 0 # reset wait counter debido a que ya cambio de entidad
                

def main(args=None):
    rclpy.init(args=args)
    node = TrajPlanNode() # object definition (creation)

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == "__main__":
    main()