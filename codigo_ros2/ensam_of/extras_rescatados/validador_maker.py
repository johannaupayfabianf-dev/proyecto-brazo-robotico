import rclpy
from rclpy.node import Node
from visualization_msgs.msg import Marker
import numpy as np

# Reutilizamos tu lógica de parámetros DH
class KukaValidator:
    def __init__(self):
        self.D1, self.A1, self.A2, self.D4, self.D6 = 0.340, 0.025, 0.400, 0.400, 0.120

    def matriz_dh(self, theta, d, a, alpha):
        ct, st, ca, sa = np.cos(theta), np.sin(theta), np.cos(alpha), np.sin(alpha)
        return np.array([[ct, -st*ca, st*sa, a*ct], [st, ct*ca, -ct*sa, a*st], [0, sa, ca, d], [0, 0, 0, 1]])

    def calcular_posicion(self, q_deg):
        q = np.radians(q_deg)
# 1. Matriz de la Base al Joint 2 (Donde está tu esfera ahora)
    # Alpha = -pi/2 para que el siguiente eje gire hacia arriba
        t1 = self.matriz_dh(q[0], self.D1, self.A1, -np.pi/2) 
    
    # 2. Brazo principal (Hacia adelante en 'L')
    # Añadimos -pi/2 para compensar que en Home el robot está en L
        t2 = self.matriz_dh(q[1] - np.pi/2, 0, self.A2, 0)
    
    # 3. Codo
        t3 = self.matriz_dh(q[2], 0, 0, -np.pi/2)
    
    # 4. Antebrazo (El tramo largo naranja/blanco)
        t4 = self.matriz_dh(q[3], self.D4, 0, np.pi/2)
    
    # 5. Muñeca
        t5 = self.matriz_dh(q[4], 0, 0, -np.pi/2)
    
    # 6. Punta del Gripper
        t6 = self.matriz_dh(q[5], self.D6, 0, 0)
        
        t_final = t1 @ t2 @ t3 @ t4 @ t5 @ t6
        return t_final[0:3, 3] # Retorna X, Y, Z

class MarkerPublisher(Node):
    def __init__(self):
        super().__init__('marker_publisher')
        self.publisher = self.create_publisher(Marker, 'visualizacion_dh', 10)
        self.timer = self.create_timer(0.5, self.publish_marker)
        self.validator = KukaValidator()

    def publish_marker(self):
        # 1. Calculamos la posición con tus parámetros DH
        # Puedes cambiar estos ángulos para probar otras posiciones
        angulos_actuales = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
        pos = self.validator.calcular_posicion(angulos_actuales)

        # 2. Configuramos el Marcador para RViz
        marker = Marker()
        marker.header.frame_id = "base_link" # Debe coincidir con la base de tu robot
        marker.type = Marker.SPHERE
        marker.action = Marker.ADD
        
        # Posición calculada por tu script
        marker.pose.position.x = pos[0]
        marker.pose.position.y = pos[1]
        marker.pose.position.z = pos[2]
        
        # Apariencia (Esfera roja pequeña)
        marker.scale.x, marker.scale.y, marker.scale.z = 0.05, 0.05, 0.05
        marker.color.a, marker.color.r = 1.0, 1.0 # Opaco y Rojo
        
        self.publisher.publish(marker)
        self.get_logger().info(f'Marcador publicado en: X={pos[0]:.3f} Y={pos[1]:.3f} Z={pos[2]:.3f}')

def main():
    rclpy.init()
    node = MarkerPublisher()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()