import rclpy
from rclpy.node import Node
from visualization_msgs.msg import Marker
from geometry_msgs.msg import Point
from sensor_msgs.msg import JointState
import numpy as np

class KukaSeguidor(Node):
    def __init__(self):
        super().__init__('kuka_seguidor_marker')

        # ------------------------------------------------------------------
        # Cinemática directa construida EXACTAMENTE desde el URDF.
        # NO se usa convención DH forzada — se usa Trans(xyz) × Rot(axis,q)
        # para cada joint, exactamente como lo define el URDF.
        #
        # Verificación con q=[0,0,0,0,0]:
        #   EEF → x=-0.070  y=1.142  z=1.612   (posición real del gripper)
        #
        # Comportamiento correcto de cada joint:
        #   J1 → rota el brazo en el plano horizontal (cambia X e Y)
        #   J2 → sube/baja el brazo (cambia Y y Z)
        #   J3 → dobla el codo (cambia Y y Z)
        #   J4 → flexión muñeca (cambia Z)
        #   J5 → abre/cierra gripper (no desplaza EEF)
        # ------------------------------------------------------------------

        self.JOINT_NAMES = [
            'Joint_1',
            'Joint_2',
            'Joint_3',
            'Joint_4',
            'Joint_Griper',
        ]

        self.subscription = self.create_subscription(
            JointState, '/joint_states', self.listener_callback, 10)
        self.marker_pub = self.create_publisher(Marker, 'visualizacion_dh', 10)
        self.get_logger().info(
            'Nodo FK-URDF listo | home esperado: x=-0.070  y=1.142  z=1.612')

    # ------------------------------------------------------------------
    # Matrices elementales
    # ------------------------------------------------------------------
    @staticmethod
    def Rx(a):
        c, s = np.cos(a), np.sin(a)
        return np.array([[1,0,0,0],[0,c,-s,0],[0,s,c,0],[0,0,0,1]], dtype=float)

    @staticmethod
    def Rz(a):
        c, s = np.cos(a), np.sin(a)
        return np.array([[c,-s,0,0],[s,c,0,0],[0,0,1,0],[0,0,0,1]], dtype=float)

    @staticmethod
    def Trans(x, y, z):
        return np.array([[1,0,0,x],[0,1,0,y],[0,0,1,z],[0,0,0,1]], dtype=float)

    # ------------------------------------------------------------------
    # FK directa del URDF
    #
    # Cada línea es:  Trans(origin_xyz) @ Rot(axis, q_i)
    # axis "-1 0 0" → Rx(-q),  axis "0 0 -1" → Rz(-q),  axis "1 0 0" → Rx(+q)
    # ------------------------------------------------------------------
    def fk(self, q):
        q1, q2, q3, q4, q5 = q

        # base_link → Link1  (J1: origin z=0.45, axis=-Z)
        M  = self.Trans(0.000,  0.000,  0.450) @ self.Rz(-q1)

        # Link1    → Link2  (J2: origin x=0.270 y=-0.003 z=0.274, axis=-X)
        M @= self.Trans(0.270, -0.003,  0.274) @ self.Rx(-q2)

        # Link2    → Link3  (J3: origin z=0.860, axis=-X)
        M @= self.Trans(0.000,  0.000,  0.860) @ self.Rx(-q3)

        # Link3    → Link4  (J4: origin x=-0.420 y=0.700, axis=+X)
        M @= self.Trans(-0.420, 0.700,  0.000) @ self.Rx(+q4)

        # Link4    → EEF   (J5: origin x=0.080 y=0.445 z=0.028, axis=-Z)
        M @= self.Trans(0.080,  0.445,  0.028) @ self.Rz(-q5)

        return M

    # ------------------------------------------------------------------
    def extraer_q(self, msg):
        idx = {n: p for n, p in zip(msg.name, msg.position)}
        try:
            return [idx[j] for j in self.JOINT_NAMES]
        except KeyError:
            return None

    # ------------------------------------------------------------------
    def listener_callback(self, msg):
        q = self.extraer_q(msg)
        if q is None:
            return

        T   = self.fk(q)
        pos = T[0:3, 3]

        self.get_logger().info(
            f'EEF → x={pos[0]:.4f}  y={pos[1]:.4f}  z={pos[2]:.4f}'
        )
        self.publicar_marcadores(pos)

    # ------------------------------------------------------------------
    def publicar_marcadores(self, pos):
        stamp = self.get_clock().now().to_msg()

        # Esfera roja — EEF
        m = Marker()
        m.header.frame_id = 'base_link'
        m.header.stamp    = stamp
        m.ns = 'dh_eef'; m.id = 0
        m.type = Marker.SPHERE; m.action = Marker.ADD
        m.pose.position.x = float(pos[0])
        m.pose.position.y = float(pos[1])
        m.pose.position.z = float(pos[2])
        m.pose.orientation.w = 1.0
        m.scale.x = m.scale.y = m.scale.z = 0.06
        m.color.a = 1.0; m.color.r = 1.0; m.color.g = 0.0; m.color.b = 0.0
        self.marker_pub.publish(m)

        # Línea amarilla base → EEF
        m2 = Marker()
        m2.header.frame_id = 'base_link'
        m2.header.stamp    = stamp
        m2.ns = 'dh_traza'; m2.id = 1
        m2.type = Marker.LINE_STRIP; m2.action = Marker.ADD
        p0 = Point(); p0.x = 0.0;           p0.y = 0.0;           p0.z = 0.0
        p1 = Point(); p1.x = float(pos[0]); p1.y = float(pos[1]); p1.z = float(pos[2])
        m2.points = [p0, p1]
        m2.scale.x = 0.01
        m2.color.a = 0.5; m2.color.r = 1.0; m2.color.g = 1.0; m2.color.b = 0.0
        self.marker_pub.publish(m2)


def main():
    rclpy.init()
    node = KukaSeguidor()
    rclpy.spin(node)
    rclpy.shutdown()

if __name__ == '__main__':
    main()