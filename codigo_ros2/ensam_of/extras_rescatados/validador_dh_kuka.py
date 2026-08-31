import numpy as np

class KukaValidator:
    def __init__(self):
        # --- CONFIGURACIÓN DE DIMENSIONES (AJUSTA SEGÚN TU URDF) ---
        # Estos valores deben coincidir con los "origin xyz" de tus joints en el URDF
        self.D1 = 0.340  # Altura de la base al eje 2
        self.A1 = 0.025  # Desplazamiento lateral eje 1 a 2
        self.A2 = 0.400  # Longitud del primer brazo (eje 2 a 3)
        self.D4 = 0.400  # Longitud del segundo brazo (eje 3 a 5)
        self.D6 = 0.120  # Distancia del eje 5 a la punta del gripper
        
    def matriz_dh(self, theta, d, a, alpha):
        """Calcula la matriz de transformación homogénea estándar."""
        return np.array([
            [np.cos(theta), -np.sin(theta)*np.cos(alpha),  np.sin(theta)*np.sin(alpha), a*np.cos(theta)],
            [np.sin(theta),  np.cos(theta)*np.cos(alpha), -np.cos(theta)*np.sin(alpha), a*np.sin(theta)],
            [0,              np.sin(alpha),               np.cos(alpha),              d],
            [0,              0,                           0,                          1]
        ])

    def calcular_cinematica(self, articulaciones_deg):
        """Calcula la FK y muestra los pasos intermedios."""
        # Convertir ángulos de entrada a radianes
        q = np.radians(articulaciones_deg)
        
        # TABLA DH: [theta, d, a, alpha]
        # Esta estructura es común en KUKA (6 DOF)
        tabla_dh = [
        # Joint | Theta      |  D     |  A     | Alpha
        [ q[0],      self.D1,  self.A1, -np.pi/2 ], # J1: Rotación base
        [ q[1]-np.pi/2, 0,     self.A2,  0       ], # J2: EL OFFSET -np.pi/2 crea la "L"
        [ q[2],      0,        0,       -np.pi/2 ], # J3
        [ q[3],      self.D4,  0,        np.pi/2 ], # J4: Si Z sigue bajando, cambia este a -np.pi/2
        [ q[4],      0,        0,       -np.pi/2 ], # J5
        [ q[5],      self.D6,  0,        0       ]  # J6
        ]
        T_acumulada = np.eye(4)
        
        print(f"{'Eslabón':<10} | {'X':<8} | {'Y':<8} | {'Z':<8}")
        print("-" * 40)

        for i, p in enumerate(tabla_dh):
            T_i = self.matriz_dh(p[0], p[1], p[2], p[3])
            T_acumulada = T_acumulada @ T_i
            
            # Extraer posición actual del origen de este link
            pos = T_acumulada[:3, 3]
            print(f"Joint {i+1:<4} | {pos[0]:.3f}  | {pos[1]:.3f}  | {pos[2]:.3f}")

        return T_acumulada

# --- BLOQUE DE PRUEBA Y VALIDACIÓN ---
def main():
    robot = KukaValidator()
    print("\n--- INICIANDO VALIDACIÓN DH ---")
    
    # Prueba en posición Home
    angulos = [0, 0, 0, 0, 0, 0]
    t_final = robot.calcular_cinematica(angulos)
    
    pos = t_final[:3, 3]
    print("\n" + "="*30)
    print(f"COORDENADAS FINALES (TCP):")
    print(f"X: {pos[0]:.4f} m | Y: {pos[1]:.4f} m | Z: {pos[2]:.4f} m")
    print("="*30)

if __name__ == '__main__':
    main()