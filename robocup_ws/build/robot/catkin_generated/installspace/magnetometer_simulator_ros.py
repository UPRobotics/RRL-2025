#!/usr/bin/env python3
"""
Simulador de magnetómetro que publica directamente a ROS
Para demostración del sistema sin hardware real
"""

import rospy
import time
import random
import math
from std_msgs.msg import String, Float32
from geometry_msgs.msg import Vector3

class MagnetometerSimulator:
    def __init__(self):
        rospy.init_node('magnetometer_simulator', anonymous=True)
        
        # Publishers (mismos tópicos que el lector real)
        self.magnet_vector_pub = rospy.Publisher('magnetometer/vector', Vector3, queue_size=10)
        self.magnet_magnitude_pub = rospy.Publisher('magnetometer/magnitude', Float32, queue_size=10)
        self.magnet_status_pub = rospy.Publisher('magnetometer/status', String, queue_size=10)
        
        # Umbrales (mismos que el lector real)
        self.weak_magnet_threshold = 20.0
        self.medium_magnet_threshold = 50.0
        self.strong_magnet_threshold = 100.0
        
        rospy.loginfo("🧲 Simulador de magnetómetro iniciado")
        rospy.loginfo("📡 Publicando datos simulados cada 2 segundos...")
        
        # Timer para publicar datos simulados
        self.timer = rospy.Timer(rospy.Duration(2.0), self.publish_simulated_data)
        
        # Variables para el patrón de simulación
        self.scenario_counter = 0
        self.scenarios = ['no_magnet', 'weak_magnet', 'medium_magnet', 'strong_magnet']
    
    def get_magnet_status(self, magnitude):
        """Determina el estado del imán basado en la magnitud"""
        if magnitude < self.weak_magnet_threshold:
            return "Sin imán detectado"
        elif magnitude < self.medium_magnet_threshold:
            return f"Imán débil detectado ({magnitude:.2f} uT)"
        elif magnitude < self.strong_magnet_threshold:
            return f"Imán moderado detectado ({magnitude:.2f} uT)"
        else:
            return f"Imán fuerte detectado ({magnitude:.2f} uT)"
    
    def publish_simulated_data(self, event):
        """Publica datos simulados del magnetómetro"""
        try:
            # Ciclar entre diferentes escenarios
            scenario = self.scenarios[self.scenario_counter % len(self.scenarios)]
            self.scenario_counter += 1
            
            if scenario == 'no_magnet':
                # Campo magnético terrestre normal
                base_magnitude = random.uniform(15.0, 25.0)
                description = "🟢 Campo magnético normal (sin imán)"
            elif scenario == 'weak_magnet':
                # Imán débil
                base_magnitude = random.uniform(25.0, 45.0)
                description = "🟡 Simulando imán débil"
            elif scenario == 'medium_magnet':
                # Imán moderado
                base_magnitude = random.uniform(50.0, 90.0)
                description = "🟠 Simulando imán moderado"
            else:  # strong_magnet
                # Imán fuerte
                base_magnitude = random.uniform(100.0, 200.0)
                description = "🔴 Simulando imán fuerte"
            
            # Añadir ruido realista
            magnitude = base_magnitude + random.uniform(-2.0, 2.0)
            
            # Generar componentes X, Y, Z aleatorias
            theta = random.uniform(0, 2 * math.pi)
            phi = random.uniform(0, math.pi)
            
            x = magnitude * math.sin(phi) * math.cos(theta)
            y = magnitude * math.sin(phi) * math.sin(theta)
            z = magnitude * math.cos(phi)
            
            # Publicar vector del campo magnético
            vector_msg = Vector3()
            vector_msg.x = x
            vector_msg.y = y
            vector_msg.z = z
            self.magnet_vector_pub.publish(vector_msg)
            
            # Publicar magnitud
            magnitude_msg = Float32()
            magnitude_msg.data = magnitude
            self.magnet_magnitude_pub.publish(magnitude_msg)
            
            # Publicar estado del imán
            status_msg = String()
            status_msg.data = self.get_magnet_status(magnitude)
            self.magnet_status_pub.publish(status_msg)
            
            # Log para mostrar qué está pasando
            rospy.loginfo(f"{description}")
            rospy.loginfo(f"📊 X: {x:.1f}, Y: {y:.1f}, Z: {z:.1f}, Mag: {magnitude:.2f} µT")
            rospy.loginfo(f"🔍 Estado: {self.get_magnet_status(magnitude)}")
            rospy.loginfo("-" * 50)
            
        except Exception as e:
            rospy.logerr(f"Error en simulación: {e}")

def main():
    try:
        simulator = MagnetometerSimulator()
        rospy.spin()
    except rospy.ROSInterruptException:
        rospy.loginfo("🛑 Simulador detenido")
    except Exception as e:
        rospy.logerr(f"Error en simulador: {e}")

if __name__ == '__main__':
    main()
