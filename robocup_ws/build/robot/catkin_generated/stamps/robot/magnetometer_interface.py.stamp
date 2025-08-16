#!/usr/bin/env python3
"""
Interfaz para mostrar los datos del magnetómetro
Muestra la detección de imanes y su intensidad en tiempo real
"""

import rospy
import sys
import time
from std_msgs.msg import String, Float32
from geometry_msgs.msg import Vector3

class MagnetometerInterface:
    def __init__(self):
        rospy.init_node('magnetometer_interface', anonymous=True)
        
        # Variables para almacenar los datos
        self.magnitude = 0.0
        self.vector = (0.0, 0.0, 0.0)
        self.status = "Sin datos"
        self.last_update = 0.0
        
        # Suscriptores
        rospy.Subscriber('magnetometer/magnitude', Float32, self.magnitude_callback)
        rospy.Subscriber('magnetometer/vector', Vector3, self.vector_callback)
        rospy.Subscriber('magnetometer/status', String, self.status_callback)
        
        rospy.loginfo("Interfaz del magnetómetro iniciada")
        rospy.loginfo("Presiona Ctrl+C para salir")
        
        # Timer para mostrar datos cada segundo
        self.display_timer = rospy.Timer(rospy.Duration(1.0), self.display_data)
    
    def magnitude_callback(self, msg):
        """Callback para la magnitud del campo magnético"""
        self.magnitude = msg.data
        self.last_update = time.time()
    
    def vector_callback(self, msg):
        """Callback para el vector del campo magnético"""
        self.vector = (msg.x, msg.y, msg.z)
    
    def status_callback(self, msg):
        """Callback para el estado del imán"""
        self.status = msg.data
    
    def display_data(self, event):
        """Muestra los datos del magnetómetro en la consola"""
        # Limpiar pantalla (solo en terminales compatibles)
        print("\033[2J\033[H", end="")
        
        print("=" * 60)
        print("             DETECTOR DE IMANES - MAGNETÓMETRO")
        print("=" * 60)
        print()
        
        # Verificar si hay datos recientes
        current_time = time.time()
        if current_time - self.last_update > 5.0:
            print("⚠️  ADVERTENCIA: No se han recibido datos en los últimos 5 segundos")
            print("   Verifica que el robot esté funcionando y conectado")
            print()
        
        # Mostrar datos del vector magnético
        print(f"📊 VECTOR MAGNÉTICO:")
        print(f"   X: {self.vector[0]:8.2f}")
        print(f"   Y: {self.vector[1]:8.2f}")
        print(f"   Z: {self.vector[2]:8.2f}")
        print()
        
        # Mostrar magnitud con indicador visual
        print(f"🧲 MAGNITUD DEL CAMPO: {self.magnitude:.2f} µT")
        
        # Crear barra de intensidad visual
        max_display = 150.0  # Máximo para la barra visual
        bar_length = 40
        filled_length = int(min(self.magnitude / max_display, 1.0) * bar_length)
        bar = "█" * filled_length + "░" * (bar_length - filled_length)
        print(f"   [{bar}] {self.magnitude:.1f} µT")
        print()
        
        # Mostrar estado del imán con emojis
        print(f"🔍 ESTADO: {self.status}")
        print()
        
        # Mostrar nivel de alerta
        if "Sin imán" in self.status:
            print("🟢 ESTADO: Normal - No se detecta imán")
        elif "débil" in self.status:
            print("🟡 ESTADO: Imán débil detectado")
        elif "moderado" in self.status:
            print("🟠 ESTADO: Imán moderado detectado")
        elif "fuerte" in self.status:
            print("🔴 ESTADO: Imán fuerte detectado")
        
        print()
        print("=" * 60)
        print(f"Última actualización: {time.strftime('%H:%M:%S')}")
        print("Presiona Ctrl+C para salir")
    
    def run(self):
        """Ejecuta la interfaz"""
        try:
            rospy.spin()
        except KeyboardInterrupt:
            print("\n\nInterfaz del magnetómetro cerrada")

def main():
    try:
        interface = MagnetometerInterface()
        interface.run()
    except rospy.ROSInterruptException:
        pass
    except Exception as e:
        rospy.logerr(f"Error en la interfaz del magnetómetro: {e}")

if __name__ == '__main__':
    main()
