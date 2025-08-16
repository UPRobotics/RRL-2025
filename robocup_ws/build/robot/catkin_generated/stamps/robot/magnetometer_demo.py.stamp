#!/usr/bin/env python3
"""
Script de demostración del sistema de magnetómetro
Muestra cómo suscribirse a los datos del magnetómetro y procesarlos
"""

import rospy
from std_msgs.msg import String, Float32
from geometry_msgs.msg import Vector3

class MagnetometerDemo:
    def __init__(self):
        rospy.init_node('magnetometer_demo', anonymous=True)
        
        # Variables para almacenar datos
        self.magnitude = 0.0
        self.vector = [0.0, 0.0, 0.0]
        self.status = "Sin datos"
        
        # Suscriptores
        rospy.Subscriber('magnetometer/magnitude', Float32, self.magnitude_callback)
        rospy.Subscriber('magnetometer/vector', Vector3, self.vector_callback)
        rospy.Subscriber('magnetometer/status', String, self.status_callback)
        
        rospy.loginfo("Demo del magnetómetro iniciado")
        
        # Timer para procesamiento de datos
        rospy.Timer(rospy.Duration(2.0), self.process_data)
    
    def magnitude_callback(self, msg):
        """Callback para la magnitud del campo magnético"""
        self.magnitude = msg.data
    
    def vector_callback(self, msg):
        """Callback para el vector del campo magnético"""
        self.vector = [msg.x, msg.y, msg.z]
    
    def status_callback(self, msg):
        """Callback para el estado del imán"""
        self.status = msg.data
    
    def process_data(self, event):
        """Procesa los datos del magnetómetro y ejecuta acciones"""
        rospy.loginfo(f"Magnetómetro - Estado: {self.status}")
        rospy.loginfo(f"Magnitud: {self.magnitude:.2f} µT")
        rospy.loginfo(f"Vector: X={self.vector[0]:.1f}, Y={self.vector[1]:.1f}, Z={self.vector[2]:.1f}")
        
        # Ejemplos de acciones basadas en la detección de imanes
        if "fuerte" in self.status:
            rospy.logwarn("¡IMÁN FUERTE DETECTADO! - Acción: Detener robot")
            # Aquí podrías publicar un comando para detener el robot
            
        elif "moderado" in self.status:
            rospy.loginfo("Imán moderado detectado - Acción: Reducir velocidad")
            # Aquí podrías publicar un comando para reducir velocidad
            
        elif "débil" in self.status:
            rospy.loginfo("Imán débil detectado - Acción: Precaución")
            # Aquí podrías activar luces de advertencia
            
        else:
            rospy.logdebug("Campo magnético normal - Operación normal")
        
        print("-" * 50)

def main():
    try:
        demo = MagnetometerDemo()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass

if __name__ == '__main__':
    main()
