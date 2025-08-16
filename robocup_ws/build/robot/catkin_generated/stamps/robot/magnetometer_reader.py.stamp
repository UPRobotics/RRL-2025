#!/usr/bin/env python3
"""
Lector de magnetómetro para detectar imanes
Recibe datos del magnetómetro via puerto serial y los procesa
Formato esperado: X: 204, Y: -333, Z: -67, Mag: 36.35 uT
"""

import rospy
import serial
import serial.tools.list_ports
from serial import SerialException
import time
import threading
import re
import math
from std_msgs.msg import String, Float32
from geometry_msgs.msg import Vector3

class MagnetometerReader:
    def __init__(self):
        rospy.init_node('magnetometer_reader', anonymous=True)
        
        # Configuración del puerto serial
        self.serial_port = rospy.get_param('~serial_port', '/dev/ttyACM1')
        self.baudrate = rospy.get_param('~baudrate', 115200)
        self.timeout = rospy.get_param('~timeout', 1.0)
        
        # Umbrales para detección de imanes
        self.weak_magnet_threshold = rospy.get_param('~weak_magnet_threshold', 20.0)  # uT
        self.medium_magnet_threshold = rospy.get_param('~medium_magnet_threshold', 50.0)  # uT
        self.strong_magnet_threshold = rospy.get_param('~strong_magnet_threshold', 100.0)  # uT
        
        # Publishers
        self.magnet_vector_pub = rospy.Publisher('magnetometer/vector', Vector3, queue_size=10)
        self.magnet_magnitude_pub = rospy.Publisher('magnetometer/magnitude', Float32, queue_size=10)
        self.magnet_status_pub = rospy.Publisher('magnetometer/status', String, queue_size=10)
        
        # Variables de estado
        self.ser = None
        self.running = False
        self.last_magnitude = 0.0
        self.last_x = 0.0
        self.last_y = 0.0
        self.last_z = 0.0
        
        # Patrón regex para parsear los datos del magnetómetro
        self.magnet_pattern = re.compile(r'X:\s*(-?\d+(?:\.\d+)?),\s*Y:\s*(-?\d+(?:\.\d+)?),\s*Z:\s*(-?\d+(?:\.\d+)?),\s*Mag:\s*(-?\d+(?:\.\d+)?)\s*uT')
        
        # Inicializar conexión serial
        self.connect_serial()
        
        # Hilo para lectura continua
        if self.ser:
            self.reading_thread = threading.Thread(target=self.read_magnetometer_data)
            self.reading_thread.daemon = True
            self.reading_thread.start()
            
            # Timer para publicar datos periódicamente
            self.timer = rospy.Timer(rospy.Duration(0.1), self.publish_data)
    
    def connect_serial(self):
        """Conecta al puerto serial del magnetómetro"""
        try:
            self.ser = serial.Serial(self.serial_port, self.baudrate, timeout=self.timeout)
            self.running = True
            rospy.loginfo(f"Magnetómetro conectado en {self.serial_port}")
            return True
        except SerialException as e:
            rospy.logerr(f"Error al conectar magnetómetro en {self.serial_port}: {e}")
            self.ser = None
            self.running = False
            return False
    
    def read_magnetometer_data(self):
        """Lee datos del magnetómetro continuamente"""
        while self.running and not rospy.is_shutdown():
            try:
                if self.ser and self.ser.in_waiting > 0:
                    data = self.ser.readline().decode('utf-8').strip()
                    if data:
                        rospy.logdebug(f"Datos magnetómetro recibidos: {data}")
                        self.parse_magnetometer_data(data)
                
                time.sleep(0.01)  # Pausa pequeña para no saturar CPU
                
            except UnicodeDecodeError:
                rospy.logwarn("Error decodificando datos del magnetómetro")
            except Exception as e:
                rospy.logerr(f"Error leyendo magnetómetro: {e}")
                time.sleep(1.0)
    
    def parse_magnetometer_data(self, data_string):
        """Parsea los datos del magnetómetro desde el string recibido"""
        match = self.magnet_pattern.search(data_string)
        if match:
            try:
                self.last_x = float(match.group(1))
                self.last_y = float(match.group(2))
                self.last_z = float(match.group(3))
                self.last_magnitude = float(match.group(4))
                
                rospy.logdebug(f"Magnetómetro - X: {self.last_x}, Y: {self.last_y}, Z: {self.last_z}, Mag: {self.last_magnitude} uT")
                
            except ValueError as e:
                rospy.logwarn(f"Error convirtiendo datos del magnetómetro: {e}")
        else:
            rospy.logdebug(f"Formato de datos del magnetómetro no reconocido: {data_string}")
    
    def get_magnet_status(self):
        """Determina el estado del imán basado en la magnitud del campo magnético"""
        if self.last_magnitude < self.weak_magnet_threshold:
            return "Sin imán detectado"
        elif self.last_magnitude < self.medium_magnet_threshold:
            return f"Imán débil detectado ({self.last_magnitude:.2f} uT)"
        elif self.last_magnitude < self.strong_magnet_threshold:
            return f"Imán moderado detectado ({self.last_magnitude:.2f} uT)"
        else:
            return f"Imán fuerte detectado ({self.last_magnitude:.2f} uT)"
    
    def publish_data(self, event):
        """Publica los datos del magnetómetro"""
        if not self.running:
            return
            
        try:
            # Publicar vector del campo magnético
            vector_msg = Vector3()
            vector_msg.x = self.last_x
            vector_msg.y = self.last_y
            vector_msg.z = self.last_z
            self.magnet_vector_pub.publish(vector_msg)
            
            # Publicar magnitud
            magnitude_msg = Float32()
            magnitude_msg.data = self.last_magnitude
            self.magnet_magnitude_pub.publish(magnitude_msg)
            
            # Publicar estado del imán
            status_msg = String()
            status_msg.data = self.get_magnet_status()
            self.magnet_status_pub.publish(status_msg)
            
        except Exception as e:
            rospy.logerr(f"Error publicando datos del magnetómetro: {e}")
    
    def disconnect(self):
        """Desconecta el puerto serial"""
        self.running = False
        if self.ser and self.ser.is_open:
            try:
                self.ser.close()
                rospy.loginfo("Magnetómetro desconectado")
            except Exception as e:
                rospy.logerr(f"Error desconectando magnetómetro: {e}")
    
    def shutdown(self):
        """Cierra todas las conexiones al apagar el nodo"""
        rospy.loginfo("Cerrando lector de magnetómetro...")
        self.disconnect()

def main():
    try:
        magnetometer = MagnetometerReader()
        rospy.on_shutdown(magnetometer.shutdown)
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
    except Exception as e:
        rospy.logerr(f"Error en el lector de magnetómetro: {e}")

if __name__ == '__main__':
    main()
