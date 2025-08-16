#!/usr/bin/env python3
"""
Nodo ROS para leer datos del magnetómetro desde puerto serial
Publica datos en formato: X: 77, Y: -165, Z: -546, Mag: 52.80 uT
"""

import rospy
import serial
import re
import time
from std_msgs.msg import Header
from magnetometer.msg import MagnetometerData

class MagnetometerNode:
    def __init__(self):
        # Inicializar nodo ROS
        rospy.init_node('magnetometer_node', anonymous=True)
        
        # Parámetros del puerto serial
        self.port = rospy.get_param('~port', '/dev/ttyACM0')
        self.baudrate = rospy.get_param('~baudrate', 115200)
        self.timeout = rospy.get_param('~timeout', 1.0)
        
        # Publisher para los datos del magnetómetro
        self.pub = rospy.Publisher('magnetometer_data', MagnetometerData, queue_size=10)
        
        # Conexión serial
        self.serial_connection = None
        
        # Patrón regex para parsear los datos
        # Formato: X: 77, Y: -165, Z: -546, Mag: 52.80 uT
        self.data_pattern = re.compile(
            r'X:\s*(-?\d+(?:\.\d+)?),?\s*Y:\s*(-?\d+(?:\.\d+)?),?\s*Z:\s*(-?\d+(?:\.\d+)?),?\s*Mag:\s*(-?\d+(?:\.\d+)?)\s*(\w+)'
        )
        
        rospy.loginfo(f"Iniciando nodo magnetómetro en puerto {self.port} a {self.baudrate} baudios")
        
    def connect_serial(self):
        """Conecta al puerto serial"""
        try:
            self.serial_connection = serial.Serial(
                port=self.port,
                baudrate=self.baudrate,
                timeout=self.timeout,
                parity=serial.PARITY_NONE,
                stopbits=serial.STOPBITS_ONE,
                bytesize=serial.EIGHTBITS
            )
            rospy.loginfo(f"Conexión establecida en {self.port}")
            return True
        except serial.SerialException as e:
            rospy.logerr(f"Error al conectar al puerto {self.port}: {e}")
            return False
        except Exception as e:
            rospy.logerr(f"Error inesperado: {e}")
            return False
    
    def parse_magnetometer_data(self, line):
        """
        Parsea una línea de datos del magnetómetro
        
        Args:
            line (str): Línea de datos del formato "X: 77, Y: -165, Z: -546, Mag: 52.80 uT"
            
        Returns:
            dict: Datos parseados o None si no coincide el formato
        """
        match = self.data_pattern.match(line.strip())
        if match:
            try:
                x = float(match.group(1))
                y = float(match.group(2))
                z = float(match.group(3))
                magnitude = float(match.group(4))
                unit = match.group(5)
                
                return {
                    'x': x,
                    'y': y,
                    'z': z,
                    'magnitude': magnitude,
                    'unit': unit
                }
            except ValueError as e:
                rospy.logwarn(f"Error al convertir datos a float: {e}")
                return None
        return None
    
    def read_and_publish(self):
        """Lee datos del puerto serial y los publica"""
        if not self.serial_connection or not self.serial_connection.is_open:
            return False
        
        try:
            if self.serial_connection.in_waiting > 0:
                # Leer línea del puerto serial
                raw_line = self.serial_connection.readline()
                
                # Intentar decodificar
                try:
                    line = raw_line.decode('utf-8').strip()
                except UnicodeDecodeError:
                    try:
                        line = raw_line.decode('latin-1').strip()
                    except UnicodeDecodeError:
                        rospy.logwarn(f"No se pudo decodificar: {raw_line.hex()}")
                        return True
                
                if line:
                    # Parsear los datos
                    data = self.parse_magnetometer_data(line)
                    if data:
                        # Crear mensaje ROS
                        msg = MagnetometerData()
                        msg.header = Header()
                        msg.header.stamp = rospy.Time.now()
                        msg.header.frame_id = "magnetometer"
                        msg.x = data['x']
                        msg.y = data['y']
                        msg.z = data['z']
                        msg.magnitude = data['magnitude']
                        msg.unit = data['unit']
                        
                        # Publicar mensaje
                        self.pub.publish(msg)
                        
                        rospy.loginfo(f"Datos publicados: X={data['x']}, Y={data['y']}, Z={data['z']}, Mag={data['magnitude']} {data['unit']}")
                    else:
                        rospy.logdebug(f"Línea no reconocida: {line}")
            return True
            
        except Exception as e:
            rospy.logerr(f"Error al leer del puerto serial: {e}")
            return False
    
    def run(self):
        """Función principal del nodo"""
        if not self.connect_serial():
            rospy.logerr("No se pudo conectar al puerto serial. Saliendo...")
            return
        
        rate = rospy.Rate(50)  # 50 Hz
        
        try:
            while not rospy.is_shutdown():
                if not self.read_and_publish():
                    rospy.logwarn("Error en lectura, reintentando...")
                    time.sleep(1)
                    if not self.connect_serial():
                        rospy.logerr("No se pudo reconectar. Saliendo...")
                        break
                
                rate.sleep()
                
        except KeyboardInterrupt:
            rospy.loginfo("Interrupción de teclado recibida")
        finally:
            if self.serial_connection and self.serial_connection.is_open:
                self.serial_connection.close()
                rospy.loginfo("Conexión serial cerrada")

if __name__ == '__main__':
    try:
        node = MagnetometerNode()
        node.run()
    except rospy.ROSInterruptException:
        pass
