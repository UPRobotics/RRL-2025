#!/usr/bin/env python3
"""
Archivo para leer datos del puerto serial
Autor: Sistema de lectura de magnetómetro
Fecha: 2025-07-12
"""

import serial
import time
import sys

class SerialReader:
    def __init__(self, port='/dev/ttyACM0', baudrate=115200, timeout=1):
        """
        Inicializa el lector de puerto serial
        
        Args:
            port (str): Puerto serial a usar (ej: '/dev/ttyUSB0', '/dev/ttyACM0')
            baudrate (int): Velocidad de comunicación en baudios
            timeout (float): Tiempo de espera en segundos
        """
        self.port = port
        self.baudrate = baudrate
        self.timeout = timeout
        self.serial_connection = None
        
    def connect(self):
        """
        Establece la conexión con el puerto serial
        
        Returns:
            bool: True si la conexión fue exitosa, False en caso contrario
        """
        try:
            self.serial_connection = serial.Serial(
                port=self.port,
                baudrate=self.baudrate,
                timeout=self.timeout,
                parity=serial.PARITY_NONE,
                stopbits=serial.STOPBITS_ONE,
                bytesize=serial.EIGHTBITS
            )
            print(f"Conexión establecida en {self.port} a {self.baudrate} baudios")
            return True
        except serial.SerialException as e:
            print(f"Error al conectar al puerto {self.port}: {e}")
            return False
        except Exception as e:
            print(f"Error inesperado: {e}")
            return False
    
    def read_line(self):
        """
        Lee una línea del puerto serial
        
        Returns:
            str: Línea leída del puerto serial, o None si hay error
        """
        if not self.serial_connection or not self.serial_connection.is_open:
            print("No hay conexión activa")
            return None
        
        try:
            if self.serial_connection.in_waiting > 0:
                line = self.serial_connection.readline().decode('utf-8').strip()
                return line
            return ""
        except Exception as e:
            print(f"Error al leer del puerto serial: {e}")
            return None
    
    def read_continuous(self, duration=None):
        """
        Lee continuamente del puerto serial
        
        Args:
            duration (float): Duración en segundos para leer (None para infinito)
        """
        if not self.serial_connection or not self.serial_connection.is_open:
            print("No hay conexión activa")
            return
        
        print(f"Leyendo del puerto {self.port}...")
        print("Presiona Ctrl+C para detener")
        
        start_time = time.time()
        
        try:
            while True:
                # Verificar duración si se especificó
                if duration and (time.time() - start_time) > duration:
                    break
                
                line = self.read_line()
                if line:
                    timestamp = time.strftime("%H:%M:%S")
                    print(f"[{timestamp}] {line}")
                
                time.sleep(0.01)  # Pequeña pausa para no saturar el CPU
                
        except KeyboardInterrupt:
            print("\nLectura interrumpida por el usuario")
        except Exception as e:
            print(f"Error durante la lectura continua: {e}")
    
    def disconnect(self):
        """
        Cierra la conexión del puerto serial
        """
        if self.serial_connection and self.serial_connection.is_open:
            self.serial_connection.close()
            print(f"Conexión cerrada en {self.port}")
    
    def __del__(self):
        """
        Destructor para asegurar que la conexión se cierre
        """
        self.disconnect()

def main():
    """
    Función principal para demostrar el uso del SerialReader
    """
    # Configuración por defecto
    port = '/dev/ttyACM0'  # Cambiar según tu puerto
    baudrate = 115200        # Cambiar según tu dispositivo
    
    # Permitir argumentos de línea de comandos
    if len(sys.argv) > 1:
        port = sys.argv[1]
    if len(sys.argv) > 2:
        baudrate = int(sys.argv[2])
    
    # Crear instancia del lector
    reader = SerialReader(port=port, baudrate=baudrate)
    
    # Intentar conectar
    if reader.connect():
        try:
            # Leer continuamente
            reader.read_continuous()
        finally:
            # Asegurar que se cierre la conexión
            reader.disconnect()
    else:
        print("No se pudo establecer la conexión")
        sys.exit(1)

if __name__ == "__main__":
    main()
