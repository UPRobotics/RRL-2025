#!/usr/bin/env python3
"""
Analizador específico para datos de magnetómetro
Útil para interpretar datos binarios de sensores magnetométricos
"""

import struct
from serial_reader import SerialReader

class MagnetometerReader(SerialReader):
    def __init__(self, port='/dev/ttyACM0', baudrate=9600, timeout=1):
        super().__init__(port, baudrate, timeout)
        
    def parse_binary_data(self, raw_data):
        """
        Intenta parsear datos binarios comunes de magnetómetros
        
        Args:
            raw_data (bytes): Datos binarios del puerto serial
            
        Returns:
            dict: Datos parseados o None si no se puede parsear
        """
        if len(raw_data) < 6:
            return None
            
        try:
            # Intentar formato común: 3 valores float (X, Y, Z)
            if len(raw_data) >= 12:
                x, y, z = struct.unpack('<fff', raw_data[:12])
                return {'x': x, 'y': y, 'z': z, 'format': 'float32_xyz'}
        except:
            pass
            
        try:
            # Intentar formato: 3 valores int16 (X, Y, Z)
            if len(raw_data) >= 6:
                x, y, z = struct.unpack('<hhh', raw_data[:6])
                return {'x': x, 'y': y, 'z': z, 'format': 'int16_xyz'}
        except:
            pass
            
        try:
            # Intentar formato: 3 valores int16 big endian
            if len(raw_data) >= 6:
                x, y, z = struct.unpack('>hhh', raw_data[:6])
                return {'x': x, 'y': y, 'z': z, 'format': 'int16_xyz_be'}
        except:
            pass
            
        return None
    
    def read_magnetometer_data(self):
        """
        Lee e intenta interpretar datos de magnetómetro
        
        Returns:
            dict: Datos interpretados o datos raw si no se puede interpretar
        """
        if not self.serial_connection or not self.serial_connection.is_open:
            return None
            
        try:
            if self.serial_connection.in_waiting > 0:
                raw_data = self.serial_connection.readline()
                
                # Intentar parsear como datos binarios
                parsed = self.parse_binary_data(raw_data)
                if parsed:
                    return parsed
                
                # Si no se puede parsear, devolver como hex
                return {
                    'raw_hex': raw_data.hex(),
                    'raw_bytes': list(raw_data),
                    'length': len(raw_data),
                    'format': 'unknown'
                }
        except Exception as e:
            return {'error': str(e)}
            
        return None
    
    def read_continuous_magnetometer(self, duration=None):
        """
        Lee continuamente datos de magnetómetro con interpretación automática
        """
        if not self.serial_connection or not self.serial_connection.is_open:
            print("No hay conexión activa")
            return
        
        print(f"Leyendo datos de magnetómetro del puerto {self.port}...")
        print("Intentando auto-detectar formato de datos...")
        print("Presiona Ctrl+C para detener")
        
        import time
        start_time = time.time()
        data_count = 0
        
        try:
            while True:
                if duration and (time.time() - start_time) > duration:
                    break
                
                data = self.read_magnetometer_data()
                if data:
                    data_count += 1
                    timestamp = time.strftime("%H:%M:%S")
                    
                    if 'x' in data and 'y' in data and 'z' in data:
                        print(f"[{timestamp}] X:{data['x']:8.3f} Y:{data['y']:8.3f} Z:{data['z']:8.3f} ({data['format']})")
                    elif 'raw_hex' in data:
                        print(f"[{timestamp}] RAW: {data['raw_hex']} (bytes: {data['length']})")
                    elif 'error' in data:
                        print(f"[{timestamp}] ERROR: {data['error']}")
                
                time.sleep(0.01)
                
        except KeyboardInterrupt:
            print(f"\nLectura interrumpida. Se leyeron {data_count} paquetes de datos.")

def main():
    import sys
    
    port = '/dev/ttyACM0'
    baudrate = 9600
    
    if len(sys.argv) > 1:
        port = sys.argv[1]
    if len(sys.argv) > 2:
        baudrate = int(sys.argv[2])
    
    reader = MagnetometerReader(port=port, baudrate=baudrate)
    
    if reader.connect():
        try:
            reader.read_continuous_magnetometer()
        finally:
            reader.disconnect()
    else:
        print("No se pudo conectar al puerto")

if __name__ == "__main__":
    main()
