#!/usr/bin/env python3
"""
Sistema de asignación automática de puertos serie para VESCs
Actualiza el config.json con los puertos correctos basándose en los IDs de VESC

Uso:
1. Desde línea de comandos: python3 vesc_auto_mapper.py
2. Desde código: from vesc_auto_mapper import VESCAutoMapper
"""

import json
import serial
import struct
import time
import glob
import os
import subprocess
from typing import Dict, List, Optional, Tuple


class VESCAutoMapper:
    def __init__(self, config_path: str = "/home/robotica/robocup_ws/src/robot/config.json"):
        self.config_path = config_path
        self.baudrate = 115200
        self.timeout = 0.5
        
    def load_config(self) -> Dict:
        """Cargar configuración actual del config.json"""
        try:
            with open(self.config_path, 'r') as f:
                return json.load(f)
        except (FileNotFoundError, json.JSONDecodeError) as e:
            print(f"Error al cargar config.json: {e}")
            return None
    
    def save_config(self, config: Dict) -> bool:
        """Guardar configuración actualizada al config.json"""
        try:
            # Crear backup del archivo original
            backup_path = f"{self.config_path}.backup"
            if os.path.exists(self.config_path):
                import shutil
                shutil.copy2(self.config_path, backup_path)
                print(f"Backup creado: {backup_path}")
            
            # Guardar nueva configuración
            with open(self.config_path, 'w') as f:
                json.dump(config, f, indent=2)
            print(f"✓ Configuración guardada en {self.config_path}")
            return True
        except Exception as e:
            print(f"✗ Error al guardar config.json: {e}")
            return False
    
    def check_and_setup_permissions(self, verbose: bool = True) -> bool:
        """Verifica y configura permisos para puertos VESC"""
        ports = glob.glob("/dev/ttyACM*")
        
        if not ports:
            if verbose:
                print("⚠️  No se encontraron puertos ttyACM.")
            return False
        
        if verbose:
            print(f"Puertos encontrados: {ports}")
        
        # Verificar permisos
        need_permissions = False
        for port in ports:
            try:
                with open(port, 'r+b'):
                    if verbose:
                        print(f"✓ {port}: Permisos OK")
            except PermissionError:
                need_permissions = True
                if verbose:
                    print(f"✗ {port}: Sin permisos")
            except (OSError, IOError):
                pass  # Puerto en uso pero con permisos
        
        if need_permissions:
            if verbose:
                print("🔐 Configurando permisos automáticamente...")
            
            try:
                cmd = ["sudo", "chmod", "666"] + ports
                result = subprocess.run(cmd, check=True, capture_output=True, text=True, timeout=30)
                if verbose:
                    print("✓ Permisos configurados exitosamente")
                return True
            except subprocess.CalledProcessError as e:
                if verbose:
                    print(f"✗ Error al configurar permisos: {e}")
                    print("Ejecuta manualmente: sudo chmod 666 /dev/ttyACM*")
                return False
        else:
            if verbose:
                print("✓ Permisos ya configurados")
            return True
    
    @staticmethod
    def crc16(data, poly=0x1021, init_val=0):
        """Calcular CRC16 para protocolo VESC"""
        crc = init_val
        for b in data:
            crc ^= (b << 8)
            for _ in range(8):
                if crc & 0x8000:
                    crc = ((crc << 1) ^ poly) & 0xFFFF
                else:
                    crc = (crc << 1) & 0xFFFF
        return crc
    
    @staticmethod
    def build_packet(payload):
        """Construir paquete VESC"""
        length = len(payload)
        header = bytearray([2, length])
        crc = VESCAutoMapper.crc16(payload)
        packet = header + payload + bytearray([(crc >> 8) & 0xFF, crc & 0xFF, 3])
        return bytes(packet)
    
    @staticmethod
    def find_packet(response):
        """Encontrar paquete válido en respuesta VESC"""
        if not response or len(response) < 5:
            return None
        
        for i in range(len(response) - 2):
            if response[i] == 2:
                length = response[i + 1]
                packet_end = i + 2 + length + 3
                if packet_end <= len(response) and response[packet_end - 1] == 3:
                    data = response[i + 2:i + 2 + length]
                    crc_received = (response[i + 2 + length] << 8) + response[i + 2 + length + 1]
                    crc_calculated = VESCAutoMapper.crc16(data)
                    if crc_received == crc_calculated:
                        return data
        return None
    
    def get_vesc_id(self, port: str, verbose: bool = True, debug_raw: bool = False, max_attempts: int = 20) -> Optional[int]:
        """Obtener ID del VESC en un puerto específico con múltiples intentos"""
        
        for attempt in range(max_attempts):
            try:
                if verbose and attempt == 0:
                    print(f"  └─ Intentando conectar...")
                elif verbose and attempt > 0:
                    print(f"  └─ Intento {attempt + 1}/{max_attempts}...")
                
                ser = serial.Serial(port, self.baudrate, timeout=self.timeout)
                
                # Enviar comando GET_VALUES
                payload = bytes([4])  # COMM_GET_VALUES
                packet = self.build_packet(payload)
                ser.write(packet)
                
                # Leer respuesta
                ser.reset_input_buffer()
                time.sleep(0.2)
                response = ser.read(100)
                
                ser.close()
                
                if not response:
                    if verbose and attempt < 3:  # Solo mostrar los primeros fallos
                        print(f"    ⚠️  Sin respuesta en intento {attempt + 1}")
                    time.sleep(0.1)  # Pausa breve antes del siguiente intento
                    continue
                
                if verbose and attempt > 0:
                    print(f"    ✓ Respuesta recibida en intento {attempt + 1}: {len(response)} bytes")
                elif verbose:
                    print(f"  └─ Respuesta recibida: {len(response)} bytes")
                
                if debug_raw:
                    print(f"  └─ Datos en crudo: {response.hex()}")
                
                data = self.find_packet(response)
                if not data:
                    if verbose and attempt < 3:
                        print(f"    ⚠️  Paquete inválido en intento {attempt + 1}")
                    time.sleep(0.1)
                    continue
                
                if len(data) <= 58:
                    if verbose and attempt < 3:
                        print(f"    ⚠️  Datos cortos en intento {attempt + 1}: {len(data)} bytes")
                    time.sleep(0.1)
                    continue
                
                vesc_id = data[58]  # ID está en el byte 58
                if verbose:
                    success_msg = f"  └─ ✅ ID encontrado: {vesc_id} (byte 58: 0x{data[58]:02x})"
                    if attempt > 0:
                        success_msg += f" [éxito en intento {attempt + 1}]"
                    print(success_msg)
                    if debug_raw:
                        print(f"  └─ Datos completos: {data.hex()}")
                return vesc_id
                
            except serial.SerialException as e:
                if verbose and attempt < 3:
                    print(f"    ⚠️  Error de puerto en intento {attempt + 1}: {e}")
                time.sleep(0.1)
                continue
            except Exception as e:
                if verbose and attempt < 3:
                    print(f"    ⚠️  Error inesperado en intento {attempt + 1}: {e}")
                time.sleep(0.1)
                continue
        
        # Si llegamos aquí, todos los intentos fallaron
        if verbose:
            print(f"  └─ ❌ No se pudo obtener ID después de {max_attempts} intentos")
        return None
    
    def scan_vesc_ids(self, max_attempts_per_port: int = 20) -> Dict[int, str]:
        """Escanear todos los puertos y obtener mapeo ID -> puerto"""
        print("\n=== ESCANEANDO VESCs DISPONIBLES ===")
        print(f"Configurado para {max_attempts_per_port} intentos por puerto")
        
        # Verificar permisos
        if not self.check_and_setup_permissions():
            print("❌ No se pudieron configurar permisos")
            return {}
        
        # Obtener puertos disponibles
        available_ports = glob.glob("/dev/ttyACM*")
        if not available_ports:
            print("❌ No se encontraron puertos ttyACM")
            return {}
        
        print(f"Puertos encontrados: {available_ports}")
        print("Iniciando escaneo intensivo...")
        
        # Escanear cada puerto
        id_to_port_mapping = {}
        total_ports = len(available_ports)
        
        for idx, port in enumerate(available_ports):
            print(f"\n[{idx+1}/{total_ports}] Escaneando {port}...")
            vesc_id = self.get_vesc_id(port, verbose=True, max_attempts=max_attempts_per_port)
            
            if vesc_id is not None:
                id_to_port_mapping[vesc_id] = port
                print(f"🎉 VESC ID {vesc_id} encontrado en {port}")
            else:
                print(f"❌ No se pudo obtener ID de {port} después de {max_attempts_per_port} intentos")
            
            # Pequeña pausa entre puertos para estabilidad
            if idx < total_ports - 1:  # No pausar después del último puerto
                time.sleep(0.2)
        
        print(f"\n=== MAPEO COMPLETADO ===")
        print(f"Se encontraron {len(id_to_port_mapping)} VESCs de {total_ports} puertos escaneados:")
        for vesc_id, port in sorted(id_to_port_mapping.items()):
            print(f"  VESC ID {vesc_id}: {port}")
        
        if len(id_to_port_mapping) == 0:
            print("⚠️  No se encontraron VESCs funcionales")
            print("Posibles causas:")
            print("  - VESCs no están encendidos")
            print("  - VESCs no tienen IDs configurados")
            print("  - Problemas de comunicación serie")
            print("  - Puertos en uso por otros procesos")
        
        return id_to_port_mapping
    
    def create_motor_id_mapping(self) -> Dict[str, int]:
        """
        Crear mapeo de nombres de motor a IDs de VESC
        Personaliza este mapeo según tu configuración específica
        """
        # PERSONALIZA ESTE MAPEO SEGÚN TUS VESCs
        motor_to_id_mapping = {
            "Flipper Trasero": 1,
            "Track Izquierdo": 3,
            "Track Derecho": 2,
            "Flipper Delantero": 4,
            "Cadera": 5,
            "Hombro": 6,
            "Codo": 7,
            "Roll": 8,
            "Pitch": 9,
            "Grip": 10
        }
        
        return motor_to_id_mapping
    
    def update_config_with_mapping(self, id_to_port_mapping: Dict[int, str]) -> bool:
        """Actualizar config.json con el nuevo mapeo de puertos"""
        
        # Cargar configuración actual
        config = self.load_config()
        if not config:
            return False
        
        # Obtener mapeo de motor a ID
        motor_to_id = self.create_motor_id_mapping()
        
        print("\n=== ACTUALIZANDO CONFIG.JSON ===")
        
        # Actualizar cada motor
        updates_made = 0
        for motor in config.get("motors", []):
            motor_name = motor.get("name", "")
            
            if motor_name in motor_to_id:
                expected_vesc_id = motor_to_id[motor_name]
                
                if expected_vesc_id in id_to_port_mapping:
                    old_port = motor.get("serial_port", "")
                    new_port = id_to_port_mapping[expected_vesc_id]
                    
                    if old_port != new_port:
                        motor["serial_port"] = new_port
                        print(f"✓ {motor_name} (ID {expected_vesc_id}): {old_port} -> {new_port}")
                        updates_made += 1
                    else:
                        print(f"✓ {motor_name} (ID {expected_vesc_id}): {new_port} (sin cambios)")
                else:
                    print(f"✗ {motor_name}: VESC ID {expected_vesc_id} no encontrado")
            else:
                print(f"⚠️  {motor_name}: No tiene ID asignado en el mapeo")
        
        if updates_made > 0:
            # Guardar configuración actualizada
            if self.save_config(config):
                print(f"\n✅ Configuración actualizada exitosamente")
                print(f"   Se actualizaron {updates_made} motores")
                return True
            else:
                print("\n❌ Error al guardar la configuración")
                return False
        else:
            print("\n✅ No se necesitaron actualizaciones")
            return True
    
    def auto_assign_ports(self, max_attempts_per_port: int = 20) -> bool:
        """Proceso completo de asignación automática"""
        print("🤖 INICIANDO ASIGNACIÓN AUTOMÁTICA DE PUERTOS VESC")
        print(f"Configurado para {max_attempts_per_port} intentos por puerto")
        
        # 1. Escanear VESCs
        id_mapping = self.scan_vesc_ids(max_attempts_per_port)
        if not id_mapping:
            print("❌ No se encontraron VESCs para mapear")
            return False
        
        # 2. Actualizar configuración
        success = self.update_config_with_mapping(id_mapping)
        
        if success:
            print("🎉 ASIGNACIÓN AUTOMÁTICA COMPLETADA EXITOSAMENTE")
            print("El archivo config.json ha sido actualizado con los puertos correctos")
        else:
            print("❌ LA ASIGNACIÓN AUTOMÁTICA FALLÓ")
        
        return success
    
    def show_current_mapping(self):
        """Mostrar mapeo actual del config.json"""
        config = self.load_config()
        if not config:
            return
        
        print("\n=== MAPEO ACTUAL EN CONFIG.JSON ===")
        for i, motor in enumerate(config.get("motors", [])):
            name = motor.get("name", f"Motor {i}")
            port = motor.get("serial_port", "No definido")
            print(f"{i+1:2d}. {name:20s}: {port}")


def main():
    """Función principal para ejecutar desde línea de comandos"""
    import argparse
    
    parser = argparse.ArgumentParser(description="Asignador automático de puertos VESC")
    parser.add_argument("--config", default="/home/robotica/robocup_ws/src/robot/config.json",
                       help="Ruta al archivo config.json")
    parser.add_argument("--show", action="store_true",
                       help="Solo mostrar mapeo actual")
    parser.add_argument("--scan-only", action="store_true", 
                       help="Solo escanear VESCs sin actualizar config")
    parser.add_argument("--attempts", type=int, default=20,
                       help="Número de intentos por puerto (default: 20)")
    parser.add_argument("--debug", action="store_true",
                       help="Mostrar datos en crudo para depuración")
    
    args = parser.parse_args()
    
    mapper = VESCAutoMapper(args.config)
    
    if args.show:
        mapper.show_current_mapping()
    elif args.scan_only:
        # Para scan-only, usar debug si se solicita
        if args.debug:
            print("Modo de depuración activado - mostrando datos en crudo")
        mapper.scan_vesc_ids(args.attempts)
    else:
        mapper.auto_assign_ports(args.attempts)


if __name__ == "__main__":
    main()
