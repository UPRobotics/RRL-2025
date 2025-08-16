#!/usr/bin/env python3
"""
Script para solo escanear y mapear IDs de VESCs sin ejecutar motores.
Útil para verificar qué VESC tiene qué ID y en qué puerto está.
"""

import sys
import os

# Agregar el directorio donde está VESCRPMDutyCycle.py
sys.path.append('/home/robotica')

try:
    from VESCRPMDutyCycle import VESCController
except ImportError:
    print("❌ No se pudo importar VESCController")
    print("Asegúrate de que VESCRPMDutyCycle.py esté en /home/robotica/")
    sys.exit(1)

def main():
    print("🔍 ESCÁNER DE IDs DE VESC")
    print("=" * 50)
    
    try:
        # Solo escanear y mapear
        result = VESCController.just_scan_and_map()
        
        if result is None:
            print("❌ Error en el escaneo")
            return
        
        motor_configs, id_mapping = result
        
        print("\n" + "=" * 50)
        print("📋 RESUMEN DEL MAPEO:")
        print("=" * 50)
        
        if id_mapping:
            print("\n🟢 VESCs ENCONTRADOS:")
            for vesc_id in sorted(id_mapping.keys()):
                port = id_mapping[vesc_id]
                print(f"   VESC ID {vesc_id:2d} → {port}")
            
            print("\n🔧 CONFIGURACIÓN PARA MOTOR_CONFIGS:")
            print("---")
            for motor_id in sorted(motor_configs.keys()):
                if motor_id in id_mapping:
                    port = motor_configs[motor_id]["serial_port"]
                    status = "✓"
                    color = "🟢"
                else:
                    port = motor_configs[motor_id]["serial_port"]
                    status = "✗"
                    color = "🔴"
                
                print(f"{color} Motor ID {motor_id:2d}: \"{port}\" {status}")
            
            print("\n📝 DICCIONARIO ACTUALIZADO:")
            print("MOTOR_CONFIGS = {")
            for motor_id, config in sorted(motor_configs.items()):
                if motor_id in id_mapping:
                    comment = "# ✓ MAPEADO"
                else:
                    comment = "# ✗ NO ENCONTRADO"
                print(f"    {motor_id}: {{\"serial_port\": \"{config['serial_port']}\", \"direction\": 1, \"target_rpm\": 0, \"control_mode\": \"duty_cycle\", \"target_duty_cycle\": 0.0}}, {comment}")
            print("}")
            
        else:
            print("\n🔴 NO SE ENCONTRARON VESCs")
            print("Verifica:")
            print("   - Los VESCs están conectados")
            print("   - Los cables USB funcionan")
            print("   - Los drivers están instalados")
        
        print("\n" + "=" * 50)
        print("✅ ESCANEO COMPLETADO")
        
    except KeyboardInterrupt:
        print("\n⚠️  Escaneo interrumpido por el usuario")
    except Exception as e:
        print(f"\n❌ Error durante el escaneo: {e}")

if __name__ == "__main__":
    main()
