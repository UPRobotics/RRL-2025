#!/usr/bin/env python3
"""
Script para verificar que el config.json tiene el control_mode correcto
"""

import json
import os

def check_config():
    config_path = "/home/robotica/robocup_ws/src/robot/config.json"
    
    print("🔍 Verificando configuración del robot...")
    print(f"Archivo: {config_path}")
    
    if not os.path.exists(config_path):
        print("❌ El archivo config.json no existe")
        return
    
    try:
        with open(config_path, 'r') as f:
            config = json.load(f)
        
        global_settings = config.get('global_settings', {})
        control_mode = global_settings.get('control_mode', 'No definido')
        
        print(f"\n📊 Estado de la configuración:")
        print(f"   control_mode: {control_mode}")
        
        if control_mode == 0:
            print("   ✅ Modo MOVEMENT (correcto)")
        elif control_mode == 1:
            print("   ✅ Modo ARM (correcto)")
        elif control_mode == 2:
            print("   ❌ Modo GRIPPER (obsoleto - debe ser 0 o 1)")
        else:
            print(f"   ❌ Modo DESCONOCIDO ({control_mode})")
        
        print(f"\n🎯 Modos válidos:")
        print(f"   0 = MOVEMENT (movimiento + gripper con botones)")
        print(f"   1 = ARM (brazo + gripper con botones)")
        
        print(f"\n🎮 Control del gripper:")
        print(f"   Botón 4 = Cerrar gripper")
        print(f"   Botón 5 = Abrir gripper")
        print(f"   (Disponible en ambos modos)")
        
    except json.JSONDecodeError as e:
        print(f"❌ Error al leer JSON: {e}")
    except Exception as e:
        print(f"❌ Error inesperado: {e}")

if __name__ == "__main__":
    check_config()
