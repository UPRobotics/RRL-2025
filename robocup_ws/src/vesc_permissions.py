#!/usr/bin/env python3
"""
Script de Python para configurar permisos de puertos VESC
Puede ser llamado desde el código principal o ejecutado independientemente
"""

import os
import subprocess
import glob
import sys

def check_sudo():
    """Verifica si el script se ejecuta con permisos de sudo"""
    return os.geteuid() == 0

def get_ttyacm_ports():
    """Obtiene lista de puertos ttyACM disponibles"""
    return glob.glob("/dev/ttyACM*")

def set_port_permissions(port, mode="666"):
    """Configura permisos para un puerto específico"""
    try:
        subprocess.run(["chmod", mode, port], check=True)
        return True
    except subprocess.CalledProcessError:
        return False

def setup_vesc_permissions():
    """Función principal para configurar permisos de VESCs"""
    
    if not check_sudo():
        print("❌ Este script necesita permisos de administrador.")
        print("Ejecuta: sudo python3 vesc_permissions.py")
        print("O desde tu código: os.system('sudo python3 vesc_permissions.py')")
        return False
    
    print("=== CONFIGURANDO PERMISOS PARA PUERTOS VESC ===")
    
    # Obtener puertos disponibles
    ports = get_ttyacm_ports()
    
    if not ports:
        print("⚠️  No se encontraron puertos ttyACM.")
        print("   Verifica que los VESCs estén conectados.")
        return False
    
    print(f"Puertos encontrados: {len(ports)}")
    
    success_count = 0
    for port in ports:
        if set_port_permissions(port):
            print(f"✓ Permisos configurados para {port}")
            success_count += 1
        else:
            print(f"✗ Error al configurar permisos para {port}")
    
    print(f"\n✓ Configurados {success_count}/{len(ports)} puertos exitosamente")
    
    # Verificar permisos
    print("\n=== VERIFICACIÓN DE PERMISOS ===")
    for port in ports:
        try:
            stat_info = os.stat(port)
            perms = oct(stat_info.st_mode)[-3:]
            print(f"{port}: {perms}")
        except OSError:
            print(f"{port}: Error al leer permisos")
    
    return success_count == len(ports)

def setup_udev_rules():
    """Configura reglas udev para permisos permanentes"""
    
    if not check_sudo():
        print("❌ Se necesitan permisos de administrador para configurar reglas udev.")
        return False
    
    udev_rule = '''# Regla para VESCs - permisos automáticos
KERNEL=="ttyACM*", MODE="0666", GROUP="dialout"
'''
    
    udev_file = "/etc/udev/rules.d/99-vesc.rules"
    
    try:
        with open(udev_file, 'w') as f:
            f.write(udev_rule)
        
        # Recargar reglas udev
        subprocess.run(["udevadm", "control", "--reload-rules"], check=True)
        subprocess.run(["udevadm", "trigger"], check=True)
        
        print(f"✓ Reglas udev configuradas en {udev_file}")
        print("✓ Los permisos serán automáticos en futuros reinicios")
        return True
        
    except Exception as e:
        print(f"✗ Error al configurar reglas udev: {e}")
        return False

# Función para usar desde el código principal de VESCRPMDutyCycle.py
def auto_setup_permissions():
    """
    Función para llamar automáticamente desde VESCRPMDutyCycle.py
    Intenta configurar permisos si es necesario
    """
    ports = get_ttyacm_ports()
    
    if not ports:
        print("⚠️  No se encontraron puertos VESC.")
        return False
    
    # Verificar si ya tenemos permisos
    need_permissions = False
    for port in ports:
        try:
            # Intentar abrir el puerto para verificar permisos
            with open(port, 'r+b'):
                pass
        except PermissionError:
            need_permissions = True
            break
        except (OSError, IOError):
            # Puerto puede estar en uso, pero tenemos permisos
            pass
    
    if need_permissions:
        print("🔐 Se necesitan permisos para los puertos VESC.")
        print("Ejecutando configuración de permisos...")
        
        # Intentar configurar permisos automáticamente
        script_path = os.path.abspath(__file__)
        try:
            result = subprocess.run([
                "sudo", "python3", script_path, "--auto"
            ], check=True, capture_output=True, text=True)
            print("✓ Permisos configurados automáticamente")
            return True
        except subprocess.CalledProcessError as e:
            print(f"✗ Error al configurar permisos automáticamente: {e}")
            print("Ejecuta manualmente: sudo python3 vesc_permissions.py")
            return False
    else:
        print("✓ Permisos de puertos VESC ya configurados")
        return True

if __name__ == "__main__":
    if len(sys.argv) > 1 and sys.argv[1] == "--auto":
        # Modo automático (llamado desde otro script)
        setup_vesc_permissions()
    elif len(sys.argv) > 1 and sys.argv[1] == "--udev":
        # Configurar reglas udev
        setup_udev_rules()
    else:
        # Modo interactivo
        print("=== CONFIGURADOR DE PERMISOS VESC ===")
        print("1. Configurar permisos temporales")
        print("2. Configurar reglas udev permanentes")
        print("3. Ambos")
        
        choice = input("Selecciona una opción (1-3): ").strip()
        
        if choice in ["1", "3"]:
            setup_vesc_permissions()
        
        if choice in ["2", "3"]:
            print("\n" + "="*50)
            setup_udev_rules()
        
        if choice not in ["1", "2", "3"]:
            print("Opción no válida. Configurando permisos temporales...")
            setup_vesc_permissions()
