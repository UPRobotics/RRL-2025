#!/usr/bin/env python3
"""
Script simple para asignación automática de VESCs
Para usar desde botones de interfaz o otros códigos
"""

import sys
import os

# Agregar el directorio al path
sys.path.append('/home/robotica/robocup_ws/src')

from vesc_auto_mapper import VESCAutoMapper

def quick_auto_assign(attempts=20):
    """Función rápida para asignación automática"""
    mapper = VESCAutoMapper()
    return mapper.auto_assign_ports(attempts)

def quick_scan_only(attempts=20):
    """Solo escanear VESCs sin actualizar config"""
    mapper = VESCAutoMapper()
    return mapper.scan_vesc_ids(attempts)

def show_current_config():
    """Mostrar configuración actual"""
    mapper = VESCAutoMapper()
    mapper.show_current_mapping()

if __name__ == "__main__":
    if len(sys.argv) > 1:
        if sys.argv[1] == "scan":
            attempts = int(sys.argv[2]) if len(sys.argv) > 2 else 20
            quick_scan_only(attempts)
        elif sys.argv[1] == "show":
            show_current_config()
        else:
            attempts = int(sys.argv[1]) if sys.argv[1].isdigit() else 20
            quick_auto_assign(attempts)
    else:
        quick_auto_assign()
