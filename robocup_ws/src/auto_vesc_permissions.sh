#!/bin/bash

# Script silencioso para dar permisos automáticos (para usar desde Python)
# Uso: sudo ./auto_vesc_permissions.sh

# Configurar permisos para todos los ttyACM
chmod 666 /dev/ttyACM* 2>/dev/null

# Verificar si se configuraron permisos
if ls /dev/ttyACM* > /dev/null 2>&1; then
    echo "Permisos configurados para puertos VESC"
    exit 0
else
    echo "No se encontraron puertos ttyACM"
    exit 1
fi
