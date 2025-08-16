#!/bin/bash

# Script simple para dar permisos rápidos a puertos VESC
# Uso: sudo ./quick_vesc_permissions.sh

echo "Configurando permisos para puertos VESC..."

# Dar permisos a todos los ttyACM
sudo chmod 666 /dev/ttyACM* 2>/dev/null

if [ $? -eq 0 ]; then
    echo "✓ Permisos configurados para todos los puertos ttyACM"
    echo "Puertos disponibles:"
    ls -la /dev/ttyACM* 2>/dev/null | awk '{print "  " $1 " " $9}'
else
    echo "⚠️  No se encontraron puertos ttyACM o error al configurar permisos"
    echo "Verifica que los VESCs estén conectados"
fi
