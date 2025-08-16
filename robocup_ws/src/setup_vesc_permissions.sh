#!/bin/bash

# Script para dar permisos de lectura/escritura a todos los puertos ttyACM
# Uso: ./setup_vesc_permissions.sh

echo "=== CONFIGURANDO PERMISOS PARA PUERTOS VESC ==="
echo

# Verificar si se ejecuta como root
if [ "$EUID" -eq 0 ]; then
    echo "Ejecutándose como root/sudo..."
else
    echo "Este script necesita permisos de administrador."
    echo "Ejecuta: sudo ./setup_vesc_permissions.sh"
    exit 1
fi

# Buscar todos los puertos ttyACM disponibles
echo "Buscando puertos ttyACM disponibles..."
ttyacm_ports=$(ls /dev/ttyACM* 2>/dev/null)

if [ -z "$ttyacm_ports" ]; then
    echo "⚠️  No se encontraron puertos ttyACM."
    echo "   Verifica que los VESCs estén conectados."
    exit 1
fi

echo "Puertos encontrados:"
for port in $ttyacm_ports; do
    echo "  - $port"
done

echo
echo "Configurando permisos (chmod 666)..."

# Dar permisos a cada puerto encontrado
for port in $ttyacm_ports; do
    if [ -e "$port" ]; then
        chmod 666 "$port"
        if [ $? -eq 0 ]; then
            echo "✓ Permisos configurados para $port"
        else
            echo "✗ Error al configurar permisos para $port"
        fi
    else
        echo "⚠️  Puerto $port no existe"
    fi
done

echo
echo "=== VERIFICACIÓN DE PERMISOS ==="
for port in $ttyacm_ports; do
    if [ -e "$port" ]; then
        perms=$(ls -l "$port" | cut -d' ' -f1)
        echo "$port: $perms"
    fi
done

echo
echo "=== CONFIGURACIÓN OPCIONAL: REGLAS UDEV ==="
echo "Para permisos permanentes, puedes crear una regla udev:"
echo
echo "1. Crear archivo de regla:"
echo "   sudo nano /etc/udev/rules.d/99-vesc.rules"
echo
echo "2. Agregar esta línea:"
echo '   SUBSYSTEM=="tty", ATTRS{idVendor}=="0483", ATTRS{idProduct}=="5740", MODE="0666", GROUP="dialout"'
echo "   O para todos los ttyACM:"
echo '   KERNEL=="ttyACM*", MODE="0666", GROUP="dialout"'
echo
echo "3. Recargar reglas:"
echo "   sudo udevadm control --reload-rules"
echo "   sudo udevadm trigger"
echo
echo "4. Agregar usuario al grupo dialout:"
echo "   sudo usermod -a -G dialout $SUDO_USER"
echo

echo "=== CONFIGURACIÓN COMPLETADA ==="
echo "Los permisos han sido configurados para esta sesión."
echo "Para permisos permanentes, sigue las instrucciones de REGLAS UDEV arriba."
