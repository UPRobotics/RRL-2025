#!/bin/bash
# Script de instalación para el paquete magnetometer

echo "=== Instalación del paquete Magnetómetro ==="

# Colores para output
RED='\033[0;31m'
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
NC='\033[0m' # No Color

# Función para imprimir con colores
print_status() {
    echo -e "${GREEN}[INFO]${NC} $1"
}

print_warning() {
    echo -e "${YELLOW}[WARNING]${NC} $1"
}

print_error() {
    echo -e "${RED}[ERROR]${NC} $1"
}

# Verificar que estamos en el directorio correcto
if [ ! -f "package.xml" ]; then
    print_error "No se encuentra package.xml. Ejecutar desde el directorio del paquete magnetometer"
    exit 1
fi

print_status "Directorio correcto encontrado"

# Instalar dependencias Python
print_status "Instalando dependencias Python..."
if pip install -r requirements.txt; then
    print_status "Dependencias Python instaladas correctamente"
else
    print_warning "Algunas dependencias podrían no haberse instalado correctamente"
fi

# Hacer ejecutables los scripts
print_status "Haciendo ejecutables los scripts..."
chmod +x scripts/*.py
print_status "Scripts marcados como ejecutables"

# Verificar permisos del puerto serial
print_status "Verificando permisos del puerto serial..."
if groups $USER | grep -q dialout; then
    print_status "Usuario ya está en el grupo dialout"
else
    print_warning "Usuario no está en el grupo dialout"
    echo "Para acceder al puerto serial sin sudo, ejecuta:"
    echo "sudo usermod -a -G dialout $USER"
    echo "Luego cierra sesión y vuelve a iniciarla"
fi

# Compilar el workspace (si catkin está disponible)
print_status "Intentando compilar el workspace..."
cd ../../..
if command -v catkin_make &> /dev/null; then
    if catkin_make; then
        print_status "Workspace compilado correctamente"
        print_status "No olvides ejecutar: source devel/setup.bash"
    else
        print_error "Error al compilar el workspace"
    fi
else
    print_warning "catkin_make no encontrado. Compila manualmente con:"
    echo "cd /home/robotica/robocup_ws && catkin_make"
fi

echo ""
print_status "=== Instalación completada ==="
echo ""
echo "Para usar el paquete:"
echo "1. source /home/robotica/robocup_ws/devel/setup.bash"
echo "2. roslaunch magnetometer magnetometer_with_gui.launch"
echo ""
echo "O manualmente:"
echo "1. roscore"
echo "2. rosrun magnetometer magnetometer_node.py _port:=/dev/ttyACM0"
echo "3. rosrun magnetometer magnetometer_gui.py"
