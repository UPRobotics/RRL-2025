# RRL-2025 - Robotics Research Laboratory

[![License: MIT](https://img.shields.io/badge/License-MIT-yellow.svg)](https://opensource.org/licenses/MIT)
[![Python](https://img.shields.io/badge/Python-3.8+-blue.svg)](https://www.python.org/)
[![ROS](https://img.shields.io/badge/ROS-Noetic-green.svg)](http://wiki.ros.org/noetic)
[![ROS2](https://img.shields.io/badge/ROS2-Humble-blue.svg)](https://docs.ros.org/en/humble/)

Este repositorio contiene el sistema completo de robótica desarrollado por el Laboratorio de Investigación en Robótica (RRL) para 2025, incluyendo sistemas de visión por computadora, control de robots, navegación autónoma y competencias de robótica.

## 🎯 Visión General

El proyecto RRL-2025 es una plataforma integral que combina:

- **Sistema de Control Robótico**: Control avanzado de motores VESC con brazos robóticos
- **Visión por Computadora**: Detección de objetos con YOLO y procesamiento de video en tiempo real
- **Navegación Autónoma**: Sistema SLAM para mapeo y localización
- **Sistema de Cámaras**: Visor multi-cámara con latencia ultra-baja
- **Competencias RoboCup**: Implementaciones específicas para competencias de robótica

## 📁 Estructura del Proyecto

```
RRL-2025/
├── 📹 camaras/              # Sistema multi-cámara con latencia ultra-baja
├── 🏆 robocup/              # Sistemas para competencias RoboCup
├── 🤖 robocup_ws/           # Workspace ROS para control de robots
├── 🗺️ ros2_ws/              # Workspace ROS2 para navegación y SLAM
└── 📄 README.md             # Este archivo
```

## 🎯 Componentes Principales

### 📹 Sistema de Cámaras (`camaras/`)

**Visor multi-cámara robusto con latencia ultra-baja**

- ✨ **Streaming RTSP optimizado** con pipeline FFmpeg
- 🔄 **Rotación persistente** de cámaras (0°, 90°, 180°, 270°)
- ⚡ **Latencia mínima** (32KB probe, 0.1s análisis)
- 🖥️ **Escalabilidad automática** para cualquier número de cámaras
- 🎛️ **Control por teclado** y configuración en tiempo real

**Características destacadas:**
- Pipeline optimizado con `tcp://` y buffering mínimo
- Aceleración por hardware cuando está disponible
- Anti-flickering automático
- Switching de calidad de stream dinámico

### 🏆 Sistema RoboCup (`robocup/`)

**Implementaciones para competencias de robótica**

- 🧠 **Detección de objetos** con YOLO v8 y cámara OAK-D
- 📱 **Lectura de códigos QR** con resolución de URLs
- 🎯 **Tracking de movimiento** y detección de colores
- 🌐 **Sistema cliente-servidor** para transmisión de video
- ⚡ **Procesamiento en tiempo real** con threading optimizado

**Sistemas incluidos:**
- `cam_oak.py`: Sistema principal con cámara OAK-D
- `server.py`: Servidor de video con múltiples cámaras
- `detecciones.py`: Cliente para recepción de detecciones
- `motion.py`: Tracking de objetos por color
- `hazmat.py`: Detección de materiales peligrosos

### 🤖 Control de Robots (`robocup_ws/`)

**Sistema ROS completo para control de robots con motores VESC**

- 🕹️ **Control por joystick** con múltiples modos de operación
- ⚙️ **10 motores VESC** configurables individualmente
- 🦾 **Brazo robótico** con 6 grados de libertad
- 📊 **Telemetría en tiempo real** con GUI
- 🔄 **Modo simulación** completo sin hardware
- 💾 **Configuración persistente** en JSON

**Características del sistema:**
- Control de tracks con inversión de motores
- Flippers delantero y trasero
- Brazo articulado (Cadera, Hombro, Codo, Roll, Pitch, Grip)
- Límites RPM individuales por motor
- Monitoreo de estado de conexión
- Detección de fallas y recuperación automática

### 🗺️ Navegación SLAM (`ros2_ws/`)

**Sistema de navegación autónoma con ROS2**

- 🗺️ **SLAM Toolbox** para mapeo y localización
- 📡 **Integración LIDAR** con transformadas automáticas
- 👀 **Visualización RViz** con configuración optimizada
- ⚡ **Scripts de configuración** automática
- 🔧 **Herramientas de diagnóstico** y optimización

**Componentes incluidos:**
- Configuración automática de SLAM
- Scripts de optimización de velocidad
- Herramientas de visualización 3D
- Sistema de transformadas completo

## 🚀 Instalación y Configuración

### Prerrequisitos

```bash
# Sistemas operativos compatibles
Ubuntu 20.04 LTS (ROS Noetic) / Ubuntu 22.04 LTS (ROS2 Humble)

# Dependencias principales
sudo apt update
sudo apt install python3-pip git cmake build-essential
```

### Instalación de ROS/ROS2

```bash
# Para ROS Noetic (Ubuntu 20.04)
sudo sh -c 'echo "deb http://packages.ros.org/ros/ubuntu $(lsb_release -sc) main" > /etc/apt/sources.list.d/ros-latest.list'
curl -s https://raw.githubusercontent.com/ros/rosdistro/master/ros.asc | sudo apt-key add -
sudo apt update
sudo apt install ros-noetic-desktop-full

# Para ROS2 Humble (Ubuntu 22.04)
sudo apt install software-properties-common
sudo add-apt-repository universe
sudo apt update && sudo apt install curl gnupg lsb-release
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $(. /etc/os-release && echo $UBUNTU_CODENAME) main" | sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null
sudo apt update
sudo apt install ros-humble-desktop
```

### Configuración del Workspace

```bash
# Clonar el repositorio
git clone https://github.com/UPRobotics/RRL-2025.git
cd RRL-2025

# Configurar workspace ROS (robocup_ws)
cd robocup_ws
source /opt/ros/noetic/setup.bash
catkin_make
source devel/setup.bash

# Configurar workspace ROS2 (ros2_ws)
cd ../ros2_ws
source /opt/ros/humble/setup.bash
colcon build
source install/setup.bash
```

### Instalación de Dependencias Python

```bash
# Sistema de cámaras
cd camaras
pip install -r requirements.txt

# Sistema RoboCup
cd ../robocup
pip install -r requirements.txt
```

## 🎮 Uso

### Sistema de Cámaras

```bash
cd camaras

# Configurar cámaras en config.ini
# Ejecutar viewer robusto
python3 main_robust.py

# Controles de teclado:
# R: Rotar cámara seleccionada
# F: Pantalla completa
# G: Toggle grid
# Q: Salir
```

### Control de Robot

```bash
cd robocup_ws
source devel/setup.bash

# Modo hardware (con robot físico)
roslaunch robot robot.launch

# Modo simulación (sin hardware)
roslaunch telemetry_display simulation_mode.launch

# Control por joystick:
# Stick izquierdo: Movimiento de tracks
# Stick derecho: Control de flipper
# Botones: Cambio entre flippers
```

### Sistema SLAM

```bash
cd ros2_ws
source install/setup.bash

# Configuración automática completa
./lsc_slam_complete.sh

# Visualización
rviz2 -d src/testing/rviz/slam_config.rviz

# Scripts de optimización
./optimize_slam_speed.sh
```

### Sistema RoboCup

```bash
cd robocup

# Servidor de cámara OAK-D (en robot)
python3 cam_oak.py

# Cliente de detecciones (en estación base)
python3 detecciones.py

# Tracking de movimiento
python3 motion.py
```

## 🔧 Configuración

### Configuración de Cámaras (`camaras/config.ini`)

```ini
[cameras]
camera_1_url = rtsp://192.168.1.100:554/stream
camera_1_name = Cámara Principal
camera_2_url = rtsp://192.168.1.101:554/stream
camera_2_name = Cámara Secundaria

[display]
fullscreen = false
grid_enabled = true
```

### Configuración de Robot (`robocup_ws/src/robot/config.json`)

```json
{
  "motor_inversions": [false, false, false, false, false, false, false, false, false, false],
  "rpm_limits": {
    "mobility_max_rpm": 5000.0,
    "flipper_max_rpm": 5000.0,
    "cadera_max_rpm": 3000.0,
    "hombro_max_rpm": 3000.0,
    "codo_max_rpm": 3000.0,
    "roll_max_rpm": 2000.0,
    "pitch_max_rpm": 1000.0,
    "grip_max_rpm": 1000.0
  }
}
```

## 📊 Monitoreo y Diagnóstico

### Telemetría del Robot

```bash
# Ver estado de todos los motores
rostopic echo /vesc_data

# Monitorear targets de motores
rostopic echo /motor_targets

# Estado de conexión
rostopic echo /motor_connection_status
```

### Diagnóstico SLAM

```bash
# Verificar tópicos SLAM
ros2 topic list | grep -E "(map|scan|tf)"

# Estado del SLAM Toolbox
ros2 service call /slam_toolbox/get_state lifecycle_msgs/srv/GetState

# Frecuencia de datos
ros2 topic hz /scan
ros2 topic hz /map
```

## 🤝 Contribución

1. Fork el repositorio
2. Crea una rama para tu feature (`git checkout -b feature/AmazingFeature`)
3. Commit tus cambios (`git commit -m 'Add some AmazingFeature'`)
4. Push a la rama (`git push origin feature/AmazingFeature`)
5. Abre un Pull Request

## 📝 Documentación Adicional

### Documentación Detallada por Componente

- **Cámaras**: [`camaras/docs/`](camaras/docs/) - Guías técnicas detalladas
- **SLAM**: [`ros2_ws/README_SLAM_Scripts.md`](ros2_ws/README_SLAM_Scripts.md) - Configuración SLAM
- **Simulación**: [`robocup_ws/SIMULATION_README.md`](robocup_ws/SIMULATION_README.md) - Sistema de simulación
- **Dependencias**: [`robocup_ws/DEPENDENCIES_SUMMARY.md`](robocup_ws/DEPENDENCIES_SUMMARY.md) - Resumen de paquetes

### Archivos de Configuración

- [`camaras/config.ini`](camaras/config.ini) - Configuración de cámaras
- [`camaras/camera_rotations.json`](camaras/camera_rotations.json) - Rotaciones persistentes
- [`robocup_ws/src/robot/config.json`](robocup_ws/src/robot/config.json) - Configuración de robot

## ⚠️ Solución de Problemas

### Problemas Comunes

**Error de conexión con cámaras RTSP:**
```bash
# Verificar conectividad
ping [IP_CAMARA]
# Probar stream manualmente
ffplay rtsp://[IP_CAMARA]:554/stream
```

**Motores VESC no responden:**
```bash
# Verificar puertos serie
ls /dev/ttyACM*
# Reiniciar motores
rostopic pub /restart_motors std_msgs/String "data: 'restart'"
```

**SLAM no inicializa:**
```bash
# Usar script de configuración
./configure_slam_simple.sh
# Verificar transformadas
ros2 run tf2_tools view_frames
```

## 📄 Licencia

Este proyecto está licenciado bajo la Licencia MIT - ver el archivo [LICENSE](LICENSE) para más detalles.

## 🏢 Organización

**Universidad de Puerto Rico - Laboratorio de Investigación en Robótica**

- **Repositorio**: [UPRobotics/RRL-2025](https://github.com/UPRobotics/RRL-2025)
- **Rama principal**: `main`
- **Año**: 2025

## 🙏 Agradecimientos

- Equipo de desarrollo del Laboratorio de Investigación en Robótica
- Comunidad ROS/ROS2
- Contribuidores del proyecto OpenCV y YOLO
- Desarrolladores de SLAM Toolbox

---

*Desarrollado con ❤️ por el equipo de UPRobotics*
