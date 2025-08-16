# Paquete Magnetómetro para ROS

Este paquete ROS lee datos de un magnetómetro desde puerto serial y proporciona una interfaz gráfica para visualizar la potencia magnética en tiempo real.

## Formato de datos soportado

El sensor debe enviar datos en el formato:
```
X: 77, Y: -165, Z: -546, Mag: 52.80 uT
```

## Archivos del paquete

### Nodos ROS
- `scripts/magnetometer_node.py`: Nodo que lee el puerto serial y publica datos
- `scripts/magnetometer_gui.py`: Interfaz gráfica para visualizar datos

### Mensajes
- `msg/MagnetometerData.msg`: Mensaje personalizado para datos del magnetómetro

### Launch files
- `launch/magnetometer.launch`: Solo el nodo de lectura
- `launch/magnetometer_with_gui.launch`: Nodo + GUI

### Otros
- `serial_reader.py`: Lector general de puerto serial (para pruebas)
- `magnetometer_reader.py`: Lector específico para magnetómetros

## Instalación

1. **Instalar dependencias Python:**
```bash
cd /home/robotica/robocup_ws/src/magnetometer
pip install -r requirements.txt
```

2. **Compilar el paquete:**
```bash
cd /home/robotica/robocup_ws
catkin_make
source devel/setup.bash
```

3. **Hacer ejecutables los scripts:**
```bash
chmod +x /home/robotica/robocup_ws/src/magnetometer/scripts/*.py
```

## Uso

### Opción 1: Lanzar solo el nodo (sin GUI)
```bash
roslaunch magnetometer magnetometer.launch port:=/dev/ttyACM0 baudrate:=115200
```

### Opción 2: Lanzar con GUI
```bash
roslaunch magnetometer magnetometer_with_gui.launch port:=/dev/ttyACM0 baudrate:=115200
```

### Opción 3: Manual (paso a paso)

1. **Iniciar roscore:**
```bash
roscore
```

2. **Lanzar el nodo del magnetómetro:**
```bash
rosrun magnetometer magnetometer_node.py _port:=/dev/ttyACM0 _baudrate:=115200
```

3. **En otra terminal, lanzar la GUI:**
```bash
rosrun magnetometer magnetometer_gui.py
```

## Características de la GUI

### Pantalla principal
- **Datos actuales**: Muestra valores X, Y, Z y magnitud en tiempo real
- **Potencia magnética destacada**: Valor principal con código de colores:
  - 🟢 Verde: < 20 uT (Bajo)
  - 🟠 Naranja: 20-50 uT (Medio)
  - 🔴 Rojo: > 50 uT (Alto)

### Indicador de intensidad
- Barra visual que muestra la intensidad relativa
- Cambio de color automático según el nivel

### Gráfica en tiempo real
- Historial de los últimos 100 puntos
- Actualización automática cada 100ms
- Escalado dinámico del eje Y

## Tópicos ROS

### Publicados por magnetometer_node
- `/magnetometer_data` (magnetometer/MagnetometerData): Datos del magnetómetro

### Estructura del mensaje MagnetometerData
```
Header header
float64 x          # Componente X
float64 y          # Componente Y  
float64 z          # Componente Z
float64 magnitude  # Magnitud total
string unit        # Unidad (ej: "uT")
```

## Configuración del puerto serial

### Puertos comunes:
- `/dev/ttyACM0` - Arduino/dispositivos CDC ACM
- `/dev/ttyUSB0` - Convertidores USB-Serial

### Velocidades soportadas:
- 9600 baudios
- 115200 baudios (por defecto)
- Otras velocidades estándar

## Solución de problemas

### Error de permisos en puerto serial
```bash
sudo usermod -a -G dialout $USER
# Luego cerrar sesión y volver a iniciarla
```

### Verificar datos del puerto
Usar el lector independiente para verificar:
```bash
python3 /home/robotica/robocup_ws/src/magnetometer/serial_reader.py /dev/ttyACM0 115200 auto
```

### No aparecen datos en la GUI
1. Verificar que roscore esté ejecutándose
2. Verificar que el nodo esté publicando:
```bash
rostopic echo /magnetometer_data
```

### Error de importación del mensaje
Si aparece error de importación, recompilar:
```bash
cd /home/robotica/robocup_ws
catkin_make
source devel/setup.bash
```

## Estructura del paquete
```
magnetometer/
├── CMakeLists.txt
├── package.xml
├── README.md
├── requirements.txt
├── msg/
│   └── MagnetometerData.msg
├── scripts/
│   ├── magnetometer_node.py
│   └── magnetometer_gui.py
├── launch/
│   ├── magnetometer.launch
│   └── magnetometer_with_gui.launch
├── serial_reader.py
└── magnetometer_reader.py
```

## Desarrollo y extensión

### Agregar nuevos formatos de datos
Modificar el patrón regex en `magnetometer_node.py`:
```python
self.data_pattern = re.compile(r'tu_nuevo_patron_aqui')
```

### Personalizar la GUI
Editar `magnetometer_gui.py` para cambiar:
- Colores y umbrales de intensidad
- Tamaño del historial
- Frecuencia de actualización

### Agregar logging
Los nodos usan `rospy.loginfo()`, `rospy.logwarn()`, etc.
Ver logs con:
```bash
rosrun rqt_console rqt_console
```
