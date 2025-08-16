# Sistema de Detección de Magnetómetro

Este sistema integra un magnetómetro al robot para detectar imanes y medir la intensidad del campo magnético.

## Archivos Principales

### Scripts de Python
- `magnetometer_reader.py` - Lector independiente del magnetómetro
- `magnetometer_interface.py` - Interfaz visual para mostrar datos del magnetómetro
- `test_magnetometer_simulator.py` - Simulador para pruebas sin hardware
- `mainRobot.py` - Robot principal con magnetómetro integrado

### Launch Files
- `robot_with_magnetometer.launch` - Robot completo con magnetómetro
- `magnetometer_only.launch` - Solo magnetómetro para pruebas

## Configuración del Hardware

### Conexión del Magnetómetro
El magnetómetro debe estar conectado via puerto serial USB. Por defecto se espera en `/dev/ttyACM1`.

### Formato de Datos Esperado
El magnetómetro debe enviar datos en el formato:
```
X: 204, Y: -333, Z: -67, Mag: 36.35 uT
```

## Uso del Sistema

### 1. Robot Completo con Magnetómetro
Para ejecutar el robot completo con magnetómetro integrado:
```bash
roslaunch robot robot_with_magnetometer.launch
```

### 2. Solo Magnetómetro (para pruebas)
Para ejecutar solo el magnetómetro:
```bash
roslaunch robot magnetometer_only.launch
```

### 3. Interfaz Visual
Para ver solo la interfaz del magnetómetro (requiere que el robot esté ejecutándose):
```bash
rosrun robot magnetometer_interface.py
```

## Tópicos ROS

### Publicados por el magnetómetro:
- `/magnetometer/vector` (geometry_msgs/Vector3) - Vector del campo magnético (X, Y, Z)
- `/magnetometer/magnitude` (std_msgs/Float32) - Magnitud del campo magnético en µT
- `/magnetometer/status` (std_msgs/String) - Estado del imán detectado

### Ejemplos de estados:
- "Sin imán" - Campo magnético normal (< 20 µT)
- "Imán débil (25.3 µT)" - Imán débil detectado (20-50 µT)
- "Imán moderado (75.8 µT)" - Imán moderado detectado (50-100 µT)
- "Imán fuerte (150.2 µT)" - Imán fuerte detectado (> 100 µT)

## Configuración de Umbrales

Los umbrales de detección se pueden ajustar en los archivos de configuración:

```xml
<param name="weak_magnet_threshold" value="20.0" />    <!-- µT -->
<param name="medium_magnet_threshold" value="50.0" />  <!-- µT -->
<param name="strong_magnet_threshold" value="100.0" /> <!-- µT -->
```

## Pruebas sin Hardware

Para probar el sistema sin el magnetómetro físico:

1. Ejecutar el simulador:
```bash
rosrun robot test_magnetometer_simulator.py
```

2. En otra terminal, ejecutar la interfaz:
```bash
rosrun robot magnetometer_interface.py
```

## Solución de Problemas

### El magnetómetro no se conecta
- Verificar que el dispositivo esté conectado en `/dev/ttyACM1`
- Verificar permisos: `sudo chmod 666 /dev/ttyACM1`
- Cambiar el puerto en el launch file si es necesario

### No se reciben datos
- Verificar que el magnetómetro esté enviando datos en el formato correcto
- Verificar la velocidad de transmisión (baudrate)
- Usar `testSerial.py` para verificar la comunicación raw

### Interferencia en las mediciones
- Alejar el robot de fuentes de campos magnéticos fuertes
- Calibrar los umbrales según el entorno de trabajo
- Verificar que no haya metales ferrosos cerca del sensor

## Desarrollo y Personalización

### Modificar Umbrales
Editar los valores en `MagnetometerManager` o en los parámetros de ROS.

### Añadir Nuevas Funcionalidades
El sistema está diseñado para ser extensible. Se pueden añadir:
- Filtros de señal
- Calibración automática
- Logging de datos
- Integración con otros sensores

### Cambiar Puerto Serial
Modificar el parámetro `magnetometer_port` en los launch files o como parámetro de ROS.
