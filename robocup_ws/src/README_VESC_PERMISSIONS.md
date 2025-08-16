# Scripts de Configuración de Permisos VESC

Este directorio contiene varios scripts para configurar automáticamente los permisos de los puertos serie de los VESCs.

## Archivos disponibles:

### 1. `setup_vesc_permissions.sh` (Recomendado)
Script completo en Bash con verificación y opciones avanzadas.

**Uso:**
```bash
sudo ./setup_vesc_permissions.sh
```

**Características:**
- ✅ Detecta automáticamente todos los puertos ttyACM
- ✅ Configura permisos (chmod 666)
- ✅ Verifica los permisos configurados
- ✅ Proporciona instrucciones para reglas udev permanentes
- ✅ Manejo de errores

### 2. `quick_vesc_permissions.sh`
Script rápido para uso inmediato.

**Uso:**
```bash
sudo ./quick_vesc_permissions.sh
```

**Características:**
- ⚡ Configuración rápida
- ✅ Lista puertos configurados

### 3. `vesc_permissions.py`
Script de Python con integración avanzada.

**Uso:**
```bash
# Configuración manual
sudo python3 vesc_permissions.py

# Configurar solo permisos temporales
sudo python3 vesc_permissions.py --auto

# Configurar reglas udev permanentes
sudo python3 vesc_permissions.py --udev
```

**Características:**
- 🔧 Integración con código Python
- ✅ Configuración automática desde VESCRPMDutyCycle.py
- ✅ Opciones para reglas udev permanentes
- ✅ Verificación automática de permisos

## Integración automática:

El archivo `VESCRPMDutyCycle.py` ya incluye verificación automática de permisos. Cuando lo ejecutes:

1. Verifica automáticamente si tienes permisos
2. Si no los tienes, solicita sudo automáticamente
3. Configura los permisos necesarios
4. Continúa con el escaneo de VESCs

## Configuración permanente (recomendado):

Para evitar configurar permisos cada vez que reinicies:

### Opción 1: Reglas udev automáticas
```bash
sudo python3 vesc_permissions.py --udev
```

### Opción 2: Reglas udev manuales
```bash
# 1. Crear archivo de regla
sudo nano /etc/udev/rules.d/99-vesc.rules

# 2. Agregar esta línea:
KERNEL=="ttyACM*", MODE="0666", GROUP="dialout"

# 3. Recargar reglas
sudo udevadm control --reload-rules
sudo udevadm trigger

# 4. Agregar usuario al grupo dialout
sudo usermod -a -G dialout $USER
```

### Opción 3: Agregar usuario al grupo dialout
```bash
sudo usermod -a -G dialout $USER
# Luego reiniciar sesión o reiniciar
```

## Solución de problemas:

### Error: "Permiso denegado"
```bash
sudo ./setup_vesc_permissions.sh
```

### Error: "No se encontraron puertos"
1. Verifica que los VESCs estén conectados
2. Verifica cables USB
3. Ejecuta: `ls /dev/ttyACM*`

### Error: "Script no ejecutable"
```bash
chmod +x setup_vesc_permissions.sh
chmod +x quick_vesc_permissions.sh
chmod +x vesc_permissions.py
```

## Ejemplo de uso típico:

```bash
# 1. Dar permisos de ejecución
chmod +x *.sh *.py

# 2. Configurar permisos (una vez)
sudo ./setup_vesc_permissions.sh

# 3. Ejecutar tu programa
python3 /home/robotica/VESCRPMDutyCycle.py
```

## Notas importantes:

- ⚠️ Los permisos con `chmod 666` son temporales (se pierden al reiniciar)
- ✅ Las reglas udev son permanentes
- 🔒 Solo necesitas sudo para configurar permisos, no para ejecutar el programa después
- 📁 Todos los scripts están en el workspace de ROS para fácil acceso
