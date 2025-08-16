# Sistema de Asignación Automática de VESCs

Este sistema permite asignar automáticamente los puertos serie correctos a cada motor basándose en el ID del VESC, actualizando el archivo `config.json`.

## 📁 Archivos del sistema:

- `vesc_auto_mapper.py` - Módulo principal con toda la funcionalidad
- `quick_vesc_mapper.py` - Script rápido para uso simple
- Scripts de permisos (auto_vesc_permissions.sh, etc.)

## 🚀 Uso rápido:

### **Opción 1: Asignación automática completa**
```bash
cd /home/robotica/robocup_ws/src
python3 vesc_auto_mapper.py
```

### **Opción 2: Script rápido**
```bash
python3 quick_vesc_mapper.py
```

### **Opción 3: Solo escanear (sin actualizar config)**
```bash
python3 vesc_auto_mapper.py --scan-only
```

### **Opción 4: Ver configuración actual**
```bash
python3 vesc_auto_mapper.py --show
```

## 🔧 Personalización del mapeo:

**IMPORTANTE**: Debes personalizar el mapeo en `vesc_auto_mapper.py` línea ~170:

```python
def create_motor_id_mapping(self) -> Dict[str, int]:
    """Mapeo de nombres de motor a IDs de VESC"""
    motor_to_id_mapping = {
        "Flipper Trasero": 1,     # Tu VESC con ID 1
        "Track Izquierdo": 2,     # Tu VESC con ID 2  
        "Track Derecho": 3,       # Tu VESC con ID 3
        "Flipper Delantero": 4,   # Tu VESC con ID 4
        "Cadera": 5,              # Tu VESC con ID 5
        "Hombro": 6,              # Tu VESC con ID 6
        "Codo": 7,                # Tu VESC con ID 7
        "Roll": 8,                # Tu VESC con ID 8
        "Pitch": 9,               # Tu VESC con ID 9
        "Grip": 10                # Tu VESC con ID 10
    }
    return motor_to_id_mapping
```

**Personaliza esto según tus VESCs reales:**
- Los nombres deben coincidir exactamente con los del `config.json`
- Los IDs deben ser los IDs reales configurados en cada VESC

## 🔄 Cómo funciona:

1. **Escanea puertos**: Busca todos `/dev/ttyACM*`
2. **Lee IDs**: Se conecta a cada puerto y lee el ID del VESC (byte 58)
3. **Mapea**: Relaciona cada nombre de motor con su ID de VESC
4. **Actualiza**: Modifica `config.json` con los puertos correctos
5. **Backup**: Crea backup automático del config original

## 📋 Ejemplo de funcionamiento:

**ANTES (config.json):**
```json
{
  "name": "Track Izquierdo",
  "serial_port": "/dev/ttyACM7"  // Puerto incorrecto
}
```

**Durante el escaneo:**
```
Escaneando /dev/ttyACM2...
✓ VESC ID 2 encontrado en /dev/ttyACM2
```

**DESPUÉS (config.json actualizado):**
```json
{
  "name": "Track Izquierdo", 
  "serial_port": "/dev/ttyACM2"  // Puerto correcto automáticamente
}
```

## 🤖 Uso desde código Python:

```python
from vesc_auto_mapper import VESCAutoMapper

# Asignación completa
mapper = VESCAutoMapper()
success = mapper.auto_assign_ports()

# Solo escaneo
id_mapping = mapper.scan_vesc_ids()

# Ver configuración actual
mapper.show_current_mapping()
```

## 🖥️ Uso desde interfaz gráfica:

```python
# En tu botón "Mapear VESCs"
from quick_vesc_mapper import quick_auto_assign

def on_map_button_click():
    success = quick_auto_assign()
    if success:
        show_success_message("VESCs mapeados exitosamente")
    else:
        show_error_message("Error al mapear VESCs")
```

## ⚠️ Consideraciones importantes:

1. **Los IDs de VESC nunca cambian** - Son fijos en cada VESC
2. **Los puertos serie pueden cambiar** - Al reiniciar, desconectar, etc.
3. **Backup automático** - Se crea `.backup` del config original
4. **Permisos automáticos** - Configura permisos de puertos automáticamente
5. **Personalización requerida** - Debes configurar el mapeo según tus VESCs

## 🛠️ Solución de problemas:

### Error: "No se encontraron VESCs"
- Verifica que los VESCs estén conectados y encendidos
- Ejecuta: `ls /dev/ttyACM*`

### Error: "Sin permisos"
- Ejecuta: `sudo chmod 666 /dev/ttyACM*`
- O usa: `sudo python3 vesc_auto_mapper.py`

### Error: "VESC ID X no encontrado"
- Verifica que el VESC tenga el ID correcto configurado
- Actualiza el mapeo en `create_motor_id_mapping()`

### Error: "Motor no tiene ID asignado"
- El nombre del motor no está en el mapeo
- Agrega el motor a `create_motor_id_mapping()`
