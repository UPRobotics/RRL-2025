#!/usr/bin/env python3
"""
Script para personalizar el mapeo de IDs de VESC
Modifica este archivo según tu configuración específica de VESCs
"""

# CONFIGURACIÓN PERSONALIZABLE
# ============================

# Mapeo de nombres de motor (del config.json) a IDs de VESC
# PERSONALIZA ESTOS VALORES SEGÚN TUS VESCs REALES:

MOTOR_ID_MAPPING = {
    # Nombre del motor en config.json : ID del VESC configurado
    "Flipper Trasero": 1,     # VESC configurado con ID 1
    "Track Izquierdo": 2,     # VESC configurado con ID 2
    "Track Derecho": 3,       # VESC configurado con ID 3
    "Flipper Delantero": 4,   # VESC configurado con ID 4
    "Cadera": 5,              # VESC configurado con ID 5
    "Hombro": 6,              # VESC configurado con ID 6
    "Codo": 7,                # VESC configurado con ID 7
    "Roll": 8,                # VESC configurado con ID 8
    "Pitch": 9,               # VESC configurado con ID 9
    "Grip": 10,               # VESC configurado con ID 10
}

# INSTRUCCIONES DE PERSONALIZACIÓN:
# =================================
# 
# 1. Verifica los nombres exactos en tu config.json
# 2. Configura cada VESC con un ID único (1-10) usando VESC Tool
# 3. Actualiza el diccionario arriba con el mapeo correcto
# 4. Ejecuta: python3 apply_custom_mapping.py
#
# NOTA: Los nombres deben coincidir EXACTAMENTE con los del config.json

def apply_custom_mapping():
    """Aplicar el mapeo personalizado al sistema"""
    
    print("=== CONFIGURACIÓN PERSONALIZADA DE MAPEO VESC ===")
    print("Mapeo configurado:")
    
    for motor_name, vesc_id in MOTOR_ID_MAPPING.items():
        print(f"  {motor_name:20s} -> VESC ID {vesc_id}")
    
    print(f"\nTotal de motores configurados: {len(MOTOR_ID_MAPPING)}")
    
    # Actualizar el archivo principal
    update_main_mapper()
    
    print("\n✅ Mapeo personalizado aplicado exitosamente")
    print("Ahora puedes ejecutar: python3 vesc_auto_mapper.py")

def update_main_mapper():
    """Actualizar el mapeo en vesc_auto_mapper.py"""
    
    import os
    
    mapper_file = "/home/robotica/robocup_ws/src/vesc_auto_mapper.py"
    
    if not os.path.exists(mapper_file):
        print(f"❌ No se encontró {mapper_file}")
        return
    
    # Leer archivo actual
    with open(mapper_file, 'r') as f:
        content = f.read()
    
    # Generar nuevo mapeo
    new_mapping_code = "        motor_to_id_mapping = {\n"
    for motor_name, vesc_id in MOTOR_ID_MAPPING.items():
        new_mapping_code += f'            "{motor_name}": {vesc_id},\n'
    new_mapping_code += "        }"
    
    # Buscar y reemplazar la función create_motor_id_mapping
    import re
    
    pattern = r'(def create_motor_id_mapping.*?motor_to_id_mapping = \{).*?(\s+\})'
    replacement = f'\\1\n{new_mapping_code[8:]}'  # Remover los primeros espacios
    
    new_content = re.sub(pattern, replacement, content, flags=re.DOTALL)
    
    if new_content != content:
        # Crear backup
        backup_file = f"{mapper_file}.backup_custom"
        with open(backup_file, 'w') as f:
            f.write(content)
        print(f"Backup creado: {backup_file}")
        
        # Escribir nuevo contenido
        with open(mapper_file, 'w') as f:
            f.write(new_content)
        print(f"✓ Archivo {mapper_file} actualizado")
    else:
        print("⚠️  No se necesitaron cambios en el archivo")

def validate_config_names():
    """Validar que los nombres coincidan con config.json"""
    
    try:
        import json
        config_path = "/home/robotica/robocup_ws/src/robot/config.json"
        
        with open(config_path, 'r') as f:
            config = json.load(f)
        
        config_names = [motor.get("name", "") for motor in config.get("motors", [])]
        mapping_names = list(MOTOR_ID_MAPPING.keys())
        
        print("\n=== VALIDACIÓN DE NOMBRES ===")
        
        # Nombres en config.json
        print("Nombres en config.json:")
        for i, name in enumerate(config_names, 1):
            print(f"  {i:2d}. {name}")
        
        print(f"\nNombres en mapeo personalizado:")
        for i, name in enumerate(mapping_names, 1):
            print(f"  {i:2d}. {name}")
        
        # Verificar coincidencias
        missing_in_mapping = [name for name in config_names if name not in mapping_names]
        extra_in_mapping = [name for name in mapping_names if name not in config_names]
        
        if missing_in_mapping:
            print(f"\n⚠️  Motores en config.json SIN mapeo:")
            for name in missing_in_mapping:
                print(f"     - {name}")
        
        if extra_in_mapping:
            print(f"\n⚠️  Motores en mapeo que NO están en config.json:")
            for name in extra_in_mapping:
                print(f"     - {name}")
        
        if not missing_in_mapping and not extra_in_mapping:
            print("\n✅ Todos los nombres coinciden perfectamente")
        
    except Exception as e:
        print(f"\n❌ Error al validar nombres: {e}")

def show_vesc_tool_instructions():
    """Mostrar instrucciones para configurar IDs en VESC Tool"""
    
    print("\n" + "="*60)
    print("INSTRUCCIONES PARA CONFIGURAR IDs EN VESC TOOL")
    print("="*60)
    print()
    print("1. Abre VESC Tool")
    print("2. Conecta a cada VESC individualmente")
    print("3. Ve a: App Settings > General")
    print("4. Cambia 'Controller ID' al ID deseado (1-10)")
    print("5. Haz clic en 'Write App Settings'")
    print("6. Repite para cada VESC")
    print()
    print("IDs recomendados según tu mapeo:")
    
    for motor_name, vesc_id in MOTOR_ID_MAPPING.items():
        print(f"  {motor_name:20s} -> Configurar con ID {vesc_id}")
    
    print()
    print("IMPORTANTE: Cada VESC debe tener un ID único!")
    print("="*60)

if __name__ == "__main__":
    import argparse
    
    parser = argparse.ArgumentParser(description="Configurar mapeo personalizado de VESCs")
    parser.add_argument("--validate", action="store_true", help="Solo validar nombres")
    parser.add_argument("--instructions", action="store_true", help="Mostrar instrucciones VESC Tool")
    
    args = parser.parse_args()
    
    if args.validate:
        validate_config_names()
    elif args.instructions:
        show_vesc_tool_instructions()
    else:
        validate_config_names()
        apply_custom_mapping()
        show_vesc_tool_instructions()
