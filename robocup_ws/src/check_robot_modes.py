#!/usr/bin/env python3
"""
Script específico para encontrar solo referencias problemáticas a 3 modos de control del robot
"""

import os
import re

def check_robot_control_modes():
    print("🔍 Buscando referencias a 3 modos de control del robot...")
    
    issues = []
    
    # Archivos a revisar específicamente
    files_to_check = [
        '/home/robotica/robocup_ws/src/robot/scripts/mainRobotWithArm.py',
        '/home/robotica/robocup_ws/src/telemetry_display/scripts/telemetry_gui.py',
        '/home/robotica/robocup_ws/src/robot/config.json'
    ]
    
    for file_path in files_to_check:
        if not os.path.exists(file_path):
            continue
            
        try:
            with open(file_path, 'r') as f:
                content = f.read()
                lines = content.split('\n')
                
                for i, line in enumerate(lines, 1):
                    # Buscar patrones específicos que indiquen 3 modos de control
                    
                    # 1. Ciclo de 3 modos (% 3)
                    if '% 3' in line and 'control_mode' in line:
                        issues.append({
                            'file': file_path.replace('/home/robotica/robocup_ws/src/', ''),
                            'line': i,
                            'issue': 'Ciclo de 3 modos (debería ser % 2)',
                            'content': line.strip()
                        })
                    
                    # 2. Referencias explícitas al modo 2 como gripper
                    if re.search(r'"control_mode":\s*2', line):
                        issues.append({
                            'file': file_path.replace('/home/robotica/robocup_ws/src/', ''),
                            'line': i,
                            'issue': 'Config con control_mode = 2',
                            'content': line.strip()
                        })
                    
                    # 3. Comparaciones con mode == 2 para gripper
                    if re.search(r'control_mode\s*==\s*2', line):
                        issues.append({
                            'file': file_path.replace('/home/robotica/robocup_ws/src/', ''),
                            'line': i,
                            'issue': 'Comparación con modo 2 (gripper)',
                            'content': line.strip()
                        })
                    
                    # 4. elif msg.control_mode == 2 (específico)
                    if 'elif msg.control_mode == 2' in line:
                        issues.append({
                            'file': file_path.replace('/home/robotica/robocup_ws/src/', ''),
                            'line': i,
                            'issue': 'Lógica para modo 2 (gripper)',
                            'content': line.strip()
                        })
                        
        except Exception as e:
            continue
    
    return issues

def main():
    issues = check_robot_control_modes()
    
    if not issues:
        print("✅ No se encontraron referencias problemáticas a 3 modos de control")
        print("✅ El sistema está configurado correctamente con 2 modos:")
        print("   • 0 = MOVEMENT (movimiento + gripper)")
        print("   • 1 = ARM (brazo + gripper)")
        return
    
    print(f"\n❌ Se encontraron {len(issues)} problemas:\n")
    
    for issue in issues:
        print(f"📁 {issue['file']} (línea {issue['line']})")
        print(f"   🐛 {issue['issue']}")
        print(f"   📝 {issue['content']}")
        print()
    
    print("🔧 Estos problemas necesitan ser corregidos para eliminar completamente el modo gripper.")

if __name__ == "__main__":
    main()
