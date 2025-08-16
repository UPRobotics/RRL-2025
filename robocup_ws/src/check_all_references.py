#!/usr/bin/env python3
"""
Script para encontrar todas las referencias al modo gripper o 3 modos en el proyecto
"""

import os
import re
import json

def search_files():
    print("🔍 Buscando referencias a modo gripper o 3 modos...")
    
    problematic_patterns = [
        (r'% 3|\%3', "Módulo 3 (debería ser % 2)"),
        (r'control_mode.*2', "Referencias al modo 2 (gripper)"),
        (r'mode.*2', "Referencias a modo 2"),
        (r'gripper|GRIPPER|Gripper', "Referencias a gripper en strings"),
        (r'\(.*0.*1.*2.*\)', "Tuplas/listas con 3 modos"),
        (r'"control_mode":\s*2', "JSON con control_mode = 2"),
    ]
    
    exclude_files = [
        'check_all_references.py',
        'check_config.py', 
        'test_gripper_buttons.py',
        'GRIPPER_CHANGES_SUMMARY.md'
    ]
    
    findings = []
    
    # Buscar en archivos Python
    for root, dirs, files in os.walk('/home/robotica/robocup_ws/src'):
        for file in files:
            if file.endswith(('.py', '.json')) and file not in exclude_files:
                file_path = os.path.join(root, file)
                try:
                    with open(file_path, 'r', encoding='utf-8') as f:
                        content = f.read()
                        lines = content.split('\n')
                        
                        for i, line in enumerate(lines, 1):
                            for pattern, description in problematic_patterns:
                                if re.search(pattern, line, re.IGNORECASE):
                                    # Filtrar falsos positivos
                                    if 'VESC' in line or 'byte' in line or 'anchor' in line:
                                        continue
                                    if 'magnetometer' in line or 'vector' in line:
                                        continue
                                    if 'thermal' in line or 'camera' in line:
                                        continue
                                    if 'depthai' in line or 'modelo' in line:
                                        continue
                                    
                                    findings.append({
                                        'file': file_path,
                                        'line': i,
                                        'content': line.strip(),
                                        'pattern': description
                                    })
                except Exception as e:
                    continue
    
    return findings

def main():
    findings = search_files()
    
    if not findings:
        print("✅ No se encontraron referencias problemáticas al modo gripper")
        return
    
    print(f"\n⚠️  Se encontraron {len(findings)} referencias problemáticas:\n")
    
    current_file = None
    for finding in findings:
        if finding['file'] != current_file:
            current_file = finding['file']
            rel_path = current_file.replace('/home/robotica/robocup_ws/src/', '')
            print(f"\n📁 {rel_path}")
        
        print(f"   Línea {finding['line']:3d}: {finding['content']}")
        print(f"             → {finding['pattern']}")
    
    print(f"\n🎯 Resumen:")
    pattern_count = {}
    for finding in findings:
        pattern = finding['pattern']
        pattern_count[pattern] = pattern_count.get(pattern, 0) + 1
    
    for pattern, count in pattern_count.items():
        print(f"   {pattern}: {count} ocurrencias")

if __name__ == "__main__":
    main()
