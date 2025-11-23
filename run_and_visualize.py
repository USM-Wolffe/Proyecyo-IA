#!/usr/bin/env python3
"""
Script auxiliar que ejecuta PSP-UAV y visualiza automáticamente los resultados
"""

import subprocess
import sys
import os
import tempfile
from visualize import Instance, Solution, Visualizer


def main():
    if len(sys.argv) < 5:
        print("Uso: python run_and_visualize.py <instancia> <max_drones> <K_iteraciones> <T_horizonte> [--animate] [--save FILE]")
        sys.exit(1)
    
    instance_path = sys.argv[1]
    max_drones = sys.argv[2]
    iterations = sys.argv[3]
    horizon_T = sys.argv[4]
    
    animate = '--animate' in sys.argv
    save_idx = None
    if '--save' in sys.argv:
        save_idx = sys.argv.index('--save')
        if save_idx + 1 < len(sys.argv):
            save_file = sys.argv[save_idx + 1]
        else:
            print("Error: --save requiere un nombre de archivo")
            sys.exit(1)
    else:
        save_file = None
    
    # Ejecutar PSP-UAV
    exe_name = 'PSP-UAV.exe' if os.name == 'nt' else './PSP-UAV'
    if not os.path.exists(exe_name):
        print(f"Error: No se encontró {exe_name}")
        print("Asegúrate de compilar el proyecto primero con 'make' o 'g++'")
        sys.exit(1)
    
    print("Ejecutando PSP-UAV...")
    try:
        result = subprocess.run(
            [exe_name, instance_path, max_drones, iterations, horizon_T],
            capture_output=True,
            text=True,
            check=True
        )
        output = result.stdout
        print(output)
    except subprocess.CalledProcessError as e:
        print(f"Error al ejecutar PSP-UAV: {e}")
        print(f"Salida de error: {e.stderr}")
        sys.exit(1)
    
    # Cargar instancia
    print("\nCargando instancia...")
    inst = Instance(instance_path)
    
    # Parsear solución
    print("Parseando solución...")
    sol = Solution.parse_from_output(output)
    
    print(f"\nDrones en solución: {len(sol.drones)}")
    for drone_id, route in sol.drones.items():
        print(f"  D{drone_id}: {len(route)} ticks")
    
    # Visualizar
    viz = Visualizer(inst, sol)
    
    if animate or save_file:
        viz.animate(output_file=save_file, interval=200)
    else:
        viz.plot_static()


if __name__ == '__main__':
    main()

