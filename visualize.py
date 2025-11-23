#!/usr/bin/env python3
"""
Script de visualización y animación para PSP-UAV
Visualiza soluciones iniciales, mejoras del algoritmo y resultados finales.
"""

import re
import sys
import argparse
from typing import List, Tuple, Dict, Optional
import matplotlib.pyplot as plt
import matplotlib.animation as animation
from matplotlib.patches import Rectangle, Circle
import numpy as np


class Instance:
    """Representa una instancia del problema PSP-UAV"""
    
    def __init__(self, filename: str):
        self.rows = 0
        self.cols = 0
        self.obstacles: List[Tuple[int, int]] = []
        self.urgencies: Dict[Tuple[int, int], float] = {}
        self.bases: List[Tuple[int, int, int]] = []  # (id, row, col)
        self.grid = None
        self._load(filename)
    
    def _load(self, filename: str):
        """Carga la instancia desde un archivo"""
        with open(filename, 'r') as f:
            lines = [line.strip() for line in f if line.strip()]
        
        i = 0
        # GRID_ROWS
        assert lines[i].startswith('GRID_ROWS')
        self.rows = int(lines[i].split()[1])
        i += 1
        
        # GRID_COLS
        assert lines[i].startswith('GRID_COLS')
        self.cols = int(lines[i].split()[1])
        i += 1
        
        # N_OBSTACLES
        assert lines[i].startswith('N_OBSTACLES')
        n_obstacles = int(lines[i].split()[1])
        i += 1
        
        for _ in range(n_obstacles):
            parts = lines[i].split()
            self.obstacles.append((int(parts[0]), int(parts[1])))
            i += 1
        
        # N_URGENCIES
        assert lines[i].startswith('N_URGENCIES')
        n_urgencies = int(lines[i].split()[1])
        i += 1
        
        for _ in range(n_urgencies):
            parts = lines[i].split()
            row, col, weight = int(parts[0]), int(parts[1]), float(parts[2])
            self.urgencies[(row, col)] = weight
            i += 1
        
        # N_BASES
        assert lines[i].startswith('N_BASES')
        n_bases = int(lines[i].split()[1])
        i += 1
        
        for _ in range(n_bases):
            parts = lines[i].split()
            base_id, row, col = int(parts[0]), int(parts[1]), int(parts[2])
            self.bases.append((base_id, row, col))
            i += 1
        
        # Crear grid para visualización
        self.grid = np.zeros((self.rows, self.cols))
        for (r, c) in self.obstacles:
            self.grid[r, c] = -1  # Obstáculo
        for (r, c), weight in self.urgencies.items():
            self.grid[r, c] = weight  # Urgencia
        for (_, r, c) in self.bases:
            if self.grid[r, c] == 0:
                self.grid[r, c] = -2  # Base (si no tiene urgencia)
    
    def is_obstacle(self, row: int, col: int) -> bool:
        return (row, col) in self.obstacles
    
    def get_urgency(self, row: int, col: int) -> float:
        return self.urgencies.get((row, col), 0.0)


class Solution:
    """Representa una solución con rutas de drones"""
    
    def __init__(self):
        self.drones: Dict[int, List[Tuple[int, int]]] = {}  # drone_id -> [(row, col), ...]
        self.base_ids: Dict[int, int] = {}  # drone_id -> base_id
    
    @staticmethod
    def parse_from_output(output_text: str) -> 'Solution':
        """Parsea una solución desde la salida del programa C++"""
        sol = Solution()
        
        # Buscar la sección "Rutas:" (flexible con encoding)
        routes_start = -1
        for pattern in ["Rutas:", "Rutas", "rutas:", "rutas"]:
            routes_start = output_text.find(pattern)
            if routes_start != -1:
                break
        
        if routes_start == -1:
            # Buscar patrón de dron directamente
            routes_text = output_text
        else:
            routes_text = output_text[routes_start:]
        
        # Patrón: D0: B0 -> (0,0) - (1,1) - ...
        # Buscar líneas que empiecen con D\d+:
        lines = routes_text.split('\n')
        for line in lines:
            line = line.strip()
            if not line or not line.startswith('D'):
                continue
            
            # Patrón: D0: B0 -> (0,0) - (1,1) - ...
            match = re.match(r'D(\d+):\s+B(\d+)\s+->\s+(.+)', line)
            if match:
                drone_id = int(match.group(1))
                base_id = int(match.group(2))
                coords_str = match.group(3).strip()
                
                # Parsear coordenadas: (row,col)
                coord_pattern = r'\((\d+),(\d+)\)'
                coords = re.findall(coord_pattern, coords_str)
                route = [(int(r), int(c)) for r, c in coords]
                
                if route:  # Solo agregar si hay coordenadas
                    sol.drones[drone_id] = route
                    sol.base_ids[drone_id] = base_id
        
        if not sol.drones:
            raise ValueError("No se encontraron rutas de drones en la salida")
        
        return sol
    
    @staticmethod
    def parse_from_file(filename: str) -> 'Solution':
        """Parsea una solución desde un archivo de texto con la salida del programa"""
        # Intentar diferentes encodings
        encodings = ['utf-8', 'utf-16', 'utf-16-le', 'latin-1', 'cp1252']
        content = None
        for enc in encodings:
            try:
                with open(filename, 'r', encoding=enc) as f:
                    content = f.read()
                # Verificar que tiene contenido válido
                if 'D0:' in content or 'D1:' in content or 'Rutas' in content:
                    break
            except (UnicodeDecodeError, UnicodeError):
                continue
        
        if content is None:
            # Último intento: leer como binario y decodificar
            with open(filename, 'rb') as f:
                raw = f.read()
            # Detectar BOM UTF-16
            if raw.startswith(b'\xff\xfe') or raw.startswith(b'\xfe\xff'):
                content = raw.decode('utf-16', errors='ignore')
            else:
                content = raw.decode('utf-8', errors='ignore')
        
        return Solution.parse_from_output(content)


class Visualizer:
    """Visualizador y animador de soluciones PSP-UAV"""
    
    def __init__(self, instance: Instance, solution: Solution):
        self.instance = instance
        self.solution = solution
        self.fig = None
        self.ax = None
        self.drone_artists = []
        self.max_tick = max((len(route) for route in solution.drones.values()), default=0)
        self.urgency_history = []  # Guardar urgencia en cada tick
    
    def _calculate_urgency_at_tick(self, tick: int) -> Dict[Tuple[int, int], float]:
        """Calcula la urgencia acumulada de todas las celdas en un tick específico"""
        # Inicializar urgencia para TODAS las celdas (excepto obstáculos)
        # Si una celda no tiene peso especificado, usar peso mínimo de 1.0
        current_urgency = {}
        for r in range(self.instance.rows):
            for c in range(self.instance.cols):
                if self.instance.is_obstacle(r, c):
                    continue
                # Obtener peso inicial (1.0 si no está especificado)
                weight = self.instance.urgencies.get((r, c), 1.0)
                current_urgency[(r, c)] = 0.0
        
        # Para cada tick desde 0 hasta el tick actual
        for t in range(tick + 1):
            # Acumular urgencia: cada celda aumenta su urgencia según su peso
            for (r, c) in current_urgency.keys():
                weight = self.instance.urgencies.get((r, c), 1.0)
                current_urgency[(r, c)] += weight
            
            # Resetear urgencia de celdas visitadas por drones en este tick
            for drone_id, route in self.solution.drones.items():
                if t < len(route):
                    visited_cell = route[t]
                    if visited_cell in current_urgency:
                        current_urgency[visited_cell] = 0.0
        
        return current_urgency
    
    def _setup_plot(self):
        """Configura el plot base con la grilla"""
        self.fig, self.ax = plt.subplots(figsize=(12, 10))
        self.ax.set_xlim(-0.5, self.instance.cols - 0.5)
        self.ax.set_ylim(self.instance.rows - 0.5, -0.5)  # (0,0) en esquina superior izquierda
        self.ax.set_aspect('equal')
        self.ax.set_title('PSP-UAV Visualization', fontsize=14, fontweight='bold')
        self.ax.set_xlabel('Columna')
        self.ax.set_ylabel('Fila')
        self.ax.grid(True, alpha=0.3)
        self.ax.invert_yaxis()  # Para que (0,0) esté arriba-izquierda
        
        # Dibujar grilla base (solo obstáculos y bases, urgencias se dibujan dinámicamente)
        for r in range(self.instance.rows):
            for c in range(self.instance.cols):
                # Obstáculos (negro)
                if self.instance.is_obstacle(r, c):
                    rect = Rectangle((c - 0.5, r - 0.5), 1, 1, 
                                   facecolor='black', edgecolor='gray', linewidth=0.5)
                    self.ax.add_patch(rect)
                # Bases (azul claro) - solo si no es obstáculo
                elif any(b[1] == r and b[2] == c for b in self.instance.bases):
                    rect = Rectangle((c - 0.5, r - 0.5), 1, 1,
                                   facecolor='lightblue', edgecolor='blue', linewidth=2)
                    self.ax.add_patch(rect)
                    base_id = next(b[0] for b in self.instance.bases if b[1] == r and b[2] == c)
                    self.ax.text(c, r, f'B{base_id}', ha='center', va='center',
                               fontsize=10, fontweight='bold', zorder=12)
    
    def animate(self, output_file: Optional[str] = None, interval: int = 200):
        """Anima la solución"""
        self._setup_plot()
        
        # Colores para cada dron
        colors = plt.cm.tab10(np.linspace(0, 1, len(self.solution.drones)))
        color_map = {drone_id: colors[i] for i, drone_id in enumerate(self.solution.drones.keys())}
        
        # Inicializar artistas de drones
        self.drone_artists = {}
        for drone_id, route in self.solution.drones.items():
            if not route:
                continue
            # Círculo para la posición actual
            circle = Circle((route[0][1], route[0][0]), 0.3,
                          color=color_map[drone_id], zorder=10, alpha=0.8)
            self.ax.add_patch(circle)
            # Texto con ID del dron
            text = self.ax.text(route[0][1], route[0][0], f'D{drone_id}',
                              ha='center', va='center', fontsize=8, fontweight='bold',
                              color='white', zorder=11)
            # Línea de trayectoria
            line, = self.ax.plot([], [], color=color_map[drone_id], 
                               linewidth=2, alpha=0.5, zorder=5)
            self.drone_artists[drone_id] = {'circle': circle, 'text': text, 'line': line}
        
        # Crear artistas para urgencias dinámicas (TODAS las celdas, excepto obstáculos y bases)
        urgency_artists = {}
        for r in range(self.instance.rows):
            for c in range(self.instance.cols):
                if self.instance.is_obstacle(r, c):
                    continue
                # Saltar bases (ya se dibujan en _setup_plot)
                if any(b[1] == r and b[2] == c for b in self.instance.bases):
                    continue
                # Rectángulo para mostrar urgencia
                rect = Rectangle((c - 0.5, r - 0.5), 1, 1,
                               facecolor='white', edgecolor='gray', linewidth=0.5,
                               alpha=0.0, zorder=1)
                self.ax.add_patch(rect)
                # Texto para mostrar valor de urgencia
                text = self.ax.text(c, r, '', ha='center', va='center',
                                  fontsize=6, fontweight='bold', zorder=2)
                urgency_artists[(r, c)] = {'rect': rect, 'text': text}
        
        # Texto de información
        info_text = self.ax.text(0.02, 0.98, '', transform=self.ax.transAxes,
                                fontsize=10, verticalalignment='top',
                                bbox=dict(boxstyle='round', facecolor='wheat', alpha=0.8))
        
        def update(frame):
            current_tick = min(frame, self.max_tick - 1)
            info_text.set_text(f'Tick: {current_tick}/{self.max_tick - 1}')
            
            # Calcular urgencia actual
            current_urgency = self._calculate_urgency_at_tick(current_tick)
            
            # Actualizar visualización de urgencias para TODAS las celdas
            max_urgency = max(current_urgency.values()) if current_urgency else 1.0
            for (r, c), urgency in current_urgency.items():
                if (r, c) not in urgency_artists:
                    continue
                artist = urgency_artists[(r, c)]
                
                # Calcular color según urgencia (normalizado)
                if max_urgency > 0:
                    intensity = min(urgency / max(max_urgency, 10.0), 1.0)
                else:
                    intensity = 0.0
                
                # Color rojo con intensidad variable (mostrar todas las celdas)
                color = plt.cm.Reds(0.1 + 0.9 * intensity)
                artist['rect'].set_facecolor(color)
                # Mostrar todas las celdas, con alpha proporcional a la urgencia
                artist['rect'].set_alpha(0.1 + 0.6 * min(intensity, 1.0))
                
                # Actualizar texto (mostrar si la urgencia es significativa)
                if urgency > 0.5:
                    artist['text'].set_text(f'{urgency:.1f}')
                    artist['text'].set_color('white' if intensity > 0.5 else 'black')
                else:
                    artist['text'].set_text('')
            
            # Actualizar drones
            for drone_id, route in self.solution.drones.items():
                if current_tick >= len(route):
                    continue
                
                artist = self.drone_artists[drone_id]
                row, col = route[current_tick]
                
                # Actualizar posición del círculo
                artist['circle'].center = (col, row)
                artist['text'].set_position((col, row))
                
                # Actualizar línea de trayectoria
                if current_tick > 0:
                    path_cols = [route[i][1] for i in range(current_tick + 1)]
                    path_rows = [route[i][0] for i in range(current_tick + 1)]
                    artist['line'].set_data(path_cols, path_rows)
            
            # Retornar todos los artistas para actualización
            all_artists = list(self.drone_artists.values())
            all_artists.extend(urgency_artists.values())
            all_artists.append(info_text)
            return all_artists
        
        anim = animation.FuncAnimation(self.fig, update, frames=self.max_tick,
                                     interval=interval, blit=False, repeat=True)
        
        if output_file:
            print(f"Guardando animación en {output_file}...")
            anim.save(output_file, writer='pillow', fps=5)
            print("Animación guardada.")
        else:
            plt.show()
        
        return anim
    
    def plot_static(self, tick: Optional[int] = None):
        """Muestra una visualización estática en un tick específico"""
        self._setup_plot()
        
        if tick is None:
            tick = self.max_tick - 1
        
        tick = min(tick, self.max_tick - 1)
        
        # Calcular urgencia en este tick
        current_urgency = self._calculate_urgency_at_tick(tick)
        max_urgency = max(current_urgency.values()) if current_urgency else 1.0
        
        # Dibujar urgencias dinámicas para TODAS las celdas
        for (r, c), urgency in current_urgency.items():
            if self.instance.is_obstacle(r, c):
                continue
            # Saltar bases (ya se dibujan en _setup_plot)
            if any(b[1] == r and b[2] == c for b in self.instance.bases):
                continue
            
            # Calcular color según urgencia
            if max_urgency > 0:
                intensity = min(urgency / max(max_urgency, 10.0), 1.0)
            else:
                intensity = 0.0
            
            # Dibujar todas las celdas (aunque la urgencia sea baja)
            color = plt.cm.Reds(0.1 + 0.9 * intensity)
            rect = Rectangle((c - 0.5, r - 0.5), 1, 1,
                           facecolor=color, edgecolor='gray', linewidth=0.5,
                           alpha=0.6 if urgency > 0 else 0.1, zorder=1)
            self.ax.add_patch(rect)
            # Texto con valor de urgencia (solo si es significativa)
            if urgency > 0.5:
                text_color = 'white' if intensity > 0.5 else 'black'
                self.ax.text(c, r, f'{urgency:.1f}', ha='center', va='center',
                           fontsize=6, fontweight='bold', color=text_color, zorder=2)
        
        # Colores para cada dron
        colors = plt.cm.tab10(np.linspace(0, 1, len(self.solution.drones)))
        color_map = {drone_id: colors[i] for i, drone_id in enumerate(self.solution.drones.keys())}
        
        # Dibujar rutas completas (líneas)
        for drone_id, route in self.solution.drones.items():
            if len(route) < 2:
                continue
            cols = [r[1] for r in route[:tick + 1]]
            rows = [r[0] for r in route[:tick + 1]]
            self.ax.plot(cols, rows, color=color_map[drone_id], linewidth=2,
                        alpha=0.6, label=f'Dron {drone_id}', zorder=5)
        
        # Dibujar posiciones actuales
        for drone_id, route in self.solution.drones.items():
            if tick >= len(route):
                continue
            row, col = route[tick]
            circle = Circle((col, row), 0.35, facecolor=color_map[drone_id],
                          zorder=10, alpha=0.9, edgecolor='black', linewidth=1.5)
            self.ax.add_patch(circle)
            self.ax.text(col, row, f'D{drone_id}', ha='center', va='center',
                        fontsize=9, fontweight='bold', color='white', zorder=11)
        
        self.ax.legend(loc='upper right')
        self.ax.set_title(f'PSP-UAV Visualization - Tick {tick}/{self.max_tick - 1}')
        plt.tight_layout()
        plt.show()


def main():
    parser = argparse.ArgumentParser(
        description='Visualiza y anima soluciones PSP-UAV',
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="""
Ejemplos:
  # Visualizar desde archivo de salida
  python visualize.py instance.txt output.txt

  # Animar solución
  python visualize.py instance.txt output.txt --animate

  # Guardar animación como GIF
  python visualize.py instance.txt output.txt --animate --save animation.gif

  # Visualización estática en tick específico
  python visualize.py instance.txt output.txt --tick 25
        """
    )
    parser.add_argument('instance', help='Archivo de instancia (.txt)')
    parser.add_argument('solution', help='Archivo con salida del programa o salida estándar')
    parser.add_argument('--animate', action='store_true',
                      help='Mostrar animación en lugar de visualización estática')
    parser.add_argument('--save', type=str, metavar='FILE',
                      help='Guardar animación en archivo (GIF)')
    parser.add_argument('--tick', type=int, metavar='N',
                      help='Mostrar visualización estática en tick N')
    parser.add_argument('--interval', type=int, default=200,
                      help='Intervalo entre frames en ms (default: 200)')
    
    args = parser.parse_args()
    
    # Cargar instancia
    print(f"Cargando instancia desde {args.instance}...")
    inst = Instance(args.instance)
    print(f"Grilla: {inst.rows}x{inst.cols}, Obstáculos: {len(inst.obstacles)}, "
          f"Urgencias: {len(inst.urgencies)}, Bases: {len(inst.bases)}")
    
    # Cargar solución
    print(f"Cargando solución desde {args.solution}...")
    try:
        sol = Solution.parse_from_file(args.solution)
    except FileNotFoundError:
        # Intentar parsear como texto directo
        sol = Solution.parse_from_output(args.solution)
    
    print(f"Drones en solución: {len(sol.drones)}")
    for drone_id, route in sol.drones.items():
        print(f"  D{drone_id}: {len(route)} ticks")
    
    # Visualizar
    viz = Visualizer(inst, sol)
    
    if args.animate or args.save:
        viz.animate(output_file=args.save, interval=args.interval)
    else:
        viz.plot_static(tick=args.tick)


if __name__ == '__main__':
    main()

