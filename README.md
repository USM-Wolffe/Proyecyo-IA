# Proyecto PSP-UAV 2025-2

Implementación en C++ del _Persistent Surveillance Problem with UAVs_ (PSP-UAV) para el avance parcial de la asignatura de IA.

## Estructura del repositorio

- `src/`: código fuente (`main.cpp`, `instance.cpp`, `solution.cpp`).
- `include/`: cabeceras con estructuras de datos y declaraciones.
- `data/`: instancias de prueba en formato `.txt`.
- `docs/`: notas y resúmenes para la presentación.
- `Makefile`: reglas de compilación (`make`, `make clean`).

## Compilación y ejecución

```bash
make
./PSP-UAV <ruta_instancia> <max_drones> <iteraciones_K> <T>
```

Ejemplo:

```bash
./PSP-UAV data/sample_instance.txt 5 1000 50
```

Salida esperada:

1. Urgencia acumulada en la ventana `T`.
2. Ventana de operación `T`.
3. Cantidad de drones utilizados.
4. Tiempo de ejecución del programa.
5. Rutas (coordenadas por tick) de cada dron.

## Formato de las instancias

El parser admite archivos `.txt` con el formato especificado por la cátedra:

```
GRID_ROWS m
GRID_COLS n
N_OBSTACLES o
<fila columna> × o
N_URGENCIES u
<fila columna urgencia> × u
N_BASES b
<id fila columna> × b
```

El origen `(0,0)` se ubica en la esquina superior izquierda.

## Representación interna

- **Grilla (`Instance`)**: matriz `rows × cols` con el tipo de celda (`libre`, `obstáculo`, `base`) y urgencias iniciales. Además mantiene un `unordered_map<Coord, double>` para acceder rápido a las celdas con urgencia positiva.
- **Drones (`DroneRoute`)**: cada dron posee `drone_id`, `base_id`, bandera `active` y un vector `timeline` de largo `T+1` con la posición en cada tick.
- **Solución (`Solution`)**: agrupa los drones activos y los pesos de penalización. Expone métodos para inicializar, evaluar e imprimir rutas.

## Función objetivo

`Evaluate()` acumula la urgencia de todas las celdas en cada tick y añade penalizaciones si se viola alguna restricción:

- Obstáculos sobrevolados.
- Movimientos no adyacentes (distancia de Chebyshev > 1).
- Colisiones entre drones en el mismo tick.
- Drones que no parten de su base asignada.

**Nota:** Las bases tienen urgencia 0 por estándar. Los drones siempre parten de sus bases asignadas, y múltiples drones pueden despegar de la misma base.

Se minimiza la suma `urgencia acumulada + penalizaciones`.

## Solución inicial aleatoria

`BuildRandomInitialSolution(inst, max_drones, T, seed)`:

1. Activa exactamente `max_drones` drones (múltiples drones pueden compartir la misma base).
2. Cada dron parte de su base asignada (asignación circular: `base_id = drone_id % N_BASES`).
3. Para cada tick posterior selecciona aleatoriamente una celda válida del vecindario (8 direcciones + permanecer), evitando salir de la grilla o pisar obstáculos.
4. La semilla se genera a partir de la hora (`main.cpp`) para obtener rutas distintas en cada ejecución. Si se requiere reproducibilidad, basta con fijar la semilla manualmente.

**Nota:** Los drones siempre parten de sus bases asignadas, pero múltiples drones pueden despegar de la misma base.

La metaheurística parte de rutas aleatorias factibles (o cercanas a la factibilidad) tal como solicita el enunciado, sin introducir heurísticas extra.

## Hill Climbing (Mejor Mejora)

`HillClimbingBestImprovement(inst, initial, K)` implementa una búsqueda local con **mejor mejora** que explora múltiples tipos de movimientos para generar vecinos:

### Movimientos implementados:

1. **Cambio de posición en un tick** (movimiento base):
   - Modifica la posición de un dron en un tick específico a un vecino válido.
   - Ajusta el sufijo de la ruta para mantener adyacencia.

2. **Intercambio de segmentos entre drones** (Swap Segment):
   - Intercambia bloques continuos de ticks entre dos drones diferentes.
   - Reconstruye las transiciones para mantener adyacencia en los puntos de corte.
   - Útil para diversificar la cobertura entre drones.

3. **Reversión de segmento** (Reverse Segment):
   - Invierte el orden de un segmento de la ruta de un dron.
   - Permite explorar patrones de ida y vuelta.
   - Mantiene adyacencia reconstruyendo las conexiones.

4. **Inserción de visita urgente** (Insert Urgent Visit):
   - Fuerza que un dron visite una celda con alta urgencia en un tick específico.
   - Reconstruye la ruta para llegar a la celda y continuar desde ahí.
   - Enfocado en reducir la urgencia acumulada de las celdas más críticas.

### Proceso de búsqueda:

- En cada iteración, se evalúan **todos los vecinos** generados por los cuatro tipos de movimientos.
- Se adopta el vecino que más reduce la función objetivo (best improvement).
- Si en una iteración no hay mejora, el algoritmo termina (óptimo local alcanzado).

Todos los movimientos garantizan que las rutas mantengan adyacencia (distancia de Chebyshev ≤ 1 entre ticks consecutivos).

## Resultados de referencia

Sobre la instancia `data/sample_instance.txt` con `max_drones=5`, `K=1000`, `T=50`:

```
Urgencia acumulada ≈ 6.0e3
Ventana T: 50
Drones utilizados: 2
Tiempo: ~0.2 s
```

Las rutas listan la secuencia completa de coordenadas para cada dron, partiendo desde su base.

## Visualización

El proyecto incluye scripts en Python para visualizar y animar las soluciones.

### Instalación de dependencias

```bash
pip install -r requirements.txt
```

### Uso

#### Opción 1: Ejecutar y visualizar automáticamente

```bash
python run_and_visualize.py data/sample_instance.txt 3 500 50
```

Para animar:
```bash
python run_and_visualize.py data/sample_instance.txt 3 500 50 --animate
```

Para guardar animación como GIF:
```bash
python run_and_visualize.py data/sample_instance.txt 3 500 50 --animate --save animation.gif
```

#### Opción 2: Ejecutar manualmente y visualizar después

1. Ejecutar el programa y guardar la salida:
```bash
./PSP-UAV data/sample_instance.txt 3 500 50 > output.txt
```

2. Visualizar:
```bash
# Visualización estática
python visualize.py data/sample_instance.txt output.txt

# Animación
python visualize.py data/sample_instance.txt output.txt --animate

# Guardar animación
python visualize.py data/sample_instance.txt output.txt --animate --save animation.gif

# Visualización en tick específico
python visualize.py data/sample_instance.txt output.txt --tick 25
```

### Características de la visualización

- **Grilla**: Muestra la grilla completa con coordenadas (0,0) en esquina superior izquierda
- **Obstáculos**: Celdas negras
- **Bases**: Celdas azules claras marcadas con "B0", "B1", etc.
- **Urgencias**: Celdas rojas con intensidad proporcional al peso, mostrando el valor numérico
- **Drones**: Círculos de colores con ID, mostrando posición actual y trayectoria completa
- **Animación**: Muestra la evolución temporal de las rutas de los drones

La visualización ayuda a entender cómo los drones exploran el espacio, visitan celdas urgentes y evitan obstáculos.

