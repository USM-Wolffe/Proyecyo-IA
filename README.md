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
- Despegue desde una celda distinta a su base.

Se minimiza la suma `urgencia acumulada + penalizaciones`.

## Solución inicial aleatoria

`BuildRandomInitialSolution(inst, max_drones, T, seed)`:

1. Activa `min(max_drones, N_BASES)` drones y fija el tick 0 en la base correspondiente.
2. Para cada tick posterior selecciona aleatoriamente una celda válida del vecindario (8 direcciones + permanecer), evitando salir de la grilla o pisar obstáculos.
3. La semilla se genera a partir de la hora (`main.cpp`) para obtener rutas distintas en cada ejecución. Si se requiere reproducibilidad, basta con fijar la semilla manualmente.

La metaheurística parte de rutas aleatorias factibles (o cercanas a la factibilidad) tal como solicita el enunciado, sin introducir heurísticas extra.

## Hill Climbing (Mejor Mejora)

`HillClimbingBestImprovement(inst, initial, K)` realiza:

1. Para cada iteración y para cada tick de cada dron, prueba mover la posición a todos los vecinos válidos.
2. Tras el cambio en el tick `t`, ajusta el resto de la ruta siguiendo de manera determinista la trayectoria original (pasos de una celda por tick) para mantener adyacencia.
3. Evalúa cada vecino y adopta el que más reduce la función objetivo (best improvement). Si en una iteración no hay mejora, el algoritmo termina.

No se aplican heurísticas adicionales ni reinicios aleatorios: se busca mantener la implementación simple y alineada con la consigna de “HC + mejor mejora”.

## Resultados de referencia

Sobre la instancia `data/sample_instance.txt` con `max_drones=5`, `K=1000`, `T=50`:

```
Urgencia acumulada ≈ 6.0e3
Ventana T: 50
Drones utilizados: 2
Tiempo: ~0.2 s
```

Las rutas listan la secuencia completa de coordenadas para cada dron, partiendo desde su base.

