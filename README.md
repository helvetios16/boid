# Boids — Comportamiento Colectivo

Simulación del modelo de **Boids** (Craig Reynolds, 1986) en C++ con OpenGL (GLFW).
Cada agente decide su movimiento únicamente a partir de sus vecinos cercanos y, de
reglas locales simples, emerge un comportamiento de bandada.

## Requisitos (macOS)

- `clang++` (C++17)
- GLFW3 (`brew install glfw`)
- OpenGL (framework del sistema)

## Compilar y ejecutar

```sh
make        # compila -> ./boids
make run    # compila y ejecuta
make clean  # limpia el binario
```

## Controles en tiempo real

| Tecla   | Acción                                |
|---------|---------------------------------------|
| `ESC`   | Salir                                 |
| `B`     | Alternar rebote / mundo toroidal      |
| `N` / `M` | Número de boids (− / +)             |
| `Q` / `W` | Distancia de vecindad (− / +)      |
| `A` / `S` | Intensidad de separación (− / +)   |
| `Z` / `X` | Intensidad de alineamiento (− / +) |
| `E` / `R` | Intensidad de cohesión (− / +)     |

Los valores actuales se imprimen por consola al modificarlos.

## Estructura

- `src/vec2.h` — vector 2D y operaciones.
- `src/boid.h` — agente (posición, velocidad, dirección).
- `src/config.h` — parámetros ajustables de la simulación.
- `src/flock.{h,cc}` — población y reglas (separación, alineamiento, cohesión),
  límites de velocidad y comportamiento en bordes.
- `src/main.cc` — ventana, bucle de render y entrada de teclado.

## Reglas implementadas

1. **Separación** — repulsión de vecinos demasiado cercanos.
2. **Alineamiento** — igualar la dirección promedio de los vecinos.
3. **Cohesión** — dirigirse al centro de masa de los vecinos.

Se combinan con pesos ajustables, respetando velocidad mínima/máxima y un tope de
aceleración por paso.
