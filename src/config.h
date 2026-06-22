// Parametros ajustables de la simulacion (en tiempo real en la Fase 4).
#ifndef CONFIG_H
#define CONFIG_H

enum class EdgeMode { Toroidal, Bounce };

struct Config {
    // Mundo
    float worldW = 1000.0f;
    float worldH = 700.0f;

    // Poblacion
    int numBoids = 80;          // >= 50

    // Vecindad
    float neighborRadius   = 70.0f;   // radio para alineamiento y cohesion
    float separationRadius = 28.0f;   // radio (menor) para separacion

    // Pesos de las reglas (Fase 3)
    float wSeparation = 1.6f;
    float wAlignment  = 1.0f;
    float wCohesion   = 1.0f;

    // Limites de velocidad (Fase 2)
    float minSpeed = 60.0f;
    float maxSpeed = 200.0f;
    float maxForce = 260.0f;          // tope de aceleracion por segundo

    // Comportamiento en bordes (Fase 2)
    EdgeMode edgeMode = EdgeMode::Toroidal;
};

#endif // CONFIG_H
