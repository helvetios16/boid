// Estructura de un agente autonomo (Boid).
#ifndef BOID_H
#define BOID_H

#include "vec2.h"

struct Boid {
    Vec2 position;   // posicion en coordenadas de mundo
    Vec2 velocity;   // velocidad (magnitud + sentido del movimiento)

    // La direccion es la velocidad normalizada; se usa para orientar el dibujo.
    Vec2 direction() const { return velocity.normalized(); }
};

#endif // BOID_H
