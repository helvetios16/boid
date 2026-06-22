// Bandada de boids: contiene la poblacion y aplica las reglas de actualizacion.
#ifndef FLOCK_H
#define FLOCK_H

#include <vector>

#include "boid.h"
#include "config.h"

class Flock {
public:
    explicit Flock(const Config& cfg);

    // Avanza la simulacion un paso de tiempo dt (segundos).
    void update(float dt, const Config& cfg);

    // (Re)genera la poblacion con n boids aleatorios.
    void repoblar(int n, const Config& cfg);

    const std::vector<Boid>& boids() const { return boids_; }

private:
    std::vector<Boid> boids_;

    // Mantiene la rapidez dentro de [minSpeed, maxSpeed].
    void limitarVelocidad(Boid& b, const Config& cfg) const;

    // Aplica rebote o envoltura toroidal segun la configuracion.
    void aplicarBordes(Boid& b, const Config& cfg) const;
};

#endif // FLOCK_H
