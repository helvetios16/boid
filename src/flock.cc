#include "flock.h"

#include <cmath>
#include <random>

namespace {
std::mt19937 g_rng{12345u};
float frand(float a, float b) {
    std::uniform_real_distribution<float> d(a, b);
    return d(g_rng);
}
}  // namespace

Flock::Flock(const Config& cfg) { repoblar(cfg.numBoids, cfg); }

void Flock::repoblar(int n, const Config& cfg) {
    boids_.clear();
    boids_.reserve(n);
    for (int i = 0; i < n; ++i) {
        Boid b;
        b.position = {frand(0.0f, cfg.worldW), frand(0.0f, cfg.worldH)};
        float ang  = frand(0.0f, 2.0f * 3.14159265f);
        float spd  = frand(cfg.minSpeed, cfg.maxSpeed);
        b.velocity = {std::cos(ang) * spd, std::sin(ang) * spd};
        boids_.push_back(b);
    }
}

void Flock::limitarVelocidad(Boid& b, const Config& cfg) const {
    float spd = b.velocity.length();
    if (spd < 1e-5f) {
        // Si quedo casi quieto, le damos un empujon en direccion aleatoria.
        b.velocity = {cfg.minSpeed, 0.0f};
        return;
    }
    if (spd > cfg.maxSpeed) b.velocity = b.velocity * (cfg.maxSpeed / spd);
    else if (spd < cfg.minSpeed) b.velocity = b.velocity * (cfg.minSpeed / spd);
}

void Flock::aplicarBordes(Boid& b, const Config& cfg) const {
    if (cfg.edgeMode == EdgeMode::Toroidal) {
        if (b.position.x < 0.0f)        b.position.x += cfg.worldW;
        if (b.position.x >= cfg.worldW) b.position.x -= cfg.worldW;
        if (b.position.y < 0.0f)        b.position.y += cfg.worldH;
        if (b.position.y >= cfg.worldH) b.position.y -= cfg.worldH;
    } else {  // Rebote
        if (b.position.x < 0.0f)       { b.position.x = 0.0f;        b.velocity.x = -b.velocity.x; }
        if (b.position.x > cfg.worldW) { b.position.x = cfg.worldW;  b.velocity.x = -b.velocity.x; }
        if (b.position.y < 0.0f)       { b.position.y = 0.0f;        b.velocity.y = -b.velocity.y; }
        if (b.position.y > cfg.worldH) { b.position.y = cfg.worldH;  b.velocity.y = -b.velocity.y; }
    }
}

Vec2 Flock::limitar(const Vec2& v, float maxMag) {
    float m = v.length();
    if (m > maxMag && m > 1e-6f) return v * (maxMag / m);
    return v;
}

Vec2 Flock::calcularAceleracion(int idx, const Config& cfg) const {
    const Boid& self = boids_[idx];

    Vec2 sepSum;   // suma de repulsiones (separacion)
    Vec2 velSum;   // suma de velocidades de vecinos (alineamiento)
    Vec2 posSum;   // suma de posiciones de vecinos (cohesion)
    int  nNeigh = 0;
    int  nSep   = 0;

    const float r2    = cfg.neighborRadius * cfg.neighborRadius;
    const float rSep2 = cfg.separationRadius * cfg.separationRadius;

    for (int j = 0; j < static_cast<int>(boids_.size()); ++j) {
        if (j == idx) continue;
        Vec2  diff = self.position - boids_[j].position;
        float d2   = diff.lengthSq();

        // Separacion: repulsion fuerte de los vecinos muy cercanos,
        // ponderada por el inverso de la distancia.
        if (d2 < rSep2 && d2 > 1e-6f) {
            sepSum += diff.normalized() * (1.0f / std::sqrt(d2));
            ++nSep;
        }

        // Alineamiento y cohesion usan el radio de vecindad mayor.
        if (d2 < r2) {
            velSum += boids_[j].velocity;
            posSum += boids_[j].position;
            ++nNeigh;
        }
    }

    Vec2 separacion, alineamiento, cohesion;

    if (nSep > 0) {
        // Dirige hacia la rapidez maxima en sentido de huida.
        Vec2 deseada = (sepSum / static_cast<float>(nSep)).normalized() * cfg.maxSpeed;
        separacion = limitar(deseada - self.velocity, cfg.maxForce);
    }

    if (nNeigh > 0) {
        // Alineamiento: igualar la direccion promedio de los vecinos.
        Vec2 prom = (velSum / static_cast<float>(nNeigh)).normalized() * cfg.maxSpeed;
        alineamiento = limitar(prom - self.velocity, cfg.maxForce);

        // Cohesion: dirigirse al centro de masa de los vecinos.
        Vec2 centro  = posSum / static_cast<float>(nNeigh);
        Vec2 deseada = (centro - self.position).normalized() * cfg.maxSpeed;
        cohesion = limitar(deseada - self.velocity, cfg.maxForce);
    }

    return separacion * cfg.wSeparation +
           alineamiento * cfg.wAlignment +
           cohesion * cfg.wCohesion;
}

void Flock::update(float dt, const Config& cfg) {
    // Fase 3: combina las reglas de Reynolds y luego integra el movimiento.
    // Se calculan todas las aceleraciones antes de mover para que cada boid
    // decida con el estado actual (no con vecinos ya actualizados).
    std::vector<Vec2> accel(boids_.size());
    for (int i = 0; i < static_cast<int>(boids_.size()); ++i)
        accel[i] = calcularAceleracion(i, cfg);

    for (int i = 0; i < static_cast<int>(boids_.size()); ++i) {
        Boid& b = boids_[i];
        b.velocity += accel[i] * dt;
        limitarVelocidad(b, cfg);
        b.position += b.velocity * dt;
        aplicarBordes(b, cfg);
    }
}
