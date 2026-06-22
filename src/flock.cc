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

void Flock::update(float dt, const Config& cfg) {
    // Fase 2: movimiento continuo + limites de velocidad + bordes.
    // (Las reglas de Reynolds se sumaran en la Fase 3.)
    for (Boid& b : boids_) {
        limitarVelocidad(b, cfg);
        b.position += b.velocity * dt;
        aplicarBordes(b, cfg);
    }
}
