// Simulacion de Comportamiento Colectivo (Boids) - Craig Reynolds, 1986.
// Fase 4: control de parametros en tiempo real mediante el teclado.
//
// Compilar: make    Ejecutar: make run
//
// Controles:
//   ESC        salir
//   B          alternar rebote / mundo toroidal
//   N / M      numero de boids  (- / +)
//   Q / W      distancia de vecindad  (- / +)
//   A / S      intensidad de separacion  (- / +)
//   Z / X      intensidad de alineamiento  (- / +)
//   E / R      intensidad de cohesion  (- / +)
#include <GLFW/glfw3.h>

#include <algorithm>
#include <cmath>
#include <cstdio>

#include "boid.h"
#include "config.h"
#include "flock.h"
#include "vec2.h"

static const float kBoidSize = 9.0f;  // tamano visual del triangulo

// Estado compartido con el callback de teclado.
struct App {
    Config* cfg;
    Flock*  flock;
};

// Imprime el estado actual de los parametros ajustables.
static void imprimirHUD(const Config& c) {
    std::printf("[Boids=%d  vecindad=%.0f  sep=%.2f  ali=%.2f  coh=%.2f  bordes=%s]\n",
                c.numBoids, c.neighborRadius, c.wSeparation, c.wAlignment, c.wCohesion,
                c.edgeMode == EdgeMode::Toroidal ? "toroidal" : "rebote");
}

static void keyCallback(GLFWwindow* win, int key, int /*sc*/, int action, int /*mods*/) {
    if (action != GLFW_PRESS && action != GLFW_REPEAT) return;
    App* app = static_cast<App*>(glfwGetWindowUserPointer(win));
    Config& c = *app->cfg;
    bool repoblar = false;

    switch (key) {
        case GLFW_KEY_ESCAPE: glfwSetWindowShouldClose(win, GLFW_TRUE); return;
        case GLFW_KEY_B:
            c.edgeMode = (c.edgeMode == EdgeMode::Toroidal) ? EdgeMode::Bounce : EdgeMode::Toroidal;
            break;
        case GLFW_KEY_N: c.numBoids = std::max(10, c.numBoids - 10);  repoblar = true; break;
        case GLFW_KEY_M: c.numBoids = std::min(1000, c.numBoids + 10); repoblar = true; break;
        case GLFW_KEY_Q: c.neighborRadius = std::max(10.0f, c.neighborRadius - 5.0f); break;
        case GLFW_KEY_W: c.neighborRadius = std::min(300.0f, c.neighborRadius + 5.0f); break;
        case GLFW_KEY_A: c.wSeparation = std::max(0.0f, c.wSeparation - 0.1f); break;
        case GLFW_KEY_S: c.wSeparation = std::min(5.0f, c.wSeparation + 0.1f); break;
        case GLFW_KEY_Z: c.wAlignment  = std::max(0.0f, c.wAlignment  - 0.1f); break;
        case GLFW_KEY_X: c.wAlignment  = std::min(5.0f, c.wAlignment  + 0.1f); break;
        case GLFW_KEY_E: c.wCohesion   = std::max(0.0f, c.wCohesion   - 0.1f); break;
        case GLFW_KEY_R: c.wCohesion   = std::min(5.0f, c.wCohesion   + 0.1f); break;
        default: return;
    }

    if (repoblar) app->flock->repoblar(c.numBoids, c);
    imprimirHUD(c);
}

// Dibuja un boid como triangulo orientado segun su direccion de movimiento.
static void dibujarBoid(const Boid& b) {
    Vec2 d = b.direction();
    if (d.lengthSq() < 1e-6f) d = {1.0f, 0.0f};
    float ang = std::atan2(d.y, d.x);

    glPushMatrix();
    glTranslatef(b.position.x, b.position.y, 0.0f);
    glRotatef(ang * 180.0f / 3.14159265f, 0.0f, 0.0f, 1.0f);

    glColor3f(0.85f, 0.9f, 1.0f);
    glBegin(GL_TRIANGLES);
    glVertex2f( kBoidSize,        0.0f);             // punta (hacia el frente)
    glVertex2f(-kBoidSize * 0.6f,  kBoidSize * 0.5f);
    glVertex2f(-kBoidSize * 0.6f, -kBoidSize * 0.5f);
    glEnd();

    glPopMatrix();
}

static void imprimirControles() {
    std::printf("=== Boids - Comportamiento Colectivo ===\n");
    std::printf("Controles en tiempo real:\n");
    std::printf("  ESC salir | B rebote/toroidal\n");
    std::printf("  N/M numero de boids -/+\n");
    std::printf("  Q/W distancia de vecindad -/+\n");
    std::printf("  A/S separacion -/+ | Z/X alineamiento -/+ | E/R cohesion -/+\n");
}

int main() {
    if (!glfwInit()) {
        std::fprintf(stderr, "Error: no se pudo inicializar GLFW\n");
        return 1;
    }

    Config cfg;
    GLFWwindow* win = glfwCreateWindow(static_cast<int>(cfg.worldW),
                                       static_cast<int>(cfg.worldH),
                                       "Boids - Comportamiento Colectivo", nullptr, nullptr);
    if (!win) {
        std::fprintf(stderr, "Error: no se pudo crear la ventana\n");
        glfwTerminate();
        return 1;
    }
    glfwMakeContextCurrent(win);
    glfwSwapInterval(1);  // vsync

    Flock flock(cfg);
    App app{&cfg, &flock};
    glfwSetWindowUserPointer(win, &app);
    glfwSetKeyCallback(win, keyCallback);

    imprimirControles();
    imprimirHUD(cfg);

    double prevTime = glfwGetTime();

    while (!glfwWindowShouldClose(win)) {
        // ---- Tiempo ----
        double now = glfwGetTime();
        float dt = static_cast<float>(now - prevTime);
        prevTime = now;
        if (dt > 0.05f) dt = 0.05f;  // evita saltos grandes tras pausas

        // ---- Simulacion ----
        flock.update(dt, cfg);

        // ---- Render ----
        int fbw, fbh;
        glfwGetFramebufferSize(win, &fbw, &fbh);
        glViewport(0, 0, fbw, fbh);
        glMatrixMode(GL_PROJECTION);
        glLoadIdentity();
        glOrtho(0.0, cfg.worldW, 0.0, cfg.worldH, -1.0, 1.0);
        glMatrixMode(GL_MODELVIEW);
        glLoadIdentity();

        glClearColor(0.06f, 0.07f, 0.10f, 1.0f);
        glClear(GL_COLOR_BUFFER_BIT);

        for (const Boid& b : flock.boids()) dibujarBoid(b);

        glfwSwapBuffers(win);
        glfwPollEvents();
    }

    glfwDestroyWindow(win);
    glfwTerminate();
    return 0;
}
