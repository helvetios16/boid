// Simulacion de Comportamiento Colectivo (Boids) - Craig Reynolds, 1986.
// Fase 2: movimiento continuo, limites de velocidad y comportamiento en bordes.
//
// Compilar: make    Ejecutar: make run
// Controles:  ESC salir   |   B alternar rebote / mundo toroidal
#include <GLFW/glfw3.h>

#include <cmath>
#include <cstdio>

#include "boid.h"
#include "config.h"
#include "flock.h"
#include "vec2.h"

static const float kBoidSize = 9.0f;  // tamano visual del triangulo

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
    std::printf("Poblacion inicial: %d boids\n", cfg.numBoids);
    std::printf("Controles: ESC salir | B rebote/toroidal\n");

    double prevTime = glfwGetTime();
    bool bPrev = false;  // anti-repeticion para la tecla B

    while (!glfwWindowShouldClose(win)) {
        // ---- Tiempo ----
        double now = glfwGetTime();
        float dt = static_cast<float>(now - prevTime);
        prevTime = now;
        if (dt > 0.05f) dt = 0.05f;  // evita saltos grandes tras pausas

        // ---- Entrada ----
        if (glfwGetKey(win, GLFW_KEY_ESCAPE) == GLFW_PRESS)
            glfwSetWindowShouldClose(win, GLFW_TRUE);

        bool bNow = glfwGetKey(win, GLFW_KEY_B) == GLFW_PRESS;
        if (bNow && !bPrev) {
            cfg.edgeMode = (cfg.edgeMode == EdgeMode::Toroidal) ? EdgeMode::Bounce : EdgeMode::Toroidal;
            std::printf("Bordes: %s\n", cfg.edgeMode == EdgeMode::Toroidal ? "toroidal" : "rebote");
        }
        bPrev = bNow;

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
