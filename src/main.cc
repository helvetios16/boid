// Simulacion de Comportamiento Colectivo (Boids) - Craig Reynolds, 1986.
// Fase 1: estructura Boid, poblacion aleatoria y render orientado.
//
// Compilar: make    Ejecutar: make run    Salir: ESC
#include <GLFW/glfw3.h>

#include <cmath>
#include <cstdio>
#include <random>
#include <vector>

#include "boid.h"
#include "vec2.h"

// ---- Parametros de mundo / ventana ----
static const int   kWidth     = 1000;   // ancho del mundo (= pixeles de ventana)
static const int   kHeight    = 700;    // alto del mundo
static const int   kNumBoids  = 80;     // poblacion inicial (>= 50)
static const float kBoidSize  = 9.0f;   // tamano visual del triangulo
static const float kBaseSpeed = 120.0f; // rapidez inicial (unidades/seg)

// Generador aleatorio compartido.
static std::mt19937 g_rng{12345u};
static float frand(float a, float b) {
    std::uniform_real_distribution<float> d(a, b);
    return d(g_rng);
}

// Crea una poblacion de boids con posicion y direccion aleatorias.
static std::vector<Boid> crearPoblacion(int n) {
    std::vector<Boid> boids;
    boids.reserve(n);
    for (int i = 0; i < n; ++i) {
        Boid b;
        b.position = {frand(0.0f, kWidth), frand(0.0f, kHeight)};
        float ang  = frand(0.0f, 2.0f * 3.14159265f);
        b.velocity = {std::cos(ang) * kBaseSpeed, std::sin(ang) * kBaseSpeed};
        boids.push_back(b);
    }
    return boids;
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
    glVertex2f( kBoidSize,        0.0f);            // punta (hacia el frente)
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

    GLFWwindow* win = glfwCreateWindow(kWidth, kHeight, "Boids - Comportamiento Colectivo", nullptr, nullptr);
    if (!win) {
        std::fprintf(stderr, "Error: no se pudo crear la ventana\n");
        glfwTerminate();
        return 1;
    }
    glfwMakeContextCurrent(win);
    glfwSwapInterval(1); // vsync

    std::vector<Boid> boids = crearPoblacion(kNumBoids);
    std::printf("Poblacion inicial: %zu boids\n", boids.size());

    while (!glfwWindowShouldClose(win)) {
        if (glfwGetKey(win, GLFW_KEY_ESCAPE) == GLFW_PRESS)
            glfwSetWindowShouldClose(win, GLFW_TRUE);

        // Proyeccion ortografica en coordenadas de mundo (origen abajo-izquierda).
        int fbw, fbh;
        glfwGetFramebufferSize(win, &fbw, &fbh);
        glViewport(0, 0, fbw, fbh);
        glMatrixMode(GL_PROJECTION);
        glLoadIdentity();
        glOrtho(0.0, kWidth, 0.0, kHeight, -1.0, 1.0);
        glMatrixMode(GL_MODELVIEW);
        glLoadIdentity();

        glClearColor(0.06f, 0.07f, 0.10f, 1.0f);
        glClear(GL_COLOR_BUFFER_BIT);

        for (const Boid& b : boids) dibujarBoid(b);

        glfwSwapBuffers(win);
        glfwPollEvents();
    }

    glfwDestroyWindow(win);
    glfwTerminate();
    return 0;
}
