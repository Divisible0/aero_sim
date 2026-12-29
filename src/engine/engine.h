#pragma once
#include <future>
#include <memory>
#include <vector>
#include <GL/glew.h>
#include <GLFW/glfw3.h>
#include <glm/glm.hpp>
#include "engine/camera.h"
#include "engine/object.h"
#include "engine/grid.h"
#include "engine/particles.h"
#include "engine/trails.h"
#include "engine/flowview.h"
#include "engine/simulation.h"

struct Engine {
    GLFWwindow* window;
    std::vector<std::unique_ptr<Object>> objects;
    Box visible; // nothing is drawn outside of it, except the models and the grid
    std::unique_ptr<Grid> grid;

    Camera camera;
    double mouseX = 0.0;
    double mouseY = 0.0;

    glm::vec3 lightColor = glm::vec3(1.0f, 1.0f, 1.0f);

    int WIDTH = 800;
    int HEIGHT = 600;
    unsigned int shader;
    unsigned int gridShader;
    double lastFrameTime;
    float unsimulatedTime = 0.0f;

    // Each one only reads the ones before it
    std::unique_ptr<ParticleSystem> particles;
    std::unique_ptr<Trails> trails;
    std::unique_ptr<FlowView> flowView;
    std::vector<Particle> shownParticles; // from the last finished step
    std::future<void> step; // calculated in the background, so that the window doesn't have to wait
    unsigned int particleShader;
    unsigned int trailShader;

    Engine();
    ~Engine();

    void loadShaders();

    void load(const Simulation& simulation); // has to be called before run

    void run();
    void update(float dt);
    void finishStep();
    void updateCamera();
    void draw();
    void drawGrid();
    void updateProjection(unsigned int program);
    void updateLight();
    void drawParticles();
    void drawTrails();
};
