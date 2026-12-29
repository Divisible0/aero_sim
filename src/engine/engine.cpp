#include "engine/engine.h"
#include "engine/objloader.h"
#include "engine/shader.h"
#include "engine/style.h"
#include <algorithm>
#include <chrono>
#include <cstdlib>
#include <iostream>
#include <stdexcept>
#include <glm/gtc/type_ptr.hpp>

// How long a frame waits for the physics, in seconds. If it needs longer, the simulation runs in slow motion.
static const double longestWait = 0.01;

static std::unique_ptr<Object> createModel(const ModelSettings& settings) {
    auto model = std::make_unique<Object>(loadObject(settings.file));
    model->position = settings.position;
    model->rotation = settings.rotation;
    model->turning = settings.turning;
    model->scale = glm::vec3(settings.scale);
    if (!model->isClosed()) throw std::runtime_error("The surface of the model has a hole, so it has no inside");
    if (model->volume() <= 0.0f) throw std::runtime_error("The surface of the model is inside out");
    return model;
}

// For see-through things: they are mixed with what is behind them and don't hide it
static void setBlending(bool on) {
    if (on) {
        glEnable(GL_BLEND);
        glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    }
    else glDisable(GL_BLEND);
    glDepthMask(on ? GL_FALSE : GL_TRUE);
}

// Starts GLFW and GLEW, without them there is nothing to show
static GLFWwindow* openWindow(int width, int height) {
    if (!glfwInit()) {
        std::cout << "GLFW didn't start" << std::endl;
        exit(EXIT_FAILURE);
    }

    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 3);
    glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);
    glfwWindowHint(GLFW_OPENGL_FORWARD_COMPAT, GL_TRUE);

    GLFWwindow* window = glfwCreateWindow(width, height, "Viewport", NULL, NULL);

    if (!window) {
        std::cout << "Window Failed" << std::endl;
        glfwTerminate();
        exit(EXIT_FAILURE);
    }

    glfwMakeContextCurrent(window);
    glfwSwapInterval(1); // VSync
    glewExperimental = GL_TRUE;
        
    GLenum glewStatus = glewInit();
    if (glewStatus != GLEW_OK && glewStatus != GLEW_ERROR_NO_GLX_DISPLAY) {
        std::cout << "GLEW didn't start: " << glewGetErrorString(glewStatus) << std::endl;
        exit(EXIT_FAILURE);
    }
    return window;
}

Engine::Engine() {
    window = openWindow(WIDTH, HEIGHT);

    glfwSetWindowUserPointer(window, this);
    glfwSetScrollCallback(window, [](GLFWwindow* w, double, double scroll) {
        static_cast<Engine*>(glfwGetWindowUserPointer(w))->camera.zoom(scroll);
    });

    glEnable(GL_DEPTH_TEST);
    glClearColor(0.247f, 0.247f, 0.247f, 1.0f);

    loadShaders();
    grid = std::make_unique<Grid>();
}

void Engine::loadShaders() {
    shader = make_shader(
        ROOT_DIR "shaders/vertex.txt",
        ROOT_DIR "shaders/fragment.txt"
    );

    gridShader = make_shader(
        ROOT_DIR "shaders/vertex.txt",
        ROOT_DIR "shaders/grid_fragment.txt"
    );

    particleShader = make_shader(
        ROOT_DIR "shaders/vertex.txt",
        ROOT_DIR "shaders/particle_fragment.txt"
    );

    trailShader = make_shader(
        ROOT_DIR "shaders/trail_vertex.txt",
        ROOT_DIR "shaders/trail_fragment.txt"
    );
}

Engine::~Engine() {
    if (step.valid()) step.wait();
    grid.reset();
    flowView.reset();
    objects.clear();
    glDeleteProgram(shader);
    glDeleteProgram(gridShader);
    glDeleteProgram(particleShader);
    glDeleteProgram(trailShader);
    glfwTerminate(); 
}

// Replaces the current simulation, which stays if the model can't be used
void Engine::load(const Simulation& simulation) {
    // First the model, then the grid of the air around it, then the air and the particles in this grid
    std::unique_ptr<Object> model = createModel(simulation.model);
    Box reach = model->reach();
    AirGrid airGrid(reach, {model.get()}, simulation.air.velocity);
    auto newParticles = std::make_unique<ParticleSystem>(simulation.air, simulation.particles, reach, airGrid);

    // Nothing can fail from here on
    if (step.valid()) step.wait();
    step = {};
    visible = reach.grown(cutoffMargin * reach.longestSide());
    camera = Camera();
    camera.frame(reach);

    particles = std::move(newParticles);
    objects.clear();
    objects.push_back(std::move(model));
    trails = std::make_unique<Trails>(*particles, reach.longestSide(), trailLead * reach.longestSide());
    flowView = std::make_unique<FlowView>(*trails);
    shownParticles = particles->particles;
    unsimulatedTime = 0.0f;
}

void Engine::run() {
    lastFrameTime = glfwGetTime();
    while (!glfwWindowShouldClose(window)) {

        double currentTime = glfwGetTime();
        float deltaTime = std::min(currentTime - lastFrameTime, 0.1);
        lastFrameTime = currentTime;

        update(deltaTime);

        glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
        glUseProgram(shader);
        updateProjection(shader);
        updateLight();
        draw();
        drawParticles();
        drawGrid();
        drawTrails();
        glfwSwapBuffers(window);
        glfwPollEvents();
    }
}

// input, UI, camera, light
void Engine::update(float dt) {
    updateCamera();

    // Time that can't be simulated fast enough is left out
    unsimulatedTime = std::min(unsimulatedTime + dt, 0.1f);

    auto frameEnd = std::chrono::steady_clock::now() + std::chrono::duration<double>(longestWait);
    while (unsimulatedTime >= timeStep) {
        if (!step.valid()) {
            for (auto& object : objects) {
                object->update(timeStep);
            }
            step = std::async(std::launch::async, [this] { particles->update(timeStep); });
        }
        if (step.wait_until(frameEnd) != std::future_status::ready) return;
        finishStep();
        unsimulatedTime -= timeStep;
    }
}

// The trails and the drawing only use the physics between two steps
void Engine::finishStep() {
    step.get();
    trails->follow(*particles, timeStep);
    shownParticles = particles->particles;
}


void Engine::updateCamera() {
    double x;
    double y;
    int width;
    int height;
    glfwGetCursorPos(window, &x, &y);
    glfwGetWindowSize(window, &width, &height);

    float dx = x - mouseX;
    float dy = y - mouseY;
    mouseX = x;
    mouseY = y;
    if (height == 0) return;

    auto mouse = [this](int button) { return glfwGetMouseButton(window, button) == GLFW_PRESS; };
    auto key = [this](int k) { return glfwGetKey(window, k) == GLFW_PRESS; };

    bool drag = mouse(GLFW_MOUSE_BUTTON_LEFT) || mouse(GLFW_MOUSE_BUTTON_MIDDLE);
    bool shift = key(GLFW_KEY_LEFT_SHIFT) || key(GLFW_KEY_RIGHT_SHIFT);

    if (mouse(GLFW_MOUSE_BUTTON_RIGHT) || (drag && shift)) camera.pan(dx / height, dy / height);
    else if (drag) camera.orbit(dx / height, dy / height);
}

void Engine::draw() {
    for (auto& object : objects) {
        object->draw(shader);
    }
}

void Engine::drawGrid() {
    glUseProgram(gridShader);
    updateProjection(gridShader);
    glm::vec3 cameraPos = camera.position();
    glUniform3fv(glGetUniformLocation(gridShader, "cameraPos"), 1, glm::value_ptr(cameraPos));
    grid->setPosition(cameraPos.x, 0.0f, cameraPos.z);

    setBlending(true);
    grid->draw(gridShader);
    setBlending(false);
}

void Engine::drawParticles() {
    glUseProgram(particleShader);
    updateProjection(particleShader);
    glm::mat4 model(1.0f);
    glUniformMatrix4fv(glGetUniformLocation(particleShader, "model"), 1, GL_FALSE, glm::value_ptr(model));
    flowView->drawParticles(shownParticles, visible);
}

void Engine::drawTrails() {
    glUseProgram(trailShader);
    updateProjection(trailShader);
    glUniform3fv(glGetUniformLocation(trailShader, "colormap"), colormapSize, glm::value_ptr(colormap[0]));
    glUniform1i(glGetUniformLocation(trailShader, "colormapSize"), colormapSize);
    glUniform1f(glGetUniformLocation(trailShader, "undisturbedSpeed"), glm::length(particles->streamVelocity));
    glUniform1f(glGetUniformLocation(trailShader, "slowRange"), slowRange);
    glUniform1f(glGetUniformLocation(trailShader, "fastRange"), fastRange);
    glUniform1f(glGetUniformLocation(trailShader, "currentTime"), trails->time);
    glUniform1f(glGetUniformLocation(trailShader, "fadeTime"), std::min(trailFade, particles->lifetime));
    glUniform1f(glGetUniformLocation(trailShader, "opacity"), trailOpacity);
    glUniform3fv(glGetUniformLocation(trailShader, "visibleMin"), 1, glm::value_ptr(visible.min));
    glUniform3fv(glGetUniformLocation(trailShader, "visibleMax"), 1, glm::value_ptr(visible.max));

    setBlending(true);
    flowView->drawTrails(*trails);
    setBlending(false);
}

void Engine::updateProjection(unsigned int program) {
    int width;
    int height;
    glfwGetFramebufferSize(window, &width, &height);
    if (height == 0) return;

    glViewport(0, 0, width, height);
    float aspectRatio = (float)width / (float)height;
    glm::mat4 projection = camera.projection(aspectRatio);
    glm::mat4 view = camera.view();
    glUniformMatrix4fv(glGetUniformLocation(program, "view"), 1, GL_FALSE, glm::value_ptr(view));
    glUniformMatrix4fv(glGetUniformLocation(program, "projection"), 1, GL_FALSE, glm::value_ptr(projection));
}

void Engine::updateLight() {
    glUniform3fv(glGetUniformLocation(shader, "lightPos"), 1, glm::value_ptr(camera.position()));
    glUniform3fv(glGetUniformLocation(shader, "lightColor"), 1, glm::value_ptr(lightColor));
}
