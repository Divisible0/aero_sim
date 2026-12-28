#pragma once
#include <vector>
#include <glm/glm.hpp>
#include "engine/body.h"
#include "engine/box.h"
#include "engine/simulation.h"
#include "engine/trianglegrid.h"

const float timeStep = 1.0f / 120.0f;

struct Particle {
    glm::vec3 pos;
    glm::vec3 vel;
    bool flying;
    bool touched; // it has hit an object since its start
};

// Where a particle hit an object during the last step
struct Contact {
    int particle;
    glm::vec3 pos;
    glm::vec3 vel;
};

struct Collider {
    const Body* object;
    glm::vec3 scale;
    TriangleGrid grid;

    glm::mat4 toLocal;
    glm::mat4 carry = glm::mat4(1.0f);
    glm::mat4 carryBack = glm::mat4(1.0f);
    bool moved = false;

    Collider(const Body& object);
    void update();
    Hit findHit(glm::vec3 from, glm::vec3 to) const;
    glm::vec3 surfaceVelocity(glm::vec3 point, float dt) const;
};

// Calculates how the air moves the particles. It knows nothing about trails, colors or drawing.
struct ParticleSystem {
    AirSettings air;
    ParticleSettings settings;

    // Calculated from the settings and the model: every layer has the same starts but its own age
    glm::vec3 streamVelocity;
    float lifetime = 0.0f;
    std::vector<glm::vec3> starts;
    std::vector<float> layerAges;

    std::vector<Particle> particles;
    std::vector<Contact> contacts;
    std::vector<Collider> colliders;

    ParticleSystem(const AirSettings& air, const ParticleSettings& settings, const Box& model);

    void addObject(const Body& object);
    void removeObject(const Body& object);
    void update(float dt);

private:
    void createStream(const Box& model);
    void startLayer(size_t layer);
    void updateParticle(int i, float dt, float pullTime);
    void moveParticle(int i, glm::vec3 from, glm::vec3 move, const Collider* only, float dt);
};
