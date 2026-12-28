/* --- This was made by Claude --- */

#pragma once
#include <vector>
#include <glm/glm.hpp>
#include "engine/particles.h"

struct TrailPoint {
    glm::vec3 pos;
    float speed;
    float time;
};

struct Trail {
    TrailPoint last = {};
    TrailPoint tip = {};
    glm::vec3 tipVelocity = glm::vec3(0.0f);
    glm::vec3 direction = glm::vec3(0.0f);
    float speedChange = 0.0f;
    int points = 0;
    bool wrapped = false;
    bool tracing = false;
};

// Calculates the paths of the particles, starting shortly before their first collision.
// It only reads the physics and doesn't know how the paths are drawn.
struct Trails {
    static const int maxPoints = 128;
    std::vector<Trail> trails;
    float time = 0.0f;

    // Points that were added or replaced since they were last taken for drawing
    struct NewPoint {
        size_t index;
        TrailPoint point;
    };
    std::vector<NewPoint> newPoints;

    // The lead is the length of a trail before its first collision
    Trails(const ParticleSystem& physics, float modelSize, float lead);

    void follow(const ParticleSystem& physics, float dt); // after every step of the physics

private:
    float lead;
    float maxError;
    float maxSpeedError;

    void begin(size_t i);
    void moveTo(size_t i, glm::vec3 pos, glm::vec3 velocity);
    void finish(size_t i);
    void store(size_t i, TrailPoint point);
};
