/* --- This was made by Claude --- */

#include "engine/trails.h"

Trails::Trails(const ParticleSystem& physics, float modelSize, float lead) :
    trails(physics.particles.size()),
    lead(lead),
    maxError(0.0001f * modelSize),
    maxSpeedError(0.03f * glm::length(physics.streamVelocity)) {
    follow(physics, 0.0f);
}

void Trails::follow(const ParticleSystem& physics, float dt) {
    time += dt;

    // Collisions bend the path in the middle of a step
    for (const Contact& contact : physics.contacts) {
        if (!trails[contact.particle].tracing) begin(contact.particle);
        moveTo(contact.particle, contact.pos, contact.vel);
    }

    for (size_t i = 0; i < trails.size(); i++) {
        const Particle& p = physics.particles[i];
        Trail& trail = trails[i];

        // The particle started again
        if (trail.tracing && !p.touched) finish(i);
        if (!trail.tracing && !p.flying) continue;

        if (!trail.tracing && p.touched) begin(i);
        moveTo(i, p.pos, p.vel);
        if (!p.flying) finish(i);
    }
}

void Trails::store(size_t i, TrailPoint point) {
    Trail& trail = trails[i];
    newPoints.push_back({i * maxPoints + trail.points, point});
    trail.points++;
    trail.last = point;
    trail.direction = glm::vec3(0.0f);

    // When the memory is full, continue at its beginning and overwrite the oldest points
    if (trail.points == maxPoints) {
        newPoints.push_back({i * maxPoints, point});
        trail.points = 1;
        trail.wrapped = true;
    }
}

void Trails::begin(size_t i) {
    Trail& trail = trails[i];
    trail.tracing = true;
    trail.points = 0;
    trail.wrapped = false;

    // Until the first collision the path is straight, so its beginning can be calculated
    TrailPoint hit = trail.tip;
    float leadTime = lead / hit.speed;
    store(i, {hit.pos - trail.tipVelocity * leadTime, hit.speed, hit.time - leadTime});
    store(i, hit);
}

void Trails::moveTo(size_t i, glm::vec3 pos, glm::vec3 velocity) {
    Trail& trail = trails[i];
    TrailPoint point = {pos, glm::length(velocity), time};

    // Only store a point where the path or the speed bends
    if (trail.tracing && trail.direction != glm::vec3(0.0f)) {
        glm::vec3 path = point.pos - trail.last.pos;
        glm::vec3 closest = trail.direction * glm::max(glm::dot(path, trail.direction), 0.0f);
        float expectedSpeed = trail.last.speed + trail.speedChange * glm::length(path);
        bool bends = glm::distance(path, closest) > maxError;
        bool speedBends = glm::abs(point.speed - expectedSpeed) > maxSpeedError;
        if (bends || speedBends) store(i, trail.tip);
    }

    // Direction and speed change expected from here on
    if (trail.tracing && trail.direction == glm::vec3(0.0f)) {
        glm::vec3 path = point.pos - trail.last.pos;
        float length = glm::length(path);
        if (length > maxError) {
            trail.direction = path / length;
            trail.speedChange = (point.speed - trail.last.speed) / length;
        }
    }
    trail.tip = point;
    trail.tipVelocity = velocity;
}

void Trails::finish(size_t i) {
    store(i, trails[i].tip);
    trails[i].tracing = false;
}
