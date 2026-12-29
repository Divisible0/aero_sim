/* --- This was made by Claude --- */

#include "engine/trails.h"

Trails::Trails(const ParticleSystem& physics, float modelSize, float lead) :
    trails(2 * physics.particles.size()),
    lead(lead),
    maxError(0.0001f * modelSize),
    maxSpeedError(0.03f * glm::length(physics.streamVelocity)) {
    for (size_t i = 0; i < physics.particles.size(); i++) {
        current.push_back(2 * i);
        restart(i, physics.particles[i]);
    }
}

void Trails::follow(const ParticleSystem& physics, float dt) {
    time += dt;

    // Collisions bend the path in the middle of a step
    for (const Contact& contact : physics.contacts) {
        size_t i = current[contact.particle];
        if (!trails[i].tracing) begin(i);
        moveTo(i, contact.pos, contact.vel);
    }

    for (size_t particle = 0; particle < current.size(); particle++) {
        const Particle& p = physics.particles[particle];

        // The particle started again
        if (physics.layerAges[particle / physics.starts.size()] < dt) {
            if (trails[current[particle]].tracing) finish(current[particle]);
            restart(particle, p);
        }
        size_t i = current[particle];
        const Trail& trail = trails[i];
        if (!trail.tracing && !p.flying) continue;

        if (!trail.tracing && physics.flow.isAtSurface(p.pos)) begin(i);
        moveTo(i, p.pos, p.vel);
        if (!p.flying) finish(i);
    }
}

void Trails::restart(size_t particle, const Particle& state) {
    size_t& i = current[particle];
    if (trails[i].points > 0) i ^= 1; // the other trail of the pair
    trails[i] = {};
    trails[i].tip = {state.pos, glm::length(state.vel), time};
    store(i, trails[i].tip);
}

void Trails::store(size_t i, TrailPoint point) {
    Trail& trail = trails[i];
    trail.last = point;
    trail.direction = glm::vec3(0.0f);
    if (!trail.tracing) {
        trail.approach.push_back(point);
        return;
    }
    newPoints.push_back({i * maxPoints + trail.points, point});
    trail.points++;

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

    // Go back until the lead is reached, only what comes after it is shown
    std::vector<TrailPoint> path = std::move(trail.approach);
    path.push_back(trail.tip);
    size_t first = path.size() - 1;
    float missing = lead;
    while (first > 0 && missing > 0.0f) {
        TrailPoint& from = path[first - 1];
        const TrailPoint& to = path[first];
        float length = glm::distance(from.pos, to.pos);
        if (length > missing) {
            float part = missing / length;
            from = {glm::mix(to.pos, from.pos, part), glm::mix(to.speed, from.speed, part), glm::mix(to.time, from.time, part)};
        }
        missing -= length;
        first--;
    }
    for (; first < path.size(); first++) store(i, path[first]);
}

void Trails::moveTo(size_t i, glm::vec3 pos, glm::vec3 velocity) {
    Trail& trail = trails[i];
    TrailPoint point = {pos, glm::length(velocity), time};

    // Only store a point where the path or the speed bends
    if (trail.direction != glm::vec3(0.0f)) {
        glm::vec3 path = point.pos - trail.last.pos;
        glm::vec3 closest = trail.direction * glm::max(glm::dot(path, trail.direction), 0.0f);
        float expectedSpeed = trail.last.speed + trail.speedChange * glm::length(path);
        bool bends = glm::distance(path, closest) > maxError;
        bool speedBends = glm::abs(point.speed - expectedSpeed) > maxSpeedError;
        if (bends || speedBends) store(i, trail.tip);
    }

    // Direction and speed change expected from here on
    if (trail.direction == glm::vec3(0.0f)) {
        glm::vec3 path = point.pos - trail.last.pos;
        float length = glm::length(path);
        if (length > maxError) {
            trail.direction = path / length;
            trail.speedChange = (point.speed - trail.last.speed) / length;
        }
    }
    trail.tip = point;
}

void Trails::finish(size_t i) {
    store(i, trails[i].tip);
    trails[i].tracing = false;
}
