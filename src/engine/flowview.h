/* --- This was made by Claude --- */

#pragma once
#include <vector>
#include <GL/glew.h>
#include "engine/box.h"
#include "engine/particles.h"
#include "engine/trails.h"

// Draws the particles and trails from what was calculated. It never changes the physics.
struct FlowView {
    unsigned int particleVAO;
    unsigned int particleVBO;
    unsigned int trailVAO;
    unsigned int trailVBO;

    FlowView(const Trails& trails);
    ~FlowView();

    FlowView(const FlowView&) = delete;
    FlowView& operator=(const FlowView&) = delete;

    void drawParticles(const std::vector<Particle>& particles, const Box& visible);
    void drawTrails(Trails& trails); // takes the new points
};
