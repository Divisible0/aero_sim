/* --- This was made by Claude --- */

#include "engine/flowview.h"
#include "engine/style.h"
#include <cstddef>

FlowView::FlowView(const Trails& trails) {
    glGenVertexArrays(1, &particleVAO);
    glGenBuffers(1, &particleVBO);
    glBindVertexArray(particleVAO);
    glBindBuffer(GL_ARRAY_BUFFER, particleVBO);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, sizeof(glm::vec3), (void*)0);
    glEnableVertexAttribArray(0);

    glGenVertexArrays(1, &trailVAO);
    glGenBuffers(1, &trailVBO);
    glBindVertexArray(trailVAO);
    glBindBuffer(GL_ARRAY_BUFFER, trailVBO);
    glBufferData(GL_ARRAY_BUFFER, trails.trails.size() * Trails::maxPoints * sizeof(TrailPoint), nullptr, GL_DYNAMIC_DRAW);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, sizeof(TrailPoint), (void*)0);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(1, 1, GL_FLOAT, GL_FALSE, sizeof(TrailPoint), (void*)offsetof(TrailPoint, speed));
    glEnableVertexAttribArray(1);
    glVertexAttribPointer(2, 1, GL_FLOAT, GL_FALSE, sizeof(TrailPoint), (void*)offsetof(TrailPoint, time));
    glEnableVertexAttribArray(2);
}

FlowView::~FlowView() {
    glDeleteBuffers(1, &particleVBO);
    glDeleteVertexArrays(1, &particleVAO);
    glDeleteBuffers(1, &trailVBO);
    glDeleteVertexArrays(1, &trailVAO);
}

void FlowView::drawParticles(const std::vector<Particle>& particles, const Box& visible) {
    if (!showParticles) return;

    std::vector<glm::vec3> points;
    for (const Particle& p : particles) {
        bool inside = glm::clamp(p.pos, visible.min, visible.max) == p.pos;
        if (p.flying && inside) points.push_back(p.pos);
    }

    glBindBuffer(GL_ARRAY_BUFFER, particleVBO);
    glBufferData(GL_ARRAY_BUFFER, points.size() * sizeof(glm::vec3), points.data(), GL_DYNAMIC_DRAW);
    glBindVertexArray(particleVAO);
    glVertexAttrib4f(1, 1.0f, 1.0f, 1.0f, 1.0f);
    glPointSize(5.0f);
    glDrawArrays(GL_POINTS, 0, points.size());
}

void FlowView::drawTrails(Trails& trails) {
    std::vector<int> first;
    std::vector<int> count;
    std::vector<Trails::NewPoint> tips;
    for (size_t i = 0; i < trails.trails.size(); i++) {
        const Trail& trail = trails.trails[i];
        bool faded = !trail.tracing && trail.last.time < trails.time - trailFade;
        if (trail.points == 0 || faded) continue;

        // The moving end is written behind the stored points
        size_t begin = i * Trails::maxPoints;
        if (trail.tracing) tips.push_back({begin + trail.points, trail.tip});
        first.push_back(begin);
        count.push_back(trail.points + trail.tracing);

        // Older part of a trail that continued at the beginning
        if (trail.wrapped) {
            first.push_back(begin + trail.points + 1);
            count.push_back(Trails::maxPoints - trail.points - 1);
        }
    }

    // Only the points that changed are sent to the GPU, the others are already there
    glBindBuffer(GL_ARRAY_BUFFER, trailVBO);
    if (!trails.newPoints.empty() || !tips.empty()) {
        void* memory = glMapBufferRange(GL_ARRAY_BUFFER, 0,
            trails.trails.size() * Trails::maxPoints * sizeof(TrailPoint), GL_MAP_WRITE_BIT);
        if (memory) {
            TrailPoint* points = static_cast<TrailPoint*>(memory);
            for (const auto& added : trails.newPoints) points[added.index] = added.point;
            for (const auto& tip : tips) points[tip.index] = tip.point;
            glUnmapBuffer(GL_ARRAY_BUFFER);
            trails.newPoints.clear();
        }
    }

    glBindVertexArray(trailVAO);
    glMultiDrawArrays(GL_LINE_STRIP, first.data(), count.data(), first.size());
}
