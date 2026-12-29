/* --- This was made by Claude --- */

#pragma once
#include <glm/glm.hpp>

// These values only change the picture, never the simulation

const bool showParticles = false;

// Lengths as part of the longest side of the model: how far around it something is drawn
// and how long before the first collision a trail starts
const float cutoffMargin = 0.15f;
const float trailLead = 0.06f;

const float trailFade = 1.0f; // seconds, or the time a particle flies if that is shorter
const float trailOpacity = 0.8f;

// Colors from slower to faster than the undisturbed air, which is in the middle. The ranges are parts of its
// speed, everything beyond has the color of the end. Air can slow down much more than it can speed up.
const float slowRange = 0.2f;
const float fastRange = 0.05f;
const glm::vec3 colormap[] = {
    glm::vec3(0, 72, 255) / 255.0f,
    glm::vec3(0, 136, 255) / 255.0f,
    glm::vec3(0, 200, 255) / 255.0f,
    glm::vec3(0, 225, 78) / 255.0f,
    glm::vec3(255, 230, 0) / 255.0f,
    glm::vec3(255, 47, 0) / 255.0f,
    glm::vec3(190, 40, 255) / 255.0f
};
const int colormapSize = sizeof(colormap) / sizeof(colormap[0]);
