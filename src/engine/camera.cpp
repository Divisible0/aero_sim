#include "engine/camera.h"
#include <algorithm>
#include <cmath>
#include <glm/gtc/matrix_transform.hpp>

// Lowest height above the ground to start at, as part of the distance
static const float lowestStart = 0.1f;

// Limits as part of the distance that shows the whole model
static const float nearestZoom = 0.01f;
static const float furthestZoom = 5.0f;
static const float nearestVisible = 0.001f;
static const float furthestVisible = 50.0f;

glm::vec3 Camera::position() const {
    float y = glm::radians(yaw);
    float p = glm::radians(pitch);
    return target + distance * glm::vec3(std::cos(p) * std::sin(y), std::sin(p), std::cos(p) * std::cos(y));
}

glm::mat4 Camera::view() const {
    return glm::lookAt(position(), target, glm::vec3(0.0f, 1.0f, 0.0f));
}

glm::mat4 Camera::projection(float aspectRatio) const {
    return glm::perspective(glm::radians(fov), aspectRatio, nearestVisible * wholeModel, furthestVisible * wholeModel);
}

// Shows the whole box, seen from above the ground
void Camera::frame(const Box& box) {
    target = box.center();
    wholeModel = glm::length(box.halfSize()) / std::sin(glm::radians(fov) / 2.0f);
    distance = wholeModel;
    float lowestPitch = glm::degrees(std::asin(std::clamp(lowestStart - target.y / distance, -1.0f, 1.0f)));
    pitch = std::max(pitch, lowestPitch);
}

void Camera::orbit(float dx, float dy) {
    const float degreesPerWindow = 200.0f;
    yaw -= dx * degreesPerWindow;
    pitch = std::clamp(pitch + dy * degreesPerWindow, -89.9f, 89.9f);
}

void Camera::pan(float dx, float dy) {
    glm::vec3 forward = glm::normalize(target - position());
    glm::vec3 right = glm::normalize(glm::cross(forward, glm::vec3(0.0f, 1.0f, 0.0f)));
    glm::vec3 up = glm::cross(right, forward);

    float visibleHeight = 2.0f * distance * std::tan(glm::radians(fov) / 2.0f);
    target += (-dx * right + dy * up) * visibleHeight;
}

void Camera::zoom(float scroll) {
    distance = std::clamp(distance * std::pow(0.9f, scroll), nearestZoom * wholeModel, furthestZoom * wholeModel);
}
