#pragma once
#include <vector>
#include <glm/glm.hpp>
#include "engine/box.h"
#include "engine/triangle.h"

// Shape and position of an object, everything the physics has to know about it
struct Body {
    std::vector<Triangle> triangles;
    
    glm::vec3 position = glm::vec3(0.0f);
    glm::vec3 scale = glm::vec3(1.0f);
    glm::vec3 rotation = glm::vec3(0.0f);
    glm::vec3 turning = glm::vec3(0.0f); // per second

    void readTriangles(const std::vector<float>& vertices);

    void move(float x, float y, float z);
    void setPosition(float x, float y, float z);
    void setScale(float x, float y, float z);
    void rotate(float phi, float theta, float psi);

    void update(float dt);
    glm::mat4 modelMatrix() const;
    Box reach() const;
    float volume() const;
    bool isClosed() const;
};
