#pragma once
#include <glm/glm.hpp>
#include "engine/box.h"

struct Triangle {
    glm::vec3 a, b, c;

    Box box() const { return {glm::min(a, glm::min(b, c)), glm::max(a, glm::max(b, c))}; }
};
