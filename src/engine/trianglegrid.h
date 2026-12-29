/* --- This was made by Claude --- */

#pragma once
#include <vector>
#include <glm/glm.hpp>
#include "engine/triangle.h"

struct Hit {
    float time = 1.0f; // part of the path before the hit
    glm::vec3 normal = glm::vec3(0.0f);

    bool found() const { return time < 1.0f; }
};

struct TriangleGrid {
    const std::vector<Triangle>* triangles;

    float tolerance;

    glm::vec3 origin;
    glm::ivec3 size;
    glm::vec3 cellSize;

    std::vector<int> cellStart;
    std::vector<int> cellTriangles;

    TriangleGrid(const std::vector<Triangle>& triangles, float worldUnit);
    TriangleGrid(const std::vector<Triangle>&& triangles, float worldUnit) = delete;

    Hit findHit(glm::vec3 from, glm::vec3 to) const;

private:
    // Calls action(cell) for every cell the box touches
    template <typename Action>
    void forEachCell(const Box& box, const Action& action) const;
};
