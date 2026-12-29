/* --- This was made by Claude --- */

#include "engine/trianglegrid.h"
#include <algorithm>
#include <cmath>

template <typename Action>
void TriangleGrid::forEachCell(const Box& box, const Action& action) const {
    glm::ivec3 first = glm::max(glm::ivec3(glm::floor((box.min - origin) / cellSize)), 0);
    glm::ivec3 last = glm::min(glm::ivec3(glm::floor((box.max - origin) / cellSize)), size - 1);
    for (int z = first.z; z <= last.z; z++) {
        for (int y = first.y; y <= last.y; y++) {
            for (int x = first.x; x <= last.x; x++) action(x + size.x * (y + size.y * z));
        }
    }
}

TriangleGrid::TriangleGrid(const std::vector<Triangle>& triangles, float worldUnit) : triangles(&triangles) {

    tolerance = 0.001f * worldUnit;
    const float padding = 5.0f * tolerance;

    Box box;
    for (const Triangle& t : triangles) {
        for (glm::vec3 corner : {t.a, t.b, t.c}) box.add(corner);
    }
    box = box.grown(padding);

    glm::vec3 extent = box.max - box.min;
    float edge = std::cbrt(extent.x * extent.y * extent.z / triangles.size());
    origin = box.min;
    size = glm::clamp(glm::ivec3(glm::ceil(extent / edge)), glm::ivec3(1), glm::ivec3(256));
    cellSize = extent / glm::vec3(size);

    cellStart.assign(size.x * size.y * size.z + 1, 0);
    for (const Triangle& t : triangles) forEachCell(t.box().grown(padding), [&](int cell) { cellStart[cell + 1]++; });
    for (size_t i = 1; i < cellStart.size(); i++) cellStart[i] += cellStart[i - 1];

    cellTriangles.resize(cellStart.back());
    std::vector<int> next = cellStart;
    for (size_t i = 0; i < triangles.size(); i++) {
        forEachCell(triangles[i].box().grown(padding), [&](int cell) { cellTriangles[next[cell]++] = i; });
    }
}

static void checkTriangle(glm::vec3 from, glm::vec3 to, const Triangle& t, float tolerance, Hit& nearest) {
    glm::vec3 n = glm::cross(t.b - t.a, t.c - t.a);
    float length = glm::length(n);
    if (length == 0.0f) return;
    n /= length;

    // Distances to the surface, positive on the side the path starts on
    float side = glm::dot(from - t.a, n) < 0.0f ? -1.0f : 1.0f;
    float d0 = side * glm::dot(from - t.a, n);
    float d1 = side * glm::dot(to - t.a, n);

    // Hit slightly before the surface, so that rounding errors never end up behind it
    if (d1 >= tolerance || d1 >= d0) return;
    float time = std::max(d0 - tolerance, 0.0f) / (d0 - d1);
    if (time >= nearest.time) return;

    // The triangle has to be where the path meets the surface, or below its end
    glm::vec3 point = from + (to - from) * std::min(d0 / (d0 - d1), 1.0f);
    point -= glm::dot(point - t.a, n) * n;
    auto outside = [&](glm::vec3 start, glm::vec3 end) {
        glm::vec3 edge = end - start;
        return glm::dot(glm::cross(edge, point - start), n) < -tolerance * glm::length(edge);
    };
    if (outside(t.a, t.b) || outside(t.b, t.c) || outside(t.c, t.a)) return;

    Box box = t.box().grown(tolerance);
    if (glm::clamp(point, box.min, box.max) != point) return;

    nearest = {time, side * n};
}

Hit TriangleGrid::findHit(glm::vec3 from, glm::vec3 to) const {
    Hit nearest;
    forEachCell({glm::min(from, to), glm::max(from, to)}, [&](int cell) {
        for (int i = cellStart[cell]; i < cellStart[cell + 1]; i++) {
            checkTriangle(from, to, (*triangles)[cellTriangles[i]], tolerance, nearest);
        }
    });
    return nearest;
}
