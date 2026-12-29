/* --- This was made by Claude --- */

#pragma once
#include <vector>
#include <glm/glm.hpp>
#include "engine/triangle.h"

// Fills a box with cubes that halve in size towards a surface. Lengths are in sides of the smallest cube.
struct CubeTree {
    struct Cube {
        glm::ivec3 place; // its lowest corner
        int size;
    };
    std::vector<Cube> cubes; // the ones that are not divided, neighbors mostly follow each other

    // The box has size * 2^halvings of the smallest cubes along each axis
    CubeTree(glm::ivec3 size, int halvings, const std::vector<Triangle>& surface);

    int cubeAt(glm::ivec3 place) const; // its number, -1 outside of the box
    static glm::ivec3 part(int k) { return glm::ivec3(k & 1, k >> 1 & 1, k >> 2); } // the 8 corners of a cube

private:
    struct Node {
        int parts = -1; // the first of its 8 halves, -1 if it isn't divided
        int cube = -1;
    };
    struct Branch { // a node that may be divided
        int node;
        glm::ivec3 place;
        std::vector<int> triangles; // that are near
    };
    glm::ivec3 size;
    int largest; // size of the largest cubes
    std::vector<Node> nodes; // first the largest cubes

    glm::ivec3 placeOf(int root) const;
    std::vector<Branch> divide(const std::vector<Branch>& branches, int half, const std::vector<Triangle>& surface);
    void numberCubes();
};
