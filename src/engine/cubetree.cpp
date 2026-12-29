/* --- This was made by Claude --- */

#include "engine/cubetree.h"
#include <cassert>
#include <numeric>
#include "engine/parallel.h"

static const float layers = 4.0f; // of equal cubes at least, before they get larger. 2 is the least the grid needs

// The triangle doesn't touch the cube if there is a direction in which they lie side by side. It is enough to look along
// the axes, the normal of the triangle and the directions at a right angle to an edge of both (separating axis theorem).
static bool touches(const Triangle& triangle, glm::vec3 center, float halfSize) {
    const glm::vec3 a = triangle.a - center;
    const glm::vec3 b = triangle.b - center;
    const glm::vec3 c = triangle.c - center;
    auto isBeside = [&](glm::vec3 direction) {
        float reach = halfSize * (std::abs(direction.x) + std::abs(direction.y) + std::abs(direction.z));
        glm::vec3 places(glm::dot(a, direction), glm::dot(b, direction), glm::dot(c, direction));
        float low = std::min(places.x, std::min(places.y, places.z));
        float high = std::max(places.x, std::max(places.y, places.z));
        return low > reach || high < -reach;
    };

    if (glm::any(glm::greaterThan(glm::min(a, glm::min(b, c)), glm::vec3(halfSize)))) return false;
    if (glm::any(glm::lessThan(glm::max(a, glm::max(b, c)), glm::vec3(-halfSize)))) return false;
    if (isBeside(glm::cross(b - a, c - a))) return false;
    for (int axis = 0; axis < 3; axis++) {
        glm::vec3 direction(0.0f);
        direction[axis] = 1.0f;
        for (glm::vec3 edge : {b - a, c - b, a - c}) {
            if (isBeside(glm::cross(direction, edge))) return false;
        }
    }
    return true;
}

CubeTree::CubeTree(glm::ivec3 size, int halvings, const std::vector<Triangle>& surface) : size(size), largest(1 << halvings) {
    assert(halvings >= 0 && halvings < 20);
    nodes.resize(size_t(size.x) * size.y * size.z);

    std::vector<int> all(surface.size());
    std::iota(all.begin(), all.end(), 0);
    std::vector<Branch> branches;
    for (size_t root = 0; root < nodes.size(); root++) branches.push_back({int(root), placeOf(root), all});
    for (int half = largest / 2; half >= 1; half /= 2) branches = divide(branches, half, surface);
    numberCubes();
}

glm::ivec3 CubeTree::placeOf(int root) const {
    return glm::ivec3(root % size.x, root / size.x % size.y, root / size.x / size.y) * largest;
}

// Divides the cubes that have a triangle within a few layers of the halves. Returns the halves, which may be divided next.
std::vector<CubeTree::Branch> CubeTree::divide(const std::vector<Branch>& branches, int half, const std::vector<Triangle>& surface) {
    std::vector<std::vector<int>> near(branches.size());
    forEach(branches.size(), [&](int b) {
        glm::vec3 center = glm::vec3(branches[b].place) + float(half);
        for (int i : branches[b].triangles) {
            if (!touches(surface[i], center, half * (1.0f + layers))) continue;
            near[b].push_back(i);
            if (half == 1) break; // the smallest cubes are not divided, so one is enough
        }
    }, 16);

    std::vector<Branch> next;
    for (size_t b = 0; b < branches.size(); b++) {
        if (near[b].empty()) continue;
        int parts = nodes.size();
        nodes[branches[b].node].parts = parts;
        nodes.resize(parts + 8);
        for (int k = 0; k < 8; k++) next.push_back({parts + k, branches[b].place + part(k) * half, near[b]});
    }
    return next;
}

// Goes through all nodes, the halves of a cube right after each other
void CubeTree::numberCubes() {
    struct Visit {
        int node;
        Cube cube;
    };
    std::vector<Visit> open;
    int roots = size.x * size.y * size.z;
    for (int root = roots - 1; root >= 0; root--) open.push_back({root, {placeOf(root), largest}});

    for (size_t visits = 0; visits < nodes.size(); visits++) {
        Visit visit = open.back();
        open.pop_back();
        Node& node = nodes[visit.node];
        if (node.parts < 0) {
            node.cube = cubes.size();
            cubes.push_back(visit.cube);
            continue;
        }
        int half = visit.cube.size / 2;
        for (int k = 7; k >= 0; k--) open.push_back({node.parts + k, {visit.cube.place + part(k) * half, half}});
    }
    assert(open.empty());
}

int CubeTree::cubeAt(glm::ivec3 place) const {
    if (glm::any(glm::lessThan(place, glm::ivec3(0)))) return -1;
    if (glm::any(glm::greaterThanEqual(place, size * largest))) return -1;

    glm::ivec3 root = place / largest;
    int node = root.x + size.x * (root.y + size.y * root.z);
    for (int half = largest / 2; half >= 1 && nodes[node].parts >= 0; half /= 2) {
        glm::ivec3 upper = place / half % 2;
        node = nodes[node].parts + upper.x + 2 * upper.y + 4 * upper.z;
    }
    return nodes[node].cube;
}
