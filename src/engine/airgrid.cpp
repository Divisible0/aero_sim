/* --- This was made by Claude --- */

#include "engine/airgrid.h"
#include <algorithm>
#include <cassert>
#include <cmath>
#include <limits>
#include <numeric>
#include <stdexcept>
#include <tuple>

static const float cellsAlongObject = 100.0f; // smallest cubes along its longest side
static const float airMargin = 8.0f; // air around the objects, as part of their longest side
static const int largestCubes = 4; // along the longest side of the air, at least
static const glm::dvec3 shift(0.000011, 0.000017, 0.000023); // in cubes, so that no line hits an edge of a triangle exactly

AirGrid::AirGrid(const Box& box, const std::vector<const Body*>& objects, glm::vec3 wind)
    : objects(objects), wind(wind), box(box), tree(makeTree(box)) {
    findCrossings();
    connectCubes();
    closeTrappedAir();
    moveCorners();
    repairCells();
    shapeCells();
    shapeFaces();
    shapeWalls();
    sortSides();
    findSlopes();
    findSpeeds();
    markSqueezedCells();
}

CubeTree AirGrid::makeTree(const Box& reach) {
    if (reach.max.y <= 0.0f) throw std::runtime_error("The model is below the ground");
    Box air = reach.grown(airMargin * reach.longestSide());
    air.min.y = std::max(air.min.y, 0.0f);
    cellSize = reach.longestSide() / cellsAlongObject;
    origin = air.min;

    int halvings = std::max(0, int(std::log2(air.longestSide() / cellSize / largestCubes)));
    glm::ivec3 size(glm::ceil((air.max - air.min) / (cellSize * float(1 << halvings))));
    std::vector<Triangle> surface;
    for (const Body* body : objects) {
        for (const Corners& c : cornersInCubes(*body)) surface.push_back({c[0], c[1], c[2]});
    }
    return CubeTree(size, halvings, surface);
}

// Exact enough (double) that no line slips through between two triangles
std::vector<AirGrid::Corners> AirGrid::cornersInCubes(const Body& body) const {
    glm::dmat4 model = body.modelMatrix();
    auto inCubes = [&](glm::vec3 corner) {
        glm::dvec3 position = model * glm::dvec4(corner, 1.0);
        return (position - glm::dvec3(origin)) / double(cellSize) + shift;
    };
    std::vector<Corners> triangles;
    for (const Triangle& t : body.triangles) triangles.push_back({inCubes(t.a), inCubes(t.b), inCubes(t.c)});
    return triangles;
}

// Follows the lines through the centers of the smallest cubes. If one crosses a surface between two centers, the side
// between them is closed, so a wing is never too thin for the grid.
void AirGrid::findCrossings() {
    closed.assign(tree.cubes.size(), 0);
    for (const Body* body : objects) {
        for (const Corners& triangle : cornersInCubes(*body)) crossTriangle(triangle, body);
    }

    // If several surfaces cross a side, the one next to the center of the cube counts
    auto order = [](const Crossing& c) { return std::tie(c.cube, c.side, c.distance); };
    std::sort(crossings.begin(), crossings.end(), [&](const Crossing& a, const Crossing& b) { return order(a) < order(b); });
    auto isSameSide = [](const Crossing& a, const Crossing& b) { return a.cube == b.cube && a.side == b.side; };
    crossings.erase(std::unique(crossings.begin(), crossings.end(), isSameSide), crossings.end());
}

void AirGrid::crossTriangle(const Corners& triangle, const Body* body) {
    const auto& [a, b, c] = triangle;
    const glm::dvec3 normal = glm::cross(b - a, c - a);
    const glm::dvec3 low = glm::ceil(glm::min(a, glm::min(b, c)) - 0.5) + 0.5;
    const glm::dvec3 high = glm::max(a, glm::max(b, c));

    for (int axis = 0; axis < 3; axis++) {
        int u = (axis + 1) % 3;
        int v = (axis + 2) % 3;
        glm::dvec3 point(0.0);
        auto isInside = [&](glm::dvec3 from, glm::dvec3 to) {
            return glm::cross(to - from, point - from)[axis] * normal[axis] > 0.0;
        };
        for (point[v] = low[v]; point[v] <= high[v]; point[v]++) {
            for (point[u] = low[u]; point[u] <= high[u]; point[u]++) {
                if (!isInside(a, b) || !isInside(b, c) || !isInside(c, a)) continue;
                point[axis] = a[axis] - (normal[u] * (point[u] - a[u]) + normal[v] * (point[v] - a[v])) / normal[axis];
                addCrossing(axis, point, glm::normalize(normal), body);
            }
        }
    }
}

// Closes the sides of the two cubes, the one the surface faces to is in the air
void AirGrid::addCrossing(int axis, glm::dvec3 point, glm::dvec3 normal, const Body* body) {
    glm::ivec3 upper(glm::floor(point));
    upper[axis] = int(std::ceil(point[axis] - 0.5));
    glm::ivec3 lower = upper;
    lower[axis]--;

    int below = tree.cubeAt(lower);
    int above = tree.cubeAt(upper);
    if (below < 0 || above < 0) return;
    assert(tree.cubes[below].size == 1 && tree.cubes[above].size == 1);
    closed[below] |= 2 << 2 * axis;
    closed[above] |= 1 << 2 * axis;

    bool enters = normal[axis] < 0.0;
    int cube = enters ? below : above;
    float distance = std::abs(point[axis] - (enters ? lower : upper)[axis] - 0.5);
    crossings.push_back({cube, 2 * axis + enters, normal, point, distance, body});
}

// At the ground and where the wind comes in
bool AirGrid::windIsGiven(int cube, int side) const {
    int axis = side / 2;
    bool upper = side % 2;
    bool ground = side == 2 && origin.y <= 0.0f && tree.cubes[cube].place.y == 0;
    return ground || (upper ? wind[axis] < 0.0f : wind[axis] > 0.0f);
}

// Makes the faces between the cubes. The smaller one of two cubes makes it, or the lower one if they are equal.
void AirGrid::connectCubes() {
    int outside = tree.cubes.size();
    for (int i = 0; i < outside; i++) {
        const CubeTree::Cube& cube = tree.cubes[i];
        for (int side = 0; side < 6; side++) {
            int axis = side / 2;
            bool upper = side % 2;
            glm::ivec3 beside = cube.place;
            beside[axis] += upper ? cube.size : -1;
            int other = tree.cubeAt(beside);
            if (other >= 0) {
                int size = tree.cubes[other].size;
                if (size < cube.size || (size == cube.size && !upper)) continue;
                assert(size <= 2 * cube.size);
                if (closed[i] >> side & 1) continue;
            }

            Face face = {};
            face.cube = i;
            face.side = side;
            face.weight = other < 0 && windIsGiven(i, side) ? 0.0f : 1.0f;
            if (other < 0) other = outside;
            face.lower = upper ? i : other;
            face.upper = upper ? other : i;
            faces.push_back(face);
        }
    }
}

// Leaves out everything the air can't reach from the free sides: the inside of the objects and air that is trapped in
// them. Its pressure would have no solution.
void AirGrid::closeTrappedAir() {
    int outside = tree.cubes.size();
    std::vector<int> group(outside + 1); // points to another cube it is connected to, the first one points to itself
    std::iota(group.begin(), group.end(), 0);
    auto firstOf = [&](int i) {
        while (group[i] != i) i = group[i] = group[group[i]]; // ends, because the numbers get smaller
        return i;
    };
    for (const Face& face : faces) {
        if (face.weight == 0.0f) continue;
        int a = firstOf(face.lower);
        int b = firstOf(face.upper);
        group[std::max(a, b)] = std::min(a, b);
    }

    cellOf.assign(outside, -1);
    int free = firstOf(outside);
    for (int i = 0; i < outside; i++) {
        if (firstOf(i) != free) continue;
        cellOf[i] = cells.size();
        cells.push_back({glm::vec3(0.0f), 0.0f, i, glm::mat3(0.0f)});
    }

    int last = cells.size();
    auto isTrapped = [&](int cube) { return cube != outside && cellOf[cube] < 0; };
    faces.erase(std::remove_if(faces.begin(), faces.end(), [&](const Face& f) { return isTrapped(f.lower) || isTrapped(f.upper); }), faces.end());
    crossings.erase(std::remove_if(crossings.begin(), crossings.end(), [&](const Crossing& c) { return isTrapped(c.cube); }), crossings.end());
    for (Face& face : faces) {
        face.lower = face.lower == outside ? last : cellOf[face.lower];
        face.upper = face.upper == outside ? last : cellOf[face.upper];
    }
}

int AirGrid::cellIn(glm::ivec3 place) const {
    int cube = tree.cubeAt(place);
    return cube < 0 ? outside() : cellOf[cube];
}

int AirGrid::cellAt(glm::vec3 position) const {
    return cellIn(glm::ivec3(glm::floor((position - origin) / cellSize)));
}

int AirGrid::nearestCell(glm::vec3 position) const {
    int nearest = cellAt(position);
    if (nearest >= 0) return nearest;
    float shortest = std::numeric_limits<float>::max();
    for (int k = 0; k < 27; k++) { // the cubes around it
        glm::vec3 beside = position + glm::vec3(glm::ivec3(k % 3, k / 3 % 3, k / 9) - 1) * cellSize;
        int cell = cellAt(beside);
        if (cell < 0 || cell == outside() || glm::distance(middle(cell), position) >= shortest) continue;
        shortest = glm::distance(middle(cell), position);
        nearest = cell;
    }
    return nearest;
}

glm::vec3 AirGrid::middle(int cell) const {
    return origin + glm::vec3(tree.cubes[cells[cell].cube].place) * cellSize + cells[cell].middle;
}
