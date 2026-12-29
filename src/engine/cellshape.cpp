/* --- This was made by Claude --- */

// Second part of AirGrid: bends the cells to the surface and measures them

#include "engine/airgrid.h"
#include <algorithm>
#include <cmath>
#include <tuple>

static const float farthestMove = 1.2f; // of a corner, in cubes
static const float stepBack = 0.5f; // part of its move a corner keeps if a cell around it is broken
static const int repairRounds = 8;
static const float smallestVolume = 0.1f; // of a cell, in cubes

static const float smallestStraight = 0.3f; // cosine of the angle between a face and the line through it
static const float largestGift = 1.25f; // energy a cell gives to its sides, as part of what it has
static const float largestSkew = 1.0f; // as part of the area

// The place nearest to all planes, found in several careful steps so that a corner doesn't slide along a flat surface
static glm::vec3 nearestTo(const std::vector<Plane>& planes, glm::vec3 place) {
    for (int step = 0; step < 8; step++) {
        glm::mat3 normals(1.0f);
        glm::vec3 distances(0.0f);
        for (const Plane& p : planes) {
            normals += glm::outerProduct(p.normal, p.normal);
            distances += p.normal * glm::dot(p.normal, p.point - place);
        }
        place += glm::inverse(normals) * distances;
    }
    return place;
}

// From the corner to the planes, but not farther than allowed
static glm::vec3 limitedMove(const std::vector<Plane>& planes, glm::ivec3 place, bool isOnGround) {
    glm::vec3 move = nearestTo(planes, place) - glm::vec3(place);
    move *= farthestMove / std::max(glm::length(move), farthestMove);
    if (isOnGround) move.y = std::max(move.y, float(-place.y)); // not below the ground
    return move;
}

static bool isBefore(glm::ivec3 a, glm::ivec3 b) {
    return std::tie(a.z, a.y, a.x) < std::tie(b.z, b.y, b.x);
}

// Moves the corners of all walls onto the real surface
void AirGrid::moveCorners() {
    std::vector<Pull> pulls;
    for (const Crossing& c : crossings) {
        int axis = c.side / 2;
        for (int k = 0; k < 4; k++) {
            glm::ivec3 place = tree.cubes[c.cube].place;
            place[axis] += c.side % 2;
            place[(axis + 1) % 3] += k % 2;
            place[(axis + 2) % 3] += k / 2;
            pulls.push_back({place, c.cube, c.normal, c.point});
        }
    }
    std::sort(pulls.begin(), pulls.end(), [&](const Pull& a, const Pull& b) { return isBefore(a.corner, b.corner); });

    bentIn.assign(tree.cubes.size(), -1);
    for (size_t first = 0; first < pulls.size();) {
        size_t end = first + 1;
        while (end < pulls.size() && pulls[end].corner == pulls[first].corner) end++;
        moveCorner(pulls.data() + first, end - first);
        first = end;
    }
}

// The 8 cubes around a corner share it only if the air connects them. So on a thin wing, the air on each side has its own
// corner, which lies on its side of the surface.
void AirGrid::moveCorner(const Pull* pulls, int count) {
    glm::ivec3 place = pulls[0].corner;
    std::array<int, 8> cubes;
    for (int k = 0; k < 8; k++) cubes[k] = tree.cubeAt(place - 1 + CubeTree::part(k));
    std::array<int, 8> group = groupsAround(cubes);

    for (int k = 0; k < 8; k++) {
        if (cubes[k] < 0 || cellOf[cubes[k]] < 0) continue;
        std::vector<Plane> planes = planesOfGroup(group[k], cubes, group, pulls, count);
        storeMove(cubes[k], 7 - k, limitedMove(planes, place, origin.y <= 0.0f)); // it is the opposite corner of the cube
    }
}

// Which of the 8 cubes around a corner the air connects, they get the same number
std::array<int, 8> AirGrid::groupsAround(const std::array<int, 8>& cubes) const {
    std::array<int, 8> group;
    for (int k = 0; k < 8; k++) group[k] = k;
    for (int round = 0; round < 3; round++) { // the longest way around a corner has 3 steps in each half
        for (int k = 0; k < 8; k++) {
            for (int axis = 0; axis < 3; axis++) {
                int next = k ^ 1 << axis;
                bool upper = next > k;
                if (cubes[k] < 0 || cubes[next] < 0 || closed[cubes[k]] >> (2 * axis + upper) & 1) continue;
                group[k] = group[next] = std::min(group[k], group[next]);
            }
        }
    }
    return group;
}

// Of the walls that belong to the cubes of this group
std::vector<Plane> AirGrid::planesOfGroup(int wanted, const std::array<int, 8>& cubes, const std::array<int, 8>& group,
                                          const Pull* pulls, int count) {
    std::vector<Plane> planes;
    for (int i = 0; i < count; i++) {
        int in = std::find(cubes.begin(), cubes.end(), pulls[i].cube) - cubes.begin();
        if (group[in] == wanted) planes.push_back({pulls[i].normal, pulls[i].point});
    }
    return planes;
}

void AirGrid::storeMove(int cube, int corner, glm::vec3 move) {
    int& bent = bentIn[cube];
    if (bent < 0) {
        bent = moves.size();
        moves.push_back({});
    }
    moves[bent][corner] = move;
}

glm::vec3 AirGrid::centerOf(int cube) const {
    glm::vec3 center(0.0f);
    for (int k = 0; k < 8; k++) center += corner(cube, CubeTree::part(k)) / 8.0f;
    return center;
}

// Of the pyramid from the center to a side
float AirGrid::pyramidVolume(const Quad& base, int side, glm::vec3 center) {
    return glm::dot(base.area, base.middle - center) / (side % 2 ? 3.0f : -3.0f);
}

// Air can only flow through a cell as it should if none of its open sides lies behind its center, and if enough of it is left
bool AirGrid::isBroken(int cube) const {
    if (cellOf[cube] < 0) return false;
    glm::vec3 center = centerOf(cube);
    float volume = 0.0f;
    for (int side = 0; side < 6; side++) {
        float pyramid = pyramidVolume(quad(cube, side), side, center);
        if (pyramid < 0.0f && !(closed[cube] >> side & 1)) return true;
        volume += pyramid;
    }
    return volume < smallestVolume * cellSize * cellSize * cellSize;
}

// Moving corners can break a cell. Then its corners go halfway back until it is fine again, so the shape is a little less exact
// there. Other mesh generators do the same.
void AirGrid::repairCells() {
    for (int round = 0; round < repairRounds; round++) {
        std::vector<glm::ivec3> corners; // of the broken cells
        for (size_t i = 0; i < tree.cubes.size(); i++) {
            if (bentIn[i] < 0 || !isBroken(i)) continue;
            for (int k = 0; k < 8; k++) corners.push_back(tree.cubes[i].place + CubeTree::part(k) * tree.cubes[i].size);
        }
        if (corners.empty()) return;

        std::sort(corners.begin(), corners.end(), isBefore);
        for (size_t i = 0; i < tree.cubes.size(); i++) {
            if (bentIn[i] < 0) continue;
            for (int k = 0; k < 8; k++) {
                glm::ivec3 place = tree.cubes[i].place + CubeTree::part(k) * tree.cubes[i].size;
                if (std::binary_search(corners.begin(), corners.end(), place, isBefore)) moves[bentIn[i]][k] *= stepBack;
            }
        }
    }
}

// Of a cube, from its place, in the world's size
glm::vec3 AirGrid::corner(int cube, glm::ivec3 part) const {
    glm::vec3 corner = part * tree.cubes[cube].size;
    if (bentIn[cube] >= 0) corner += moves[bentIn[cube]][part.x + 2 * part.y + 4 * part.z];
    return corner * cellSize;
}

// Goes around the side, seen against its axis
std::array<glm::vec3, 4> AirGrid::cornersOf(int cube, int side) const {
    glm::ivec3 first(0);
    glm::ivec3 u(0);
    glm::ivec3 v(0);
    first[side / 2] = side % 2;
    u[(side / 2 + 1) % 3] = 1;
    v[(side / 2 + 2) % 3] = 1;
    return {corner(cube, first), corner(cube, first + u), corner(cube, first + u + v), corner(cube, first + v)};
}

AirGrid::Quad AirGrid::quad(int cube, int side) const {
    std::array<glm::vec3, 4> corners = cornersOf(cube, side);
    glm::vec3 center = (corners[0] + corners[1] + corners[2] + corners[3]) / 4.0f;

    // Four triangles around the center
    Quad quad = {glm::vec3(0.0f), glm::vec3(0.0f)};
    float total = 0.0f;
    for (int k = 0; k < 4; k++) {
        glm::vec3 from = corners[k];
        glm::vec3 to = corners[(k + 1) % 4];
        glm::vec3 area = glm::cross(from - center, to - center) / 2.0f;
        float size = glm::length(area);
        quad.area += area;
        quad.middle += (from + to + center) / 3.0f * size;
        total += size;
    }
    quad.middle = total > 0.0f ? quad.middle / total : center;
    return quad;
}

// A bent cell is made of pyramids, one from its center to each side
void AirGrid::shapeCells() {
    for (Cell& cell : cells) {
        float length = tree.cubes[cell.cube].size * cellSize;
        cell.middle = glm::vec3(length / 2.0f);
        cell.volume = length * length * length;
        if (bentIn[cell.cube] < 0) continue;

        glm::vec3 center = centerOf(cell.cube);
        float volume = 0.0f;
        glm::vec3 middle(0.0f);
        for (int side = 0; side < 6; side++) {
            Quad base = quad(cell.cube, side);
            float pyramid = pyramidVolume(base, side, center);
            volume += pyramid;
            middle += pyramid * (center + 3.0f * base.middle) / 4.0f;
        }
        float smallest = smallestVolume * cell.volume;
        cell.middle = volume > smallest ? middle / volume : center;
        cell.volume = std::max(volume, smallest);
    }
    cells.push_back({glm::vec3(0.0f), 1.0f, -1, glm::mat3(0.0f)}); // the air outside
}

// To a point that is measured from the lowest corner of a cube
glm::vec3 AirGrid::fromMiddle(int cell, int cube, glm::vec3 point) const {
    glm::vec3 apart = glm::vec3(tree.cubes[cube].place - cubeOf(cell).place) * cellSize;
    return apart + point - cells[cell].middle;
}

void AirGrid::shapeFaces() {
    for (Face& face : faces) {
        Quad between = quad(face.cube, face.side);
        face.area = between.area;
        if (face.lower != outside()) face.fromLower = fromMiddle(face.lower, face.cube, between.middle);
        if (face.upper != outside()) face.fromUpper = fromMiddle(face.upper, face.cube, between.middle);
        if (face.weight == 0.0f) continue;

        glm::vec3 line = face.fromLower - face.fromUpper;
        // The skew is corrected with the pull of the step before, so it has to stay smaller than the flow itself
        float area = glm::length(face.area);
        float distance = std::max(glm::length(line), 0.1f * cellSize);
        float straight = glm::dot(face.area, line) / std::max(area * distance, 1e-20f); // 1 if the line is at a right angle
        face.weight = area / distance / std::max(straight, smallestStraight);
        face.skew = face.area - face.weight * line;
        face.skew *= std::min(1.0f, largestSkew * area / std::max(glm::length(face.skew), 1e-20f));
    }
}

void AirGrid::shapeWalls() {
    for (const Crossing& c : crossings) {
        Quad side = quad(c.cube, c.side);
        int cell = cellOf[c.cube];
        glm::vec3 area = c.side % 2 ? side.area : -side.area;
        walls.push_back({cell, area, fromMiddle(cell, c.cube, side.middle), origin + c.point * cellSize, c.body});
    }
    std::stable_sort(walls.begin(), walls.end(), [](const Wall& a, const Wall& b) { return a.cell < b.cell; });
    firstWall.assign(cells.size() + 1, 0);
    for (const Wall& wall : walls) firstWall[wall.cell + 1]++;
    for (size_t i = 0; i < cells.size(); i++) firstWall[i + 1] += firstWall[i];
}

void AirGrid::sortSides() {
    firstSide.assign(cells.size() + 1, 0);
    for (const Face& face : faces) {
        firstSide[face.lower + 1]++;
        firstSide[face.upper + 1]++;
    }
    for (size_t i = 0; i < cells.size(); i++) firstSide[i + 1] += firstSide[i];

    std::vector<int> next(firstSide.begin(), firstSide.end() - 1);
    sides.resize(2 * faces.size());
    for (size_t f = 0; f < faces.size(); f++) {
        const Face& face = faces[f];
        sides[next[face.lower]++] = {int(f), face.upper, 1.0f, glm::vec3(0.0f)};
        sides[next[face.upper]++] = {int(f), face.lower, -1.0f, glm::vec3(0.0f)};
    }
}

// Least squares: the slope that fits best to all cells around
void AirGrid::findSlopes() {
    for (int i = 0; i < outside(); i++) {
        glm::mat3 sum(0.001f * cells[i].volume); // a little, for cells that are almost closed
        for (int s = firstSide[i]; s < firstSide[i + 1]; s++) {
            const Face& face = faces[sides[s].face];
            if (sides[s].other == outside()) continue;
            glm::vec3 line = sides[s].outwards * (face.fromLower - face.fromUpper);
            sum += face.weight * glm::outerProduct(line, line);
            sides[s].slope = face.weight * line;
        }
        // Divided by the volume and back, otherwise the determinant of small cells becomes 0
        glm::mat3 toSlope = glm::inverse(sum / cells[i].volume) / cells[i].volume;
        for (int s = firstSide[i]; s < firstSide[i + 1]; s++) sides[s].slope = toSlope * sides[s].slope;
    }
}

// How much a symmetric matrix stretches a vector at most
static float largestStretch(const glm::mat3& matrix) {
    glm::vec3 direction(1.0f, 0.7f, 0.4f);
    float stretch = 0.0f;
    for (int round = 0; round < 20; round++) {
        direction = matrix * direction;
        stretch = glm::length(direction);
        if (stretch == 0.0f) return 0.0f;
        direction /= stretch;
    }
    return stretch;
}

// The speed of a cell can't hold more energy than the air that flows through its sides. In a cube, both are equal.
void AirGrid::limitSpeedEnergy(int i) {
    Cell& cell = cells[i];
    glm::mat3 held(0.0f);
    for (int s = firstSide[i]; s < firstSide[i + 1]; s++) {
        const Face& face = faces[sides[s].face];
        if (face.weight == 0.0f) continue; // the wind stays
        glm::vec3 part = cell.toSpeed * toSide(sides[s]);
        held += face.weight * cell.volume * glm::outerProduct(part, part);
    }
    cell.toSpeed /= std::sqrt(std::max(largestStretch(held), 1.0f));
}

// A squeezed cell would give its sides more energy than it has
void AirGrid::markSqueezedCells() {
    for (int i = 0; i < outside(); i++) {
        Cell& cell = cells[i];
        glm::mat3 given(0.0f);
        for (int s = firstSide[i]; s < firstSide[i + 1]; s++) {
            const Face& face = faces[sides[s].face];
            if (face.weight == 0.0f) continue;
            given += glm::outerProduct(face.area, face.area) / (2.0f * face.weight * cell.volume);
        }
        cell.isSqueezed = largestStretch(given) > largestGift;
    }
}

// What comes in on one side and leaves on the other one moves by the distance between them. For flat sides, the sum is the
// volume of the cell, but the sides of a bent cell are not always flat.
void AirGrid::findSpeeds() {
    for (int i = 0; i < outside(); i++) {
        glm::mat3 sum(0.0f);
        for (int s = firstSide[i]; s < firstSide[i + 1]; s++) {
            const Face& face = faces[sides[s].face];
            sum += glm::outerProduct(toSide(sides[s]), sides[s].outwards * face.area);
        }
        for (int w = firstWall[i]; w < firstWall[i + 1]; w++) sum += glm::outerProduct(walls[w].fromCell, walls[w].area);
        cells[i].toSpeed = glm::inverse(sum / cells[i].volume) / cells[i].volume; // as in findSlopes
        limitSpeedEnergy(i);
    }
}
