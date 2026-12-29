/* --- This was made by Claude --- */

#include "engine/airflow.h"
#include <cmath>
#include "engine/parallel.h"

static const float courant = 0.8f; // largest part of its volume that flows through a cell in one step, set by the full cubes
static const int maxSteps = 1000;
static const int startRounds = 5;
static const float imbalance = 0.001f; // of the pressure in a cell, as part of the pressure of the wind

static const float friction = 0.0128f; // of a turbulent layer (Prandtl)
static const float layerLimit = 0.06f; // the air tears off where its layer grows faster (Buri)
static const float layerEdge = 10.0f; // how far the slow air reaches, as part of the thickness its missing momentum has
static const float layerMemory = 3.0f; // the layer doesn't notice changes that are shorter than this, in layers
static const float layerGrowth = 1.25f * friction; // of the layer with the distance (Buri)
static const float fullPart = 0.25f; // of the air has to come from a surface, so that its layer counts fully
static const float largestSpeedup = 10.0f; // ratio of the speed upstream to the speed here
static const float tornShear = 0.5f; // loss where the air tears off (speed^2 / 2), friction can't take more

AirFlow::AirFlow(const AirGrid& grid) : grid(grid), solver(grid) {
    readGrid([](const Body&, glm::vec3) { return glm::vec3(0.0f); });

    // Without wind the air is at rest and there is nothing to solve
    float speed = glm::length(grid.wind);
    if (speed == 0.0f) return;

    // The allowed error is a part of the pressure of the wind, which fits to the time the wind needs to cross a smallest cube.
    // The first solution doesn't know the skew of the faces.
    float time = grid.cellSize / speed;
    for (int round = 0; round < startRounds; round++) {
        for (size_t f = 0; f < grid.faces.size(); f++) flow[f] = glm::dot(grid.faces[f].area, grid.wind);
        std::fill(velocity.begin(), velocity.end(), grid.wind);
        balance(time);
    }
    std::fill(pressure.begin(), pressure.end(), 0.0f);
    std::fill(pull.begin(), pull.end(), glm::vec3(0.0f));
}

void AirFlow::readGrid(const SurfaceVelocity& surfaceVelocity) {
    size_t count = grid.cells.size();
    velocity.assign(count, grid.wind);
    change.assign(count, glm::vec3(0.0f));
    pressure.assign(count, 0.0f);
    pull.assign(count, glm::vec3(0.0f));
    slopes.assign(count, glm::mat3(0.0f));
    surplus.assign(count, 0.0f);
    flow.assign(grid.faces.size(), 0.0f);
    surfaces.clear();
    surfaceIn.assign(count, -1);
    wallFlow.clear();
    for (const AirGrid::Wall& wall : grid.walls) {
        if (surfaceIn[wall.cell] < 0) {
            surfaceIn[wall.cell] = surfaces.size();
            surfaces.push_back({wall.cell});
            surfaces.back().velocity = surfaceVelocity(*wall.body, wall.point);
        }
        Surface& surface = surfaces.back();
        surface.normal -= wall.area;
        surface.area += glm::length(wall.area);
        wallFlow.push_back(glm::dot(wall.area, surface.velocity));
    }
    for (Surface& surface : surfaces) surface.normal /= std::max(glm::length(surface.normal), 1e-20f);
    grownLayers.assign(surfaces.size(), 0.0f);

    fastestSquared = std::max(fastestSquared, glm::dot(grid.wind, grid.wind));
    for (const Surface& surface : surfaces) fastestSquared = std::max(fastestSquared, glm::dot(surface.velocity, surface.velocity));
    share.assign(count, 1.0f); // stays 1 for the air outside
    allowed.resize(count);
    for (size_t i = 0; i < count; i++) allowed[i] = imbalance * fastestSquared * std::cbrt(grid.cells[i].volume);
}

// The cells follow the objects, and the air stays where it is
void AirFlow::moveObjects(const SurfaceVelocity& surfaceVelocity) {
    const AirFlow before = *this;
    grid = AirGrid(grid.box, grid.objects, grid.wind);
    solver = PressureSolver(grid);
    readGrid(surfaceVelocity);
    copyPressure(before);
    forEach(grid.faces.size(), [&](int f) { flow[f] = flowBefore(before, f); });
    forEach(grid.outside(), [&](int i) { velocity[i] = speedIn(i); });
    copyLayers(before);
}

// Pressure and pull of the cell that was at the same place
void AirFlow::copyPressure(const AirFlow& before) {
    forEach(grid.outside(), [&](int i) {
        int old = before.grid.nearestCell(grid.middle(i));
        if (old < 0) return;
        pressure[i] = before.pressure[old];
        pull[i] = before.pull[old];
    });
}

void AirFlow::copyLayers(const AirFlow& before) {
    for (Surface& surface : surfaces) {
        int old = before.grid.nearestCell(grid.middle(surface.cell));
        if (old >= 0 && before.surfaceIn[old] >= 0) surface.layer = before.surfaces[before.surfaceIn[old]].layer;
    }
}

// Air through a face before the objects have moved. Most faces were already there.
float AirFlow::flowBefore(const AirFlow& before, int f) const {
    const AirGrid::Face& face = grid.faces[f];
    if (face.weight == 0.0f) return glm::dot(face.area, grid.wind);
    bool fromLower = face.lower != grid.outside();
    int cell = fromLower ? face.lower : face.upper;
    glm::vec3 fromCell = fromLower ? face.fromLower : face.fromUpper;
    int old = before.grid.cellAt(grid.middle(cell));
    if (old >= 0 && old != before.grid.outside()) {
        for (int s = before.grid.firstSide[old]; s < before.grid.firstSide[old + 1]; s++) {
            const AirGrid::Face& other = before.grid.faces[before.grid.sides[s].face];
            bool isSame = other.side == face.side && other.area == face.area;
            if (isSame && other.fromLower == face.fromLower && other.fromUpper == face.fromUpper) {
                return before.flow[before.grid.sides[s].face];
            }
        }
    }
    return glm::dot(face.area, before.velocityAt(grid.middle(cell) + fromCell));
}

void AirFlow::update(float dt) {
    float left = dt;
    for (int i = 0; i < maxSteps && left > 0.0f; i++) {
        int steps = std::min(1 + int(crossings() * left / courant), maxSteps); // again every time, the air can get faster
        float step = left / steps;
        findShares(step);
        carry(step);
        rubAtWalls(step);
        takeShares(step);
        balance(step);
        left = steps > 1 ? left - step : 0.0f;
    }
}

// How often the air in a cell is replaced per second, at most. It sets the number of steps. Bending leaves some cells with
// little volume, they would make the steps very short. So every cell counts with at least its full cube.
float AirFlow::crossings() const {
    return largestOf(grid.outside(), [&](int i) {
        float length = grid.cubeOf(i).size * grid.cellSize;
        return airThrough(i) / std::max(grid.cells[i].volume, length * length * length);
    });
}

// Air that flows through a cell per second: half of what goes through its sides, because it comes in and leaves
float AirFlow::airThrough(int cell) const {
    float sum = 0.0f;
    for (int s = grid.firstSide[cell]; s < grid.firstSide[cell + 1]; s++) sum += std::abs(flow[grid.sides[s].face]);
    return sum / 2.0f;
}

// A small cell can get more air in a step than it has room for. Then it takes only this part of its change.
void AirFlow::findShares(float dt) {
    forEach(grid.outside(), [&](int i) {
        share[i] = std::min(1.0f, courant * grid.cells[i].volume / std::max(airThrough(i) * dt, 1e-20f));
    });
}

// The rest of the change is what the pressure held against in the last step. So once the flow has settled, where the change
// and the pull of the pressure are equal, the shares don't change the result.
void AirFlow::takeShares(float dt) {
    forEach(grid.outside(), [&](int i) { change[i] = share[i] * change[i] + (1.0f - share[i]) * pull[i] * dt; });
}

// First part of the equation: what the air that flows through the sides brings along
void AirFlow::carry(float dt) {
    forEach(grid.outside(), [&](int i) {
        slopes[i] = glm::mat3(0.0f);
        for (int s = grid.firstSide[i]; s < grid.firstSide[i + 1]; s++) {
            const AirGrid::Side& side = grid.sides[s];
            slopes[i] += glm::outerProduct(velocity[side.other] - velocity[i], side.slope);
        }
    });
    forEach(grid.outside(), [&](int i) { change[i] = gainThroughSides(i, dt) * dt / grid.cells[i].volume; });
}

// The air brings the speed it has at the side in the middle of the step, seen from the cell it comes from (second order).
// Seen from there, it can't be more than halfway to the speed of the next cell, otherwise the air would gain energy on the way.
// In a cell that takes only a share of its change, the step is shorter by the same part.
glm::vec3 AirFlow::gainThroughSides(int cell, float dt) const {
    glm::vec3 gain(0.0f);
    for (int s = grid.firstSide[cell]; s < grid.firstSide[cell + 1]; s++) {
        const AirGrid::Side& side = grid.sides[s];
        const AirGrid::Face& face = grid.faces[side.face];
        bool isUpwards = flow[side.face] > 0.0f;
        int from = isUpwards ? face.lower : face.upper;
        glm::vec3 apart = velocity[isUpwards ? face.upper : face.lower] - velocity[from];
        glm::vec3 toFace = isUpwards ? face.fromLower : face.fromUpper;
        glm::vec3 ahead = slopes[from] * (toFace - velocity[from] * share[from] * dt / 2.0f) - pull[from] * share[from] * dt / 2.0f;
        float over = glm::dot(ahead, apart) - glm::dot(apart, apart) / 2.0f;
        if (over > 0.0f) ahead -= apart * over / std::max(glm::dot(apart, apart), 1e-20f);
        glm::vec3 speed = velocity[from] + ahead;
        gain -= side.outwards * flow[side.face] * (speed - velocity[cell]);
        gain += viscosity * face.weight * (velocity[side.other] - velocity[cell]);
    }
    return gain;
}

// Air sticks to a surface. The slow layer this makes is too thin for the cells, so only its thickness is known. It grows
// through friction, and with the fourth power of the speed where the air outside of it gets slower (Buri):
//
//     layer = thickness * (speed * thickness / viscosity)^(1/4)
//
// Where it grows too fast, the air tears off.
void AirFlow::rubAtWalls(float dt) {
    forEach(surfaces.size(), [&](int s) { surfaces[s].wind = windOutside(surfaces[s]); });

    forEach(surfaces.size(), [&](int s) {
        const Surface& surface = surfaces[s];
        grownLayers[s] = surface.layer;
        float speed = glm::length(surface.wind);
        if (speed == 0.0f) return;

        Growth growth = growLayer(surface, dt);
        grownLayers[s] = growth.layer;
        slowAtSurface(surface, wallShear(speed, growth), dt);
    });
    for (size_t s = 0; s < surfaces.size(); s++) surfaces[s].layer = grownLayers[s];
}

// The air along the surface, just outside of the slow layer
glm::vec3 AirFlow::windOutside(const Surface& surface) const {
    float speed = glm::length(surface.wind);
    float edge = speed > 0.0f ? layerEdge * std::pow(std::pow(surface.layer, 4.0f) * viscosity / speed, 0.2f) : 0.0f;
    glm::vec3 air = velocityAt(grid.middle(surface.cell) + surface.normal * (grid.cellSize + edge)) - surface.velocity;
    return air - surface.normal * glm::dot(surface.normal, air);
}

// Thickness of the layer after a step, the wind must not be 0
AirFlow::Growth AirFlow::growLayer(const Surface& surface, float dt) const {
    float speed = glm::length(surface.wind);
    float distance = std::max(grid.cellSize, layerMemory * surface.layer);
    Upstream before = findUpstream(surface, distance);
    float slower = before.part > 0.0f ? std::min(before.speed / speed, largestSpeedup) : 1.0f;
    float grown = before.layer * std::min(before.part / fullPart, 1.0f) * std::pow(slower, 4.0f) + layerGrowth * distance;
    float layer = surface.layer;
    layer += std::min(speed * dt / distance, 1.0f) * (std::min(grown, grid.box.longestSide()) - surface.layer);
    return {layer, slower, distance};
}

// Friction as part of speed^2. Where the air tears off, it loses as much as at a sharp edge.
float AirFlow::wallShear(float speed, const Growth& growth) const {
    bool tearsOff = growth.layer * (growth.slower - 1.0f) / growth.distance > layerLimit;
    return tearsOff ? tornShear : std::min(friction * std::pow(viscosity / (speed * growth.layer), 0.2f), tornShear);
}

void AirFlow::slowAtSurface(const Surface& surface, float shear, float dt) {
    float speed = glm::length(surface.wind);
    float loss = speed * shear * surface.area * dt / grid.cells[surface.cell].volume;
    change[surface.cell] -= (velocity[surface.cell] - surface.velocity) * std::min(loss, 1.0f);
}

// The layer comes from the surface upstream. What comes from somewhere else is fresh air without a layer.
AirFlow::Upstream AirFlow::findUpstream(const Surface& surface, float distance) const {
    glm::vec3 place = grid.cubeOf(surface.cell).place;
    glm::vec3 from = place - glm::normalize(surface.wind) * distance / grid.cellSize;
    Upstream result = {0.0f, 0.0f, 0.0f};
    for (int k = 0; k < 8; k++) {
        glm::ivec3 beside = glm::ivec3(glm::floor(from)) + CubeTree::part(k);
        int cell = grid.cellIn(beside);
        if (cell < 0 || surfaceIn[cell] < 0) continue;
        const Surface& other = surfaces[surfaceIn[cell]];
        if (glm::dot(other.normal, surface.normal) <= 0.0f) continue;
        if (glm::dot(other.wind, place - glm::vec3(beside)) <= 0.0f) continue;
        glm::vec3 near = 1.0f - glm::abs(from - glm::vec3(beside));
        float weight = near.x * near.y * near.z;
        result.part += weight;
        result.layer += weight * other.layer;
        result.speed += weight * glm::length(other.wind);
    }
    if (result.part > 0.0f) {
        result.layer /= result.part;
        result.speed /= result.part;
    }
    return result;
}

// Second part of the equation: the pressure pushes air out of cells that get too much of it
void AirFlow::balance(float dt) {
    forEach(grid.faces.size(), [&](int f) { flow[f] = estimateFlow(f, dt); });
    findSurplus(dt);
    solver.solve(surplus, allowed, pressure);
    pushFlow(dt);
    updateSpeeds(dt);
}

// Air through a face after a step, before the new pressure
float AirFlow::estimateFlow(int f, float dt) const {
    auto push = [&](int cell) { return grid.cells[cell].volume * glm::transpose(grid.cells[cell].toSpeed) * change[cell]; };
    const AirGrid::Face& face = grid.faces[f];
    float result = flow[f];
    if (face.weight == 0.0f) return result; // the wind stays
    int lower = face.lower == grid.outside() ? face.upper : face.lower;
    int upper = face.upper == grid.outside() ? face.lower : face.upper;

    glm::vec3 gain = (change[lower] + change[upper]) / 2.0f;
    glm::vec3 area = face.weight * (face.fromLower - face.fromUpper) + face.skew; // the same one the pressure pushes on
    result += glm::dot(area, gain) - glm::dot(face.skew, pull[lower] + pull[upper]) / 2.0f * dt;
    if (lower == upper || !(grid.cells[lower].isSqueezed || grid.cells[upper].isSqueezed)) return result;

    // Here, the mean can push the wrong way. Every cell pushes for its own part of the way, the exact opposite of speedIn.
    result += face.weight * (glm::dot(face.fromLower, push(lower) - gain) - glm::dot(face.fromUpper, push(upper) - gain));
    return result;
}

void AirFlow::pushFlow(float dt) {
    forEach(grid.faces.size(), [&](int f) {
        const AirGrid::Face& face = grid.faces[f];
        flow[f] -= face.weight * (pressure[face.upper] - pressure[face.lower]) * dt;
    });
}

// Speed in the middle of the cells from the new flow, and the pull that led there
void AirFlow::updateSpeeds(float dt) {
    forEach(grid.outside(), [&](int i) {
        glm::vec3 before = velocity[i];
        velocity[i] = speedIn(i);
        pull[i] = (before + change[i] - velocity[i]) / dt;
    });
}

// How much more air comes into a cell than leaves it
void AirFlow::findSurplus(float dt) {
    forEach(grid.outside(), [&](int i) {
        float sum = 0.0f;
        for (int s = grid.firstSide[i]; s < grid.firstSide[i + 1]; s++) sum -= grid.sides[s].outwards * flow[grid.sides[s].face];
        for (int w = grid.firstWall[i]; w < grid.firstWall[i + 1]; w++) sum -= wallFlow[w];
        surplus[i] = sum / dt;
    });
}

// Speed that fits to the air that flows through the sides (Perot)
glm::vec3 AirFlow::speedIn(int cell) const {
    glm::vec3 sum(0.0f);
    for (int s = grid.firstSide[cell]; s < grid.firstSide[cell + 1]; s++) {
        const AirGrid::Side& side = grid.sides[s];
        sum += grid.toSide(side) * side.outwards * flow[side.face];
    }
    for (int w = grid.firstWall[cell]; w < grid.firstWall[cell + 1]; w++) sum += grid.walls[w].fromCell * wallFlow[w];
    return grid.cells[cell].toSpeed * sum;
}

// Inside a cell, the speed can't be further from the one in its middle than the speeds of the neighbors are
glm::vec3 AirFlow::velocityAt(glm::vec3 position) const {
    int cell = grid.nearestCell(position);
    if (cell < 0) return glm::vec3(0.0f);
    if (cell == grid.outside()) return grid.wind;
    float farthest = 0.0f;
    for (int s = grid.firstSide[cell]; s < grid.firstSide[cell + 1]; s++) {
        farthest = std::max(farthest, glm::length(velocity[grid.sides[s].other] - velocity[cell]));
    }
    glm::vec3 apart = slopes[cell] * (position - grid.middle(cell));
    return velocity[cell] + apart * std::min(1.0f, farthest / std::max(glm::length(apart), 1e-20f));
}

bool AirFlow::isAtSurface(glm::vec3 position) const {
    int cell = grid.nearestCell(position);
    return cell >= 0 && surfaceIn[cell] >= 0;
}
