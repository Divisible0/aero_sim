/* --- This was made by Claude --- */

#include "engine/pressure.h"
#include <cassert>
#include <cmath>
#include "engine/parallel.h"

static const int maxRounds = 100;
static const int maxLevels = 24;
static const int smallestLevel = 50; // cells
static const int sweeps = 2; // before and after the larger blocks
static const int lastSweeps = 40; // on the largest blocks
static const float damping = 0.8f; // of a sweep, without it neighbors would jump back and forth

PressureSolver::PressureSolver(const AirGrid& grid) {
    levels.push_back(firstLevel(grid));
    std::vector<Place> places;
    int largest = 1;
    for (int i = 0; i < grid.outside(); i++) {
        const CubeTree::Cube& cube = grid.cubeOf(i);
        places.push_back({cube.place, cube.size});
        largest = std::max(largest, cube.size);
    }
    for (int size = 2; size <= largest && int(levels.size()) < maxLevels && levels.back().count() > smallestLevel; size *= 2) {
        places = join(levels.back(), places, size);
        levels.push_back(blocksOf(levels.back(), places.size()));
    }
    for (Level& level : levels) {
        level.pressure.resize(level.count());
        level.surplus.resize(level.count());
        level.left.resize(level.count());
    }
    applied.resize(levels[0].count());
    direction.resize(levels[0].count());
}

PressureSolver::Level PressureSolver::firstLevel(const AirGrid& grid) {
    Level level;
    level.firstLink.push_back(0);
    for (int i = 0; i < grid.outside(); i++) {
        float sum = 0.0f;
        for (int s = grid.firstSide[i]; s < grid.firstSide[i + 1]; s++) {
            float weight = grid.faces[grid.sides[s].face].weight;
            sum += weight;
            if (grid.sides[s].other != grid.outside()) level.links.push_back({grid.sides[s].other, weight});
        }
        level.weight.push_back(sum);
        level.firstLink.push_back(level.links.size());
    }
    return level;
}

// Joins the cells in every cube of this size. Cells that are not connected, such as the ones on both sides of a thin wing,
// stay apart. The cells of a cube always follow each other.
std::vector<PressureSolver::Place> PressureSolver::join(Level& level, const std::vector<Place>& places, int size) {
    std::vector<Place> blocks;
    level.block.resize(level.count());
    int first = 0; // cell of the cube
    for (int i = 0; i < level.count(); i++) {
        glm::ivec3 cube = places[i].corner / size;
        if (places[i].size >= size) {
            level.block[i] = blocks.size();
            blocks.push_back(places[i]);
            continue;
        }
        if (places[first].size >= size || places[first].corner / size != cube) first = i;

        int block = blocks.size();
        for (int k = level.firstLink[i]; k < level.firstLink[i + 1]; k++) {
            int other = level.links[k].other;
            if (other >= first && other < i) block = std::min(block, level.block[other]);
        }
        level.block[i] = block;
        if (block == int(blocks.size())) blocks.push_back({cube * size, size});
    }
    return blocks;
}

PressureSolver::Level PressureSolver::blocksOf(const Level& level, int count) {
    std::vector<std::vector<int>> cells(count);
    for (int i = 0; i < level.count(); i++) cells[level.block[i]].push_back(i);

    Level blocks;
    blocks.firstLink.push_back(0);
    std::vector<int> linkTo(count, -1);
    for (int b = 0; b < count; b++) {
        int first = blocks.links.size();
        float weight = 0.0f;
        for (int i : cells[b]) {
            weight += level.weight[i];
            for (int k = level.firstLink[i]; k < level.firstLink[i + 1]; k++) {
                int other = level.block[level.links[k].other];
                if (other == b) {
                    weight -= level.links[k].weight;
                } else if (linkTo[other] >= first) {
                    blocks.links[linkTo[other]].weight += level.links[k].weight;
                } else {
                    linkTo[other] = blocks.links.size();
                    blocks.links.push_back({other, level.links[k].weight});
                }
            }
        }
        blocks.weight.push_back(weight);
        blocks.firstLink.push_back(blocks.links.size());
    }
    return blocks;
}

// The surplus that a pressure pushes out of every cell
void PressureSolver::apply(const Level& level, const std::vector<float>& pressure, std::vector<float>& result) {
    forEach(level.count(), [&](int i) {
        float sum = level.weight[i] * pressure[i];
        for (int k = level.firstLink[i]; k < level.firstLink[i + 1]; k++) sum -= level.links[k].weight * pressure[level.links[k].other];
        result[i] = sum;
    });
}

// Every cell takes the pressure that would be right if its neighbors were right
void PressureSolver::sweep(Level& level, int sweeps) {
    for (int k = 0; k < sweeps; k++) {
        apply(level, level.pressure, level.left);
        forEach(level.count(), [&](int i) { level.pressure[i] += damping * (level.surplus[i] - level.left[i]) / level.weight[i]; });
    }
}

// One way down to the largest blocks and back up
void PressureSolver::improve() {
    int last = levels.size() - 1;
    for (int l = 0; l <= last; l++) {
        Level& level = levels[l];
        std::fill(level.pressure.begin(), level.pressure.end(), 0.0f);
        sweep(level, l == last ? lastSweeps : sweeps);
        if (l == last) break;
        apply(level, level.pressure, level.left);
        std::vector<float>& next = levels[l + 1].surplus;
        std::fill(next.begin(), next.end(), 0.0f);
        for (int i = 0; i < level.count(); i++) next[level.block[i]] += level.surplus[i] - level.left[i];
    }
    for (int l = last - 1; l >= 0; l--) {
        Level& level = levels[l];
        forEach(level.count(), [&](int i) { level.pressure[i] += levels[l + 1].pressure[level.block[i]]; });
        sweep(level, sweeps);
    }
}

// Conjugate gradients: every round goes into a new direction that doesn't spoil the ones before
int PressureSolver::solve(const std::vector<float>& surplus, const std::vector<float>& allowed, std::vector<float>& pressure) {
    Level& cells = levels[0];
    int count = cells.count();
    assert(int(surplus.size()) >= count && int(pressure.size()) >= count);
    apply(cells, pressure, applied);
    forEach(count, [&](int i) { cells.surplus[i] = surplus[i] - applied[i]; });

    double before = 0.0;
    for (int round = 0; round < maxRounds; round++) {
        if (largestOf(count, [&](int i) { return std::abs(cells.surplus[i]) / allowed[i]; }) <= 1.0f) return round;
        improve();
        double gain = sumOf(count, [&](int i) { return double(cells.surplus[i]) * cells.pressure[i]; });
        float keep = round == 0 ? 0.0f : float(gain / before);
        forEach(count, [&](int i) { direction[i] = cells.pressure[i] + keep * direction[i]; });
        apply(cells, direction, applied);
        double resistance = sumOf(count, [&](int i) { return double(direction[i]) * applied[i]; });
        if (gain <= 0.0 || resistance <= 0.0) return round; // nothing left to improve
        float length = float(gain / resistance);
        forEach(count, [&](int i) {
            pressure[i] += length * direction[i];
            cells.surplus[i] -= length * applied[i];
        });
        before = gain;
    }
    return maxRounds;
}
