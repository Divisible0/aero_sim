/* --- This was made by Claude --- */

#pragma once
#include <vector>
#include "engine/airgrid.h"

// Finds the pressure that pushes the surplus air out of every cell:
//
//     sum over all sides of weight * (pressure - pressure of the other cell) = surplus
//
// A cell only knows its neighbors, so the pressure would need as many sweeps as there are cells to cross the grid. That's
// why the same is also solved for blocks of cells, which get larger from level to level (multigrid).
struct PressureSolver {
    PressureSolver(const AirGrid& grid);

    // Starts with the pressure that is already there. Allowed is the surplus that may be left in each cell. Returns the
    // number of rounds it took.
    int solve(const std::vector<float>& surplus, const std::vector<float>& allowed, std::vector<float>& pressure);

private:
    struct Link {
        int other;
        float weight;
    };
    struct Level {
        std::vector<int> firstLink; // of a cell, the next number is the end
        std::vector<Link> links;
        std::vector<float> weight; // sum around a cell, with the free sides
        std::vector<int> block; // of the next level, that a cell belongs to
        std::vector<float> pressure, surplus, left;
        int count() const { return int(weight.size()); }
    };
    struct Place { // of a cell or block
        glm::ivec3 corner;
        int size;
    };
    std::vector<Level> levels;
    std::vector<float> applied, direction; // of the conjugate gradients

    static Level firstLevel(const AirGrid& grid);
    static std::vector<Place> join(Level& level, const std::vector<Place>& places, int size);
    static Level blocksOf(const Level& level, int count);
    static void apply(const Level& level, const std::vector<float>& pressure, std::vector<float>& result);
    static void sweep(Level& level, int sweeps);
    void improve();
};
