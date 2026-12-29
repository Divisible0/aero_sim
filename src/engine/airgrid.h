/* --- This was made by Claude --- */

#pragma once
#include <array>
#include <cstdint>
#include <vector>
#include <glm/glm.hpp>
#include "engine/body.h"
#include "engine/box.h"
#include "engine/cubetree.h"

struct Plane { // of the real surface at a wall
    glm::vec3 normal, point;
};

// Divides the air around the objects into cells: cubes that get smaller towards the objects, the ones that touch an object
// are bent, so that they follow its surface. Only shape, no air.
struct AirGrid {
    std::vector<const Body*> objects;
    glm::vec3 wind; // the undisturbed air
    Box box; // the objects never leave it
    float cellSize; // side of the smallest cubes
    glm::vec3 origin; // lowest corner of the air

    struct Cell {
        glm::vec3 middle; // from the lowest corner of its cube
        float volume;
        int cube;
        glm::mat3 toSpeed; // times the air that leaves through each side * where the side is, added up: the speed in the middle
        bool isSqueezed = false; // between surfaces, so its shape is far from a cube
    };
    std::vector<Cell> cells; // the last one stands for all the air outside

    // Between two cells. The area points from the lower to the upper one.
    struct Face {
        int lower, upper;
        int cube; // the smaller one of the two cubes
        int side; // of this cube: 0 to 5, lower and upper side along each axis
        glm::vec3 area;
        glm::vec3 fromLower, fromUpper; // from the middles of the cells to the middle of the face
        float weight; // air it lets through for a difference of the pressure, 0 if the speed of the wind is given
        glm::vec3 skew; // rest of the area, because the line between the middles isn't at a right angle to the face
    };
    std::vector<Face> faces;

    // Side of a cell that is closed by an object. The area points into the object.
    struct Wall {
        int cell;
        glm::vec3 area;
        glm::vec3 fromCell; // from the middle of the cell to the middle of the wall
        glm::vec3 point; // where the real surface is
        const Body* body;
    };
    std::vector<Wall> walls; // sorted by cell

    // What a cell has around it
    struct Side {
        int face;
        int other; // cell on the other side
        float outwards; // 1 if the area of the face points out of the cell, otherwise -1
        glm::vec3 slope; // times the difference to the other cell, added up over all sides: how a value changes in space
    };
    std::vector<Side> sides; // sorted by cell
    std::vector<int> firstSide; // of a cell, the next number is the end
    std::vector<int> firstWall;

    AirGrid(const Box& box, const std::vector<const Body*>& objects, glm::vec3 wind);

    int outside() const { return int(cells.size()) - 1; }
    int cellIn(glm::ivec3 place) const; // -1 inside an object
    int cellAt(glm::vec3 position) const;
    int nearestCell(glm::vec3 position) const; // the bent cells reach into the cubes next to them. -1 deep inside an object
    glm::vec3 middle(int cell) const; // in the world
    glm::vec3 toSide(const Side& side) const { // from the middle of the cell to the middle of the face
        return side.outwards > 0.0f ? faces[side.face].fromLower : faces[side.face].fromUpper;
    }
    const CubeTree::Cube& cubeOf(int cell) const { return tree.cubes[cells[cell].cube]; }

private:
    // Where a line between the centers of two of the smallest cubes crosses the surface
    struct Crossing {
        int cube;
        int side; // 0 to 5
        glm::vec3 normal; // of the real surface
        glm::vec3 point; // in smallest cubes
        float distance; // from the center of the cube
        const Body* body;
    };
    struct Pull { // of a wall on one of its corners
        glm::ivec3 corner;
        int cube;
        glm::vec3 normal, point;
    };
    using Corners = std::array<glm::dvec3, 3>; // of a triangle, in smallest cubes
    struct Quad { // side of a cube, its corners are moved to the surface
        glm::vec3 area; // points along the axis
        glm::vec3 middle; // from the lowest corner of the cube
    };

    CubeTree tree;
    std::vector<int> cellOf; // number of the cell in each cube, -1 inside an object
    std::vector<Crossing> crossings; // sorted by cube and side, each side once
    std::vector<std::uint8_t> closed; // sides of each cube, one bit for each
    std::vector<int> bentIn; // number of the moves of each cube, -1 if it isn't bent
    std::vector<std::array<glm::vec3, 8>> moves; // of its corners to the surface, in smallest cubes

    CubeTree makeTree(const Box& reach);
    std::vector<Corners> cornersInCubes(const Body& body) const;
    void findCrossings();
    void crossTriangle(const Corners& triangle, const Body* body);
    void addCrossing(int axis, glm::dvec3 point, glm::dvec3 normal, const Body* body);
    bool windIsGiven(int cube, int side) const;

    void connectCubes();
    void closeTrappedAir();
    void moveCorners();
    void moveCorner(const Pull* pulls, int count);
    std::array<int, 8> groupsAround(const std::array<int, 8>& cubes) const;
    static std::vector<Plane> planesOfGroup(int wanted, const std::array<int, 8>& cubes, const std::array<int, 8>& group,
                                            const Pull* pulls, int count);
    void storeMove(int cube, int corner, glm::vec3 move);
    bool isBroken(int cube) const;
    void repairCells();
    glm::vec3 corner(int cube, glm::ivec3 part) const;
    std::array<glm::vec3, 4> cornersOf(int cube, int side) const;
    Quad quad(int cube, int side) const;
    glm::vec3 centerOf(int cube) const;
    static float pyramidVolume(const Quad& base, int side, glm::vec3 center);
    glm::vec3 fromMiddle(int cell, int cube, glm::vec3 point) const;
    void shapeCells();
    void shapeFaces();
    void shapeWalls();
    void sortSides();
    void findSlopes();
    void findSpeeds();
    void limitSpeedEnergy(int cell);
    void markSqueezedCells();
};
