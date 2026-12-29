/* --- This was made by Claude --- */

#pragma once
#include <functional>
#include <vector>
#include <glm/glm.hpp>
#include "engine/airgrid.h"
#include "engine/pressure.h"

// Calculates how the air flows around the objects (Navier-Stokes equations for incompressible air). What a cell gains is
// what comes in through its sides (finite volumes):
//
//     change of velocity = -(velocity * gradient) velocity - gradient(pressure) + viscosity * laplace(velocity)
//     divergence(velocity) = 0
struct AirFlow {
    AirGrid grid;
    float viscosity = 0.000015f; // of air, in m^2/s

    std::vector<float> flow; // air through the faces, in m^3/s. Everything else follows from it
    std::vector<glm::vec3> velocity; // in the middle of the cells
    std::vector<float> pressure; // there too, compared to the air outside and divided by the density
    std::vector<glm::vec3> pull; // of the pressure: how it changes in space

    AirFlow(const AirGrid& grid); // starts with the wind that suddenly meets the objects

    // Has to be called when an object has moved. The function gives the velocity of the surface of a body at a point.
    using SurfaceVelocity = std::function<glm::vec3(const Body&, glm::vec3)>;
    void moveObjects(const SurfaceVelocity& surfaceVelocity);

    void update(float dt);

    glm::vec3 velocityAt(glm::vec3 position) const;
    bool isAtSurface(glm::vec3 position) const; // in a cell with a wall

private:
    // A cell with walls
    struct Surface {
        int cell;
        glm::vec3 velocity = glm::vec3(0.0f); // of the surface itself
        glm::vec3 normal = glm::vec3(0.0f); // points into the air
        float area = 0.0f;
        glm::vec3 wind = glm::vec3(0.0f); // the air along the surface, just outside of the slow layer
        float layer = 0.0f; // thickness of the slow air
    };
    struct Upstream { // the surface where the air comes from
        float layer, speed;
        float part; // of the air that comes from a surface
    };
    std::vector<Surface> surfaces;
    std::vector<int> surfaceIn; // number of the surface in a cell, -1 without one
    std::vector<float> wallFlow; // air that a moving surface makes room for

    PressureSolver solver;
    std::vector<glm::mat3> slopes; // how the velocity changes along each axis
    std::vector<glm::vec3> change; // of the velocity in a step, without the pressure
    std::vector<float> surplus, allowed;

    void readGrid(const SurfaceVelocity& surfaceVelocity);
    float flowBefore(const AirFlow& before, int face) const;
    float crossings() const;
    void carry(float dt);
    glm::vec3 gainThroughSides(int cell, float dt) const;
    void rubAtWalls(float dt);
    Upstream findUpstream(const Surface& surface, float distance) const;
    void balance(float dt);
    void findSurplus(float dt);
    glm::vec3 speedIn(int cell) const;
};
