#pragma once
#include <memory>
#include <vector>
#include <GL/glew.h>
#include "engine/body.h"
#include "engine/mesh.h"

// A body that can be drawn
struct Object : Body {
    std::unique_ptr<Mesh> mesh;

    Object(const std::vector<float>& vertices, GLenum m = GL_TRIANGLES);

    void draw(unsigned int shader);

};
