#pragma once
#include <vector>
#include <GL/glew.h>

struct Mesh {
    unsigned int VAO; 
    unsigned int VBO;
    int vertexCount;

    Mesh(const std::vector<float>& vertices);
    ~Mesh();

    Mesh(const Mesh&) = delete;
    Mesh& operator=(const Mesh&) = delete;

    void draw();
};
