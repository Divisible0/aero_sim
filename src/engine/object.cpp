#include "engine/object.h"
#include <glm/gtc/type_ptr.hpp>


Object::Object(const std::vector<float>& vertices, GLenum m) {
    mesh = std::make_unique<Mesh>(vertices, m);
    if (m == GL_TRIANGLES) readTriangles(vertices);
}

void Object::draw(unsigned int shader) {
    glm::mat4 model = modelMatrix();
    glUniformMatrix4fv(glGetUniformLocation(shader, "model"), 1, GL_FALSE, glm::value_ptr(model));
    mesh->draw();

}
