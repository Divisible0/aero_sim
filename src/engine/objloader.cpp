/* --- This was made by Claude --- */

#include "engine/objloader.h"
#include <cctype>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <unordered_map>
#include <glm/glm.hpp>

// The rest of a line, because names can contain spaces
static std::string readName(std::istringstream& stream) {
    std::string name;
    std::getline(stream >> std::ws, name);
    while (!name.empty() && std::isspace((unsigned char)name.back())) name.pop_back();
    return name;
}

static std::unordered_map<std::string, glm::vec3> loadMaterials(const std::string& path) {
    std::ifstream file(path);
    if (!file) throw std::runtime_error("Could not open file: " + path);

    std::unordered_map<std::string, glm::vec3> materials;
    std::string name;

    std::string line;
    while (std::getline(file, line)) {
        std::istringstream stream(line);
        std::string type;
        stream >> type;

        if (type == "newmtl") {
            name = readName(stream);
        }
        else if (type == "Kd") {
            glm::vec3 color;
            stream >> color.r >> color.g >> color.b;
            materials[name] = color;
        }
    }

    return materials;
}

// Numbers in the file start at 1, negative ones count back from the last value
static glm::vec3 pick(const std::vector<glm::vec3>& values, const std::string& number) {
    int index = std::stoi(number);
    index = index < 0 ? int(values.size()) + index : index - 1;
    return values.at(index);
}

struct Corner {
    glm::vec3 position;
    glm::vec3 normal; // zero if the file has none
};

// Written as position, position/texture, position//normal or position/texture/normal
static Corner readCorner(const std::string& text, const std::vector<glm::vec3>& positions, const std::vector<glm::vec3>& normals) {
    Corner corner = {pick(positions, text), glm::vec3(0.0f)};
    size_t slash = text.find('/');
    slash = slash == std::string::npos ? slash : text.find('/', slash + 1);
    if (slash != std::string::npos) corner.normal = pick(normals, text.substr(slash + 1));
    return corner;
}

[[noreturn]] static void failAt(const std::string& path, int line, const std::string& problem) {
    throw std::runtime_error(path + ", line " + std::to_string(line) + ": " + problem);
}

// Of a face line, after the "f"
static std::vector<Corner> readCorners(std::istringstream& stream, const std::vector<glm::vec3>& positions,
                                       const std::vector<glm::vec3>& normals, const std::string& path, int line) {
    std::vector<Corner> corners;
    std::string text;
    try {
        while (stream >> text) corners.push_back(readCorner(text, positions, normals));
    }
    catch (const std::logic_error&) {
        failAt(path, line, "wrong corner " + text);
    }
    if (corners.size() < 3) failAt(path, line, "a face needs three corners");
    return corners;
}

// A face with more corners becomes triangles that all start at its first corner
static void addFace(const std::vector<Corner>& corners, glm::vec3 color, std::vector<float>& vertices) {
    for (size_t i = 1; i + 1 < corners.size(); i++) {
        const Corner triangle[3] = {corners[0], corners[i], corners[i + 1]};
        glm::vec3 flat = glm::cross(triangle[1].position - triangle[0].position, triangle[2].position - triangle[0].position);
        if (flat != glm::vec3(0.0f)) flat = glm::normalize(flat);
        for (const Corner& corner : triangle) {
            glm::vec3 p = corner.position;
            glm::vec3 n = corner.normal != glm::vec3(0.0f) ? corner.normal : flat;
            vertices.insert(vertices.end(), {p.x, p.y, p.z, color.r, color.g, color.b, 1.0f, n.x, n.y, n.z});
        }
    }
}

std::vector<float> loadObject(const std::string& path) {
    std::ifstream file(path);
    if (!file) throw std::runtime_error("Could not open file: " + path);
    std::string folder = path.substr(0, path.rfind('/') + 1);

    std::vector<glm::vec3> positions;
    std::vector<glm::vec3> normals;
    std::vector<float> vertices;

    std::unordered_map<std::string, glm::vec3> materials;
    glm::vec3 color = glm::vec3(1.0f);

    std::string line;
    for (int lineNumber = 1; std::getline(file, line); lineNumber++) {
        std::istringstream stream(line);
        std::string type;
        stream >> type;

        if (type == "v" || type == "vn") {
            glm::vec3 value;
            stream >> value.x >> value.y >> value.z;
            if (!stream) failAt(path, lineNumber, "expected three numbers");
            (type == "v" ? positions : normals).push_back(value);
        }
        else if (type == "mtllib") {
            materials = loadMaterials(folder + readName(stream));
        }
        else if (type == "usemtl") {
            auto material = materials.find(readName(stream));
            color = material == materials.end() ? glm::vec3(1.0f) : material->second;
        }
        else if (type == "f") {
            addFace(readCorners(stream, positions, normals, path, lineNumber), color, vertices);
        }
    }

    if (vertices.empty()) throw std::runtime_error("No faces in file: " + path);
    return vertices;
}
