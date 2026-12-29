/* --- This was made by Claude --- */

#include "engine/simulation.h"
#include "engine/config.h"
#include <filesystem>
#include <map>
#include <stdexcept>
#include <variant>

struct Setting {
    std::variant<std::string*, float*, glm::vec3*> variable;
    bool required = false;
    std::string place = ""; // where it was set, empty if it wasn't
};

// Fills the variable of a setting, throws if it needs another kind of value
static void assign(const ConfigSetting& read, Setting& setting) {
    const char* kinds[] = {"\"text\"", "a number", "(x, y, z)"}; // same order as in the variant
    std::visit([&](auto* variable) {
        auto value = std::get_if<std::decay_t<decltype(*variable)>>(&read.value);
        if (!value) throw std::runtime_error(read.place + read.name + " has to be " + kinds[setting.variable.index()]);
        *variable = *value;
    }, setting.variable);
}

using Settings = std::map<std::string, Setting>;

// Every value a simulation file can contain, true if it has to be there
static Settings settingsOf(Simulation& simulation) {
    auto& [model, air, particles] = simulation;
    return {
        {"model.file", {&model.file, true}},
        {"model.position", {&model.position}},
        {"model.rotation", {&model.rotation}},
        {"model.turning", {&model.turning}},
        {"model.scale", {&model.scale}},

        {"air.velocity", {&air.velocity, true}},
        {"air.acceleration", {&air.acceleration}},
        {"air.pull", {&air.pull}},

        {"particles.spacing", {&particles.spacing, true}},
        {"particles.layerSpacing", {&particles.layerSpacing, true}},
        {"particles.margin", {&particles.margin, true}},
    };
}

// Fills the variables behind the settings from the file
static void readSettings(const std::string& path, Settings& settings) {
    for (const ConfigSetting& read : readConfig(path)) {
        auto setting = settings.find(read.name);
        if (setting == settings.end()) throw std::runtime_error(read.place + "unknown setting " + read.name);
        if (!setting->second.place.empty()) throw std::runtime_error(read.place + read.name + " is set twice");
        assign(read, setting->second);
        setting->second.place = read.place;
    }

    for (const auto& [name, setting] : settings) {
        if (setting.required && setting.place.empty()) throw std::runtime_error(path + ": " + name + " is missing");
    }
}

// Values the simulation can't work with
static void checkValues(const Simulation& simulation, const Settings& settings) {
    const auto& [model, air, particles] = simulation;
    auto check = [&](bool valid, const std::string& name, const std::string& rule) {
        if (!valid) throw std::runtime_error(settings.at(name).place + name + " " + rule);
    };
    check(!model.file.empty(), "model.file", "can't be empty");
    check(model.scale > 0.0f, "model.scale", "has to be above 0");
    check(air.pull >= 0.0f, "air.pull", "can't be below 0");
    check(particles.spacing > 0.0f, "particles.spacing", "has to be above 0");
    check(particles.layerSpacing > 0.0f, "particles.layerSpacing", "has to be above 0");
    check(particles.margin >= 0.0f, "particles.margin", "can't be below 0");
}

Simulation loadSimulation(const std::string& path) {
    Simulation simulation;
    Settings settings = settingsOf(simulation);
    readSettings(path, settings);
    checkValues(simulation, settings);

    // The model is searched from the folder of the simulation file, a full path stays as it is
    std::string& file = simulation.model.file;
    file = (std::filesystem::path(path).parent_path() / file).lexically_normal().string();

    return simulation;
}
