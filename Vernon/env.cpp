#include "env.h"
#include "arch/ecs/entity_manager.h"
#include <chrono>
#include <iostream>
namespace Vernon {

#define _STR(x) #x
#define STRINGIFY(x) _STR(x)

// clang-format off

#ifndef PROJECT_DIR
std::string vernon_base_dir = "";
#else
std::string vernon_base_dir = STRINGIFY(PROJECT_DIR/);
#endif

// clang-format on

double VernonTimer::scene_current_time = 0.0;
double VernonTimer::scene_startup_time = 0.0;

double VernonTimer::getSceneRunningTime() {
    auto now = std::chrono::steady_clock::now();
    auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(now.time_since_epoch());
    scene_current_time = ms.count();
    return scene_current_time - scene_startup_time;
}

void VernonTimer::sceneStartup() {
    auto now = std::chrono::steady_clock::now();
    auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(now.time_since_epoch());
    scene_startup_time = ms.count();
}

std::string PropertyTag::property_tags[8] = {
    "Default Value", // item has default value
    "Range Value",   // item value has a range
    "List Value",    // item value has several optional
    "Expandable",    // item could be expand with sub items
    "Color Panel",   // item value could be set with color panel
    "Img Panel",     // item value could be set with image panel
    "File Panel",    // item value could be set with file panel
    "Hint"           // Description for item
};

static std::unordered_map<std::string, std::unique_ptr<World>> world_map;
static std::string current_world_name;

void World::createWorld(const std::string &name) {
    world_map[name].reset(new World(name));
    makeCurrentWorld(name);
}

void World::makeCurrentWorld(const std::string &name) {
    if (world_map.count(name))
        current_world_name = name;
}

World *World::currentWorld() { return world_map[current_world_name].get(); }

World::World(const std::string &name) : _name(name) { _manager = std::make_unique<ECS::EntityManager>(); }

ECS::EntityManager *World::manager() { return _manager.get(); }

} // namespace Vernon
