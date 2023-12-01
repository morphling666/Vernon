#include "env.h"
#include <chrono>
#include <iostream>
namespace Vernon {

#define _STR(x) #x
#define STRINGIFY(x) _STR(x)

#ifndef PROJECT_DIR
std::string vernon_base_dir = "";
#else
std::string vernon_base_dir = STRINGIFY(PROJECT_DIR /);
#endif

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

} // namespace Vernon
