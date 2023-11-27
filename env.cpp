#include "env.h"
#include <chrono>

namespace Vernon {

#if defined(WIN32) || defined(_WIN32) || defined(__WIN32__) || defined(__NT__)
   //define something for Windows (32-bit and 64-bit, this part is common)
    std::string vernon_base_dir = "C:/Users/12825/Vernon/";
#elif __APPLE__
    std::string vernon_base_dir = "/Users/yuanxinyu/Vernon/";
#elif __ANDROID__
    // Below __linux__ check should be enough to handle Android,
    // but something may be unique to Android.
#elif __linux__
    // linux
#elif __unix__ // all unices not caught above
    // Unix
#elif defined(_POSIX_VERSION)
    // POSIX
#else
#   error "Unknown compiler"
#endif

void getVernonBaseAddressFromExecutionPath(const std::string &path) {
    // vernon_base_dir = path + "/";
    // vernon_base_dir = "/Users/yuanxinyu/Vernon/";
    // vernon_base_dir = "C:/Users/12825/Vernon/";
}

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
