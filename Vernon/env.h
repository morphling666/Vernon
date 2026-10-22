#ifndef VERNON_ENV_H
#define VERNON_ENV_H

#include "macro.h"
#include <string>

namespace vernon {

// clang-format off

#ifndef PROJECT_DIR
inline std::string vernon_base_dir = "";
#else
inline std::string vernon_base_dir = VERNON_STRINGIFY(PROJECT_DIR/);
#endif

// clang-format on
struct VernonTimer {
    static double getSceneRunningTime();
    static void sceneStartup();
    static double scene_current_time;
    static double scene_startup_time;
};

struct PropertyTag {
    static std::string property_tags[8];
};

} // namespace vernon

#endif
