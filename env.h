#ifndef ENV_H
#define ENV_H

#include <string>

namespace Vernon {

void getVernonBaseAddressFromExecutionPath(const std::string &path);

extern std::string vernon_base_dir;

struct VernonTimer {
    static double getSceneRunningTime();
    static void sceneStartup();
    static double scene_current_time;
    static double scene_startup_time;
};

struct PropertyTag {
    static std::string property_tags[8];
};

} // namespace Vernon

#endif
