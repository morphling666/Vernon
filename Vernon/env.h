#ifndef ENV_H
#define ENV_H

#include "macro.h"
#include <memory>
#include <pybind11/embed.h>
#include <string>

namespace py = pybind11;
namespace vernon {
namespace ecs {
class EntityManager;
}

#define VERNON_STR(x) #x
#define VERNON_STRINGIFY(x) VERNON_STR(x)

// clang-format off

#ifndef PROJECT_DIR
inline std::string vernon_base_dir = "";
#else
inline std::string vernon_base_dir = VERNON_STRINGIFY(PROJECT_DIR/);
#endif

#ifndef PYTHON_PACKAGE_DIR
inline std::string python_pkg_dir = "";
#else
inline std::string python_pkg_dir = VERNON_STRINGIFY(PYTHON_PACKAGE_DIR/);
#endif

// clang-format on

class PythonEnv {
public:
    DELETE_ALL(PythonEnv)
    static py::module_ &pyModule(const std::string &name);

private:
    PythonEnv();
    static PythonEnv &instance();
    ~PythonEnv();
    std::unordered_map<std::string, py::module_> modules;
};

struct VernonTimer {
    static double getSceneRunningTime();
    static void sceneStartup();
    static double scene_current_time;
    static double scene_startup_time;
};

class World {
public:
    static void createWorld(const std::string &name);
    static void makeCurrentWorld(const std::string &name);
    static World *currentWorld();
    ecs::EntityManager *manager();
    std::string name() const { return _name; }

protected:
    World(const std::string &name);
    std::unique_ptr<ecs::EntityManager> _manager;
    std::string _name;
};

struct PropertyTag {
    static std::string property_tags[8];
};

} // namespace vernon

#endif
