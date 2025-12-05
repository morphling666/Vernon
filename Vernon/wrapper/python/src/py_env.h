#ifndef VERNON_PYTHON_ENV_H
#define VERNON_PYTHON_ENV_H

#include "macro.h"
#include <pybind11/embed.h>

namespace py = pybind11;

namespace vernon {

// clang-format off
#ifndef PYTHON_PACKAGE_DIR
inline std::string python_pkg_dir = "";
#else
inline std::string python_pkg_dir = VERNON_STRINGIFY(PYTHON_PACKAGE_DIR/);
#endif

// clang-format on

class PythonEnv {
public:
    DELETE_ALL(PythonEnv)
    static py::module_ &pyModule(const std::string &name) {
        // if module not exist, import module first
        if (!instance().modules_.count(name)) {
            instance().modules_[name] = py::module::import(name.c_str());
        }
        return instance().modules_[name];
    }

private:
    PythonEnv() {
        py::initialize_interpreter();
        // use venv packages
        py::module sys = py::module::import("sys");
        sys.attr("path").attr("append")(python_pkg_dir);
    }
    static PythonEnv &instance() {
        static PythonEnv py_env;
        return py_env;
    }
    ~PythonEnv() {
        instance().modules_.clear();
        py::finalize_interpreter();
    }
    std::unordered_map<std::string, py::module_> modules_;
};

} // namespace vernon

#endif