#include "src/py_gui.h"
#include "src/py_robot.h"
#include "src/py_scene.h"
#include "src/py_system.h"
#include <pybind11/functional.h>
#include <pybind11/pybind11.h>
#include <pybind11/pytypes.h>
#include <pybind11/stl.h>

namespace py = pybind11;
namespace vn = vernon;

PYBIND11_MODULE(libvcore, m) {
    py::class_<vn::PyObject>(m, "PyObject").def(py::init<std::string>());
    py::class_<vn::PyRobot, vn::PyObject>(m, "PyRobot")
        .def(py::init<>())
        .def("importFromURDF", &vn::PyRobot::importFromURDF);
    py::class_<vn::PyScene>(m, "PyScene")
        .def(py::init<std::string, vn::PyGUI *>())
        .def("addObject", &vn::PyScene::addObject)
        .def("render", &vn::PyScene::render);
    py::class_<vn::PyGUI>(m, "PyGUI")
        .def(py::init<int, int>())
        .def("buildWindow", &vn::PyGUI::buildWindow)
        .def("buildText", &vn::PyGUI::buildText)
        .def("addChild", &vn::PyGUI::addChild)
        .def("shouldClose", &vn::PyGUI::shouldClose)
        .def("update", &vn::PyGUI::update)
        .def("postUpdate", &vn::PyGUI::postUpdate);
    py::class_<vn::PySystemGraph>(m, "PySystemGraph")
        .def(py::init<>())
        .def("addSystem", &vn::PySystemGraph::addSystem)
        .def("setUpdateCallback", &vn::PySystemGraph::setUpdateCallback, py::arg("system"), py::arg("callback"))
        .def("setFixedUpdateCallback", &vn::PySystemGraph::setFixedUpdateCallback, py::arg("system"),
             py::arg("callback"))
        .def("removeSystem", &vn::PySystemGraph::removeSystem, py::arg("system"))
        .def("run", &vn::PySystemGraph::run);
}