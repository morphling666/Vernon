#include "src/py_gui.h"
#include "src/py_robot.h"
#include "src/py_system.h"
#include <pybind11/functional.h>
#include <pybind11/pybind11.h>
#include <pybind11/pytypes.h>
#include <pybind11/stl.h>

namespace py = pybind11;
using namespace vernon;

PYBIND11_MODULE(libvcore, m) {
    py::class_<PyRobot>(m, "PyRobot").def(py::init<>()).def("importFromURDF", &PyRobot::importFromURDF);
    py::class_<PyGUI>(m, "PyGUI")
        .def(py::init<int, int>())
        .def("buildWindow", &PyGUI::buildWindow)
        .def("buildText", &PyGUI::buildText)
        .def("addChild", &PyGUI::addChild)
        .def("shouldClose", &PyGUI::shouldClose)
        .def("update", &PyGUI::update)
        .def("postUpdate", &PyGUI::postUpdate);
    py::class_<PySystemGraph>(m, "PySystemGraph")
        .def(py::init<>())
        .def("addSystem", &PySystemGraph::addSystem, py::arg("deps"))
        .def("setUpdateCallback", &PySystemGraph::setUpdateCallback, py::arg("system"), py::arg("callback"))
        .def("setFixedUpdateCallback", &PySystemGraph::setFixedUpdateCallback, py::arg("system"), py::arg("callback"))
        .def("removeSystem", &PySystemGraph::removeSystem, py::arg("system"))
        .def("run", &PySystemGraph::run);
}