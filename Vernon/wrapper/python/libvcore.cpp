#include "src/py_gui.h"
#include "src/py_robot.h"
#include "src/py_scene.h"
#include "src/py_ui_element.h"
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
        .def(py::init<>())
        .def("addChild", &vn::PyGUI::addChild)
        .def("shouldClose", &vn::PyGUI::shouldClose)
        .def("update", &vn::PyGUI::update)
        .def("postUpdate", &vn::PyGUI::postUpdate);
    py::class_<vn::PyText>(m, "PyText")
        .def(py::init<std::string, vn::PyGUI *>())
        .def("handle", &vn::PyText::handle)
        .def("setContent", &vn::PyText::setContent);
    py::class_<vn::PyButton>(m, "PyButton")
        .def(py::init<std::string, vn::PyGUI *>())
        .def("handle", &vn::PyButton::handle);
    py::class_<vn::PyWindow>(m, "PyWindow")
        .def(py::init<std::string, vn::PyGUI *>())
        .def("handle", &vn::PyWindow::handle);
    py::class_<vn::PyWidget>(m, "PyWidget")
        .def(py::init<std::string, vn::PyGUI *>())
        .def("handle", &vn::PyWidget::handle);
    py::class_<vn::PyApplication>(m, "PyApplication")
        .def(py::init<>())
        .def("addGUI", &vn::PyApplication::addGUI)
        .def("addSystem", &vn::PyApplication::addSystem)
        .def("setUpdateCallback", &vn::PyApplication::setUpdateCallback, py::arg("system"), py::arg("callback"))
        .def("setFixedUpdateCallback", &vn::PyApplication::setFixedUpdateCallback, py::arg("system"),
             py::arg("callback"))
        .def("removeSystem", &vn::PyApplication::removeSystem, py::arg("system"))
        .def("run", &vn::PyApplication::run);
}