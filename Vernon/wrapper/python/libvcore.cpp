#include "arch/ui_system/device_input.h"
#include "src/py_asset.h"
#include "src/py_event.h"
#include "src/py_gui.h"
#include "src/py_landscape.h"
#include "src/py_planet_actor.h"
#include "src/py_robot.h"
#include "src/py_scene.h"
#include "src/py_ui_element.h"
#include "utils/types.h"
#include <pybind11/eigen.h>
#include <pybind11/functional.h>
#include <pybind11/pybind11.h>
#include <pybind11/pytypes.h>
#include <pybind11/stl.h>

namespace py = pybind11;
namespace vn = vernon;

PYBIND11_MODULE(libvcore, m) {
    m.def("validate_texture_asset", &vn::validateTextureAsset, py::arg("manifest_path"), py::arg("asset_root"),
          py::call_guard<py::gil_scoped_release>());

    py::enum_<vn::KeyboardModifier>(m, "KeyboardModifier")
        .value("NoModifier", vn::NoModifier)
        .value("ShiftModifier", vn::ShiftModifier)
        .value("ControlModifier", vn::ControlModifier)
        .value("AltModifier", vn::AltModifier)
        .value("SuperModifier", vn::SuperModifier)
        .value("CapsLockModifier", vn::CapsLockModifier)
        .value("NumLockModifier", vn::NumLockModifier)
        .export_values();

    py::enum_<vn::Key>(m, "Key")
        .value("Key_None", vn::Key_None)
        .value("Key_Tab", vn::Key_Tab)
        .value("Key_LeftArrow", vn::Key_LeftArrow)
        .value("Key_RightArrow", vn::Key_RightArrow)
        .value("Key_UpArrow", vn::Key_UpArrow)
        .value("Key_DownArrow", vn::Key_DownArrow)
        .value("Key_PageUp", vn::Key_PageUp)
        .value("Key_PageDown", vn::Key_PageDown)
        .value("Key_Home", vn::Key_Home)
        .value("Key_End", vn::Key_End)
        .value("Key_Insert", vn::Key_Insert)
        .value("Key_Delete", vn::Key_Delete)
        .value("Key_Backspace", vn::Key_Backspace)
        .value("Key_Space", vn::Key_Space)
        .value("Key_Enter", vn::Key_Enter)
        .value("Key_Escape", vn::Key_Escape)
        .value("Key_LeftCtrl", vn::Key_LeftCtrl)
        .value("Key_LeftShift", vn::Key_LeftShift)
        .value("Key_LeftAlt", vn::Key_LeftAlt)
        .value("Key_LeftSuper", vn::Key_LeftSuper)
        .value("Key_RightCtrl", vn::Key_RightCtrl)
        .value("Key_RightShift", vn::Key_RightShift)
        .value("Key_RightAlt", vn::Key_RightAlt)
        .value("Key_RightSuper", vn::Key_RightSuper)
        .value("Key_Menu", vn::Key_Menu)
        .value("Key_0", vn::Key_0)
        .value("Key_1", vn::Key_1)
        .value("Key_2", vn::Key_2)
        .value("Key_3", vn::Key_3)
        .value("Key_4", vn::Key_4)
        .value("Key_5", vn::Key_5)
        .value("Key_6", vn::Key_6)
        .value("Key_7", vn::Key_7)
        .value("Key_8", vn::Key_8)
        .value("Key_9", vn::Key_9)
        .value("Key_A", vn::Key_A)
        .value("Key_B", vn::Key_B)
        .value("Key_C", vn::Key_C)
        .value("Key_D", vn::Key_D)
        .value("Key_E", vn::Key_E)
        .value("Key_F", vn::Key_F)
        .value("Key_G", vn::Key_G)
        .value("Key_H", vn::Key_H)
        .value("Key_I", vn::Key_I)
        .value("Key_J", vn::Key_J)
        .value("Key_K", vn::Key_K)
        .value("Key_L", vn::Key_L)
        .value("Key_M", vn::Key_M)
        .value("Key_N", vn::Key_N)
        .value("Key_O", vn::Key_O)
        .value("Key_P", vn::Key_P)
        .value("Key_Q", vn::Key_Q)
        .value("Key_R", vn::Key_R)
        .value("Key_S", vn::Key_S)
        .value("Key_T", vn::Key_T)
        .value("Key_U", vn::Key_U)
        .value("Key_V", vn::Key_V)
        .value("Key_W", vn::Key_W)
        .value("Key_X", vn::Key_X)
        .value("Key_Y", vn::Key_Y)
        .value("Key_Z", vn::Key_Z)
        .value("Key_F1", vn::Key_F1)
        .value("Key_F2", vn::Key_F2)
        .value("Key_F3", vn::Key_F3)
        .value("Key_F4", vn::Key_F4)
        .value("Key_F5", vn::Key_F5)
        .value("Key_F6", vn::Key_F6)
        .value("Key_F7", vn::Key_F7)
        .value("Key_F8", vn::Key_F8)
        .value("Key_F9", vn::Key_F9)
        .value("Key_F10", vn::Key_F10)
        .value("Key_F11", vn::Key_F11)
        .value("Key_F12", vn::Key_F12)
        .value("Key_F13", vn::Key_F13)
        .value("Key_F14", vn::Key_F14)
        .value("Key_F15", vn::Key_F15)
        .value("Key_F16", vn::Key_F16)
        .value("Key_F17", vn::Key_F17)
        .value("Key_F18", vn::Key_F18)
        .value("Key_F19", vn::Key_F19)
        .value("Key_F20", vn::Key_F20)
        .value("Key_F21", vn::Key_F21)
        .value("Key_F22", vn::Key_F22)
        .value("Key_F23", vn::Key_F23)
        .value("Key_F24", vn::Key_F24)
        .value("Key_Apostrophe", vn::Key_Apostrophe)
        .value("Key_Comma", vn::Key_Comma)
        .value("Key_Minus", vn::Key_Minus)
        .value("Key_Period", vn::Key_Period)
        .value("Key_Slash", vn::Key_Slash)
        .value("Key_Semicolon", vn::Key_Semicolon)
        .value("Key_Equal", vn::Key_Equal)
        .value("Key_LeftBracket", vn::Key_LeftBracket)
        .value("Key_Backslash", vn::Key_Backslash)
        .value("Key_RightBracket", vn::Key_RightBracket)
        .value("Key_GraveAccent", vn::Key_GraveAccent)
        .value("Key_CapsLock", vn::Key_CapsLock)
        .value("Key_ScrollLock", vn::Key_ScrollLock)
        .value("Key_NumLock", vn::Key_NumLock)
        .value("Key_PrintScreen", vn::Key_PrintScreen)
        .value("Key_Pause", vn::Key_Pause)
        .value("Key_Keypad0", vn::Key_Keypad0)
        .value("Key_Keypad1", vn::Key_Keypad1)
        .value("Key_Keypad2", vn::Key_Keypad2)
        .value("Key_Keypad3", vn::Key_Keypad3)
        .value("Key_Keypad4", vn::Key_Keypad4)
        .value("Key_Keypad5", vn::Key_Keypad5)
        .value("Key_Keypad6", vn::Key_Keypad6)
        .value("Key_Keypad7", vn::Key_Keypad7)
        .value("Key_Keypad8", vn::Key_Keypad8)
        .value("Key_Keypad9", vn::Key_Keypad9)
        .value("Key_KeypadDecimal", vn::Key_KeypadDecimal)
        .value("Key_KeypadDivide", vn::Key_KeypadDivide)
        .value("Key_KeypadMultiply", vn::Key_KeypadMultiply)
        .value("Key_KeypadSubtract", vn::Key_KeypadSubtract)
        .value("Key_KeypadAdd", vn::Key_KeypadAdd)
        .value("Key_KeypadEnter", vn::Key_KeypadEnter)
        .value("Key_KeypadEqual", vn::Key_KeypadEqual)
        .value("Key_AppBack", vn::Key_AppBack)
        .value("Key_AppForward", vn::Key_AppForward)
        .value("Key_GamepadStart", vn::Key_GamepadStart)
        .value("Key_GamepadBack", vn::Key_GamepadBack)
        .value("Key_GamepadFaceLeft", vn::Key_GamepadFaceLeft)
        .value("Key_GamepadFaceRight", vn::Key_GamepadFaceRight)
        .value("Key_GamepadFaceUp", vn::Key_GamepadFaceUp)
        .value("Key_GamepadFaceDown", vn::Key_GamepadFaceDown)
        .value("Key_GamepadDpadLeft", vn::Key_GamepadDpadLeft)
        .value("Key_GamepadDpadRight", vn::Key_GamepadDpadRight)
        .value("Key_GamepadDpadUp", vn::Key_GamepadDpadUp)
        .value("Key_GamepadDpadDown", vn::Key_GamepadDpadDown)
        .value("Key_GamepadL1", vn::Key_GamepadL1)
        .value("Key_GamepadR1", vn::Key_GamepadR1)
        .value("Key_GamepadL2", vn::Key_GamepadL2)
        .value("Key_GamepadR2", vn::Key_GamepadR2)
        .value("Key_GamepadL3", vn::Key_GamepadL3)
        .value("Key_GamepadR3", vn::Key_GamepadR3)
        .value("Key_GamepadLStickLeft", vn::Key_GamepadLStickLeft)
        .value("Key_GamepadLStickRight", vn::Key_GamepadLStickRight)
        .value("Key_GamepadLStickUp", vn::Key_GamepadLStickUp)
        .value("Key_GamepadLStickDown", vn::Key_GamepadLStickDown)
        .value("Key_GamepadRStickLeft", vn::Key_GamepadRStickLeft)
        .value("Key_GamepadRStickRight", vn::Key_GamepadRStickRight)
        .value("Key_GamepadRStickUp", vn::Key_GamepadRStickUp)
        .value("Key_GamepadRStickDown", vn::Key_GamepadRStickDown)
        .value("Key_MouseLeft", vn::Key_MouseLeft)
        .value("Key_MouseRight", vn::Key_MouseRight)
        .value("Key_MouseMiddle", vn::Key_MouseMiddle)
        .value("Key_MouseX1", vn::Key_MouseX1)
        .value("Key_MouseX2", vn::Key_MouseX2)
        .value("Key_MouseWheelX", vn::Key_MouseWheelX)
        .value("Key_MouseWheelY", vn::Key_MouseWheelY)
        .value("Key_ReservedForModCtrl", vn::Key_ReservedForModCtrl)
        .value("Key_ReservedForModShift", vn::Key_ReservedForModShift)
        .value("Key_ReservedForModAlt", vn::Key_ReservedForModAlt)
        .value("Key_ReservedForModSuper", vn::Key_ReservedForModSuper)
        .value("Key_COUNT", vn::Key_COUNT)
        .export_values();

    py::enum_<vn::MouseButton>(m, "MouseButton")
        .value("NoButton", vn::NoButton)
        .value("LeftButton", vn::LeftButton)
        .value("RightButton", vn::RightButton)
        .value("MiddleButton", vn::MiddleButton)
        .export_values();

    py::enum_<vn::DeviceAction>(m, "DeviceAction")
        .value("NoAction", vn::NoAction)
        .value("MousePress", vn::MousePress)
        .value("MouseMove", vn::MouseMove)
        .value("MouseRelease", vn::MouseRelease)
        .value("KeyPress", vn::KeyPress)
        .value("KeyRelease", vn::KeyRelease)
        .value("WheelMove", vn::WheelMove)
        .value("ActionTrigger", vn::ActionTrigger)
        .export_values();

    py::class_<vn::MouseEvent>(m, "MouseEvent")
        .def_readonly("modifiers", &vn::MouseEvent::modifiers)
        .def_readonly("buttons", &vn::MouseEvent::buttons)
        .def_readonly("action", &vn::MouseEvent::action)
        .def("x", &vn::MouseEvent::x)
        .def("y", &vn::MouseEvent::y);

    py::class_<vn::KeyboardEvent>(m, "KeyboardEvent")
        .def_readonly("modifiers", &vn::KeyboardEvent::modifiers)
        .def_readonly("key", &vn::KeyboardEvent::key)
        .def_readonly("action", &vn::KeyboardEvent::action);

    py::class_<vn::WheelEvent>(m, "WheelEvent").def("x", &vn::WheelEvent::x).def("y", &vn::WheelEvent::y);
    py::class_<vn::PyEventBundle>(m, "PyEventBundle")
        .def(py::init<>())
        .def("subscribe", &vn::PyEventBundle::subscribe)
        .def("publish", &vn::PyEventBundle::publish)
        .def("unsubscribe", &vn::PyEventBundle::unsubscribe);
    py::class_<vn::PyObject>(m, "PyObject").def(py::init<std::string>());
    py::class_<vn::PyCamera>(m, "PyCamera").def(py::init<>());
    py::class_<vn::PyPerspectiveCamera, vn::PyCamera>(m, "PyPerspectiveCamera")
        .def(py::init<const Eigen::Ref<const Eigen::VectorXd> &, const Eigen::Ref<const Eigen::VectorXd> &, vn::f32,
                      vn::f32, vn::f32, const Eigen::Ref<const Eigen::VectorXd> &>());
    py::class_<vn::PyOrthographicCamera, vn::PyCamera>(m, "PyOrthographicCamera")
        .def(py::init<const Eigen::Ref<const Eigen::VectorXd> &, const Eigen::Ref<const Eigen::VectorXd> &, vn::f32,
                      vn::f32, vn::f32, vn::f32, vn::f32, vn::f32, const Eigen::Ref<const Eigen::VectorXd> &>());
    py::class_<vn::PyRobot, vn::PyObject>(m, "PyRobot")
        .def(py::init<>())
        .def("importFromURDF", &vn::PyRobot::importFromURDF)
        .def("computeJointTorqueRegressor", &vn::PyRobot::computeJointTorqueRegressor);
    py::class_<vn::PyLandscape>(m, "PyLandscape")
        .def(py::init<vn::f64, vn::u32, vn::u32>())
        .def("addPointsCloud", &vn::PyLandscape::addPointsCloud)
        .def("addMesh", &vn::PyLandscape::addMesh)
        .def("commit", &vn::PyLandscape::commit);
    py::class_<vn::PyPlanet>(m, "PyPlanet")
        .def(py::init<vn::f64, vn::u32, vn::u32, std::string>())
        .def("addPointsCloud", &vn::PyPlanet::addPointsCloud)
        .def("addMesh", &vn::PyPlanet::addMesh)
        .def("addMeshWithPayload", &vn::PyPlanet::addMeshWithPayload)
        .def("addSpawnField", &vn::PyPlanet::addSpawnField)
        .def("assignTileData", &vn::PyPlanet::assignTileData)
        .def("commit", &vn::PyPlanet::commit)
        .def("commitTile", &vn::PyPlanet::commitTile)
        .def("bakeAncestors", &vn::PyPlanet::bakeAncestors);
    py::class_<vn::PyScene>(m, "PyScene")
        // The scene's GPU state must go before the GUI's application shuts the graphics runtime down.
        .def(py::init<std::string, vn::PyGUI *>(), py::keep_alive<1, 3>())
        .def("addObject", &vn::PyScene::addObject)
        .def("addCamera", &vn::PyScene::addCamera)
        .def("render", &vn::PyScene::render);
    py::class_<vn::PyPlanetActor>(m, "PyPlanetActor")
        // The planet and the scene must outlive the actor, which removes its objects from the scene when it goes.
        .def(py::init<vn::PyPlanet *, vn::PyScene *>(), py::keep_alive<1, 2>(), py::keep_alive<1, 3>())
        .def("update", &vn::PyPlanetActor::update)
        .def("setTileSelection", &vn::PyPlanetActor::setTileSelection)
        .def("tileCount", &vn::PyPlanetActor::tileCount);
    py::class_<vn::PyGUI>(m, "PyGUI")
        .def(py::init<>())
        .def("addChild", &vn::PyGUI::addChild)
        .def("shouldClose", &vn::PyGUI::shouldClose)
        .def("update", &vn::PyGUI::update)
        .def("postUpdate", &vn::PyGUI::postUpdate);
    py::class_<vn::PyUIElement>(m, "PyUIElement")
        .def("handle", &vn::PyUIElement::handle)
        .def("setMouseEventHandler", &vn::PyUIElement::setMouseEventHandler)
        .def("setKeyboardEventHandler", &vn::PyUIElement::setKeyboardEventHandler)
        .def("setWheelEventHandler", &vn::PyUIElement::setWheelEventHandler)
        .def("addImage", &vn::PyUIElement::addImage)
        .def("addColor", &vn::PyUIElement::addColor)
        .def("clearVisual", &vn::PyUIElement::clearVisual);
    py::class_<vn::PyText, vn::PyUIElement>(m, "PyText")
        .def(py::init<std::string, vn::PyGUI *>())
        .def("setContent", &vn::PyText::setContent);
    py::class_<vn::PyButton, vn::PyUIElement>(m, "PyButton").def(py::init<std::string, vn::PyGUI *>());
    py::class_<vn::PyWindow, vn::PyUIElement>(m, "PyWindow").def(py::init<std::string, vn::PyGUI *>());
    py::class_<vn::PyWidget, vn::PyUIElement>(m, "PyWidget").def(py::init<std::string, vn::PyGUI *>());
    py::class_<vn::PyApplication>(m, "PyApplication")
        .def(py::init<>())
        // The application owns the GUI that the PyGUI wraps.
        .def("addGUI", &vn::PyApplication::addGUI, py::keep_alive<5, 1>())
        .def("addSystem", &vn::PyApplication::addSystem)
        .def("setUpdateCallback", &vn::PyApplication::setUpdateCallback)
        .def("setFixedUpdateCallback", &vn::PyApplication::setFixedUpdateCallback)
        .def("removeSystem", &vn::PyApplication::removeSystem)
        .def("run", &vn::PyApplication::run)
        .def("shutdown", &vn::PyApplication::shutdown);
}