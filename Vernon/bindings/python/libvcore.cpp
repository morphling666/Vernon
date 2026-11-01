#include "api/generated/vernon_engine_api.h"
#include "app/ui/device_input.h"
#include "src/py_asset.h"
#include "src/py_events.h"
#include "src/py_gui.h"
#include "src/py_landscape.h"
#include "src/py_placement_index.h"
#include "src/py_planar.h"
#include "src/py_robot.h"
#include "src/py_ui.h"
#include "utils/types.h"
#include <nanobind/eigen/dense.h>
#include <nanobind/nanobind.h>
#include <nanobind/stl/array.h>
#include <nanobind/stl/function.h>
#include <nanobind/stl/optional.h>
#include <nanobind/stl/string.h>
#include <nanobind/stl/tuple.h>
#include <nanobind/stl/vector.h>

namespace nb = nanobind;
namespace vn = vernon;

// The Engine C API's Python module, which vernon_engine_api_nanobind.cpp defines for this module to hold.
void vernon_engine_v0_nanobind(nb::module_ &m);

NB_MODULE(libvcore, m) {
    m.def("validate_texture_asset", &vn::validateTextureAsset, nb::arg("manifest_path"), nb::arg("asset_root"),
          nb::call_guard<nb::gil_scoped_release>());

    nb::enum_<vn::KeyboardModifier>(m, "KeyboardModifier", nb::is_flag())
        .value("NoModifier", vn::NoModifier)
        .value("ShiftModifier", vn::ShiftModifier)
        .value("ControlModifier", vn::ControlModifier)
        .value("AltModifier", vn::AltModifier)
        .value("SuperModifier", vn::SuperModifier)
        .value("CapsLockModifier", vn::CapsLockModifier)
        .value("NumLockModifier", vn::NumLockModifier)
        .export_values();

    nb::enum_<vn::Key>(m, "Key")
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

    nb::enum_<vn::MouseButton>(m, "MouseButton", nb::is_flag())
        .value("NoButton", vn::NoButton)
        .value("LeftButton", vn::LeftButton)
        .value("RightButton", vn::RightButton)
        .value("MiddleButton", vn::MiddleButton)
        .export_values();

    vernon_engine_v0_nanobind(m.def_submodule("api", "The Engine C API."));
    vn::bindPlanar(m.def_submodule("planar", "Polygon areas and road areas in meters."));
    vn::bindPlacementIndex(m.def_submodule("placement_index", "Region and footprint indices for placement."));

    nb::class_<vn::ui::ViewportInput>(m, "ViewportInput")
        .def_ro("key", &vn::ui::ViewportInput::key)
        .def_ro("size", &vn::ui::ViewportInput::size)
        .def_ro("scale", &vn::ui::ViewportInput::scale)
        .def_ro("pointer", &vn::ui::ViewportInput::pointer)
        .def_ro("pointer_delta", &vn::ui::ViewportInput::pointer_delta)
        .def_ro("modifiers", &vn::ui::ViewportInput::modifiers)
        .def_ro("wheel", &vn::ui::ViewportInput::wheel)
        .def_ro("keys_down", &vn::ui::ViewportInput::keys_down)
        .def_ro("keys_pressed", &vn::ui::ViewportInput::keys_pressed)
        .def_ro("keys_released", &vn::ui::ViewportInput::keys_released)
        .def("extent", &vn::ui::ViewportInput::extent)
        .def("down", &vn::ui::ViewportInput::down, nb::arg("button"))
        .def("pressed", &vn::ui::ViewportInput::pressed, nb::arg("button"))
        .def("released", &vn::ui::ViewportInput::released, nb::arg("button"))
        .def("key_down", &vn::ui::ViewportInput::keyDown, nb::arg("key"))
        .def("key_pressed", &vn::ui::ViewportInput::keyPressed, nb::arg("key"))
        .def("key_released", &vn::ui::ViewportInput::keyReleased, nb::arg("key"))
        // The name Python systems declare reading them by.
        .def_prop_ro_static("event_name", [](nb::handle) { return vn::world::typeName<vn::ui::ViewportInput>(); });
    nb::class_<vn::PyViewportInputCursor>(m, "ViewportInputCursor")
        .def(nb::init<const VernonEngineWorld &>(), nb::arg("world"))
        .def("read", &vn::PyViewportInputCursor::read);
    nb::class_<vn::PyScope>(m, "UiScope")
        .def("__enter__", &vn::PyScope::enter)
        .def("__exit__", [](vn::PyScope &scope, nb::args) { scope.exit(); });
    nb::class_<vn::PyUi>(m, "Ui")
        // The builder draws into the GUI's host and queues messages for the world.
        .def(nb::init<vn::PyGUI &, const VernonEngineWorld &>(), nb::arg("gui"), nb::arg("world"),
             nb::keep_alive<1, 2>(), nb::keep_alive<1, 3>())
        // A scope closes its container through the builder, so it keeps the builder.
        .def(
            "window",
            [](vn::PyUi &ui, const std::string &title, bool title_bar, bool tab_bar, bool scrollbar, bool menu_bar,
               bool dock) {
                return ui.window(title, vn::ui::WindowOptions{title_bar, tab_bar, scrollbar, menu_bar, dock});
            },
            nb::arg("title"), nb::arg("title_bar") = true, nb::arg("tab_bar") = true, nb::arg("scrollbar") = true,
            nb::arg("menu_bar") = false, nb::arg("dock") = false, nb::keep_alive<0, 1>())
        .def("panel", &vn::PyUi::panel, nb::arg("key"), nb::keep_alive<0, 1>())
        .def("tree", &vn::PyUi::tree, nb::arg("key"), nb::arg("label"), nb::arg("open") = true,
             nb::arg("framed") = false, nb::arg("leaf") = false, nb::arg("selected") = false,
             nb::arg("clicked") = nb::none(), nb::keep_alive<0, 1>())
        .def("menu_bar", &vn::PyUi::menuBar, nb::keep_alive<0, 1>())
        .def("menu", &vn::PyUi::menu, nb::arg("label"), nb::keep_alive<0, 1>())
        .def("menu_item", &vn::PyUi::menuItem, nb::arg("label"), nb::arg("shortcut") = "",
             nb::arg("chosen") = nb::none())
        .def("text", &vn::PyUi::text, nb::arg("content"))
        .def("button", &vn::PyUi::button, nb::arg("key"), nb::arg("label"), nb::arg("clicked"))
        .def("input_float3", &vn::PyUi::inputFloat3, nb::arg("key"), nb::arg("label"), nb::arg("value"),
             nb::arg("edited"))
        .def("viewport", &vn::PyUi::viewport, nb::arg("key"), nb::arg("viewport"), nb::arg("overlay") = "",
             nb::arg("pointer_taken") = false)
        .def("image", &vn::PyUi::image, nb::arg("asset"), nb::arg("min"), nb::arg("max"))
        .def("fill", &vn::PyUi::fill, nb::arg("color"))
        .def("same_line", &vn::PyUi::sameLine)
        .def("fps", &vn::PyUi::fps);
    nb::class_<vn::PyRobot>(m, "PyRobot")
        // The world must outlive the robot, which destroys its entities in it.
        .def(nb::init<const VernonEngineWorld *>(), nb::arg("world").none() = nb::none(), nb::keep_alive<1, 2>())
        .def("importFromURDF", &vn::PyRobot::importFromURDF, nb::arg("path"), nb::arg("flags") = 0)
        .def("degreeOfFreedom", &vn::PyRobot::degreeOfFreedom)
        .def("configLength", &vn::PyRobot::configLength)
        .def("computeJointTorqueRegressor", &vn::PyRobot::computeJointTorqueRegressor);
    nb::class_<vn::PyTerrainRecords>(m, "PyTerrainRecords")
        .def("addMesh", &vn::PyTerrainRecords::addMesh)
        .def("addMeshWithPayload",
             [](vn::PyTerrainRecords &records, const std::string &label, const std::string &archetype,
                const Eigen::Ref<const Eigen::VectorXd> &center, vn::f64 size_scale, vn::f64 yaw,
                const nb::bytes &payload) {
                 records.addMeshWithPayload(label, archetype, center, size_scale, yaw,
                                            std::string(payload.c_str(), payload.size()));
             })
        .def("addSpawnField",
             [](vn::PyTerrainRecords &records, const std::string &category, const std::string &region_kind,
                const Eigen::Ref<const Eigen::MatrixXd> &points, vn::f64 radius_m, vn::u32 seed, vn::f64 density,
                vn::i32 max_count, vn::f64 min_spacing,
                const std::vector<std::tuple<std::string, vn::f64, vn::f64, vn::f64, std::string, nb::bytes>>
                    &spawn_types) {
                 std::vector<std::tuple<std::string, vn::f64, vn::f64, vn::f64, std::string, std::string>> types;
                 types.reserve(spawn_types.size());
                 for (const auto &[label, weight, scale_min, scale_max, archetype, payload] : spawn_types) {
                     types.emplace_back(label, weight, scale_min, scale_max, archetype,
                                        std::string(payload.c_str(), payload.size()));
                 }
                 records.addSpawnField(category, region_kind, points, radius_m, seed, density, max_count, min_spacing,
                                       types);
             })
        .def("assignTileData", &vn::PyTerrainRecords::assignTileData);
    nb::class_<vn::PyPlanet, vn::PyTerrainRecords>(m, "PyPlanet")
        .def(nb::init<vn::f64, vn::u32, vn::u32, std::string>())
        .def("addPointsCloud", &vn::PyPlanet::addPointsCloud)
        .def("commit", &vn::PyPlanet::commit)
        .def("commitTile", &vn::PyPlanet::commitTile)
        .def("bakeAncestors", &vn::PyPlanet::bakeAncestors);
    nb::class_<vn::PyLandscape, vn::PyTerrainRecords>(m, "PyLandscape")
        .def(nb::init<vn::f64, vn::u32, vn::u32, std::string>())
        .def("commit", &vn::PyLandscape::commit)
        .def("bakeAncestors", &vn::PyLandscape::bakeAncestors);
    nb::class_<vn::PyGUI>(m, "PyGUI")
        .def(nb::init<>())
        .def("shouldClose", &vn::PyGUI::shouldClose)
        // A viewport's GPU state must go before the GUI's application shuts the graphics runtime down.
        .def("outlive", [](vn::PyGUI &, nb::handle) {}, nb::arg("resource"), nb::keep_alive<2, 1>());
    nb::enum_<vn::world::Phase>(m, "Phase")
        .value("Fixed", vn::world::Phase::Fixed)
        .value("Frame", vn::world::Phase::Frame)
        .value("Present", vn::world::Phase::Present);
    m.def("publishEvent", &vn::publishEvent, nb::arg("world"), nb::arg("name"), nb::arg("event"));
    nb::class_<vn::PyEventCursor>(m, "EventCursor")
        .def(nb::init<const VernonEngineWorld &, const std::string &>(), nb::arg("world"), nb::arg("name"))
        .def("read", &vn::PyEventCursor::read);
    nb::class_<vn::PySystemDeclaration>(m, "PySystemDeclaration")
        .def(nb::init<>())
        .def_rw("name", &vn::PySystemDeclaration::name)
        .def_rw("phase", &vn::PySystemDeclaration::phase)
        .def_rw("fixed_step", &vn::PySystemDeclaration::fixed_step)
        .def_rw("reads", &vn::PySystemDeclaration::reads)
        .def_rw("writes", &vn::PySystemDeclaration::writes)
        .def_rw("event_reads", &vn::PySystemDeclaration::event_reads)
        .def_rw("publishes", &vn::PySystemDeclaration::publishes)
        .def_rw("structural", &vn::PySystemDeclaration::structural)
        .def_rw("sets", &vn::PySystemDeclaration::sets)
        .def_rw("after", &vn::PySystemDeclaration::after)
        .def_rw("before", &vn::PySystemDeclaration::before);
    nb::class_<vn::PyApplication>(m, "PyApplication")
        .def(nb::init<>())
        // The application owns the GUI that the PyGUI wraps.
        .def("addGUI", &vn::PyApplication::addGUI, nb::keep_alive<5, 1>())
        .def("addSystem", &vn::PyApplication::addSystem, nb::arg("declaration"), nb::arg("world").none(),
             nb::arg("run"))
        .def("setRun", &vn::PyApplication::setRun)
        .def("setFixedStep", &vn::PyApplication::setFixedStep)
        .def("removeSystem", &vn::PyApplication::removeSystem)
        .def("orderSets", &vn::PyApplication::orderSets)
        .def("runIf", &vn::PyApplication::runIf, nb::arg("target"), nb::arg("declaration"), nb::arg("world").none(),
             nb::arg("condition"))
        .def("setTimeControl", &vn::PyApplication::setTimeControl)
        .def("update", &vn::PyApplication::update)
        .def("run", &vn::PyApplication::run)
        .def("shutdown", &vn::PyApplication::shutdown);
}
