#ifndef DEVICE_INPUT_H
#define DEVICE_INPUT_H

#include "utils/fsm.h"

#include <eigen3/Eigen/Eigen>
#include <functional>
#include <unordered_map>

namespace Vernon {

enum KeyboardModifier {
    NoModifier,
    ShiftModifier,
    ControlModifier,
    AltModifier,
    SuperModifier,
    CapsLockModifier,
    NumLockModifier
};

enum Key {
    Key_Unknown,
    Key_Space,
    Key_Comma,
    Key_Apostrophe,
    Key_Minus,
    Key_Period,
    Key_Slash,
    Key_0,
    Key_1,
    Key_2,
    Key_3,
    Key_4,
    Key_5,
    Key_6,
    Key_7,
    Key_8,
    Key_9,
    Key_Semicolon,
    Key_Equal,
    Key_A,
    Key_B,
    Key_C,
    Key_D,
    Key_E,
    Key_F,
    Key_G,
    Key_H,
    Key_I,
    Key_J,
    Key_K,
    Key_L,
    Key_M,
    Key_N,
    Key_O,
    Key_P,
    Key_Q,
    Key_R,
    Key_S,
    Key_T,
    Key_U,
    Key_V,
    Key_W,
    Key_X,
    Key_Y,
    Key_Z
};

enum MouseButton { NoButton, LeftButton, RightButton, MiddleButton };

enum DeviceAction : uint32_t {
    NoAction,
    MousePress,
    MouseMove,
    MouseRelease,
    KeyPress,
    KeyRelease,
    WheelMove,
    ActionTrigger
};

struct MouseEvent : public Event {
public:
    MouseEvent(KeyboardModifier modifiers, MouseButton buttons, DeviceAction action,
               const Eigen::Vector2f &pos = Eigen::Vector2f::Zero())
        : _modifiers(modifiers), _buttons(buttons), _action(action), _position(pos) {
        encoding = (static_cast<uint64_t>(modifiers) << 56) | static_cast<uint64_t>(action) << 32 |
                   static_cast<uint64_t>(buttons);
    }
    const KeyboardModifier &modifiers() const { return _modifiers; }
    const MouseButton &buttons() const { return _buttons; }
    const DeviceAction &action() const { return _action; }
    const Eigen::Vector2f &position() const { return _position; }
    KeyboardModifier &modifiers() { return _modifiers; }
    MouseButton &buttons() { return _buttons; }
    DeviceAction &action() { return _action; }
    Eigen::Vector2f &position() { return _position; }

private:
    KeyboardModifier _modifiers;
    MouseButton _buttons;
    DeviceAction _action;
    Eigen::Vector2f _position;
};

struct KeyboardEvent : public Event {
public:
    KeyboardEvent(KeyboardModifier modifiers, Key key, DeviceAction action)
        : _modifiers(modifiers), _key(key), _action(action) {
        encoding =
            (static_cast<uint64_t>(modifiers) << 56) | static_cast<uint64_t>(action) << 32 | static_cast<uint64_t>(key);
    }
    KeyboardModifier modifiers() const { return _modifiers; }
    Key key() const { return _key; }
    DeviceAction action() const { return _action; }

private:
    KeyboardModifier _modifiers;
    Key _key;
    DeviceAction _action;
};

struct WheelEvent : public Event {
    WheelEvent(const Eigen::Vector2f &offset = Eigen::Vector2f::Zero()) : _offset(offset) {
        encoding = static_cast<uint64_t>(WheelMove) << 32;
    }
    Eigen::Vector2f offset() const { return _offset; }

private:
    Eigen::Vector2f _offset;
};

struct CommandEvent : public Event {
    CommandEvent(uint32_t cmd_offset) : cmd_id(cmd_offset) {
        encoding = static_cast<uint64_t>(ActionTrigger + cmd_offset) << 32;
    }
    uint32_t cmd_id;
};

extern std::unordered_map<int, KeyboardModifier> glfw_modifier_map;
extern std::unordered_map<int, MouseButton> glfw_button_map;
extern std::unordered_map<int, DeviceAction> glfw_action_map;
extern std::unordered_map<int, Key> glfw_key_map;

} // namespace Vernon

#endif