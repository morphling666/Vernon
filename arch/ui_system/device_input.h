#ifndef FSM_H
#define FSM_H

#include <functional>
#include <unordered_map>

namespace Vernon {

enum KeyboardModifier { ShiftModifier, ControlModifier, AltModifier, SuperModifier, CapsLockModifier, NumLockModifier };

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

enum DeviceAction : uint32_t { MousePress, MouseMove, MouseRelease, KeyPress, KeyRelease, WheelMove, ActionTrigger };

struct EnumClassHash {
    template <typename T> std::size_t operator()(T t) const { return static_cast<std::size_t>(t); }
};

struct Event {
    uint64_t encoding;
};

struct MouseEvent : public Event {
    MouseEvent(KeyboardModifier modifiers_, MouseButton buttons_, DeviceAction action_)
        : modifiers(modifiers_), buttons(buttons_), action(action_) {
        encoding = (static_cast<uint64_t>(modifiers) << 56) | static_cast<uint64_t>(action) << 32 | buttons_;
    }
    KeyboardModifier modifiers;
    MouseButton buttons;
    DeviceAction action;
};

struct KeyboardEvent : public Event {
    KeyboardEvent(KeyboardModifier modifiers_, Key key_, DeviceAction action_)
        : modifiers(modifiers_), key(key_), action(action_) {
        encoding = (static_cast<uint64_t>(modifiers) << 56) | static_cast<uint64_t>(action_) << 32 |
                   static_cast<uint64_t>(key);
    }
    KeyboardModifier modifiers;
    Key key;
    DeviceAction action;
};

struct WheelEvent : public Event {
    WheelEvent() { encoding = static_cast<uint64_t>(WheelMove) << 32; }
};

struct CommandEvent : public Event {
    CommandEvent(uint32_t cmd_offset) : cmd_id(cmd_offset) {
        encoding = static_cast<uint64_t>(ActionTrigger + cmd_offset) << 32;
    }
    uint32_t cmd_id;
};

} // namespace Vernon

#endif