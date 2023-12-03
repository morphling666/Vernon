#include "device_input.h"
#define GLFW_INCLUDE_GLCOREARB
#include <GLFW/glfw3.h> // Will drag system OpenGL headers

namespace Vernon {

std::unordered_map<int, KeyboardModifier> glfw_modifier_map = {
    {GLFW_MOD_SHIFT, ShiftModifier}, {GLFW_MOD_CONTROL, ControlModifier},    {GLFW_MOD_ALT, AltModifier},
    {GLFW_MOD_SUPER, SuperModifier}, {GLFW_MOD_CAPS_LOCK, CapsLockModifier}, {GLFW_MOD_NUM_LOCK, NumLockModifier}};

std::unordered_map<int, MouseButton> glfw_button_map = {{GLFW_MOUSE_BUTTON_LEFT, LeftButton},
                                                        {GLFW_MOUSE_BUTTON_RIGHT, RightButton},
                                                        {GLFW_MOUSE_BUTTON_MIDDLE, MiddleButton}};

std::unordered_map<int, DeviceAction> glfw_action_map = {
    {GLFW_PRESS, MousePress}, {GLFW_RELEASE, MouseRelease}, {GLFW_REPEAT, MouseRelease}};

std::unordered_map<int, Key> glfw_key_map = {{GLFW_KEY_UNKNOWN, Key_Unknown},
                                             {GLFW_KEY_SPACE, Key_Space},
                                             {GLFW_KEY_COMMA, Key_Comma},
                                             {GLFW_KEY_APOSTROPHE, Key_Apostrophe},
                                             {GLFW_KEY_MINUS, Key_Minus},
                                             {GLFW_KEY_PERIOD, Key_Period},
                                             {GLFW_KEY_SLASH, Key_Slash},
                                             {GLFW_KEY_0, Key_0},
                                             {GLFW_KEY_1, Key_1},
                                             {GLFW_KEY_2, Key_2},
                                             {GLFW_KEY_3, Key_3},
                                             {GLFW_KEY_4, Key_4},
                                             {GLFW_KEY_5, Key_5},
                                             {GLFW_KEY_6, Key_6},
                                             {GLFW_KEY_7, Key_7},
                                             {GLFW_KEY_8, Key_8},
                                             {GLFW_KEY_9, Key_9},
                                             {GLFW_KEY_SEMICOLON, Key_Semicolon},
                                             {GLFW_KEY_EQUAL, Key_Equal},
                                             {GLFW_KEY_A, Key_A},
                                             {GLFW_KEY_B, Key_B},
                                             {GLFW_KEY_C, Key_C},
                                             {GLFW_KEY_D, Key_D},
                                             {GLFW_KEY_E, Key_E},
                                             {GLFW_KEY_F, Key_F},
                                             {GLFW_KEY_G, Key_G},
                                             {GLFW_KEY_H, Key_H},
                                             {GLFW_KEY_I, Key_I},
                                             {GLFW_KEY_J, Key_J},
                                             {GLFW_KEY_K, Key_K},
                                             {GLFW_KEY_L, Key_L},
                                             {GLFW_KEY_M, Key_M},
                                             {GLFW_KEY_N, Key_N},
                                             {GLFW_KEY_O, Key_O},
                                             {GLFW_KEY_P, Key_P},
                                             {GLFW_KEY_Q, Key_Q},
                                             {GLFW_KEY_R, Key_R},
                                             {GLFW_KEY_S, Key_S},
                                             {GLFW_KEY_T, Key_T},
                                             {GLFW_KEY_U, Key_U},
                                             {GLFW_KEY_V, Key_V},
                                             {GLFW_KEY_W, Key_W},
                                             {GLFW_KEY_X, Key_X},
                                             {GLFW_KEY_Y, Key_Y},
                                             {GLFW_KEY_Z, Key_Z}};

} // namespace Vernon