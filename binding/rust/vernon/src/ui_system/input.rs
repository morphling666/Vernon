use na::{zero, SVector, Vector2};
use nalgebra as na;

#[repr(u32)]
#[derive(Debug)]
pub enum KeyboardModifier {
    NoModifier,
    ShiftModifier,
    ControlModifier,
    AltModifier,
    SuperModifier,
    CapsLockModifier,
    NumLockModifier,
}

#[repr(u32)]
#[derive(Debug)]
pub enum Key {
    KeyUnknown,
    KeySpace,
    KeyComma,
    KeyApostrophe,
    KeyMinus,
    KeyPeriod,
    KeySlash,
    Key0,
    Key1,
    Key2,
    Key3,
    Key4,
    Key5,
    Key6,
    Key7,
    Key8,
    Key9,
    KeySemicolon,
    KeyEqual,
    KeyA,
    KeyB,
    KeyC,
    KeyD,
    KeyE,
    KeyF,
    KeyG,
    KeyH,
    KeyI,
    KeyJ,
    KeyK,
    KeyL,
    KeyM,
    KeyN,
    KeyO,
    KeyP,
    KeyQ,
    KeyR,
    KeyS,
    KeyT,
    KeyU,
    KeyV,
    KeyW,
    KeyX,
    KeyY,
    KeyZ,
}

#[repr(u32)]
#[derive(Debug)]
pub enum MouseButton {
    NoButton,
    LeftButton,
    RightButton,
    MiddleButton,
}

#[repr(u32)]
#[derive(Debug)]
pub enum DeviceAction {
    NoAction,
    MousePress,
    MouseMove,
    MouseRelease,
    KeyPress,
    KeyRelease,
    WheelMove,
    ActionTrigger,
}

#[derive(Debug)]
pub struct MouseEvent {
    pub modifiers: KeyboardModifier,
    pub buttons: MouseButton,
    pub action: DeviceAction,
    pub position: SVector<f32, 2>,
}

#[derive(Debug)]
pub struct KeyboardEvent {
    pub modifiers: KeyboardModifier,
    pub key: Key,
    pub action: DeviceAction,
}

#[derive(Debug)]
pub struct WheelEvent {
    pub offset: SVector<f32, 2>,
}
