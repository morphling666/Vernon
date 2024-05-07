use crate::utils::fsm::Event;
use na::{zero, SVector, Vector2};
use nalgebra as na;
use std::ops::{BitAnd, BitOr};
use vmacro::Event;

#[repr(u32)]
#[derive(Debug, Clone)]
pub enum KeyboardModifier {
    NoModifier = 0b0000_0000,
    ShiftModifier = 0b0000_0001,
    ControlModifier = 0b0000_0010,
    AltModifier = 0b0000_0100,
    SuperModifier = 0b0000_1000,
    CapsLockModifier = 0b0001_0000,
    NumLockModifier = 0b0010_0000,
}

impl KeyboardModifier {
    pub fn no_modifier(modifiers: u32) -> bool {
        KeyboardModifier::NoModifier as u32 == modifiers
    }
    pub fn enable(self, modifiers: u32) -> bool {
        self as u32 & modifiers != 0
    }
}

#[repr(u32)]
#[derive(Debug, Clone)]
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
#[derive(Debug, Clone)]
pub enum MouseButton {
    NoButton,
    LeftButton,
    RightButton,
    MiddleButton,
}

#[repr(u32)]
#[derive(Debug, Clone)]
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

#[derive(Debug, Clone, Event)]
pub struct MouseEvent {
    pub modifiers: KeyboardModifier,
    pub buttons: MouseButton,
    pub action: DeviceAction,
    pub position: SVector<f32, 2>,
}

#[derive(Debug, Clone, Event)]
pub struct KeyboardEvent {
    pub modifiers: KeyboardModifier,
    pub key: Key,
    pub action: DeviceAction,
}

#[derive(Debug, Clone, Event)]
pub struct WheelEvent {
    pub offset: SVector<f32, 2>,
}

#[cfg(test)]
mod tests {
    use super::{DeviceAction, Key, KeyboardModifier, MouseButton};
    #[test]
    fn test_enum() {
        let modifiers = 0b10;
        if KeyboardModifier::AltModifier.enable(modifiers) {
            println!("alt modifier");
        }
        if KeyboardModifier::ControlModifier.enable(modifiers) {
            println!("control modifier");
        }
    }
}
