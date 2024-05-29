use std::any::TypeId;
use std::hash::{Hash, Hasher,DefaultHasher};

use crate::geometry::common::boundbox::{Bound, Rectangle};
use crate::ui_system::input::*;
use crate::ui_system::style_sheet::{AssetResource, SizePolicy, StyleSheet};
use cxx::{SharedPtr, UniquePtr};
use na::{zero, SVector, Vector2};
use nalgebra as na;

use super::style_sheet::VisualEffect;

#[cxx::bridge(namespace = "Vernon")]
pub mod ffi {

    // Shared structs with fields visible to both languages.
    struct SharedMouseEvent {
        modifiers: u32,
        buttons: u32,
        action: u32,
        pos_x: f32,
        pos_y: f32,
    }
    struct SharedKeyBoardEvent {
        modifiers: u32,
        key: u32,
        action: u32,
    }
    struct SharedWheelEvent {
        offset_x: f32,
        offset_y: f32,
    }
    // struct SharedPaintEvent {
    //     offset_x: f32,
    //     offset_y: f32,
    // }
    struct SharedStyleSheet {
        size_policy: u32,
        size: *const f32,
        position: *const f32,
        border_width: f32,
        visible: bool,
    }
    // // Rust types and signatures exposed to C++.
    // extern "Rust" {
    //     type MultiBuf;

    //     fn next_chunk(buf: &mut MultiBuf) -> &[u8];
    // }
    // C++ types and signatures exposed to Rust.
    unsafe extern "C++" {
        include!("/Users/yuanxinyu/Vernon/Vernon/wrapper/rust/ui_element_wrapper.h");
        type BoundWrapper = crate::geometry::common::boundbox::ffi::BoundWrapper;
        type UIElementWrapper;
        fn new_element() -> UniquePtr<UIElementWrapper>;
        fn appy_style_sheet(self: &UIElementWrapper, style_sheet: &SharedStyleSheet);
        // window function
        fn new_window(self: &UIElementWrapper, name: &str);
        fn build_child_element(self: &UIElementWrapper, child: &UniquePtr<UIElementWrapper>)
            -> i32;
        // button function
        fn new_button(self: &UIElementWrapper, name: &str);
        // close function
        fn close(self: &UIElementWrapper);
        // close children of window
        fn close_children(self: &UIElementWrapper);
        // common function
        fn paint_image(
            self: &UIElementWrapper,
            img_path: &str,
            rect: &UniquePtr<BoundWrapper>,
            z_index: i32,
        );

        unsafe fn add_mouse_event_handler(
            self: &UIElementWrapper,
            closure: *mut c_char,
            handler: unsafe fn(*mut c_char, &SharedMouseEvent),
        );
        unsafe fn add_keyboard_event_handler(
            self: &UIElementWrapper,
            closure: *mut c_char,
            handler: unsafe fn(*mut c_char, &SharedKeyBoardEvent),
        );
        unsafe fn add_wheel_event_handler(
            self: &UIElementWrapper,
            closure: *mut c_char,
            handler: unsafe fn(*mut c_char, &SharedWheelEvent),
        );
        // unsafe fn add_custom_event_handler(
        //     self: &UIElementWrapper,
        //     type_hash: u64,
        //     closure: *mut c_char,
        //     handler: unsafe fn(*mut c_char, *mut c_char),
        // );
        // unsafe fn emit(
        //     self: &UIElementWrapper,
        //     type_hash: u64,
        //     event: *mut c_char,
        // );
        // unsafe fn add_paint_event_handler(
        //     self: &UIElementWrapper,
        //     closure: *mut c_char,
        //     handler: unsafe fn(*mut c_char, &SharedPaintEvent),
        // );
    }
}

pub enum UIElementType {
    Window,
    Button,
}

pub type UIElementHandle = i32;

fn ffi_to_mouse_event(event: &ffi::SharedMouseEvent) -> MouseEvent {
    MouseEvent {
        modifiers: KeyboardModifier::NoModifier,
        buttons: MouseButton::LeftButton,
        action: DeviceAction::KeyPress,
        position: Vector2::new(event.pos_x, event.pos_y),
    }
}

fn ffi_to_keyboard_event(event: &ffi::SharedKeyBoardEvent) -> KeyboardEvent {
    KeyboardEvent {
        modifiers: KeyboardModifier::NoModifier,
        key: Key::Key0,
        action: DeviceAction::KeyPress,
    }
}

fn ffi_to_wheel_event(event: &ffi::SharedWheelEvent) -> WheelEvent {
    WheelEvent {
        offset: Vector2::new(event.offset_x, event.offset_y),
    }
}

fn to_ffi_style_sheet(style_sheet: &StyleSheet) -> ffi::SharedStyleSheet {
    ffi::SharedStyleSheet {
        size_policy: style_sheet.size_policy.clone() as u32,
        size: style_sheet.size.as_ptr(),
        position: style_sheet.position.as_ptr(),
        border_width: style_sheet.border_width,
        visible: style_sheet.visible,
    }
}

pub trait UIElementTrait {
    fn ui_type(&self) -> UIElementType;
    // fn cxx_ptr(&self) -> &Self::CXXType;
    fn cxx_ptr(&self) -> &cxx::UniquePtr<ffi::UIElementWrapper>;
    // fn add_paint_event_handler(handler: fn(&ffi::SharedPaintEvent));
    fn add_mouse_event_handler<F: FnMut(&MouseEvent)>(&self, handler: F) {
        fn call_closure<F: FnMut(&MouseEvent)>(
            c_ptr: *mut cxx::private::c_char,
            event: &ffi::SharedMouseEvent,
        ) {
            let c = unsafe { &mut *(c_ptr as *mut F) };
            c(&ffi_to_mouse_event(event));
        }
        let box_handle = Box::new(handler);
        unsafe {
            let ch = Box::into_raw(box_handle) as *mut cxx::private::c_char;
            self.cxx_ptr()
                .add_mouse_event_handler(ch, call_closure::<F>);
        }
    }
    fn add_keyboard_event_handler<F: FnMut(&KeyboardEvent)>(&self, handler: F) {
        fn call_closure<F: FnMut(&KeyboardEvent)>(
            c_ptr: *mut cxx::private::c_char,
            event: &ffi::SharedKeyBoardEvent,
        ) {
            let c = unsafe { &mut *(c_ptr as *mut F) };
            c(&ffi_to_keyboard_event(event));
        }
        let box_handle = Box::new(handler);
        unsafe {
            let ch = Box::into_raw(box_handle) as *mut cxx::private::c_char;
            self.cxx_ptr()
                .add_keyboard_event_handler(ch, call_closure::<F>);
        }
    }
    fn add_wheel_event_handler<F: FnMut(&WheelEvent)>(&self, handler: F) {
        fn call_closure<F: FnMut(&WheelEvent)>(
            c_ptr: *mut cxx::private::c_char,
            event: &ffi::SharedWheelEvent,
        ) {
            let c = unsafe { &mut *(c_ptr as *mut F) };
            c(&ffi_to_wheel_event(event));
        }
        let box_handle = Box::new(handler);
        unsafe {
            let ch = Box::into_raw(box_handle) as *mut cxx::private::c_char;
            self.cxx_ptr()
                .add_wheel_event_handler(ch, call_closure::<F>);
        }
    }
    // fn add_custom_event_handler<F: FnMut(&E), E: Clone + 'static>(&self, handler: F) {
    //     fn call_closure<F: FnMut(&E), E: Clone>(
    //         c_ptr: *mut cxx::private::c_char,
    //         event: *mut cxx::private::c_char,
    //     ) {
    //         let c = unsafe { &mut *(c_ptr as *mut F) };
    //         let et = unsafe {
    //             &*(event as *const E)
    //         };
    //         c(et);
    //     }
    //     let box_handle = Box::new(handler);
    //     let mut hasher = DefaultHasher::new();
    //     TypeId::of::<E>().hash(&mut hasher);
    //     unsafe {
    //         let ch = Box::into_raw(box_handle) as *mut cxx::private::c_char;
    //         self.cxx_ptr()
    //             .add_custom_event_handler(hasher.finish(), ch, call_closure::<F, E>);
    //     }
    // }
    // fn emit<E: Clone + 'static>(&self, event: &E) {
    //     let event_clone = Box::new(event.clone());
    //     let mut hasher = DefaultHasher::new();
    //     TypeId::of::<E>().hash(&mut hasher);
    //     unsafe {
    //         let event_ptr = Box::into_raw(event_clone) as *mut cxx::private::c_char;
    //         self.cxx_ptr().emit(hasher.finish(), event_ptr);
    //     }
    // }
    // paint on ui element
    fn paint_image(&self, img_path: &str, rect: &Rectangle) {
        let mut hasher = DefaultHasher::new();
        7920.hash(&mut hasher);
        hasher.finish();
        self.paint_image_with_z_index(img_path, rect, -1);
    }
    fn paint_image_with_z_index(&self, img_path: &str, rect: &Rectangle, z_index: i32) {
        self.cxx_ptr()
            .paint_image(img_path, rect.cxx_ptr(), z_index);
    }
    fn handle_mut(&mut self) -> &mut UIElementHandle;
    fn handle(&self) -> Option<UIElementHandle>;
    fn appy_style_sheet(&self, style_sheet: &StyleSheet) {
        match &style_sheet.visual {
            VisualEffect::Image(images) => {
                for image in images.iter() {
                    match &image.resource {
                        AssetResource::Uri(path) => {
                            self.cxx_ptr().paint_image(
                                path.as_str(),
                                image.rectangle.cxx_ptr(),
                                image.z_index,
                            );
                        }
                        _ => {}
                    }
                }
            }
            _ => {}
        }
        let ffi_st = to_ffi_style_sheet(style_sheet);
        self.cxx_ptr().appy_style_sheet(&ffi_st);
    }
}
