use crate::geometry::common::boundbox::{BoundTrait, Rectangle};
use crate::ui_system::style_sheet::{SizePolicy, StyleSheet};
use cxx::{SharedPtr, UniquePtr};

#[cxx::bridge(namespace = "Vernon")]
pub mod ffi {

    // Shared structs with fields visible to both languages.
    struct SharedMouseEvent {
        x: f32,
        y: f32,
    }
    struct SharedKeyBoardEvent {
        key: u32,
        modifiers: u32,
        action: u32,
    }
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
        fn new_element() -> SharedPtr<UIElementWrapper>;
        fn appy_style_sheet(self: &UIElementWrapper, style_sheet: &SharedStyleSheet);
        // window function
        fn new_window(self: &UIElementWrapper, name: &str);
        fn build_child_element(self: &UIElementWrapper, child: &SharedPtr<UIElementWrapper>)
            -> i32;
        // button function
        fn new_button(self: &UIElementWrapper, name: &str);
        // common function
        fn paint_image(
            self: &UIElementWrapper,
            img_path: &str,
            rect: &UniquePtr<BoundWrapper>,
            z_index: i32,
        );
        fn add_mouse_event_handler(self: &UIElementWrapper, handler: fn(&SharedMouseEvent));
        // unsafe fn transform(&self, matrix: *const f32);
        // fn add_key_event_handler(&self, handler: fn(&SharedKeyBoardEvent));
        // fn add_paint_event_handler(&self, handler: fn(&SharedPaintEvent));
    }
}

pub enum UIElementType {
    Window,
    Button,
}

pub type UIElementHandle = i32;

pub trait UIElementTrait {
    fn ui_type(&self) -> UIElementType;
    // fn cxx_ptr(&self) -> &Self::CXXType;
    fn cxx_ptr(&self) -> &cxx::SharedPtr<ffi::UIElementWrapper>;
    // fn add_paint_event_handler(handler: fn(&ffi::SharedPaintEvent));
    fn add_mouse_event_handler(&self, handler: fn(&ffi::SharedMouseEvent));
    // paint on ui element
    fn paint_image(&self, img_path: &str, rect: &Rectangle) {
        self.paint_image_with_z_index(img_path, rect, -1);
    }
    fn paint_image_with_z_index(&self, img_path: &str, rect: &Rectangle, z_index: i32) {
        self.cxx_ptr()
            .paint_image(img_path, rect.cxx_ptr(), z_index);
    }
    fn handle_mut(&mut self) -> &mut UIElementHandle;
    fn handle(&self) -> Option<UIElementHandle>;
    fn appy_style_sheet(&self, style_sheet: &StyleSheet) {
        let ffi_st = Self::to_ffi_style_sheet(style_sheet);
        self.cxx_ptr().appy_style_sheet(&ffi_st);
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
}
