use crate::ui_element::ui_element::{UIElementHandle, UIElementType, UIElementTrait};
use crate::ui_element::button::Button;

#[cxx::bridge(namespace = "Vernon")]
pub mod ffi {
    // Shared structs with fields visible to both languages.
    // struct BlobMetadata {
    //     size: usize,
    //     tags: Vec<String>,
    // }

    // // Rust types and signatures exposed to C++.
    // extern "Rust" {
    //     type MultiBuf;

    //     fn next_chunk(buf: &mut MultiBuf) -> &[u8];
    // }

    // C++ types and signatures exposed to Rust.

    // use cxx::SharedPtr;
    unsafe extern "C++" {
        include!("/Users/yuanxinyu/Vernon/Vernon/binding/rust/window_wrapper.h");
        type ButtonWrapper = crate::ui_element::button::ffi::ButtonWrapper;
        type WindowWrapper;
        fn new_window(name: &str) -> SharedPtr<WindowWrapper>;
        fn build_child_element(self: &WindowWrapper, child: &SharedPtr<ButtonWrapper>) -> i32;
    }
    // impl SharedPtr<WindowWrapper> {}
}

pub struct Window {
    window: cxx::SharedPtr<ffi::WindowWrapper>,
    pub handle: UIElementHandle,
}


impl UIElementTrait for Window {
    fn ui_type(&self) -> UIElementType {
        UIElementType::Window
    }
}

impl Window {
    pub fn new(name: &str) -> Window {
        let win = ffi::new_window(name);
        Window { window: win, handle: -1 }
    }
    pub fn build_child_element(&self, child: &mut Button) -> UIElementHandle {
        self.window.build_child_element(child.cxx_ptr())
    }
    pub fn cxx_ptr(&self) -> &cxx::SharedPtr<ffi::WindowWrapper> {
        &self.window
    }
}