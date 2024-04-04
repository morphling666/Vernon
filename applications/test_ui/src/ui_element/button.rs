use crate::ui_element::ui_element::{UIElementHandle, UIElementType, UIElementTrait};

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
        include!("/Users/yuanxinyu/Vernon/Vernon/binding/rust/button_wrapper.h");

        type ButtonWrapper;
        fn new_button(name: &str) -> SharedPtr<ButtonWrapper>;
    }
}

pub struct Button {
    button: cxx::SharedPtr<ffi::ButtonWrapper>,
    handle: UIElementHandle,
}

impl UIElementTrait for Button {
    fn ui_type(&self) -> UIElementType {
        UIElementType::Button
    }
}

impl Button {
    pub fn new(name: &str) -> Button {
        let button = ffi::new_button(name);
        Button { button, handle: -1 }
    }
    pub fn cxx_ptr(&self) -> &cxx::SharedPtr<ffi::ButtonWrapper> {
        &self.button
    }
}