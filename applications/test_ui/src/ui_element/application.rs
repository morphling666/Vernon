use crate::ui_element::window::Window;
//use crate::ui_element::window::ffi::WindowWrapper;

#[cxx::bridge(namespace = "Vernon")]
mod ffi {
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
        include!("/Users/yuanxinyu/Vernon/Vernon/binding/rust/ui_wrapper.h");
        type WindowWrapper = crate::ui_element::window::ffi::WindowWrapper;
        type ApplicationWrapper;
        fn new_application(name: &str) -> SharedPtr<ApplicationWrapper>;
        fn build_window(self: &ApplicationWrapper, ptr: &SharedPtr<WindowWrapper>) -> i32;
        fn run(self: &ApplicationWrapper);
    }
}

pub struct Application {
    app: cxx::SharedPtr<ffi::ApplicationWrapper>
    // elements: Vec<Box<dyn UIElement>>
}

impl Application {
    pub fn new(name: &str) -> Application {
        let app = ffi::new_application(name);
        Application { app }
    }
    pub fn build_window(&self, window: &mut Window) -> i32 {
        let handle = self.app.build_window(window.cxx_ptr());
        window.handle = handle;
        handle
    }
    pub fn run(&self) {
        self.app.run();
    }
}