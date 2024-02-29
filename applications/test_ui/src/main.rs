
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
    unsafe extern "C++" {
        include!("/Users/yuanxinyu/rust_test/Vernon/Vernon/binding/rust/ui_wrapper.h");

        type ApplicationWrapper;

        fn new_application(name: &str) -> UniquePtr<ApplicationWrapper>;
        fn build_window(&self, name: &str) -> i32;
        fn build_button(&self, name: &str) -> i32;
        fn build_dependency(&self, handle: i32, parent_handle: i32);
        fn load_image(&self, handle: i32, path: &str);
        fn run(&self);
    }
}

trait UIElement {
    fn draw() {}
}

pub struct Window {
    handle: i32,
}

pub struct Button {
    handle: i32,
}

impl UIElement for Window {}
impl UIElement for Button {}

impl Window {
    pub fn new(handle: i32) -> Window {
        Window { handle }
    }
}

pub struct Application {
    app: cxx::UniquePtr<ffi::ApplicationWrapper>
    // elements: Vec<Box<dyn UIElement>>
}

impl Application {
    pub fn new(name: &str) -> Application {
        let app = ffi::new_application(name);
        Application { app }
    }
    pub fn build_window(&self, name: &str) -> i32 {
        self.app.build_window(name)
    }
    pub fn build_button(&self, name: &str) -> i32 {
        self.app.build_button(name)
    }
    pub fn load_image(&self, handle: i32, path: &str) {
        self.app.load_image(handle, path);
    }
    pub fn build_dependency(&self, handle: i32, parent_handle: i32) {
        self.app.build_dependency(handle, parent_handle);
    }
    pub fn run(&self) {
        self.app.run();
    }
}


fn main() {
    let app = Application::new("rust app");
    let window = app.build_window("display");
    let button = app.build_button("click");
    //app.load_image(window, "crate_1.jpg");
    app.load_image(window, "water.jpg");
    //app.load_image(window, "ocean.jpg");
    app.build_dependency(button, window);
    app.run();
    println!("application close!");
}