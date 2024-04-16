use std::io::{BufRead, BufReader};
use std::process;

use crate::ui_system::window::Window;
use crate::ui_system::ui_element::{UIElementTrait, UIElementHandle};
//use crate::ui_element::window::ffi::WindowWrapper;

#[cxx::bridge(namespace = "Vernon")]
mod ffi {
    // Shared structs with fields visible to both languages.
    // struct BlobMetadata {
    //     size: usize,
    //     tags: Vec<String>,
    // }

    // // Rust types and signatures exposed to C++.
    extern "Rust" {
        type App;

        // fn next_chunk(buf: &mut MultiBuf) -> &[u8];
    }

    // C++ types and signatures exposed to Rust.

    // use cxx::SharedPtr;
    unsafe extern "C++" {
        include!("/Users/yuanxinyu/Vernon/Vernon/wrapper/rust/ui_wrapper.h");
        type UIElementWrapper = crate::ui_system::ui_element::ffi::UIElementWrapper;
        type ApplicationWrapper;
        fn new_application(name: &str) -> SharedPtr<ApplicationWrapper>;
        fn add_ui_system(self: &ApplicationWrapper, app: &App, ui_loader: fn(&App));
        fn reload_toggle(self: &ApplicationWrapper);
        fn build_window(self: &ApplicationWrapper, ptr: &SharedPtr<UIElementWrapper>, dock_id: i32) -> i32;
        fn build_dock_space(self: &ApplicationWrapper) -> i32;
        fn run(self: &ApplicationWrapper);
    }
}

use std::path::Path;
use lightningcss::{
    bundler::{Bundler, FileProvider},
    stylesheet::ParserOptions
};
use markup5ever_rcdom as rcdom;

use rcdom::{NodeData, RcDom, Handle};
use xml5ever::driver::parse_document;
use xml5ever::Attribute;
use xml5ever::tendril::TendrilSink;
pub struct App {
    app: cxx::SharedPtr<ffi::ApplicationWrapper>
    // elements: Vec<Box<dyn UIElement>>
}
unsafe impl Send for ffi::ApplicationWrapper {}
unsafe impl Sync for ffi::ApplicationWrapper {}

impl App {
    pub fn new(name: &str) -> App {
        let app = ffi::new_application(name);
        App { app }
    }
    pub fn add_ui_system(&self, ui_loader: fn(&App)) {
        self.app.add_ui_system(&self, ui_loader);
    }
    pub fn reload_toggle(&self) {
        self.app.reload_toggle();
    }
    fn process_document(&self, handle: Handle) {
        self.traverse_dom(String::from(""), handle, 0);
    }

    fn traverse_dom(&self, pelem: String, handle: Handle, depth: usize) {
        // let node = handle.data.clone();
        let mut elem_type = String::from("");
        let mut attr_list: Vec<Attribute> = vec![];
        match &handle.data {
            NodeData::Element { name, attrs, .. } => {
                //println!("name={}, attrs={:?}, depth={}", name.local, attrs, depth);
                elem_type = name.local.parse().unwrap();
                attr_list = attrs.borrow().clone();
            }
            NodeData::Text { ref contents } => {
                //println!("content={}, depth={}", contents.borrow().escape_default(), depth);
                elem_type = contents.borrow().parse().unwrap();
            }
            _ => ()
        }
        match elem_type.as_str() {
            "link" => {
                println!("parser css");
            }
            "title" => {
                println!("tile content={}", elem_type);
            }
            "dock" => {
                println!("build dock space");
                // self.build_dock_space();
            }
            "window" => {
                println!("build window");
            }
            "button" => {
                println!("build button");
            }
            _ => {}
        }
        for child in handle.children.borrow().iter() {
            self.traverse_dom(elem_type.clone(), child.clone(), depth + 1);
        }
    }
    pub fn from_xml(&self, xml_path: &str) -> Result<(), String> {
        let xml_content = std::fs::read_to_string(xml_path).map_err(|e| e.to_string())?;
        let dom = parse_document(RcDom::default(), Default::default()).one(xml_content);
        self.process_document(dom.document);
        Ok(())
    }

    pub fn parser_css(&self, css_path: &str) {
        let fs = FileProvider::new();
        let mut bundler = Bundler::new(&fs, None, ParserOptions::default());
        let stylesheet = bundler.bundle(Path::new(css_path)).unwrap();
        println!("style sheet={:?}", stylesheet);
    }
    pub fn build_window(&self, window: &mut Window, dock_handle: Option<UIElementHandle>) -> UIElementHandle {
        let handle = self.app.build_window(window.cxx_ptr(), dock_handle.unwrap_or(-1));
        *window.handle_mut() = handle;
        handle
    }
    pub fn build_dock_space(&self) -> UIElementHandle {
        self.app.build_dock_space()
    }
    pub fn run(&self) {
        self.app.run();
    }
}