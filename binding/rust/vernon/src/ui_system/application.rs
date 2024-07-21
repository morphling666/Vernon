use std::alloc::System;
use std::any::TypeId;
use std::collections::HashMap;
use std::io::{BufRead, BufReader};
use std::process;

use nalgebra::OPoint;

use crate::ecs;
use crate::ui_system::ui_element::{UIElementHandle, UIElementTrait};
use crate::ui_system::window::Window;
use crate::utils::graph::*;

use super::button::Button;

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
        fn new_application(name: &str) -> UniquePtr<ApplicationWrapper>;
        fn add_ui_system(self: &ApplicationWrapper, app: &App, ui_loader: fn(&App));
        fn reload_toggle(self: &ApplicationWrapper);
        fn build_window(
            self: &ApplicationWrapper,
            ptr: &UniquePtr<UIElementWrapper>,
            dock_id: i32,
        ) -> i32;
        fn build_dock_space(self: &ApplicationWrapper) -> i32;
        fn close(self: &ApplicationWrapper, handle: i32);
        fn run(self: &ApplicationWrapper);
    }
}

// use lightningcss::{
//     bundler::{Bundler, FileProvider},
//     stylesheet::ParserOptions,
// };
// use markup5ever_rcdom as rcdom;
// use std::path::Path;

// use rcdom::{Handle, NodeData, RcDom};
// use xml5ever::driver::parse_document;
// use xml5ever::tendril::TendrilSink;
// use xml5ever::Attribute;
pub struct App {
    app: cxx::UniquePtr<ffi::ApplicationWrapper>,
    // next_system_id: usize,
    // id_to_system: HashMap<usize, Box<dyn ecs::system::System>>,
    // system_graph: DiGraph<usize, usize>,
    // elements: Vec<Box<dyn UIElement>>
}
unsafe impl Send for ffi::ApplicationWrapper {}
unsafe impl Sync for ffi::ApplicationWrapper {}

impl App {
    pub fn new(name: &str) -> App {
        let app = ffi::new_application(name);
        App {
            app,
            // next_system_id: 0,
            // id_to_system: HashMap::new(),
            // system_graph: DiGraph::new(),
        }
    }
    pub fn add_ui_system(&self, ui_loader: fn(&App)) {
        self.app.add_ui_system(&self, ui_loader);
    }
    pub fn close(&self, handle: UIElementHandle) {
        self.app.close(handle);
    }
    pub fn reload_toggle(&self) {
        self.app.reload_toggle();
    }
    // pub fn build_system(
    //     &mut self,
    //     system: Box<dyn ecs::system::System>,
    //     parent: Option<usize>,
    // ) -> usize {
    //     let id = self.next_system_id;
    //     self.id_to_system.insert(id, system);
    //     self.system_graph.add_node(&id);
    //     if let Some(parent_id) = parent {
    //         self.system_graph.add_edge(&parent_id, &id, None);
    //     }
    //     self.next_system_id += 1;
    //     id
    // }
    // fn process_document(&self, handle: Handle) {
    //     self.traverse_dom(String::from(""), handle, 0);
    // }

    // fn traverse_dom(&self, pelem: String, handle: Handle, depth: usize) {
    //     // let node = handle.data.clone();
    //     let mut elem_type = String::from("");
    //     let mut attr_list: Vec<Attribute> = vec![];
    //     match &handle.data {
    //         NodeData::Element { name, attrs, .. } => {
    //             //println!("name={}, attrs={:?}, depth={}", name.local, attrs, depth);
    //             elem_type = name.local.parse().unwrap();
    //             attr_list = attrs.borrow().clone();
    //         }
    //         NodeData::Text { ref contents } => {
    //             //println!("content={}, depth={}", contents.borrow().escape_default(), depth);
    //             elem_type = contents.borrow().parse().unwrap();
    //         }
    //         _ => (),
    //     }
    //     match elem_type.as_str() {
    //         "link" => {
    //             println!("parser css");
    //         }
    //         "title" => {
    //             println!("tile content={}", elem_type);
    //         }
    //         "dock" => {
    //             println!("build dock space");
    //             // self.build_dock_space();
    //         }
    //         "window" => {
    //             println!("build window");
    //         }
    //         "button" => {
    //             println!("build button");
    //         }
    //         _ => {}
    //     }
    //     for child in handle.children.borrow().iter() {
    //         self.traverse_dom(elem_type.clone(), child.clone(), depth + 1);
    //     }
    // }
    // pub fn from_xml(&self, xml_path: &str) -> Result<(), String> {
    //     let xml_content = std::fs::read_to_string(xml_path).map_err(|e| e.to_string())?;
    //     let dom = parse_document(RcDom::default(), Default::default()).one(xml_content);
    //     self.process_document(dom.document);
    //     Ok(())
    // }

    // pub fn parser_css(&self, css_path: &str) {
    //     let fs = FileProvider::new();
    //     let mut bundler = Bundler::new(&fs, None, ParserOptions::default());
    //     let stylesheet = bundler.bundle(Path::new(css_path)).unwrap();
    //     println!("style sheet={:?}", stylesheet);
    // }
    pub fn build_window(
        &self,
        window: &mut Window,
        dock_handle: Option<UIElementHandle>,
    ) -> UIElementHandle {
        let handle = self
            .app
            .build_window(window.cxx_ptr(), dock_handle.unwrap_or(-1));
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
