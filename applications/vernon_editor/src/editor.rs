use hot_lib_reloader::BlockReload;
use vernon::ui_system::application::App;
use vernon::ui_system::window::Window;
use vernon::ui_system::button::Button;
use vernon::geometry::common::boundbox::Rectangle;
use vernon::ui_system::ui_element::{UIElementHandle, UIElementTrait};
use vernon::ui_system::style_sheet::{StyleSheet, SizePolicy};

use std::sync::Arc;

use nalgebra::Vector2;

pub struct Editor {
    app: Arc<App>,
    reload_handle: JoinHandle<()>,
    is_run: Arc<Mutex<bool>>
}

use hot_lib::*;

#[hot_lib_reloader::hot_module(dylib = "lib")]
mod hot_lib {
    use vernon::ui_system::application::App;
    // Reads public no_mangle functions from lib.rs and  generates hot-reloadable
    // wrapper functions with the same signature inside this module.
    hot_functions_from_file!("lib/src/lib.rs");

    // Because we generate functions with the exact same signatures,
    // we need to import types used
    // pub use lib::State;
    // expose a type to subscribe to lib load events
    #[lib_change_subscription]
    pub fn subscribe() -> hot_lib_reloader::LibReloadObserver {}

    #[lib_updated]
    pub fn was_updated() -> bool {}
}

use notify::{Config, Event, RecommendedWatcher, RecursiveMode, Watcher};
use std::path::Path;
use std::sync::Mutex;
use std::thread::JoinHandle;



impl Editor {
    pub fn new() -> Editor {
        let app = Arc::new(App::new("rust app"));
        // let (tx, rx) = std::sync::mpsc::channel();
        let is_run = Arc::new(Mutex::new(true));
        let reload_run = Arc::clone(&is_run);
        let reload_app = Arc::clone(&app);
        let reload_handle = std::thread::spawn(move || {
            while *reload_run.lock().unwrap() {
                // reload when dyn lib update
                if hot_lib::was_updated() {
                    reload_app.reload_toggle();
                }
            }
        });
        let editor = Editor { app, reload_handle, is_run };
        editor
    }
    pub fn load_ui_system(&self) {
        self.app.add_ui_system(hot_lib::load_ui_system);
        // self.app.add_ui_system(lib::load_ui_system);
    }
    // fn build_system_graph(&self) {
    //     let ui_handle = app.system_graph.build_system(UISystem::new());
    //     let level_handle = app.system_graph.build_system(LevelSystem::new(), ui_handle);
    //     let pre_handle = app.system_graph.build_system(PresentSystem::new(), level_handle);
    //     let ui_handle = app.system_graph.build_system(FightSystem::new(), pre_handle);
    //     self.app.add_ui_system(hot_lib::load_setup_system);
    //     self.app.add_ui_system(hot_lib::load_update_system);
    // }
    pub fn run(&self) {
        self.app.run();
        *self.is_run.lock().unwrap() = false;
    }
    pub fn close(self) {
        *self.is_run.lock().unwrap() = false;
        let _ =self.reload_handle.join();
    }
    // fn hierarchy_init(&self) {
    //     let mut hierarchy = Window::new("hierarchy");
    //     self.app.build_window(&mut hierarchy, Some(self.dock_id));
    //     let mut button = Button::new("click");
    //     hierarchy.build_child_element(&mut button);
    // }
}

