use vernon::ui_system::application::App;
use vernon::ui_system::window::Window;
use vernon::ui_system::button::Button;
use vernon::geometry::common::boundbox::Rectangle;
use vernon::ui_system::ui_element::{UIElementHandle, UIElementTrait};
use vernon::ui_system::style_sheet::{StyleSheet, SizePolicy};

use nalgebra::Vector2;

pub struct Editor {
    app: App,
    dock_id: UIElementHandle,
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
    pub use lib::State;
}

impl Editor {
    pub fn new() -> Editor {
        let app = App::new("rust app");
        // app.from_xml("/Users/yuanxinyu/Vernon/applications/vernon_editor/assets/index.xml");
        // app.parser_css("/Users/yuanxinyu/Vernon/applications/vernon_editor/assets/index.css");
        // let dock_id = app.build_dock_space();
        // let mut display = Window::new("display");
        // app.build_window(&mut display, Some(dock_id));
    
        // let mut button = Button::new("click");
        // display.build_child_element(&mut button);
        // let mut assets = Window::new("assets");
        // app.build_window(&mut assets, Some(dock_id));
        // let mut property = Window::new("properties");
        // app.build_window(&mut property, Some(dock_id));
        // let rect = Rectangle::new(Vector2::new(0.0, 0.0), Vector2::new(1.0, 1.0));
        // let asset_base = "/Users/yuanxinyu/Vernon/applications/game/assets/";
        // button.paint_image(format!("{}lock.png", asset_base).as_str(), &rect);
        // button.add_mouse_event_handler(|event| {
        //     println!("mouse pos x={}, y={}", event.x, event.y);
        // });
        // let editor = Editor { app, dock_id };
        // editor.hierarchy_init();
        let editor = Editor { app, dock_id: -1 };
        editor
    }
    pub fn load_ui_system(&self) {
        self.app.add_ui_system(hot_lib::load_ui_system);
        // self.app.add_ui_system(lib::load_ui_system);
    }
    pub fn run(&self) {
        self.app.run();
    }
    fn hierarchy_init(&self) {
        let mut hierarchy = Window::new("hierarchy");
        self.app.build_window(&mut hierarchy, Some(self.dock_id));
        let mut button = Button::new("click");
        hierarchy.build_child_element(&mut button);
    }
}

