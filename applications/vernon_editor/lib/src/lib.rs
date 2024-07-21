#[macro_use] extern crate vernon;

use vernon::ui_system::application::App;
use vernon::ui_system::style_sheet::*;
use vernon::ecs::system::*;

use vernon::ui_system::ui_element::{UIElementHandle, UIElementTrait};
use vernon::ui_system::window::Window;
use vernon::ui_system::button::Button;
use vernon::geometry::common::boundbox::Rectangle;
use nalgebra::Vector2;
use std::sync::Arc;

pub mod component {
    pub mod scene_editor;
}

style_sheet! {
    click_btn {
        size: {
            let a = 0.05;
            let b = 0.05;
            Vector2::new(a, b)
        },
        position: Vector2::new(0.1, 0.1),
        visual: VisualEffect::Image(String::from("path")),
    }
}

#[no_mangle]
pub fn load_ui_system(app: &App) {
    let dock_id = app.build_dock_space();
    let mut display = Window::new("display");
    app.build_window(&mut display, Some(dock_id));
    let mut button = Button::new("click");
    let button_handle = display.build_child_element(&mut button);
    let mut assets = Window::new("assets");
    app.build_window(&mut assets, Some(dock_id));
    let mut property = Window::new("properties");
    app.build_window(&mut property, Some(dock_id));
    let rect = Rectangle::new(Vector2::new(0.0, 0.0), Vector2::new(1.0, 1.0));
    let asset_base = "/Users/yuanxinyu/Vernon/applications/game/assets/";
    button.paint_image(format!("{}lock.png", asset_base).as_str(), &rect);
    println!("btn handle={}", button_handle);
    button.add_mouse_event_handler(move |event| {
        println!("mouse event = {:?}, button_handle = {}", event, button_handle);
    });
    let click_style = get_style_sheet!(click_btn);
    button.appy_style_sheet(&click_style);
    init_hierarchy(app, dock_id);
    //app.system_graph.execute(StartUp);
}

fn init_hierarchy(app: &App, dock_id: UIElementHandle) {
    let mut hierarchy = Window::new("hierarchy");
    app.build_window(&mut hierarchy, Some(dock_id));
    let mut button = Button::new("click");
    hierarchy.build_child_element(&mut button);
}

fn init_tool(app: &App, dock_id: UIElementHandle) {
    let mut tool = Window::new("tool");
    app.build_window(&mut tool, Some(dock_id));
    let mut button = Button::new("click");
    tool.build_child_element(&mut button);
}

// #[no_mangle]
// pub fn load_setup_system(app: &App) {
//     let handles = app.system_graph.toposort();
//     for handle in handles {
//         let sys = app.system_graph.get_system(handle);
//         sys.setup();
//     }
// }

// #[no_mangle]
// pub fn load_update_system(app: &App) {
//     let handles = app.system_graph.toposort();
//     for handle in handles {
//         let sys = app.system_graph.get_system(handle);
//         sys.update();
//     }
// }
