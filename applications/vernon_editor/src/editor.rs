use vernon::ui_system::application::Application;
use vernon::ui_system::window::Window;
use vernon::ui_system::button::Button;
use vernon::geometry::common::boundbox::Rectangle;
use vernon::ui_system::ui_element::{UIElementHandle, UIElementTrait, UIElementType};

use nalgebra::Vector2;

pub struct Editor {
    app: Application,
    dock_id: UIElementHandle,
}

impl Editor {
    pub fn new() -> Editor {
        let mut app = Application::new("rust app");
        let dock_id = app.build_dock_space();
        let mut display = Window::new("display");
        app.build_window(&mut display, Some(dock_id));
        let mut button = Button::new("click");
        display.build_child_element(&mut button);
        let mut assets = Window::new("assets");
        app.build_window(&mut assets, Some(dock_id));
        let mut property = Window::new("properties");
        app.build_window(&mut property, Some(dock_id));
        let asset_base = "/Users/yuanxinyu/Vernon/applications/game/assets/";
        let rect = Rectangle::new(Vector2::new(0.0, 0.0), Vector2::new(1.0, 1.0));
        button.paint_image(format!("{}lock.png", asset_base).as_str(), &rect);
        button.add_mouse_event_handler(|event| {
            println!("mouse pos x={}, y={}", event.x, event.y);
        });

        let editor = Editor { app, dock_id };
        editor.hierarchy_init();
        editor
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

