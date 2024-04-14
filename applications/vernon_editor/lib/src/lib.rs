use vernon::ui_system::application::App;
use vernon::ui_system::ui_element::{UIElementHandle, UIElementTrait};
use vernon::ui_system::window::Window;
use vernon::ui_system::button::Button;
use vernon::geometry::common::boundbox::Rectangle;
use nalgebra::Vector2;

pub struct State {
    pub counter: usize,
}

#[no_mangle]
pub fn do_stuff(state: &mut State) {
    state.counter += 10;
    println!("doing stuff in iteration {}", state.counter);
}

#[no_mangle]
pub fn load_ui_system(app: &App) {
    let dock_id = app.build_dock_space();
    let mut display = Window::new("display");
    app.build_window(&mut display, Some(dock_id));

    let mut button = Button::new("click");
    display.build_child_element(&mut button);
    let mut assets = Window::new("assets");
    app.build_window(&mut assets, Some(dock_id));
    let mut property = Window::new("properties");
    app.build_window(&mut property, Some(dock_id));
    let rect = Rectangle::new(Vector2::new(0.0, 0.0), Vector2::new(1.0, 1.0));
    let asset_base = "/Users/yuanxinyu/Vernon/applications/game/assets/";
    button.paint_image(format!("{}lock.png", asset_base).as_str(), &rect);
    button.add_mouse_event_handler(|event| {
        println!("mouse pos x={}, y={}", event.x, event.y);
    });
}