use notify::{Config, Event, RecommendedWatcher, RecursiveMode, Watcher};
use std::path::Path;
use std::sync::{Arc, Mutex};
use std::thread::JoinHandle;
use vernon::ui_system::application::*;
use vernon::ui_system::window::Window;
use vernon::ui_system::button::Button;
use vernon::ui_system::ui_element::*;
use vernon::ui_system::style_sheet::*;
use vernon::ecs::system::*;
use vernon::geometry::common::boundbox::Rectangle;
use nalgebra::Vector2;

pub struct Client {
    app: Arc<App>,
    reload_handle: JoinHandle<()>,
    is_run: Arc<Mutex<bool>>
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

impl Client {
    pub fn new() -> Client {
        let app = Arc::new(App::new("Adventure"));
        // let (tx, rx) = std::sync::mpsc::channel();
        let is_run = Arc::new(Mutex::new(true));
        let reload_run = Arc::clone(&is_run);
        let reload_app = Arc::clone(&app);
        let reload_handle = std::thread::spawn(move || {
            while *reload_run.lock().unwrap() {
                // reload when dyn lib update
                // if hot_lib::was_updated() {
                //     reload_app.reload_toggle();
                // }
            }
        });
        let editor = Client { app, reload_handle, is_run };
        editor
    }
    fn build_system_graph(app: &Arc<App>) {
        let mut startup_graph = SystemGraph::new();
        let player_handle = startup_graph.build_system(System::new(|| {
            let player = archetype!();
        }));
        let ui_handle = startup_graph.build_system(System::new(|| {
            let dock_id = app.build_dock_space();
            let mut display = Window::new("display");
            app.build_window(&mut display, Some(dock_id));
            let mut button = Button::new("click");
            let button_handle = display.build_child_element(&mut button);
            let rect = Rectangle::new(Vector2::new(0.0, 0.0), Vector2::new(1.0, 1.0));
            let asset_base = "/Users/yuanxinyu/Vernon/applications/game/assets/";
            button.paint_image(format!("{}lock.png", asset_base).as_str(), &rect);
            println!("btn handle={}", button_handle);
            button.add_mouse_event_handler(move |event| {
                println!("mouse event = {:?}, button_handle = {}", event, button_handle);
            });
            let click_style = get_style_sheet!(click_btn);
            button.appy_style_sheet(&click_style);
        }));
        // app.add_system_graph(StartUp, startup_graph);
        // app.add_system_graph(Update, update_graph);
    }
    pub fn run(&self) {
        self.app.run();
        *self.is_run.lock().unwrap() = false;
    }
    pub fn close(self) {
        *self.is_run.lock().unwrap() = false;
        let _ =self.reload_handle.join();
    }
}
