use nalgebra::Vector2;

use crate::ui_system::application::Application;
use crate::ui_system::window::Window;
use crate::ui_system::button::Button;
use crate::ui_system::ui_element::{ffi, UIElementTrait};
use crate::geometry::common::boundbox::{self, Rectangle};

pub mod ui_system {
    pub mod application;
    pub mod button;
    pub mod ui_element;
    pub mod window;
}

pub mod geometry {
    pub mod common {
        pub mod boundbox;
    }
    pub mod polygon_mesh;
}

pub mod render {
    pub mod texture;
}
trait Serializer<T> {
    fn encode(&self) -> String;
    fn decode(binary: &str) -> T;
}

fn serialize(obj: String) -> String {
    String::from("serial")
}
macro_rules! reflection {
    (struct $name:ident {
        $(#[$field_attr:meta] $field_name:ident: $field_type:ty,)*
    }) => {
        struct $name {
            $($field_name: $field_type,)*
        }

        impl $name {
            fn get_field_attribute(field_name_prm: &str) -> &'static str {
                let fields = vec![$(stringify!($field_name $field_attr)),*];
                let mut ret_val = "Field Not Found";

                fields.iter().for_each(|field_str| {
                    let parts : Vec<&str> = field_str.split(' ').collect();
                    if parts[0] == field_name_prm {
                        ret_val = parts[1];
                    }
                });
                ret_val
            }
        }

        impl Serializer<$name> for $name {
            fn encode(&self) -> String {
                let binarys = vec![$(serialize(self.$field_name.clone())),*];
                let mut binary = String::new();
                for bin in binarys.iter() {
                    binary.push_str(bin);
                }
                binary
            }
            fn decode(binary: &str) -> $name {
                $name { field1: String::from("a"), field2: String::from("b") }
            }
        }
    }
}

reflection! {
    struct S {
        #[serde(default)]
        field1: String,
        #[serde(default)]
        field2: String,
    }
}

fn button_handler(event: &ffi::SharedMouseEvent) {
    println!("mouse pos x={}, y={}", event.x, event.y);
}

fn main() {
    let app = Application::new("rust app");
    let dock_id = app.build_dock_space();
    let mut window = Window::new("display");
    println!("window handle={}", app.build_window(&mut window, Some(dock_id)));
    let mut button = Button::new("click");
    println!("button handle={}", window.build_child_element(&mut button));
    // button.add_mouse_event_handler(button_handler);
    let asset_base = "/Users/yuanxinyu/Vernon/applications/game/assets/";
    let rect = Rectangle::new(Vector2::new(0.0, 0.0), Vector2::new(1.0, 1.0));
    button.paint_image(format!("{}lock.png", asset_base).as_str(), &rect);
    button.add_mouse_event_handler(|event| {
        println!("mouse pos x={}, y={}", event.x, event.y);
    });
    app.run();
    // boundbox::collider_test();
    println!("application close!");
    let s = S { field1: String::from("a"), field2: String::from("b") };
    println!("encode={}", s.encode());
    let new_s = S::decode("aa");
    println!("decode={}, {}", new_s.field1, new_s.field2);
    let field1_attribute = S::get_field_attribute("field1");
    let field2_attribute = S::get_field_attribute("field2");
    let field3_attribute = S::get_field_attribute("field3");
    println!("Field 1 Attribute: {:?}", field1_attribute);
    println!("Field 2 Attribute: {:?}", field2_attribute);
    println!("Field 3 Attribute: {:?}", field3_attribute);
}