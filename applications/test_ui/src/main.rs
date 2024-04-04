use crate::ui_element::application::Application;
use crate::ui_element::window::Window;
use crate::ui_element::button::Button;

pub mod ui_element {
    pub mod application;
    pub mod button;
    pub mod ui_element;
    pub mod window;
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


fn main() {
    let app = Application::new("rust app");
    let mut window = Window::new("display");
    let mut button = Button::new("click");
    app.build_window(&mut window);
    window.build_child_element(&mut button);
    // app.load_image(window, "water.jpg");
    // //app.load_image(window, "ocean.jpg");
    // app.build_dependency(button, window);
    // app.button_onclick(button, || {
    //     println!("button from rust clicked!");
    // });
    app.run();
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