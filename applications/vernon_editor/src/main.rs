#[macro_use] extern crate vernon;

use crate::editor::Editor;

mod editor;
pub mod parser {
    pub mod scene_parser;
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


use notify::{Config, Event, RecommendedWatcher, RecursiveMode, Watcher};
use std::path::Path;

/// Async, futures channel based event watching
fn watch<P: AsRef<Path>>(path: P) -> notify::Result<()> {
    let (tx, rx) = std::sync::mpsc::channel();

    // Automatically select the best implementation for your platform.
    // You can also access each implementation directly e.g. INotifyWatcher.
    let mut watcher = RecommendedWatcher::new(tx, Config::default())?;

    // Add a path to be watched. All files and directories at that path and
    // below will be monitored for changes.
    watcher.watch(path.as_ref(), RecursiveMode::Recursive)?;

    for res in rx {
        match res {
            Ok(event) => println!("Change: {event:?}"),
            Err(error) => println!("Error: {error:?}"),
        }
    }

    Ok(())
}

fn main() {
    let editor = Editor::new();
//     let path = std::env::args()
//         .nth(1)
//         .expect("Argument 1 needs to be a path");
//     let (tx, rx) = std::sync::mpsc::channel();

//     // Automatically select the best implementation for your platform.
//     // You can also access each implementation directly e.g. INotifyWatcher.
//     let mut watcher = RecommendedWatcher::new(tx, Config::default()).unwrap();

//     // Add a path to be watched. All files and directories at that path and
//     // below will be monitored for changes.
//    let _ = watcher.watch(path.as_ref(), RecursiveMode::Recursive);

//     let handle = std::thread::spawn(move || {
//         for res in rx {
//             match res {
//                 Ok(event) => println!("Change: {event:?}"),
//                 Err(error) => println!("Error: {error:?}"),
//             }
//         }
//     });
    editor.load_ui_system();
    editor.run();
    editor.close();
    println!("application close!");
    // drop(watcher);
    // let _ = handle.join();
    // let s = S { field1: String::from("a"), field2: String::from("b") };
    // println!("encode={}", s.encode());
    // let new_s = S::decode("aa");
    // println!("decode={}, {}", new_s.field1, new_s.field2);
    // let field1_attribute = S::get_field_attribute("field1");
    // let field2_attribute = S::get_field_attribute("field2");
    // let field3_attribute = S::get_field_attribute("field3");
    // println!("Field 1 Attribute: {:?}", field1_attribute);
    // println!("Field 2 Attribute: {:?}", field2_attribute);
    // println!("Field 3 Attribute: {:?}", field3_attribute);
    // watch file changes under path
    // let path = std::env::args()
    //     .nth(1)
    //     .expect("Argument 1 needs to be a path");

    // println!("Watching {path}");

    // if let Err(error) = watch(path) {
    //     println!("Error: {error:?}");
    // }
    //hot reload test
    // let mut state = hot_lib::State { counter: 0 };
    // // Running in a loop so you can modify the code and see the effects
    // loop {
    //     hot_lib::do_stuff(&mut state);
    //     std::thread::sleep(std::time::Duration::from_secs(1));
    // }

}
