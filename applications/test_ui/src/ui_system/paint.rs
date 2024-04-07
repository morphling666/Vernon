// use nalgebra::Vector4;

// #[cxx::bridge(namespace = "Vernon")]
// pub mod ffi {
//     // Shared structs with fields visible to both languages.
//     struct Rectangle {
//         key: u32,
//         modifiers: u32,
//         action: u32,
//     }
//     struct Color {
//         r: u32,
//         g: u32,
//         b: u32,
//         a: u32,
//     }
//     // C++ types and signatures exposed to Rust.
//     unsafe extern "C++" {
//         include!("/Users/yuanxinyu/Vernon/Vernon/binding/rust/painter_wrapper.h");
//         type PainterWrapper;
//         fn new_painter() -> SharedPtr<PainterWrapper>;
//         fn fill_rect_color(&self, rect: &Rectangle, color: &Color);
//         fn fill_rect_multi_color(&self, rect: &Rectangle, up_left: &Color, up_right: &Color, bot_right: &Color, bot_left: &Color);
//         //fn fill_rect_image(&self, rect: &Rectangle, texture: &Texture2D);
//         fn fill_rect_text(&self, rect: &Rectangle, text: &str);
//     }
// }

// type Color = Vector4<u32>;

// struct Painter {
//     painter: SharedPtr<PainterWrapper>,
// }

// impl Painter {
//     fn new() -> Painter {
//         let painter = ffi::new_painter();
//         Painter { painter }
//     }
//     fn fill_rect_color(&self, color: &Color) {
//         self.painter.fill_rect_color(ffi::Color{ r: color.x, g: color.y, b: color.z, a: color.w });
//     }

// }