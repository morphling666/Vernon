use nalgebra::Vector4;

// type Color = Vector4<u32>;

// #[cxx::bridge(namespace = "Vernon")]
// pub mod ffi {
//     // Shared structs with fields visible to both languages.
//     // // Rust types and signatures exposed to C++.
//     // extern "Rust" {
//     //     type MultiBuf;

//     //     fn next_chunk(buf: &mut MultiBuf) -> &[u8];
//     // }
//     // C++ types and signatures exposed to Rust.

//     unsafe extern "C++" {
//         include!("/Users/yuanxinyu/Vernon/Vernon/binding/rust/texture_wrapper.h");
//         type TextureWrapper;
//         fn new_texture() -> SharedPtr<TextureWrapper>;
//         fn create_raw(&self);
//         fn create_with_image(&self, img_path: &str);
//         fn create_with_color(&self, color: &Color);
//         fn bind();
//         fn unbind();
//     }
// }
