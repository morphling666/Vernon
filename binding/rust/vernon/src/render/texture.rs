use cxx::UniquePtr;

// type Color = Vector4<u32>;

#[cxx::bridge(namespace = "Vernon")]
pub mod ffi {
    // Shared structs with fields visible to both languages.
    // // Rust types and signatures exposed to C++.
    // extern "Rust" {
    //     type MultiBuf;

    //     fn next_chunk(buf: &mut MultiBuf) -> &[u8];
    // }
    // C++ types and signatures exposed to Rust.

    unsafe extern "C++" {
        include!("/Users/yuanxinyu/Vernon/Vernon/wrapper/rust/texture_wrapper.h");
        type TextureWrapper;
        fn new_texture() -> UniquePtr<TextureWrapper>;
        fn instantiate_texture2d(&self);
        fn instantiate_texturecubemap(&self);
        fn clone_texture2d(&self, other: &UniquePtr<TextureWrapper>);
        fn clone_texturecubemap(&self, other: &UniquePtr<TextureWrapper>);
        fn create_texture2d_from_image(&self, img_path: &str);
        fn create_texturecubemap_from_image(
            &self,
            pos_x: &str,
            neg_x: &str,
            pos_y: &str,
            neg_y: &str,
            pos_z: &str,
            neg_z: &str,
        );
        fn bind_texture2d(&self, sampler_id: u32);
        fn bind_texturecubemap(&self, sampler_id: u32);
        fn unbind_texture2d(&self);
        fn unbind_texturecubemap(&self);
    }
}

pub struct Texture2D {
    cxx_impl: UniquePtr<ffi::TextureWrapper>,
}

pub struct TextureCubeMap {
    cxx_impl: UniquePtr<ffi::TextureWrapper>,
}

pub trait TextureTrait {
    fn cxx_ptr(&self) -> &UniquePtr<ffi::TextureWrapper>;
    fn bind(&self, sampler_id: u32);
    fn unbind(&self);
}

impl TextureTrait for Texture2D {
    fn cxx_ptr(&self) -> &UniquePtr<ffi::TextureWrapper> {
        &self.cxx_impl
    }
    fn bind(&self, sampler_id: u32) {
        self.cxx_impl.bind_texture2d(sampler_id);
    }
    fn unbind(&self) {
        self.cxx_impl.unbind_texture2d();
    }
}

impl Texture2D {
    pub fn new() -> Texture2D {
        let cxx_impl = ffi::new_texture();
        cxx_impl.instantiate_texture2d();
        Texture2D { cxx_impl }
    }
    pub fn from_image(&self, img_path: &str) {
        self.cxx_impl.create_texture2d_from_image(img_path);
    }
}

impl Clone for Texture2D {
    fn clone(&self) -> Self {
        let cxx_impl = ffi::new_texture();
        cxx_impl.clone_texture2d(&self.cxx_impl);
        Texture2D { cxx_impl }
    }
}

impl TextureTrait for TextureCubeMap {
    fn cxx_ptr(&self) -> &UniquePtr<ffi::TextureWrapper> {
        &self.cxx_impl
    }
    fn bind(&self, sampler_id: u32) {
        self.cxx_impl.bind_texturecubemap(sampler_id);
    }
    fn unbind(&self) {
        self.cxx_impl.unbind_texturecubemap();
    }
}

impl TextureCubeMap {
    pub fn new() -> TextureCubeMap {
        let cxx_impl = ffi::new_texture();
        cxx_impl.instantiate_texturecubemap();
        TextureCubeMap { cxx_impl }
    }
    pub fn from_image(
        &self,
        pos_x: &str,
        neg_x: &str,
        pos_y: &str,
        neg_y: &str,
        pos_z: &str,
        neg_z: &str,
    ) {
        self.cxx_impl
            .create_texturecubemap_from_image(pos_x, neg_x, pos_y, neg_y, pos_z, neg_z);
    }
}

impl Clone for TextureCubeMap {
    fn clone(&self) -> Self {
        let cxx_impl = ffi::new_texture();
        cxx_impl.clone_texturecubemap(&self.cxx_impl);
        TextureCubeMap { cxx_impl }
    }
}
