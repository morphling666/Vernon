use cxx::UniquePtr;

#[cxx::bridge(namespace = "Vernon")]
pub mod ffi {
    unsafe extern "C++" {
        include!("/Users/yuanxinyu/Vernon/Vernon/wrapper/rust/scene_wrapper.h");
        type SceneWrapper;
        fn new_scene() -> UniquePtr<SceneWrapper>;
    }
}

pub struct Scene {
    cxx_impl: UniquePtr<ffi::SceneWrapper>,
}

impl Scene {
    pub fn new() -> Scene {
        let cxx_impl = ffi::new_scene();
        Scene { cxx_impl }
    }
}
