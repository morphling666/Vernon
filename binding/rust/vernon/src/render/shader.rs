use cxx::UniquePtr;

#[cxx::bridge(namespace = "Vernon")]
pub mod ffi {
    unsafe extern "C++" {
        include!("/Users/yuanxinyu/Vernon/Vernon/wrapper/rust/shader_wrapper.h");
        type ShaderWrapper;
        fn new_shader(vert: &str, frag: &str) -> UniquePtr<ShaderWrapper>;
        fn bind(&self);
        fn unbind(&self);
    }
}

struct Shader {
    cxx_impl: UniquePtr<ffi::ShaderWrapper>,
}

impl Shader {
    pub fn new(vert: &str, frag: &str) -> Shader {
        let cxx_impl = ffi::new_shader(vert, frag);
        Shader { cxx_impl }
    }
    pub fn bind(&self) {
        self.cxx_impl.bind();
    }
    pub fn unbind(&self) {
        self.cxx_impl.unbind();
    }
}
