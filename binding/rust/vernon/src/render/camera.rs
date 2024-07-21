use cxx::{SharedPtr, UniquePtr};
use nalgebra::SVector;
use std::sync::{Arc, Mutex};

#[cxx::bridge(namespace = "Vernon")]
pub mod ffi {
    unsafe extern "C++" {
        include!("/Users/yuanxinyu/Vernon/Vernon/wrapper/rust/camera_wrapper.h");
        type CameraWrapper;
        unsafe fn new_camera(
            camera_type: i32,
            pos: *const f32,
            focus: *const f32,
            up_vec: *const f32,
        ) -> UniquePtr<CameraWrapper>;
        fn orth_bound(&self, left: f32, right: f32, bottom: f32, top: f32, near: f32, far: f32);
        fn persp_bound(&self, angle: f32, width: f32, height: f32, near: f32, far: f32);
    }
}

pub trait Camera {
    fn cxx_impl(&self) -> &UniquePtr<ffi::CameraWrapper>;
}

pub struct OrthCamera {
    cxx_impl: UniquePtr<ffi::CameraWrapper>,
}

impl Camera for OrthCamera {
    fn cxx_impl(&self) -> &UniquePtr<ffi::CameraWrapper> {
        &self.cxx_impl
    }
}

pub struct PerspCamera {
    cxx_impl: UniquePtr<ffi::CameraWrapper>,
}

impl Camera for PerspCamera {
    fn cxx_impl(&self) -> &UniquePtr<ffi::CameraWrapper> {
        &self.cxx_impl
    }
}

impl OrthCamera {
    pub fn new(
        pos: &SVector<f32, 3>,
        focus: &SVector<f32, 3>,
        up_vec: &SVector<f32, 3>,
    ) -> OrthCamera {
        let cxx_impl = unsafe { ffi::new_camera(0, pos.as_ptr(), focus.as_ptr(), up_vec.as_ptr()) };
        OrthCamera { cxx_impl }
    }
    pub fn orth_view(&self, left: f32, right: f32, bottom: f32, top: f32, near: f32, far: f32) {
        self.cxx_impl
            .orth_bound(left, right, bottom, top, near, far);
    }
}

impl PerspCamera {
    pub fn new(
        pos: &SVector<f32, 3>,
        focus: &SVector<f32, 3>,
        up_vec: &SVector<f32, 3>,
    ) -> PerspCamera {
        let cxx_impl = unsafe { ffi::new_camera(1, pos.as_ptr(), focus.as_ptr(), up_vec.as_ptr()) };
        PerspCamera { cxx_impl }
    }
    pub fn persp_view(&self, angle: f32, width: f32, height: f32, near: f32, far: f32) {
        self.cxx_impl.persp_bound(angle, width, height, near, far);
    }
}
