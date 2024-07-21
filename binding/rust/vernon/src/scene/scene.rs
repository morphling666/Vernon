use std::collections::HashMap;
use std::hash::Hash;
use std::sync::{Arc, Mutex};
use cxx::UniquePtr;
use crate::scene::object::Object;
use crate::render::camera::*;
use crate::geometry::common::boundbox::{IntersectInfo, Ray3f};

#[cxx::bridge(namespace = "Vernon")]
pub mod ffi {

    unsafe extern "C++" {
        include!("/Users/yuanxinyu/Vernon/Vernon/wrapper/rust/scene_wrapper.h");
        type SceneWrapper;
        type ObjectWrapper = crate::scene::object::ffi::ObjectWrapper;
        type CameraWrapper = crate::render::camera::ffi::CameraWrapper;
        fn new_scene() -> UniquePtr<SceneWrapper>;
        fn add_object(self: &SceneWrapper, object: &UniquePtr<ObjectWrapper>) -> usize;
        fn add_camera(self: &SceneWrapper, camera: &UniquePtr<CameraWrapper>) -> usize;
    }
}

// // scene only store geometry + bound + transform
pub struct Scene {
    cxx_impl: UniquePtr<ffi::SceneWrapper>,
    objects: HashMap<usize, Arc<Mutex<Object>>>,
    cameras: HashMap<usize, Arc<Mutex<dyn Camera>>>,
    // lights: HashMap<usize, Arc<Mutex<dyn Light>>>,
}

impl Scene {
    pub fn new() -> Scene {
        let cxx_impl = ffi::new_scene();
        Scene { cxx_impl, objects: HashMap::new(), cameras: HashMap::new() }
    }
    pub fn add_object(&mut self, object: Object) -> usize {
        let id = self.cxx_impl.add_object(object.cxx_impl());
        self.objects.insert(id, Arc::new(Mutex::new(object)));
        id
    }
    pub fn add_camera<C: Camera + 'static>(&mut self, camera: C) -> usize {
        let id = self.cxx_impl.add_camera(camera.cxx_impl());
        self.cameras.insert(id, Arc::new(Mutex::new(camera)));
        id
    }
    pub fn query_object(&self, id: usize) -> Option<Arc<Mutex<Object>>> {
        if let Some(obj) = self.objects.get(&id) {
            return Some(Arc::clone(obj));
        }
        None
    }
}
//     pub fn query_object(&mut self, id: i32) -> Option<&Arc<Mutex<Object>>> {
//         self.objects.get(&id)
//     }
//     pub fn query_hit_object(&self, ray: &Ray3f) -> IntersectInfo<f32> {

//     }
//     pub fn query_hit_face(&self, ray: &Ray3f) -> IntersectInfo<f32> {

//     }
//     pub fn query_hit_edge(&self, ray: &Ray3f) -> IntersectInfo<f32> {
        
//     }
//     pub fn query_hit_vertex(&self, ray: &Ray3f) -> IntersectInfo<f32> {
        
//     }
//     pub fn filter_object(&self, filter: impl Fn(&Arc<Mutex<Object>>) -> bool) -> HashMap<i32, Arc<Mutex<Object>>> {
//         let mut objects: HashMap<i32, Arc<Mutex<Object>>> = HashMap::new();
//         for (id, obj) in self.objects.iter() {
//             if filter(obj) {
//                 objects.insert(*id, Arc::clone(obj));
//             }
//         }
//         objects
//     }
// }
