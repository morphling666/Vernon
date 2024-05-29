use cxx::UniquePtr;
use nalgebra as na;
use na::{SVector, Vector3};
use crate::geometry::primitive::*;

pub struct PolygonMesh {
    cxx_impl: UniquePtr<ffi::PrimitiveWrapper>,
}

impl Primitive for PolygonMesh {
    fn cxx_impl(&self) -> &UniquePtr<ffi::PrimitiveWrapper> {
        &self.cxx_impl
    } 
}

impl Transform for PolygonMesh {
    fn translate(&mut self, translation: &SVector<f32, 3>) {
        unsafe {
            self.cxx_impl.translate(translation.as_ptr());
        }
    }
    fn rotate(&mut self, angle: f32, axis: &SVector<f32, 3>) {
        unsafe {
            self.cxx_impl.rotate(angle, axis.as_ptr());
        }
    }
    fn scale(&mut self, scale: &SVector<f32, 3>) {
        unsafe {
            self.cxx_impl.scale(scale.as_ptr());
        }
    }
}

impl PolygonMesh {
    pub fn new() -> PolygonMesh {
        let cxx_impl = ffi::new_primitive(PrimitiveType::PolygonMesh as u32);
        PolygonMesh { cxx_impl }
    }
    pub fn add_vertex(&self, vid: i32, pos: &SVector<f32, 3>) {
        unsafe {
            self.cxx_impl.add_vertex(vid, pos.as_ptr());
        }
    }
    pub fn add_face(&self, fid: i32, orient_vertex_seq: &[i32]) {
        self.cxx_impl.add_face(fid, orient_vertex_seq);
        
    }
    pub fn finalize(&self) {
        self.cxx_impl.finalize();
    }
}


pub struct Plane {
    mesh: PolygonMesh,
    width: f32,
    height: f32
}

impl Plane {
    pub fn new(width: f32, height: f32) -> Plane {
        assert!(width > 0.0 && height > 0.0);
        let cxx_impl = ffi::new_primitive(PrimitiveType::Plane as u32);
        cxx_impl.set_plane(width, height);
        Plane { mesh: PolygonMesh{ cxx_impl }, width, height }
    }
}

impl Primitive for Plane {
    fn cxx_impl(&self) -> &UniquePtr<ffi::PrimitiveWrapper> {
        &self.mesh.cxx_impl
    } 
}

impl Transform for Plane {
    fn translate(&mut self, translation: &SVector<f32, 3>) {
        self.mesh.translate(translation);
    }
    fn rotate(&mut self, angle: f32, axis: &SVector<f32, 3>) {
        self.mesh.rotate(angle, axis);
    }
    fn scale(&mut self, scale: &SVector<f32, 3>) {
        self.mesh.scale(scale);
    }
}

pub struct Cube {
    mesh: PolygonMesh,
    width: f32,
    height: f32,
    depth: f32,
}

impl Cube {
    pub fn new(width: f32, height: f32, depth: f32) -> Cube {
        assert!(width > 0.0 && height > 0.0 && depth > 0.0);
        let cxx_impl = ffi::new_primitive(PrimitiveType::Cube as u32);
        cxx_impl.set_cube(width, height, depth);
        Cube { mesh: PolygonMesh{ cxx_impl }, width, height, depth }
    }
}

impl Primitive for Cube {
    fn cxx_impl(&self) -> &UniquePtr<ffi::PrimitiveWrapper> {
        &self.mesh.cxx_impl
    } 
}

impl Transform for Cube {
    fn translate(&mut self, translation: &SVector<f32, 3>) {
        self.mesh.translate(translation);
    }
    fn rotate(&mut self, angle: f32, axis: &SVector<f32, 3>) {
        self.mesh.rotate(angle, axis);
    }
    fn scale(&mut self, scale: &SVector<f32, 3>) {
        self.mesh.scale(scale);
    }
}

pub struct Sphere {
    mesh: PolygonMesh,
    radius: f32
}

impl Sphere {
    pub fn new(radius: f32) -> Sphere {
        assert!(radius > 0.0);
        let cxx_impl = ffi::new_primitive(PrimitiveType::Sphere as u32);
        cxx_impl.set_sphere(radius);
        Sphere { mesh: PolygonMesh { cxx_impl }, radius }
    }
}

impl Primitive for Sphere {
    fn cxx_impl(&self) -> &UniquePtr<ffi::PrimitiveWrapper> {
        &self.mesh.cxx_impl
    } 
}

impl Transform for Sphere {
    fn translate(&mut self, translation: &SVector<f32, 3>) {
        self.mesh.translate(translation);
    }
    fn rotate(&mut self, angle: f32, axis: &SVector<f32, 3>) {
        self.mesh.rotate(angle, axis);
    }
    fn scale(&mut self, scale: &SVector<f32, 3>) {
        self.mesh.scale(scale);
    }
}
