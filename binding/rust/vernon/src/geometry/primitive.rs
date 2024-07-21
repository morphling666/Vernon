use cxx::UniquePtr;
use nalgebra as na;
use na::{zero, SVector, Vector3};
use crate::geometry::common::boundbox::Bound;

#[cxx::bridge(namespace = "Vernon")]
pub mod ffi {
    unsafe extern "C++" {
        include!("/Users/yuanxinyu/Vernon/Vernon/wrapper/rust/primitive_wrapper.h");
        type PrimitiveWrapper;
        fn new_primitive(ptype: u32) -> UniquePtr<PrimitiveWrapper>;
        fn set_plane(&self, width: f32, height: f32);
        fn set_cube(&self, width: f32, height: f32, depth: f32);
        fn set_sphere(&self, radius: f32);
        unsafe fn translate(&self, translation: *const f32);
        unsafe fn rotate(&self, angle: f32, axis: *const f32);
        unsafe fn scale(&self, sc: *const f32);
        // fn add_collider(self: &ObjectWrapper, primitive: &UniquePtr<ColliderWrapper>);
        unsafe fn add_vertex(&self, vid: i32, pos: *const f32);
        fn add_face(&self, fid: i32, orient_vertex_seq: &[i32]);
        fn finalize(&self);
    }
}

pub enum PrimitiveType {
    Vertex,
    Edge,
    Face,
    Curve,
    PolygonMesh,
    Plane,
    Cube,
    Sphere,
    Cone,
    Cylinder,
    Arrow,
}

pub trait Primitive: Transform {
    fn cxx_impl(&self) -> &UniquePtr<ffi::PrimitiveWrapper>;
}

pub trait Transform {
    fn translate(&mut self, translation: &SVector<f32, 3>);
    fn rotate(&mut self, angle: f32, axis: &SVector<f32, 3>);
    fn scale(&mut self, scale: &SVector<f32, 3>);
}


pub struct Vertex {
    // cxx_impl: UniquePtr<ffi::VertexWrapper>,
}

impl Transform for Vertex {
    fn translate(&mut self, translation: &SVector<f32, 3>) {
        
    }
    fn rotate(&mut self, angle: f32, axis: &SVector<f32, 3>) {
        
    }
    fn scale(&mut self, scale: &SVector<f32, 3>) {
        
    }
}