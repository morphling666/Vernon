use std::collections::HashMap;
use std::sync::{Arc, Mutex};
use cxx::UniquePtr;

use crate::geometry::common::boundbox::{Collider, Ray3f};
use crate::geometry::primitive::Primitive;

#[cxx::bridge(namespace = "Vernon")]
pub mod ffi {
    unsafe extern "C++" {
        include!("/Users/yuanxinyu/Vernon/Vernon/wrapper/rust/object_wrapper.h");
        type ObjectWrapper;
        type PrimitiveWrapper = crate::geometry::primitive::ffi::PrimitiveWrapper;
        fn new_object(name: &str) -> UniquePtr<ObjectWrapper>;
        fn add_primitive(self: &ObjectWrapper, primitive: &UniquePtr<PrimitiveWrapper>);
        fn build(self: &ObjectWrapper);
        // fn add_collider(self: &ObjectWrapper, primitive: &UniquePtr<ColliderWrapper>);
    }
}

pub struct Object {
    cxx_impl: UniquePtr<ffi::ObjectWrapper>,
}

impl Object {
    pub fn new(name: &str) -> Object {
        let cxx_impl = ffi::new_object(name);
        Object { cxx_impl }
    }
    pub fn add_primitive(&self, primitive: &impl Primitive) -> &Object {
        self.cxx_impl.add_primitive(primitive.cxx_impl());
        &self
    }
    // pub fn add_collider(&self, collider: &impl Collider) -> &Object {
    //     self.cxx_impl.add_collider(collider.cxx_ptr());
    //     &self
    // }
    pub fn build(&self) {
        self.cxx_impl.build();
    }
    pub fn cxx_impl(&self) -> &UniquePtr<ffi::ObjectWrapper> {
        &self.cxx_impl
    }
}