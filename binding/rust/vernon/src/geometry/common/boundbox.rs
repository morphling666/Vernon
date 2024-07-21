use std::borrow::Borrow;

use cxx::UniquePtr;
use na::{zero, SVector, Vector3};
use nalgebra as na;

macro_rules! aabb_cxx_interface {
    ($ty: ty, $dim: expr) => {
        paste::paste! {
            unsafe fn [<instantiate_aabb _ $dim _ $ty>](&self, min_pos: *const $ty, max_pos: *const $ty);
        }
    };
}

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
        include!("/Users/yuanxinyu/Vernon/Vernon/wrapper/rust/bound_wrapper.h");
        type BoundWrapper;

        fn new_bound() -> UniquePtr<BoundWrapper>;
        unsafe fn instantiate_aabb_2_f32(&self, min_pos: *const f32, max_pos: *const f32);
        unsafe fn instantiate_aabb_3_f32(&self, min_pos: *const f32, max_pos: *const f32);
    }
}

macro_rules! aabb_impl {
    ($ty: ty, $dim: expr) => {
        paste::paste! {
            impl BoundBox<$ty, $dim> {
                pub fn new(min_pos: SVector<$ty, $dim>, max_pos: SVector<$ty, $dim>) -> Self {
                    let cxx_impl= ffi::new_bound();
                    unsafe {
                        cxx_impl.[<instantiate_aabb _ $dim _ $ty>](min_pos.as_ptr(), max_pos.as_ptr());
                    }
                    BoundBox::<$ty, $dim> { min_pos, max_pos, cxx_impl }
                }
            }
            impl Clone for BoundBox<$ty, $dim> {
                fn clone(&self) -> Self {
                    Self::new(self.min_pos.clone(), self.max_pos.clone())
                }
            }
            pub type [<AABB $dim $ty>] = BoundBox<$ty, $dim>;
        }
    };
}

aabb_impl!(f32, 2);
aabb_impl!(f32, 3);

pub struct Ray<T, const D: usize>
where
    T: nalgebra::Scalar + num::Float,
{
    position: SVector<T, D>,
    direction: SVector<T, D>,
}

impl<T, const D: usize> Ray<T, D>
where
    T: nalgebra::Scalar + num::Float,
{
    fn new(position: SVector<T, D>, direction: SVector<T, D>) -> Ray<T, D> {
        Ray {
            position,
            direction,
        }
    }
}

pub struct IntersectInfo<T>
where
    T: nalgebra::Scalar + num::Float,
{
    is_hit: bool,
    distance: T,
}

pub struct CollideInfo<T, const D: usize>
where
    T: nalgebra::Scalar + num::Float,
{
    is_collide: bool,
    distance: SVector<T, D>,
}

pub trait Bound<T, const D: usize>
where
    T: nalgebra::Scalar + num::Num + Copy + PartialEq + PartialOrd,
{
    fn in_bound(&self, pos: &SVector<T, D>) -> bool;
    fn cxx_ptr(&self) -> &cxx::UniquePtr<ffi::BoundWrapper>;
}

pub struct BoundBox<T, const D: usize>
where
    T: nalgebra::Scalar + num::Num + Copy + PartialEq + PartialOrd,
{
    min_pos: SVector<T, D>,
    max_pos: SVector<T, D>,
    cxx_impl: UniquePtr<ffi::BoundWrapper>,
}

impl<T, const D: usize> BoundBox<T, D>
where
    T: nalgebra::Scalar + num::Num + Copy + PartialEq + PartialOrd,
{
    pub fn length(&self, i: usize) -> Result<T, String> {
        if i >= D {
            Err(format!(
                "invalid dimension index, ensure value in {} to {}",
                0, D
            ))
        } else {
            Ok(self.max_pos[i] - self.min_pos[i])
        }
    }
}

pub trait Collider<T, const D: usize>
where
    T: nalgebra::Scalar + num::Float,
{
    fn intersect(&self, ray: &Ray<T, D>) -> IntersectInfo<T>;
    fn collide(&self, bound: &dyn Collider<T, D>) -> CollideInfo<T, D>;
    fn collide_with_aabb(&self, aabb: &BoundBox<T, D>) -> CollideInfo<T, D>;
}

impl<T, const D: usize> Bound<T, D> for BoundBox<T, D>
where
    T: nalgebra::Scalar + num::Num + Copy + PartialEq + PartialOrd,
{
    fn in_bound(&self, point: &SVector<T, D>) -> bool {
        for i in 0..(D + 1) {
            if point[i] - self.min_pos[i] > self.max_pos[i] {
                return false;
            }
        }
        true
    }
    fn cxx_ptr(&self) -> &cxx::UniquePtr<ffi::BoundWrapper> {
        &self.cxx_impl
    }
}

impl<T, const D: usize> Collider<T, D> for BoundBox<T, D>
where
    T: nalgebra::Scalar + num::Float,
{
    fn intersect(&self, ray: &Ray<T, D>) -> IntersectInfo<T> {
        IntersectInfo {
            is_hit: false,
            distance: T::zero(),
        }
    }
    fn collide(&self, bound: &dyn Collider<T, D>) -> CollideInfo<T, D> {
        bound.collide_with_aabb(self)
    }
    fn collide_with_aabb(&self, aabb: &BoundBox<T, D>) -> CollideInfo<T, D> {
        CollideInfo {
            is_collide: false,
            distance: SVector::zeros(),
        }
    }
}

pub type Rectangle = AABB2f32;
pub type Ray3f = Ray<f32, 3>;
pub type IntersectInfof = IntersectInfo<f32>;

pub fn collider_test() {
    let mut bound_vector: Vec<Box<dyn Collider<f32, 3>>> = vec![];
    for i in 0..5 {
        let i_f32 = i as f32;
        let min_pos: SVector<f32, 3> = Vector3::new(i_f32, i_f32, i_f32);
        let max_pos: SVector<f32, 3> = Vector3::new(i_f32 + 1.0, i_f32 + 1.0, i_f32 + 1.0);
        let bbx = AABB3f32::new(min_pos, max_pos);
        bound_vector.push(Box::new(bbx));
    }
    for i in 0..5 {
        for j in i..5 {
            bound_vector[i].collide(bound_vector[j].borrow());
        }
    }
}
