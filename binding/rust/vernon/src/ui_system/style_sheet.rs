use nalgebra::{SVector, Vector2, Vector4};

use crate::{geometry::common::boundbox::Rectangle, render::texture::Texture2D};

#[macro_export]
macro_rules! style_sheet {
    ($name: ident {
        $($key: ident: $value: expr,)*
    }) => {
        paste::paste! {
            pub fn [<style_sheet_ $name>]() -> StyleSheet {
                let mut style_sheet = StyleSheet::default();
                $(style_sheet.$key = $value;)*
                // println!("style_sheet={:?}", style_sheet);
                style_sheet
            }
        }
    };
}

#[macro_export]
macro_rules! get_style_sheet {
    ($name: ident) => {
        paste::paste! {
            [<style_sheet_ $name>]()
        };
    };
}

#[derive(Debug, Clone)]
pub struct Animation {
    duration: f32,
}

#[derive(Clone)]
pub struct ImageLayer {
    pub resource: AssetResource,
    pub rectangle: Rectangle,
    pub z_index: i32,
}

impl ImageLayer {
    pub fn from_path(path: &str) -> ImageLayer {
        let rect = Rectangle::new(Vector2::new(0.0, 0.0), Vector2::new(1.0, 1.0));
        ImageLayer {
            resource: AssetResource::Uri(path.to_string()),
            rectangle: rect,
            z_index: -1,
        }
    }
}

#[derive(Clone)]
pub enum AssetResource {
    Uri(String),
    RawData(Vec<u8>),
    Texture(Texture2D),
}

#[derive(Clone)]
pub enum VisualEffect {
    Color(SVector<u32, 4>),
    Image(Vec<ImageLayer>),
    Text(String),
    Animation(Animation),
    NoEffect,
}

#[derive(Debug, Clone)]
pub enum SizePolicy {
    Fixed = 0,
    Relative,
    Expand,
    EndOfSizePolicy,
}

impl From<SizePolicy> for u32 {
    fn from(c: SizePolicy) -> Self {
        match c {
            SizePolicy::Fixed => 0,
            SizePolicy::Relative => 1,
            SizePolicy::Expand => 2,
            SizePolicy::EndOfSizePolicy => 3,
        }
    }
}

impl Into<SizePolicy> for u32 {
    fn into(self) -> SizePolicy {
        match self {
            0 => SizePolicy::Fixed,
            1 => SizePolicy::Relative,
            2 => SizePolicy::Expand,
            _ => SizePolicy::EndOfSizePolicy,
        }
    }
}

// #[derive(Debug, Clone)]
pub struct StyleSheet {
    pub size_policy: SizePolicy,
    pub size: SVector<f32, 2>,
    pub position: SVector<f32, 2>,
    pub border_width: f32,
    pub visible: bool,
    pub visual: VisualEffect,
}

impl Default for StyleSheet {
    fn default() -> Self {
        StyleSheet {
            size_policy: SizePolicy::Relative,
            size: Vector2::new(0.0, 0.0),
            position: Vector2::new(0.0, 0.0),
            border_width: 0.0,
            visible: true,
            visual: VisualEffect::NoEffect,
        }
    }
}
