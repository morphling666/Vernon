use nalgebra::{SVector, Vector2, Vector4};

#[macro_export]
macro_rules! style_sheet {
    ($name: ident {
        $($key: ident: $value: expr,)*
    }) => {
        use paste;
        paste::paste! {
            pub fn [<style_sheet_ $name>]() -> StyleSheet {
                let mut style_sheet = StyleSheet::default();
                $(style_sheet.$key = $value;)*
                println!("style_sheet={:?}", style_sheet);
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
struct Animation {
    duration: f32,
}

#[derive(Debug, Clone)]
pub enum VisualEffect {
    Color(SVector<u32, 4>),
    Image(String),
    Text(String),
    Animation(Animation),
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

#[derive(Debug, Clone)]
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
            visual: VisualEffect::Color(Vector4::new(0, 0, 0, 255)),
        }
    }
}
