use nalgebra::{Vector2, Vector4, SVector};

#[macro_export]
macro_rules! style_sheet {
    ($st_name: ident {
        $($key: ident: $value: expr,)*
    }) => {
        impl $st_name {
            fn load_style_sheet() -> $st_name {
                // $(println!("key={}, value={}", $key, $value);)*
                let mut style_sheet = StyleSheet::default();
                $(style_sheet.$key = $value;)*
                println!("style_sheet={:?}", style_sheet);
                $st_name { style_sheet }
                
            }
        }
    };
}

#[macro_export]
macro_rules! cssheet {
    ($($($selector: literal)?$name: ident)* {
        $($key: ident: $value: expr,)*
    }) => {
        pub fn get_style_sheet() {
            let mut selected: Vec<i32> = vec![];
            $(
                $(if $selector == '#' {
                    selected.push(1);
                    println!("select by id");
                } else if $selector == '.' {
                    selected.push(3);
                    println!("select by class");
                } else {
                    selected.push(0);
                })?
                println!("name={:?}", stringify!($name));
            )*
            let mut style_sheet = StyleSheet::default();
            $(style_sheet.$key = $value;)*
            println!("selector={:?}", selected);
            println!("style_sheet={:?}", style_sheet);
        }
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
    Animation(Animation)
}

#[derive(Debug, Clone)]
pub enum SizePolicy {
    Fixed = 0,
    Relative,
    Expand,
    EndOfSizePolicy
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
            visual: VisualEffect::Color(Vector4::new(0, 0, 0, 255))
        }
    }
}