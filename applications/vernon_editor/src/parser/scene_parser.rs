use nalgebra::{Vector2, Vector4, SVector};
use vernon::ui_system::style_sheet::*;


style_sheet! {
    refresh_button {
        size: {
            let a = 5.0;
            let b = 6.0;
            Vector2::new(a, b)
        },
        position: Vector2::new(10.0, 10.0),
        visual: VisualEffect::Image(String::from("path")),
    }
}

struct RefreshButton {
    style_sheet: StyleSheet,
}

pub fn test_style_sheet() {
    let st = get_style_sheet!(refresh_button);
    // let button = RefreshButton::load_style_sheet();
}