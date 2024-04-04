
pub enum UIElementType {
    Window,
    OpenGLWindow,
    DockWindow,
    Button,
    Text
}

pub type UIElementHandle = i32;

pub trait UIElementTrait {
    fn ui_type(&self) -> UIElementType;
}
