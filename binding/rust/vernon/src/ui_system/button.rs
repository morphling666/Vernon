use crate::ui_system::ui_element::ffi;
use crate::ui_system::ui_element::{UIElementHandle, UIElementTrait, UIElementType};

pub struct Button {
    button: cxx::SharedPtr<ffi::UIElementWrapper>,
    pub handle: UIElementHandle,
}

impl UIElementTrait for Button {
    //type CXXType = cxx::SharedPtr<ffi::ButtonWrapper>;
    fn ui_type(&self) -> UIElementType {
        UIElementType::Button
    }
    fn cxx_ptr(&self) -> &cxx::SharedPtr<ffi::UIElementWrapper> {
        &self.button
    }
    fn handle(&self) -> Option<UIElementHandle> {
        if self.handle != -1 {
            Some(self.handle)
        } else {
            None
        }
    }
    fn handle_mut(&mut self) -> &mut UIElementHandle {
        &mut self.handle
    }
    fn add_mouse_event_handler(&self, handler: fn(&ffi::SharedMouseEvent)) {
        self.button.add_mouse_event_handler(handler);
    }
}

impl Button {
    pub fn new(name: &str) -> Button {
        let button = ffi::new_element();
        button.new_button(name);
        Button { button, handle: -1 }
    }
}
