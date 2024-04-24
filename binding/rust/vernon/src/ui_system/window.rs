use crate::ui_system::ui_element::ffi;
use crate::ui_system::ui_element::{UIElementHandle, UIElementTrait, UIElementType};
use nalgebra::{zero, SVector, Vector3};

pub struct Window {
    window: cxx::SharedPtr<ffi::UIElementWrapper>,
    handle: UIElementHandle,
}

impl UIElementTrait for Window {
    fn ui_type(&self) -> UIElementType {
        UIElementType::Window
    }
    fn cxx_ptr(&self) -> &cxx::SharedPtr<ffi::UIElementWrapper> {
        &self.window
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
        self.window.add_mouse_event_handler(handler);
    }
}

impl Window {
    pub fn new(name: &str) -> Window {
        let win = ffi::new_element();
        win.new_window(name);
        Window {
            window: win,
            handle: -1,
        }
    }
    pub fn build_child_element<T: UIElementTrait>(&self, child: &mut T) -> UIElementHandle {
        // use UIElementTrait::CXXType = cxx::SharedPtr<ffi::WindowWrapper>;
        let handle = self.window.build_child_element(child.cxx_ptr());
        let min_pos: SVector<f32, 3> = Vector3::new(2.1, 3.2, 1.4);
        // unsafe {
        //     self.window.transform(min_pos.as_ptr());
        // }
        *child.handle_mut() = handle;
        handle
    }
}
