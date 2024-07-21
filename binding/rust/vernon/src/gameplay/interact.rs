use std::any::{Any, TypeId};
use std::collections::HashMap;
use crate::utils::fsm::Event;


pub struct Interaction {
    handlers: HashMap<TypeId, Box<dyn FnMut(&dyn Any)>>,
}

impl Interaction {
    pub fn new() -> Interaction {
        Interaction { handlers: HashMap::new() }
    }
    pub fn add_event_handler<T: Event + 'static>(&mut self, mut handler: impl 'static + FnMut(&T)) {
        let event_type = TypeId::of::<T>();
        self.handlers.insert(event_type, Box::new(move |event| {
            handler(event.downcast_ref::<T>().unwrap());
        }));
    }
    pub fn handle_event<T: Event + 'static>(&mut self, event: &T) {
        let event_type = TypeId::of::<T>();
        if let Some(handler) = self.handlers.get_mut(&event_type) {
            handler(event);
        }
    }
}