use std::any::{Any, TypeId};
use std::collections::HashMap;
use std::default;
use std::hash::Hash;

pub type ComponentId = TypeId;

pub trait Component {
    fn new(&self) -> Box<dyn Component>;
}
struct ComponentLibrary<T: Component> {
    component_creator: HashMap<ComponentId, Box<dyn FnMut() -> T>>,
}

impl<T: Component + 'static> ComponentLibrary<T> {
    fn new() -> ComponentLibrary<T> {
        ComponentLibrary {
            component_creator: HashMap::new(),
        }
    }
    fn create(&mut self) -> T {
        let tid = TypeId::of::<T>();
        (self.component_creator.get_mut(&tid).unwrap())()
    }
}
