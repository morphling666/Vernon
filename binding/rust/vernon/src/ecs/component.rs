use std::any::{Any, TypeId};
use std::collections::HashMap;
use std::default;
use std::hash::{DefaultHasher, Hash, Hasher};

pub trait Component {
    fn component_id() -> u64;
}

impl<F: 'static> Component for F {
    fn component_id() -> u64 {
        let mut hasher = DefaultHasher::new();
        TypeId::of::<F>().hash(&mut hasher);
        hasher.finish()
    }
}
