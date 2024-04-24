use std::collections::HashMap;

use crate::utils::graph::DiGraph;

pub trait System {
    fn setup(&mut self) {}
    fn update(&mut self) {}
}

// pub trait SystemNode<In, Out, S> {
//     type Item;
//     fn enable_if(&self) -> Self::Item;
// }

// struct Scheduler {
//     system_graph: DiGraph<i32, i32>,
//     system_node: HashMap<i32, Box<dyn System>>,
//     executor: Executor
// }

// impl Scheduler {

// }
