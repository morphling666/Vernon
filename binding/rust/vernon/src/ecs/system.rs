use crate::utils::graph::{DiGraph, GraphTrait};
use std::any::{Any, TypeId};
use std::collections::HashMap;
use std::sync::{Arc, Mutex};
use vmacro::sched_label;

pub trait SystemTrait {
    fn startup(&mut self) {}
    fn update(&mut self) {}
    fn fixed_update(&mut self) {}
}

pub struct SystemBox<'a> {
    func_map: HashMap<String, Box<dyn FnMut() + 'a>>,
    system: Arc<Mutex<dyn SystemTrait + 'a>>,
}

impl<'a> SystemBox<'a> {
    pub fn new<S: SystemTrait + 'a>(system: Arc<Mutex<S>>) -> SystemBox<'a> {
        SystemBox {
            func_map: HashMap::new(),
            system,
        }
    }
    pub fn register_func(&mut self, label: &str, func: impl FnMut() + 'a) {
        self.func_map.insert(label.to_string(), Box::new(func));
    }
    pub fn run(&mut self, label: &String) {
        if let Some(func) = self.func_map.get_mut(label) {
            func();
        }
    }
}

struct System {}

impl System {
    #[sched_label()]
    pub fn new() -> System {
        System {}
    }
    fn display(&mut self) {
        println!("display")
    }
    fn new_label(&mut self) {
        println!("new_label")
    }
}

impl SystemTrait for System {
    fn startup(&mut self) {
        println!("start")
    }
    fn update(&mut self) {
        println!("update")
    }
    fn fixed_update(&mut self) {
        println!("fixedupdate")
    }
}

pub struct SystemGraph<'a> {
    next_system_id: usize,
    id_to_system: HashMap<usize, SystemBox<'a>>,
    schedule_group: HashMap<String, DiGraph<usize, usize>>,
    label_graph: DiGraph<String, usize>,
}

impl<'a> SystemGraph<'a> {
    pub fn new() -> SystemGraph<'a> {
        let mut label_graph: DiGraph<String, usize> = DiGraph::new();
        let start_up = String::from("startup");
        let fixed_update = String::from("fixed_update");
        let update = String::from("update");
        label_graph.add_edge(&start_up, &fixed_update, None);
        label_graph.add_edge(&fixed_update, &update, None);

        SystemGraph {
            next_system_id: 0,
            id_to_system: HashMap::new(),
            schedule_group: HashMap::new(),
            label_graph,
        }
    }
    pub fn build_label(&mut self, label: &str, parent_label: Vec<&str>) {
        for pl in parent_label.iter() {
            self.label_graph
                .add_edge(&pl.to_string(), &label.to_string(), None);
        }
    }
    pub fn build_system(&mut self, system: SystemBox<'a>) -> usize {
        let id = self.next_system_id;
        for func in system.func_map.iter() {
            if !self.schedule_group.contains_key(func.0) {
                let mut graph = DiGraph::new();
                graph.add_node(&id);
                self.schedule_group.insert(func.0.clone(), graph);
                self.label_graph.add_node(func.0);
            }
        }
        self.id_to_system.insert(id, system);
        self.next_system_id += 1;
        id
    }
    pub fn add_dependency(&mut self, label: &str, from: usize, to: usize) {
        let label_string = label.to_string();
        if let Some(graph) = self.schedule_group.get_mut(&label_string) {
            graph.add_edge(&from, &to, None);
        }
    }
    pub fn execute(&mut self) {
        println!("graph={:?}", self.label_graph);
        let topo_label = self.label_graph.topological_sort().unwrap();
        for label in topo_label.iter() {
            if let Some(graph) = self.schedule_group.get_mut(label) {
                let topo = graph.topological_sort().unwrap();
                for id in topo.iter() {
                    self.id_to_system.get_mut(id).unwrap().run(label);
                }
            }
        }
    }
}

use std::thread;
use std::time::{Duration, SystemTime};

pub struct Timer<F>
where
    F: FnMut() + Send + Sync,
{
    duration: Duration,
    task: F,
    stop: Arc<Mutex<bool>>,
}

impl<F> Timer<F>
where
    F: FnMut() + Send + Sync,
{
    pub fn new(duration: Duration, task: F) -> Timer<F> {
        Timer {
            duration,
            task,
            stop: Arc::new(Mutex::new(false)),
        }
    }
    pub fn start(&mut self) {
        let start = SystemTime::now();
        let res = thread::scope(|s| {
            let handle = s.spawn(|| {
                while !*self.stop.lock().unwrap() {
                    (self.task)();
                }
            });
            loop {
                match start.elapsed() {
                    Ok(elapsed) if elapsed > self.duration => {
                        *self.stop.lock().unwrap() = true;
                        return handle.join();
                    }
                    _ => (),
                }
            }
        });
    }
}

pub struct AssetServer {
    assets: HashMap<String, Box<dyn Any>>,
}

impl AssetServer {
    pub fn new() -> AssetServer {
        AssetServer {
            assets: HashMap::new(),
        }
    }
    pub fn add_asset<T: Clone + 'static>(&mut self, name: &str, data: T) {
        self.assets.insert(name.to_string(), Box::new(data));
    }
    pub fn get_asset<T: Clone + 'static>(&self, name: &str) -> Option<T> {
        if let Some(item) = self.assets.get(&name.to_string()) {
            if let Some(any_item) = item.downcast_ref::<T>() {
                return Some(any_item.clone());
            }
        }
        None
    }
}

#[cfg(test)]
mod tests {
    use crate::ecs::entity::{self, ArcheType, ComponentSet, EntityManager};
    use std::{
        alloc::Layout,
        any::{Any, TypeId},
        collections::{HashMap, HashSet},
        hash::Hash,
    };

    use super::{AssetServer, System, SystemGraph, SystemTrait, Timer};
    use std::path::Path;
    use std::sync::{Arc, Mutex};
    use std::time::{Duration, SystemTime};
    #[test]
    fn test_system() {
        // let mut graph = SystemGraph::new();
        // let sys1 = System::new();
        // let id1 = graph.build_system(sys1);
        // let sys2 = System::new();
        // let id2 = graph.build_system(sys2);
        // graph.add_dependency("startup", id1, id2);
        // graph.add_dependency("update", id2, id1);
        // graph.build_label("new_label", vec!["update"]);
        // graph.execute();
        // let mut buffer = vec![];
        // let func = || {
        //     buffer.push(buffer.len());
        // };
        // let mut timer = Timer::new(Duration::from_millis(1), func);
        // timer.start();
        // drop(timer);
        // println!("buffer={:?}", buffer);
        let mut server = AssetServer::new();
        server.add_asset::<String>("1", String::from("aaa"));
        let res = server.get_asset::<String>("1");
        println!("res={:?}", res);
        println!("no data={:?}", server.get_asset::<String>("2"));
    }
}
