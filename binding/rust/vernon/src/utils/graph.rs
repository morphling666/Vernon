use std::borrow::{Borrow, BorrowMut};
use std::cell::{Ref, RefCell};
use std::collections::{HashMap, HashSet};
use std::hash::Hash;
use std::rc::{Rc, Weak};

#[derive(Debug)]
pub struct GraphNode<T>
where
    T: Eq + Hash + Clone,
{
    identifier: T,
    in_degree: u32,
    out_degree: u32,
}

#[derive(Debug)]
pub struct GraphEdge<T, D>
where
    T: Eq + Hash + Clone,
{
    attr: Option<D>,
    from_node: Weak<RefCell<GraphNode<T>>>,
    to_node: Weak<RefCell<GraphNode<T>>>,
}

pub trait GraphTrait<T, D>
where
    T: Eq + Hash + Clone,
{
    fn add_node(&mut self, node: &T);
    fn add_edge(&mut self, from: &T, to: &T, attr: Option<D>);
    fn remove_node(&mut self, node: &T);
    fn remove_edge(&mut self, from: &T, to: &T);
}

// TODO: undfirected graph, comment now
// struct Graph<T, D>
// where T: Eq + Hash + Clone {
//     graph_node: HashMap<T, Rc<RefCell<GraphNode<T>>>>,
//     adjacent_table: HashMap<T, HashMap<T, Rc<RefCell<GraphEdge<T, D>>>>>,
// }
// impl<T, D> GraphTrait<T, D> for Graph<T, D>
// where T: Eq + Hash + Clone {
//     fn add_node(&mut self, node: &T) {
//         if self.graph_node.contains_key(&node) {
//             return;
//         }
//         let nd = GraphNode {identifier: node.clone(), in_degree: 0, out_degree: 0};
//         self.graph_node.insert(node.clone(), Rc::new(RefCell::new(nd)));
//         self.adjacent_table.insert(node.clone(), HashMap::new());
//     }
//     fn add_edge(&mut self, from: &T, to: &T, attr: Option<D>) {
//     }
//     fn remove_node(&mut self, node: &T) {}
//     fn remove_edge(&mut self, from: &T, to: &T) {}
// }

#[derive(Debug)]
pub struct DiGraph<T, D>
where
    T: Eq + Hash + Clone,
{
    graph_node: HashMap<T, Rc<RefCell<GraphNode<T>>>>,
    adjacent_table: HashMap<T, HashMap<T, Rc<RefCell<GraphEdge<T, D>>>>>,
    succ_node: HashMap<T, HashSet<T>>,
    pred_node: HashMap<T, HashSet<T>>,
}

impl<T, D> DiGraph<T, D>
where
    T: Eq + Hash + Clone,
{
    pub fn new() -> DiGraph<T, D> {
        DiGraph {
            graph_node: HashMap::new(),
            adjacent_table: HashMap::new(),
            succ_node: HashMap::new(),
            pred_node: HashMap::new(),
        }
    }
    fn is_empty(&self) -> bool {
        self.graph_node.len() == 0
    }
    pub fn node_len(&self) -> usize {
        self.graph_node.len()
    }
    pub fn edge_len(&self) -> usize {
        let mut len = 0;
        for (from_node, node_to_edge) in self.adjacent_table.iter() {
            len += node_to_edge.len();
        }
        len
    }
    pub fn succ(&self, node: &T) -> Option<&HashSet<T>> {
        self.succ_node.get(node)
    }
    pub fn pred(&self, node: &T) -> Option<&HashSet<T>> {
        self.pred_node.get(node)
    }
    pub fn node(&self, node: &T) -> Option<Ref<GraphNode<T>>> {
        if let Some(rc_node) = self.graph_node.get(node) {
            let ref_node: &RefCell<GraphNode<T>> = rc_node.borrow();
            return Some(ref_node.borrow());
        }
        None
    }
    pub fn topological_sort(&self) -> Result<Vec<T>, String> {
        let mut topo = vec![];
        if self.is_empty() {
            return Ok(topo);
        }
        let mut in_degree = HashMap::new();
        for (key, value) in self.graph_node.iter() {
            let node: &RefCell<GraphNode<T>> = value.borrow();
            in_degree.insert(key.clone(), node.borrow().in_degree);
            if node.borrow().in_degree == 0 {
                topo.push(key.clone());
            }
        }
        let start = 0;
        if topo.len() == 0 {
            return Err(String::from("Graph is not acyclic"));
        }
        self.recursive_topo_sort(&mut topo, &mut in_degree, start)?;
        Ok(topo)
    }
    pub fn dfs<F: Fn(Ref<GraphNode<T>>)>(&self, f: F) {
        let mut visited: HashMap<T, bool> = HashMap::new();
        for item in self.graph_node.iter() {
            visited.insert(item.0.clone(), false);
        }
        for item in self.graph_node.iter() {
            let ref_node: &RefCell<GraphNode<T>> = item.1.borrow();
            if ref_node.borrow().in_degree == 0 && !visited[item.0] {
                self.dfs_recursive(item.0, &mut visited, &f);
            }
        }
    }
    pub fn dfs_from<F: Fn(Ref<GraphNode<T>>)>(&self, node: &T, f: F) {
        let mut visited: HashMap<T, bool> = HashMap::new();
        for item in self.graph_node.iter() {
            visited.insert(item.0.clone(), false);
        }
        self.dfs_recursive(node, &mut visited, &f);
    }
    fn dfs_recursive<F: Fn(Ref<GraphNode<T>>)>(
        &self,
        node: &T,
        visited: &mut HashMap<T, bool>,
        f: &F,
    ) {
        if visited[node] {
            return;
        }
        f(self.node(node).unwrap());
        *visited.get_mut(node).unwrap() = true;
        if let Some(nd_to_edge) = self.adjacent_table.get(node) {
            for item in nd_to_edge.iter() {
                self.dfs_recursive(item.0, visited, f);
            }
        }
    }
    fn recursive_topo_sort(
        &self,
        topo: &mut Vec<T>,
        in_degree: &mut HashMap<T, u32>,
        start: usize,
    ) -> Result<(), String> {
        if topo.len() == self.node_len() {
            return Ok(());
        }
        let pre_start = topo.len();
        for i in start..topo.len() {
            let s_nodes = self.succ(topo.get(i).unwrap()).unwrap();
            for succ in s_nodes.iter() {
                let degree = in_degree.get_mut(succ).unwrap();
                *degree -= 1;
                if *degree == 0 {
                    topo.push(succ.clone());
                }
            }
        }
        if topo.len() == pre_start && topo.len() < self.node_len() {
            return Err(String::from("Graph is not acyclic"));
        }
        self.recursive_topo_sort(topo, in_degree, pre_start)?;
        Ok(())
    }
}

impl<T, D> GraphTrait<T, D> for DiGraph<T, D>
where
    T: Eq + Hash + Clone,
{
    /// Add a node into directed graph, if node already exists, nothing happen
    ///
    /// # Arguments
    ///
    /// * `node` - A hashable value which will be added into graph
    ///
    /// # Examples
    ///
    /// ```
    /// use vernon::utils::graph::{DiGraph, GraphTrait};
    /// let mut graph: DiGraph<i32, i32>  = DiGraph::new();
    /// graph.add_node(&1);
    /// ```
    fn add_node(&mut self, node: &T) {
        if self.graph_node.contains_key(node) {
            return;
        }
        let nd = GraphNode {
            identifier: node.clone(),
            in_degree: 0,
            out_degree: 0,
        };
        self.graph_node
            .insert(node.clone(), Rc::new(RefCell::new(nd)));
        self.adjacent_table.insert(node.clone(), HashMap::new());
        self.succ_node.insert(node.clone(), HashSet::new());
        self.pred_node.insert(node.clone(), HashSet::new());
    }
    /// Add a edge into directed graph. If in_node and out_node not exist, automatically
    /// add node into graph
    ///
    /// # Arguments
    ///
    /// * `from` - A from node of the added edge
    /// * `to` - A to node of the added edge
    ///
    /// # Examples
    ///
    /// ```
    /// use vernon::utils::graph::{DiGraph, GraphTrait};
    /// let mut graph: DiGraph<i32, i32>  = DiGraph::new();
    /// graph.add_edge(&1, &2, None);
    /// ```
    fn add_edge(&mut self, from: &T, to: &T, attr: Option<D>) {
        self.add_node(from);
        self.add_node(to);
        // node must exist here
        let from_node = self.graph_node.get(from).unwrap();
        let to_node = self.graph_node.get(to).unwrap();
        let fnode: &RefCell<GraphNode<T>> = from_node.borrow();
        fnode.borrow_mut().out_degree += 1;
        let tnode: &RefCell<GraphNode<T>> = to_node.borrow();
        tnode.borrow_mut().in_degree += 1;
        let edge = GraphEdge {
            attr,
            from_node: Rc::downgrade(from_node),
            to_node: Rc::downgrade(to_node),
        };
        let ed = self.adjacent_table.get_mut(from).unwrap();
        ed.insert(to.clone(), Rc::new(RefCell::new(edge)));
        // update succ and pred
        let succ = self.succ_node.get_mut(from).unwrap();
        succ.insert(to.clone());
        let pred = self.pred_node.get_mut(to).unwrap();
        pred.insert(from.clone());
    }
    /// Remove a node from directed graph, if node already does not exist, nothing happen
    ///
    /// # Arguments
    ///
    /// * `node` - A hashable value which will be removed from graph
    ///
    /// # Examples
    ///
    /// ```
    /// use vernon::utils::graph::{DiGraph, GraphTrait};
    /// let mut graph: DiGraph<i32, i32>  = DiGraph::new();
    /// graph.add_node(&1);
    /// graph.remove_node(&1);
    /// ```
    fn remove_node(&mut self, node: &T) {
        if self.graph_node.contains_key(node) {
            for pred in self.pred_node.get(node).unwrap().iter() {
                let n: &RefCell<GraphNode<T>> = self.graph_node.get(pred).unwrap().borrow();
                n.borrow_mut().out_degree -= 1;
                let edges = self.adjacent_table.get_mut(pred).unwrap();
                if edges.contains_key(node) {
                    edges.remove(node);
                }
                self.succ_node.get_mut(pred).unwrap().remove(node);
            }
            for succ in self.succ_node.get(node).unwrap().iter() {
                let n: &RefCell<GraphNode<T>> = self.graph_node.get(succ).unwrap().borrow();
                n.borrow_mut().in_degree -= 1;
                self.pred_node.get_mut(succ).unwrap().remove(node);
            }
            self.adjacent_table.remove(node);
            self.graph_node.remove(node);
            self.succ_node.remove(node);
            self.pred_node.remove(node);
        }
    }
    /// Remove an edge from directed graph, if from/to node does not exist, nothing happen
    ///
    /// # Arguments
    ///
    /// * `from` - A from node of the removed edge
    /// * `to` - A to node of the removed edge
    ///
    /// # Examples
    ///
    /// ```
    /// use vernon::utils::graph::{DiGraph, GraphTrait};
    /// let mut graph: DiGraph<i32, i32>  = DiGraph::new();
    /// graph.add_edge(&1, &2, None);
    /// graph.remove_edge(&1, &2);
    /// ```
    fn remove_edge(&mut self, from: &T, to: &T) {
        if let Some(node_to_edge) = self.adjacent_table.get_mut(from) {
            node_to_edge.remove(to);
            self.succ_node.get_mut(from).unwrap().remove(to);
            let fnode: &RefCell<GraphNode<T>> = self.graph_node.get(from).unwrap().borrow();
            fnode.borrow_mut().out_degree -= 1;
        }
        if let Some(pred) = self.pred_node.get_mut(to) {
            pred.remove(from);
            let tnode: &RefCell<GraphNode<T>> = self.graph_node.get(to).unwrap().borrow();
            tnode.borrow_mut().in_degree -= 1;
        }
    }
}

#[cfg(test)]
mod tests {
    use crate::utils::graph::*;

    #[test]
    fn test_digraph() {
        let mut graph: DiGraph<i32, i32> = DiGraph::new();
        graph.add_node(&1);
        graph.add_node(&2);
        graph.add_node(&4);
        graph.add_node(&5);
        graph.add_edge(&1, &2, None);
        graph.add_edge(&1, &4, None);
        graph.add_edge(&5, &2, None);
        graph.add_edge(&4, &5, None);
        graph.add_edge(&1, &5, None);
        // println!("graph={:?}", graph);
        // graph.remove_node(&1);
        println!("graph={:?}", graph);
        graph.dfs(|node| {
            println!(
                "node id={}, in_degree={}, out_degree={}",
                node.identifier, node.in_degree, node.out_degree
            );
        });
        let topo = graph.topological_sort();
        println!("topo={:?}", topo);
    }
}
