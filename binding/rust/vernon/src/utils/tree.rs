// use std::{borrow::{Borrow, BorrowMut}, cell::RefCell, collections::HashMap, fmt::Error, rc::{Rc, Weak}, vec};

// struct TreeNode<T> {
//     node: Box<T>,
//     children: Vec<Rc<TreeNode<T>>>,
//     parent: Option<Weak<TreeNode<T>>>,
// }

// struct Tree<T> {
//     id_to_node: HashMap<i32, Rc<TreeNode<T>>>,
//     children_node: HashMap<i32, Vec<i32>>,
//     cur_node_idx: i32,
// }

// impl<T> Tree<T> {
//     fn new() -> Tree<T> {
//         let mut children_node = HashMap::new();
//         children_node.insert(-1, vec![]);
//         Tree { id_to_node: HashMap::new(), children_node, cur_node_idx: 0 }
//     }
//     fn add_node(&mut self, node: T, parent_id: Option<i32>) -> i32 {
//         let id = self.cur_node_idx;
//         self.cur_node_idx += 1;
//         if let Some(pid) = parent_id {
//             self.children_node.get_mut(&pid).unwrap().push(id);
//             let nd = Rc::new(TreeNode::new(node, Some(Rc::downgrade(self.id_to_node.get(&pid).unwrap()))));
//             self.id_to_node.insert(id, nd);
//         } else {
//             let root_idx = -1;
//             self.children_node.get_mut(&root_idx).unwrap().push(id);
//             let nd = Rc::new(TreeNode::new(node, None));
//             self.id_to_node.insert(id, nd);
//         }
//         id
//     }
// }

// impl<T> TreeNode<T> {
//     fn new(node: T, parent: Option<Weak<TreeNode<T>>>) -> TreeNode<T> {
//         let val = Box::new(node);
//         let children = vec![];
//         TreeNode {node: val, children, parent }
//     }
// }

// use std::hash::Hash;

// struct GraphNode<T>
// where T: Eq + Hash + Clone {
//     identifier: T,
//     in_degree: u32,
//     out_degree: u32,
// }

// struct GraphEdge<T, D>
// where T: Eq + Hash + Clone {
//     attr: Option<D>,
//     in_node: Weak<RefCell<GraphNode<T>>>,
//     out_node: Weak<RefCell<GraphNode<T>>>,
// }

// struct Graph<T, D>
// where T: Eq + Hash + Clone {
//     graph_node: HashMap<T, Rc<RefCell<GraphNode<T>>>>,
//     adjacent_table: HashMap<T, HashMap<T, Rc<RefCell<GraphEdge<T, D>>>>>,
// }

// trait GraphTrait<T, D>
// where T: Eq + Hash + Clone {
//     fn add_node(&mut self, node: T);
//     fn add_edge(&mut self, in_node: T, out_node: T, attr: Option<D>);
// }

// impl<T, D> GraphTrait<T, D> for Graph<T, D>
// where T: Eq + Hash + Clone {
//     fn add_node(&mut self, node: T) {
//         if let Some(n) = self.graph_node.get(&node) {
//             return;
//         }
//         let nd = GraphNode {identifier: node.clone(), in_degree: 0, out_degree: 0};
//         self.graph_node.insert(node.clone(), Rc::new(RefCell::new(nd)));
//         self.adjacent_table.insert(node, HashMap::new());
//     }
//     fn add_edge(&mut self, in_node: T, out_node: T, attr: Option<D>) {
//         if let Some(in_n) = self.graph_node.get(&in_node) {
//             if let Some(out_n) = self.graph_node.get(&out_node) {
//                 let inode: &RefCell<GraphNode<T>> = in_n.borrow();
//                 inode.borrow_mut().out_degree += 1;
//                 let onode: &RefCell<GraphNode<T>> = out_n.borrow();
//                 onode.borrow_mut().in_degree += 1;
//                 let edge = GraphEdge { attr, in_node: Rc::downgrade(in_n), out_node: Rc::downgrade(out_n) };
//                 let ed = self.adjacent_table.get_mut(&in_node).unwrap();
//                 ed.insert(out_node, Rc::new(RefCell::new(edge)));
//             }
//         }
//     }
// }

use std::collections::HashMap;
use std::marker::PhantomData;

pub struct Callback<'a, T> {
    callbacks: Vec<Box<dyn FnMut(T) + 'a>>,
}

impl<'a, T> Callback<'a, T> {
    pub fn new() -> Self {
        Callback {
            callbacks: Vec::new(),
        }
    }
    pub fn register<F>(&mut self, callback: F)
    where
        F: FnMut(T) + 'a,
    {
        self.callbacks.push(Box::new(callback));
    }

    pub fn call(&mut self, val: T)
    where
        T: Copy,
    {
        let repeat = "*".repeat(20);
        println!("{} Begin {}", repeat, repeat);
        for callback in self.callbacks.iter_mut() {
            // val is move to closure, we need T: Copy
            callback(val);
            // or
            // (&mut *callback)(val);
        }
        println!("{} End   {}", repeat, repeat);
    }
}
#[cfg(test)]
mod tests {
    use crate::utils::tree::Callback;

    #[test]
    fn test_callback() {
        let mut c = Callback::new();
        // c.register(Box::new(|val| println!("Callback 1: {}", val)));
        c.register(|val| println!("Callback 1: {}", val));
        // I **CAN** call register again
        c.register(|val| println!("XXX {}", val));
        c.call(1_i32);
    }
}
