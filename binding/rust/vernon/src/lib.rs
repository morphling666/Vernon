pub mod ui_system {
    pub mod application;
    pub mod button;
    pub mod input;
    pub mod style_sheet;
    pub mod ui_element;
    pub mod window;
}

pub mod geometry {
    pub mod common {
        pub mod boundbox;
    }
    pub mod primitive;
    pub mod polygon_mesh;
}

pub mod render {
    pub mod backend {
        pub mod opengl;
    }
    pub mod camera;
    pub mod shader;
    pub mod texture;
}

pub mod utils {
    pub mod fsm;
    pub mod graph;
    pub mod tree;
}

pub mod ecs {
    pub mod component;
    pub mod entity;
    pub mod system;
}

pub mod gameplay {
    pub mod interact;
}

pub mod scene {
    pub mod scene;
    pub mod object;
}
// pub fn add(left: usize, right: usize) -> usize {
//     left + right
// }

// #[cfg(test)]
// mod tests {
//     use super::*;

//     #[test]
//     fn it_works() {
//         let result = add(2, 2);
//         assert_eq!(result, 4);
//     }
// }
