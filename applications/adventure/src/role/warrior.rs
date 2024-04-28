use crate::skill::skill::*;
use vernon::{ecs::{entity::{Entity, EntityManager}, system::*}, ui_system::ui_element::UIElementHandle};

pub trait Role {
    fn attributes(&self) -> &RoleAttribute;
    fn attributes_mut(&self) -> &mut RoleAttribute;
}

struct RoleAttribute {
    // base attribute
    strength: u32,
    agility: u32,
    intellect: u32,
    attack_power: u32,
    attack_speed: u32,
    // skill
    base_skill: Box<dyn Skill>,
    final_skill: Box<dyn Skill>,
}

struct Warrior {
    attr: RoleAttribute,
}

// struct MoveSystem<'a> {
//     player: Entity,
//     manager: &'a EntityManager,
//     window: &'a Window,
// }

// impl<'a> SystemTrait for MoveSystem<'a> {
//     fn execute(&mut self) {
//         let transform = self.manager.get_component::<Transform>(&self.player).unwrap();
//         if let Some(event) = self.get_keyboard_input("main_world") {
//             match event.key {
//                 Key::KeyUp => transform.translate_y(step),
//                 Key::KeyDown => transform.translate_y(-step),
//                 Key::KeyLeft => transform.translate_x(-step),
//                 Key::KeyRight => transform.translate_x(step),
//             }
//         }
//     }
// }

// struct BattleSystem<'a> {
//     player: Entity,
//     enermy: Entity,
//     manager: &'a EntityManager,
//     timer: Timer,
//     result: &'a mut Queue,
// }

// impl<'a> SystemTrait for BattleSystem<'a> {
//     fn execute(&mut self) {
//         let p_attr = self.manager.get_component::<RoleAttribute>(&self.player).unwrap();
//         let e_attr = self.manager.get_component::<RoleAttribute>(&self.enermy).unwrap();
//         let mut t = 0;
//         let mut results = vec![];
//         let mut player_residule = 0.0;
//         let mut enermy_residule = 0.0;
//         while (t < timer.duration) {
//             let (at_num, res) = calc(t.step + player_residule, p_attr.attack_speed);
//             player_residule = res;
//             let player_damage = at_num * p_attr.attack_power;
//             let (at_num, res) = calc(t.step + enermy_residule, e_attr.attack_speed);
//             enermy_residule = res;
//             let enermy_damage = at_num * e_attr.attack_power;
//             results.push((player_damage, enermy_residule));
//             t += t.step;
//         }
//         self.result.write(results)
//     }
// }




