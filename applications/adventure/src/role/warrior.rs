use crate::skill::skill::*;
use nalgebra::Vector2;
use std::any::{Any, TypeId};
use std::collections::{HashMap, HashSet};
use std::hash::Hash;
use std::sync::{Arc, Mutex, OnceLock};
use vernon::ecs::entity::*;
use vernon::ecs::system::*;
use vernon::geometry::common::boundbox::Rectangle;
use vernon::ui_system::input::{KeyboardEvent, MouseEvent};
use vernon::ui_system::style_sheet::{AssetResource, ImageLayer, VisualEffect};

#[derive(Debug, Clone)]
struct CharacterAttr {
    // base attribute
    name: String,
    chara_cate: GenreCategory,
    level: u32,
    strength: u32,
    agility: u32,
    intellect: u32,
    attack_power: u32,
    attack_speed: u32,
}

impl Default for CharacterAttr {
    fn default() -> Self {
        CharacterAttr {
            name: String::from("default"),
            chara_cate: GenreCategory::Attack,
            level: 1,
            strength: 1,
            agility: 2,
            intellect: 1,
            attack_power: 1,
            attack_speed: 1,
        }
    }
}

pub struct Character {
    pub profile_visual: VisualEffect,
    attr: CharacterAttr,
    final_skill: Option<Skill>,
    base_skill: Option<Skill>,
    selected_skills: HashMap<GenreCategory, Vec<Skill>>,
}

impl Character {
    pub fn new(name: &str) -> Character {
        let mut attr = CharacterAttr::default();
        attr.name = name.to_string();
        Character {
            profile_visual: VisualEffect::NoEffect,
            attr,
            final_skill: None,
            base_skill: None,
            selected_skills: HashMap::new(),
        }
    }
    pub fn name(&self) -> &String {
        &self.attr.name
    }
}

#[derive(Debug, Hash, Clone)]
enum GenreCategory {
    Poison,
    Attack,
    Avoid,
}

struct Skill {
    name: String,
    genre_cate: GenreCategory,
    resource: AssetResource,
    effect_hint: String,
    handler: HashMap<TypeId, Box<dyn FnMut(&dyn Any)>>,
}

struct SkillManager {
    handler: HashMap<String, HashMap<TypeId, Box<dyn FnMut(&dyn Any)>>>,
}

impl Skill {
    pub fn new(
        name: &str,
        genre_cate: GenreCategory,
        resource: AssetResource,
        effect_hint: &str,
    ) -> Skill {
        Skill {
            name: name.to_string(),
            genre_cate,
            resource,
            effect_hint: effect_hint.to_string(),
            handler: HashMap::new(),
        }
    }
}

// impl SkillManager {
//     pub fn instance() -> &'static mut SkillManager {
//         static mut SKILL_MANAGER: OnceLock<SkillManager> = OnceLock::new();
//         unsafe {
//             let mut manager = SKILL_MANAGER.get_or_init(|| SkillManager {
//                 handler: HashMap::new(),
//             });
//             &mut manager
//         }
//     }
//     pub fn add_handler<T: Hash>(&mut self, name: &str, func: impl FnMut(&T)) {
//         let mut table: HashMap<TypeId, Box<dyn FnMut(&dyn Any)>> = HashMap::new();
//         table.insert(TypeId::of::<T>(), Box::new(move |p| {
//             if let Some(event) = p.downcast_ref::<T>() {
//                 func(event);
//             }
//         }));
//         self.handler.insert(name.to_string(), table);
//     }
//     pub fn trigger<T: Hash>(&mut self, name: &str, event: &T) {
//         let event_hash = TypeId::of::<T>();
//         if let Some(table) = self.handler.get_mut(&name.to_string()) {
//             if let Some(handler) = table.get_mut(&event_hash)  {
//                 (handler)(event);
//             }
//         }
//     }
// }
trait Equipment {}

pub struct Player {
    name: String,
    chara_budget: usize,
    // equipment: Vec<dyn Equipment>,
    character: Option<Character>,
}

impl Player {
    pub fn new(name: &str) -> Player {
        Player {
            name: name.to_string(),
            chara_budget: 3,
            character: None,
        }
    }
    pub fn set_charactor(&mut self, chara: Character) {
        self.character = Some(chara);
    }
    pub fn get_charactor(&self) -> Option<&Character> {
        if let Some(chara) = &self.character {
            return Some(chara);
        }
        None
    }
}

pub struct GameBaseSystem {
    characters: HashMap<String, Character>,
    skill_pool: Vec<Skill>,
}

impl GameBaseSystem {
    pub fn new() -> GameBaseSystem {
        let mut characters = HashMap::new();
        // common genius layer
        let mut genius_layer =
            ImageLayer::from_path("/Users/yuanxinyu/Vernon/applications/game/assets/genius.png");
        genius_layer.rectangle = Rectangle::new(Vector2::new(0.7, 0.7), Vector2::new(0.2, 0.26));
        let mut avatar_layer = ImageLayer::from_path(
            "/Users/yuanxinyu/Vernon/applications/game/assets/avatar_frame.png",
        );
        avatar_layer.rectangle = Rectangle::new(Vector2::new(-0.2, -0.2), Vector2::new(1.4, 1.4));
        // ember spirit
        let mut ember_spirit = Character::new("ember spirit");
        let mut genre_layer = ImageLayer::from_path(
            "/Users/yuanxinyu/Vernon/applications/game/assets/genre/protect_style.png",
        );
        genre_layer.rectangle = Rectangle::new(Vector2::new(0.05, 0.05), Vector2::new(0.15, 0.2));
        let hero_layer = ImageLayer::from_path(
            "/Users/yuanxinyu/Vernon/applications/game/assets/hero/ember_spirit_full.png",
        );
        ember_spirit.profile_visual = VisualEffect::Image(vec![
            hero_layer,
            avatar_layer.clone(),
            genius_layer.clone(),
            genre_layer,
        ]);
        characters.insert(String::from("ember spirit"), ember_spirit);
        // jugguant spirit
        let mut juggernaut = Character::new("juggernaut");
        let mut genre_layer = ImageLayer::from_path(
            "/Users/yuanxinyu/Vernon/applications/game/assets/genre/attack_style.png",
        );
        genre_layer.rectangle = Rectangle::new(Vector2::new(0.05, 0.05), Vector2::new(0.15, 0.2));
        let hero_layer = ImageLayer::from_path(
            "/Users/yuanxinyu/Vernon/applications/game/assets/hero/juggernaut_full.png",
        );
        juggernaut.profile_visual = VisualEffect::Image(vec![
            hero_layer,
            avatar_layer.clone(),
            genius_layer.clone(),
            genre_layer,
        ]);
        characters.insert(String::from("jugguant"), juggernaut);
        // pudge setting
        let mut pudge = Character::new("pudge");
        let mut genre_layer = ImageLayer::from_path(
            "/Users/yuanxinyu/Vernon/applications/game/assets/genre/reveal_style.png",
        );
        genre_layer.rectangle = Rectangle::new(Vector2::new(0.05, 0.05), Vector2::new(0.15, 0.2));
        let hero_layer = ImageLayer::from_path(
            "/Users/yuanxinyu/Vernon/applications/game/assets/hero/pudge_full.png",
        );
        pudge.profile_visual = VisualEffect::Image(vec![
            hero_layer,
            avatar_layer.clone(),
            genius_layer.clone(),
            genre_layer,
        ]);
        characters.insert(String::from("pudge"), pudge);
        let mut skill_pool = vec![];
        skill_pool.push(Skill::new(
            "Attack Enhance",
            GenreCategory::Attack,
            AssetResource::Uri(String::from("")),
            "base attack enhance 2",
        ));
        skill_pool.push(Skill::new(
            "Avoid Enhance",
            GenreCategory::Avoid,
            AssetResource::Uri(String::from("")),
            "base avoid enhance 2",
        ));
        skill_pool.push(Skill::new(
            "Poison Enhance",
            GenreCategory::Poison,
            AssetResource::Uri(String::from("")),
            "poison level add 2 per second",
        ));
        GameBaseSystem {
            characters,
            skill_pool,
        }
    }
    // pub fn from_config_file(path: &str) -> GameBaseSystem {
    //     let chara_type = pase<CharacterType>();
    //     let chara_arche = archetype!(Character);
    //     let entity = manager.cretae_entity(chara_arche);
    //     match chara_type {
    //         CharacterType::Warrior => {
    //             manager.set_component::<Character>(&entity, Character::new());
    //         }
    //     }
    // }
    pub fn fetch_random_charactors(&mut self, num: usize) -> Vec<Character> {
        let mut keys_to_remove = vec![];
        let mut n = num;
        for (name, _chara) in self.characters.iter() {
            if n != 0 {
                keys_to_remove.push(name.clone());
                n -= 1;
            } else {
                break;
            }
        }
        let mut charas = vec![];
        for key in keys_to_remove {
            charas.push(self.characters.remove(&key).unwrap());
        }
        charas
    }
    pub fn fetch_charactor(&mut self, name: &str) -> Option<Character> {
        let name = name.to_string();
        self.characters.remove(&name)
    }
    // pub fn get_random_charactors(&self) -> Vec<&Character> {
    //     let mut charas = vec![];
    //     if let Some(player) = self.player  {
    //         for i in 0..player.chara_budget {
    //             charas.push(self.characters.get(i).unwrap());
    //         }
    //     }
    //     charas
    // }
}

pub struct LevelSystem {
    enermy: Vec<Character>,
    level: u32,
}

impl LevelSystem {
    pub fn new() -> LevelSystem {
        LevelSystem {
            enermy: Vec::new(),
            level: 1,
        }
    }
}

// struct BattleSystem {
//     player: Entity,
//     npc: Entity,
//     in_battle: bool,
//     timer: Timer,
// }

// impl SystemTrait for BattleSystem {
//     fn startup(&mut self) {

//     }
//     fn update(&mut self) {
//         if self.in_battle && !self.timer.time_out() {
//             let battle_records = self.calc_hurts(self.player, self.npc);
//             self.client.send(present_channel, battle_records);
//         } else {
//             let signal = self.client.get_channel(battle_channel);
//             self.player = signal.player;
//             self.npc = signal.npc;
//             self.timer.start();
//         }
//     }
// }

// struct PresentSystem {
//     player: Entity,
//     npc: Entity,
//     in_battle: bool,
//     timer: Timer,
// }

// impl SystemTrait for PresentSystem {
//     fn update(&mut self) {
//         let battle_records = self.client.recieve(battle_channel);
//         for record in battle_records.iter() {
//             let player = manage.get_component::<Role>(self.player);
//             let npc = manage.get_component::<NPC>(self.npc);
//             if self.client.timestamp.close_to(record.time) {
//                 self.player_health_bar.update_health(player.health);
//                 self.player.update_animation(time);
//                 self.npc_health_bar.update_health(npc.health);
//                 self.npc.update_animation(time);
//             }
//         }
//     }
// }
