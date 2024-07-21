use std::any::{Any, TypeId};
use std::collections::{HashMap, HashSet};
use std::sync::{Arc, Mutex};
use std::thread::JoinHandle;

use crate::role::warrior::*;
use nalgebra::{Vector3, Vector2};
use vernon::ecs::entity::*;
use vernon::ecs::system::*;
use vernon::geometry::common::boundbox::Rectangle;
use vernon::render::camera::OrthCamera;
use vernon::render::texture::Texture2D;
use vernon::scene::scene::Scene;
use vernon::scene::object::Object;
use vernon::geometry::polygon_mesh::*;

use vernon::ui_system::application::*;
use vernon::ui_system::button::Button;
use vernon::ui_system::input::{DeviceAction, Key, KeyboardEvent, MouseEvent};
use vernon::ui_system::style_sheet::*;
use vernon::ui_system::ui_element::*;
use vernon::ui_system::window::Window;
use vernon::utils::fsm::*;
use vmacro::{sched_label, Event};

style_sheet! {
    refresh_btn {
        size: Vector2::new(0.05, 0.05),
        position: Vector2::new(0.375, 0.6),
        visual: {
            let layer = ImageLayer::from_path("/Users/yuanxinyu/Vernon/applications/game/assets/lock.png");
            VisualEffect::Image(vec![layer])
        },
    }
}

style_sheet! {
    random_btn {
        size: Vector2::new(0.05, 0.05),
        position: Vector2::new(0.525, 0.6),
        visual: {
            let layer = ImageLayer::from_path("/Users/yuanxinyu/Vernon/applications/game/assets/lock.png");
            VisualEffect::Image(vec![layer])
        },
    }
}

style_sheet! {
    chara_btn {
        size: Vector2::new(0.16, 0.2),
    }
}

// GameBaseSystem -> GameUI -> LevelSystem
pub fn create_charactor_button(
    fsm: SharedData<FiniteStateMachine<GameState>>,
    player: SharedData<Player>,
    base_system: SharedData<GameBaseSystem>,
    window: &mut Window,
    chara_button: &mut Vec<Button>,
) {
    let mut sys = base_system.lock().unwrap();
    let charactors = sys.fetch_random_charactors(3);
    let mut i = 0;
    for chara in charactors {
        let name = chara.name().as_str();
        let mut button = Button::new(name);
        window.build_child_element(&mut button);
        let sys_clone = Arc::clone(&base_system);
        let fsm_clone = Arc::clone(&fsm);
        let player_clone = Arc::clone(&player);
        button.add_mouse_event_handler(move |event| {
            // println!("chara button={:?}", event);
            match event.action {
                DeviceAction::MousePress => {
                    // create new buttons
                    let mut sys = sys_clone.lock().unwrap();
                    let chara = sys.fetch_charactor(name).unwrap();
                    player_clone.lock().unwrap().set_charactor(chara);
                    fsm_clone.lock().unwrap().step::<BeginEvent>(&BeginEvent {});
                }
                _ => {}
            }
        });
        let mut sheet = get_style_sheet!(chara_btn);
        sheet.position = Vector2::new(0.2 + i as f32 * 0.225, 0.35);
        // let layer = ImageLayer::from_path(chara.asset_resource());
        sheet.visual = chara.profile_visual.clone();
        button.appy_style_sheet(&sheet);
        chara_button.push(button);
        i += 1;
    }
}
struct GameUISystem {
    app: SharedData<App>,
    fsm: SharedData<FiniteStateMachine<GameState>>,
    player: SharedData<Player>,
    base_system: SharedData<GameBaseSystem>,
    display_window: Window,
    chara_button: Vec<Button>,
    refresh_button: Button,
    random_button: Button,
}

impl GameUISystem {
    pub fn new(
        app: SharedData<App>,
        fsm: SharedData<FiniteStateMachine<GameState>>,
        player: SharedData<Player>,
        base_system: SharedData<GameBaseSystem>,
    ) -> GameUISystem {
        GameUISystem {
            app,
            fsm,
            player,
            base_system,
            display_window: Window::new("display"),
            chara_button: Vec::new(),
            refresh_button: Button::new("refresh"),
            random_button: Button::new("random"),
        }
    }
    pub fn level0_startup(&mut self) {
        let dock_id = self.app.lock().unwrap().build_dock_space();
        // add display window into app
        self.app
            .lock()
            .unwrap()
            .build_window(&mut self.display_window, Some(dock_id));
        // add refresh button into window and make some initialize
        self.display_window
            .build_child_element(&mut self.refresh_button);
        // let rect = Rectangle::new(Vector2::new(0.0, 0.0), Vector2::new(1.0, 1.0));
        // let asset_base = "/Users/yuanxinyu/Vernon/applications/game/assets/";
        // self.refresh_button.paint_image(format!("{}lock.png", asset_base).as_str(), &rect);
        // println!("btn handle={:?}", self.refresh_button.handle());

        self.refresh_button.add_mouse_event_handler(|event| {
            match event.action {
                DeviceAction::MousePress => {
                    // cleanup previous buttons
                    for btn in self.chara_button.iter() {
                        self.app.lock().unwrap().close(btn.handle().unwrap());
                    }
                    self.chara_button.clear();
                    // create new buttons
                    // drop(app);
                    create_charactor_button(
                        Arc::clone(&self.fsm),
                        Arc::clone(&self.player),
                        Arc::clone(&self.base_system),
                        &mut self.display_window,
                        &mut self.chara_button,
                    );
                }
                _ => {}
            }
        });
        let refresh_style = get_style_sheet!(refresh_btn);
        self.refresh_button.appy_style_sheet(&refresh_style);
        // add random button into window and make some initialize
        self.display_window
            .build_child_element(&mut self.random_button);
        self.random_button.add_mouse_event_handler(|event| {
            match event.action {
                DeviceAction::MousePress => {
                    // create new buttons
                    let mut base_system = self.base_system.lock().unwrap();
                    let mut charactors = base_system.fetch_random_charactors(1);
                    self.player.lock().unwrap().set_charactor(charactors.pop().unwrap());
                    self.fsm.lock().unwrap().step::<BeginEvent>(&BeginEvent {});
                }
                _ => {}
            }
        });
        let random_style = get_style_sheet!(random_btn);
        self.random_button.appy_style_sheet(&random_style);
        // create new buttons
        create_charactor_button(
            Arc::clone(&self.fsm),
            Arc::clone(&self.player),
            Arc::clone(&self.base_system),
            &mut self.display_window,
            &mut self.chara_button,
        );
    }
    pub fn level1_startup(&mut self) {
        self.display_window.close_children();
        let mut scene = Scene::new();
        // let texture = scene.frame_texture();
        // self.display_window.paint_image(texture, rect);
        // let orth_camera = OrthCamera::new(
        //     &Vector3::new(0.0,0.0,10.0),
        //     &Vector3::new(0.0, 0.0, 0.0),
        //     &Vector3::new(0.0, 1.0, 0.0));
        // let camera_id = scene.add_camera(orth_camera);
        // let camera_id = scene.add_object(orth_camera);
        // let base_system = self.base_system.lock().unwrap();

        // let level_map = base_system.get_level_map(1);
        // let npcs = base_system.get_npcs();
        // scene.set_camera(orth_camera);
        // let chara_id = scene.add_object(charactor);
        // let chara_id = scene.add_object(level_map);
        // let chara_id = scene.add_objects(npcs);
        // self.app.lock().unwrap().present_pass(|| {
        //     scene.render();
        // });
        // self.display_window.add_keyboard_event_handler(|event| {
        //     match event.key {
        //         Key::KeyW => {
        //             if (charactor.is_face_to_north() && level_map.is_valid(charactor.position)) {
        //                 charactor.transform.translate_x(1);
        //                 scene.camera().transform.translate_x(1);
        //             } else {
        //                 charactor.face_to_north();
        //             }
        //         }
        //         Key::KeyA => {
        //             let something = level_map.face_with(charactor);
        //             something.process_event<InteractEvent>();
        //         }
        //         _ => {}
        //     }
        // });
        self.display_window.add_keyboard_event_handler(|event| {
            match event.key {
                Key::KeyU => {
                    // self.player.lock().unwrap().move_up();
                }
                Key::KeyA => {
                    // let something = level_system.face_with(player);
                    // if something.is_enermy() {
                    //     fsm.step::<BattleEvent>(BattleEvent{something});
                    // }
                }
                _ => {}
            }
        });
    }
}

#[derive(Hash, Clone, Eq, PartialEq, Debug)]
pub enum GameState {
    StartUp,
    PrepareState,
    WalkState,
    BattleState,
    GameOver,
}

#[derive(Event)]
struct BeginEvent {}

type SharedData<T> = Arc<Mutex<T>>;

pub fn create_shared_data<T>(data: T) -> SharedData<T> {
    Arc::new(Mutex::new(data))
}
pub struct Client {
    app: SharedData<App>,
    fsm: SharedData<FiniteStateMachine<GameState>>,
    player: SharedData<Player>,
    base_system: SharedData<GameBaseSystem>,
    ui_system: SharedData<GameUISystem>,
    manager: SharedData<EntityManager>,
    reload_handle: JoinHandle<()>,
    is_run: SharedData<bool>,
}

impl Client {
    pub fn new(name: &str) -> Client {
        let app = create_shared_data(App::new("Adventure"));
        // let (tx, rx) = std::sync::mpsc::channel();
        let is_run = create_shared_data(true);
        let reload_run = Arc::clone(&is_run);
        // let reload_app = Arc::clone(&app);
        let reload_handle = std::thread::spawn(move || {
            while *reload_run.lock().unwrap() {
                // reload when dyn lib update
                // if hot_lib::was_updated() {
                //     reload_app.reload_toggle();
                // }
            }
        });
        let fsm = create_shared_data(FiniteStateMachine::new(GameState::PrepareState));
        let player = create_shared_data(Player::new(name));
        let manager = create_shared_data(EntityManager::new());
        let base_system = create_shared_data(GameBaseSystem::new());
        let ui_system = create_shared_data(GameUISystem::new(
            Arc::clone(&app),
            Arc::clone(&fsm),
            Arc::clone(&player),
            Arc::clone(&base_system),
        ));
        let client = Client {
            app,
            fsm,
            player,
            base_system,
            ui_system,
            manager,
            reload_handle,
            is_run,
        };
        client
    }

    fn fsm_setup(&mut self) {
        let mut fsm = self.fsm.lock().unwrap();
        let ui_system = Arc::clone(&self.ui_system);
        // let level_0 = Arc::clone(&self.base_system);
        // let level_1 = Arc::clone(&self.level_system);
        // let this_ref = Arc::new(self);
        fsm.transition::<MouseEvent>(
            GameState::StartUp,
            || {},
            |event| GameState::PrepareState,
            || {},
        )
        .transition::<BeginEvent>(
            GameState::PrepareState,
            || {},
            move |event| {
                ui_system.lock().unwrap().level1_startup();
                // base.get_random_charactors(1);
                GameState::WalkState
            },
            || {},
        )
        // .transition::<BattleEvent>(GameState::WalkState, ||{}, |event| {
        //     if battle(self.player, event.enermy) {
        //         return GameState::WalkState;
        //     }
        //     return GameState::GameOver
        // }, ||{})
        // .transition::<TalkEvent>(GameState::WalkState, ||{}, |event| {
        //     event.npc.talk();
        //     GameState::WalkState
        // }, ||{})
        .transition::<MouseEvent>(
            GameState::GameOver,
            || {},
            |event| {
                // self.ui_setup();
                GameState::PrepareState
            },
            || {},
        );
    }
    pub fn ui_startup(&mut self) {
        self.ui_system.lock().unwrap().level0_startup();
    }
    pub fn run(&mut self) {
        self.fsm_setup();
        self.ui_startup();
        self.app.lock().unwrap().run();
        *self.is_run.lock().unwrap() = false;
    }
    pub fn close(self) {
        *self.is_run.lock().unwrap() = false;
        let _ = self.reload_handle.join();
    }
}
