use std::any::{Any, TypeId};
use std::collections::HashMap;
use std::hash::Hash;
use std::sync::{OnceLock, RwLock};

pub trait State {}
pub trait Event {}

struct TransitionTableStorage<'a, S>
where
    S: Hash + Eq + PartialEq + Clone,
{
    enter_action: HashMap<S, HashMap<TypeId, fn()>>,
    // type erase with any
    transition_action: HashMap<S, HashMap<TypeId, Box<dyn FnMut(&dyn Any) -> S + 'a>>>,
    exit_action: HashMap<S, HashMap<TypeId, fn()>>,
}

impl<'a, S> TransitionTableStorage<'a, S>
where
    S: Hash + Eq + PartialEq + Clone,
{
    fn new() -> TransitionTableStorage<'a, S> {
        TransitionTableStorage {
            enter_action: HashMap::new(),
            transition_action: HashMap::new(),
            exit_action: HashMap::new(),
        }
    }
    pub fn transition<E: Event + 'static>(
        &mut self,
        state: S,
        enter: fn(),
        transition: impl FnMut(&dyn Any) -> S + 'a,
        exit: fn(),
    ) {
        if !self.enter_action.contains_key(&state) {
            let mut enter_table = HashMap::new();
            enter_table.insert(TypeId::of::<E>(), enter);
            let mut trans_table = HashMap::new();
            let func: Box<dyn FnMut(&dyn Any) -> S + 'a> = Box::new(transition);
            trans_table.insert(TypeId::of::<E>(), func);
            let mut exit_table = HashMap::new();
            exit_table.insert(TypeId::of::<E>(), exit);
            self.enter_action.insert(state.clone(), enter_table);
            self.transition_action.insert(state.clone(), trans_table);
            self.exit_action.insert(state.clone(), exit_table);
        } else {
            let event_type = TypeId::of::<E>();
            let enter_table = self.enter_action.get_mut(&state).unwrap();
            *enter_table.get_mut(&event_type).unwrap() = enter;
            let trans_table = self.transition_action.get_mut(&state).unwrap();
            *trans_table.get_mut(&event_type).unwrap() = Box::new(transition);
            let exit_table = self.exit_action.get_mut(&state).unwrap();
            *exit_table.get_mut(&event_type).unwrap() = exit;
        }
    }
    pub fn step<E: Event + 'static>(&mut self, state: &S, event: &E) -> Option<S> {
        if self.enter_action.contains_key(state) {
            let event_type = TypeId::of::<E>();
            let enter_table = self.enter_action.get_mut(state).unwrap();
            if enter_table.contains_key(&event_type) {
                enter_table.get_mut(&event_type).unwrap()();
                let trans_table = self.transition_action.get_mut(state).unwrap();
                let next_state = trans_table.get_mut(&event_type).unwrap()(event);
                // if state change, call exit function
                if next_state != *state {
                    let exit_table = self.exit_action.get_mut(state).unwrap();
                    exit_table.get_mut(&event_type).unwrap()();
                }
                return Some(next_state);
            }
        }
        None
    }
}
pub struct FiniteStateMachine<'a, S>
where
    S: Hash + Eq + PartialEq + Clone,
{
    cur_state: S,
    tts: TransitionTableStorage<'a, S>,
}
impl<'a, S> FiniteStateMachine<'a, S>
where
    S: Hash + Eq + PartialEq + Clone,
{
    pub fn new(init_state: S) -> FiniteStateMachine<'a, S> {
        FiniteStateMachine {
            cur_state: init_state,
            tts: TransitionTableStorage::new(),
        }
    }
    pub fn transition<E: Event + 'static>(
        &mut self,
        state: S,
        enter: fn(),
        mut transition: impl FnMut(&E) -> S + 'a,
        exit: fn(),
    ) -> &mut FiniteStateMachine<'a, S> {
        self.tts.transition::<E>(
            state.clone(),
            enter,
            move |event: &dyn Any| transition(event.downcast_ref::<E>().unwrap()),
            exit,
        );
        self
    }
    pub fn step<E: Event + 'static>(&mut self, event: &E) {
        if let Some(new_state) = self.tts.step(&self.cur_state, event) {
            self.cur_state = new_state;
        }
    }
    pub fn current_state(&self) -> &S {
        &self.cur_state
    }
}
#[cfg(test)]
mod tests {
    use crate::utils::fsm::*;
    use std::hash::Hash;

    #[derive(Hash, Clone, Eq, PartialEq, Debug)]
    enum State {
        Start,
        End,
    }
    #[derive(Debug)]
    struct MouseEvent {
        a: i32,
        b: f32,
    }
    #[derive(Debug)]
    struct KeyEvent {
        k: String,
    }
    impl Event for MouseEvent {}
    impl Event for KeyEvent {}

    #[test]
    fn test_fsm() {
        let mut fsm = FiniteStateMachine::new(State::Start);
        fsm.transition::<MouseEvent>(
            State::Start,
            || {},
            |event| {
                println!("mouse event={:?}", event);
                State::End
            },
            || {},
        )
        .transition::<KeyEvent>(
            State::End,
            || {},
            |event| {
                println!("key event={:?}", event);
                State::Start
            },
            || {},
        );
        let mouse_event = MouseEvent { a: 1, b: 3.0 };
        fsm.step(&mouse_event);
        assert_eq!(fsm.current_state(), &State::End);
        let key_event = KeyEvent {
            k: String::from("kk"),
        };
        fsm.step(&mouse_event);
        assert_eq!(fsm.current_state(), &State::End);
        fsm.step(&key_event);
        assert_eq!(fsm.current_state(), &State::Start);
    }
}
