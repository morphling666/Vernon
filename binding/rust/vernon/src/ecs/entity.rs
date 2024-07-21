use std::borrow::Borrow;
use std::hash::{Hash, Hasher};
use std::sync::OnceLock;
use std::{
    alloc::Layout,
    any::{Any, TypeId},
    collections::{HashMap, HashSet},
    fmt::Debug,
};
use crate::ecs::component::Component;

//struct Entity(u64);
pub type Entity = u64;
pub type ArcheTypeId = u64;

struct ArcheTypeMap {
    next_archetype_id: ArcheTypeId,
    componentset_to_id: HashMap<ComponentSet, ArcheTypeId>,
}

impl ArcheTypeMap {
    fn get_archetype_id(component_set: &ComponentSet) -> ArcheTypeId {
        static mut RCHETYPE_MAP: OnceLock<ArcheTypeMap> = OnceLock::new();
        unsafe {
            let arche_map = RCHETYPE_MAP.get_or_init(|| ArcheTypeMap {
                next_archetype_id: 0,
                componentset_to_id: HashMap::new(),
            });
            if let Some(archetype_id) = arche_map.componentset_to_id.get(component_set) {
                return *archetype_id;
            }
            let id = arche_map.next_archetype_id;
            RCHETYPE_MAP.get_mut().unwrap().next_archetype_id += 1;
            RCHETYPE_MAP
                .get_mut()
                .unwrap()
                .componentset_to_id
                .insert(component_set.clone(), id);
            id
        }
    }
}

pub struct ArcheType {
    archetype_id: ArcheTypeId,
    component_set: ComponentSet,
    storage: HashMap<TypeId, Storage>,
    drop_funcs: HashMap<TypeId, fn(*const u8)>,
    move_funcs: HashMap<TypeId, fn(*mut u8, *const u8)>,
    storage_offset: HashMap<Entity, usize>,
    data_inited: HashMap<Entity, HashMap<TypeId, bool>>,
    free_slots: Vec<usize>,
    max_offset: usize,
}

impl ArcheType {
    pub fn new(component_set: ComponentSet) -> ArcheType {
        ArcheType {
            archetype_id: ArcheTypeMap::get_archetype_id(&component_set),
            component_set,
            storage: HashMap::new(),
            drop_funcs: HashMap::new(),
            move_funcs: HashMap::new(),
            storage_offset: HashMap::new(),
            data_inited: HashMap::new(),
            free_slots: Vec::new(),
            max_offset: 0,
        }
    }
    pub fn add_component<T: Component + 'static>(&mut self) {
        let tid = TypeId::of::<T>();
        let storage = Storage::new::<T>();
        self.drop_funcs.insert(tid.clone(), |addr| {
            let data = unsafe { std::ptr::read(addr as *const T) };
            drop(data);
        });
        self.move_funcs.insert(tid.clone(), |dst, src| unsafe {
            std::ptr::write(dst as *mut T, std::ptr::read(src as *const T));
        });
        self.storage.insert(tid, storage);
    }
    pub fn get_component<T: Component + 'static>(&self, entity: &Entity) -> Option<&T> {
        let comp_id = TypeId::of::<T>();
        if let Some(st) = self.storage.get(&comp_id) {
            if !self.data_inited[entity][&comp_id] {
                return None;
            }
            let offset = self.storage_offset.get(entity).unwrap();
            return st.get::<T>(*offset);
        }
        None
    }
    pub fn set_component<T: Component + 'static>(&mut self, entity: &Entity, data: T) {
        let comp_id = TypeId::of::<T>();
        if let Some(st) = self.storage.get_mut(&comp_id) {
            let offset = self.storage_offset.get(entity).unwrap();
            st.write::<T>(*offset, data);
            // println!("data_inited={:?}", self.data_inited);
            let type_to_init = self.data_inited.get_mut(entity).unwrap();
            // println!("entity={:?}, type_to_init={:?}, comp_id={:?}", entity, type_to_init, comp_id);
            *type_to_init.get_mut(&comp_id).unwrap() = true;
        }
    }
    pub fn has_component<T: Component + 'static>(&self) -> bool {
        self.storage.contains_key(&TypeId::of::<T>())
    }
    fn add_entity(&mut self, entity: &Entity) {
        // entity already exist
        if !self.storage_offset.contains_key(entity) {
            let offset = self.allocate_storage_offset();
            self.storage_offset.insert(*entity, offset);
            self.data_inited.insert(*entity, HashMap::new());
            for st in self.storage.iter_mut() {
                st.1.insert(offset);
                // data is not init
                let type_to_init = self.data_inited.get_mut(entity).unwrap();
                type_to_init.insert(st.0.clone(), false);
            }
        }
    }
    fn allocate_storage_offset(&mut self) -> usize {
        if self.free_slots.is_empty() {
            let alloc_offset = self.max_offset;
            self.max_offset += 1;
            return alloc_offset;
        }
        let offset = *self.free_slots.last().unwrap();
        self.free_slots.pop();
        offset
    }
    fn remove_entity(&mut self, entity: &Entity, drop: bool) {
        let offset = self.storage_offset.get(entity).unwrap();
        if drop {
            for drop_info in self.drop_funcs.iter() {
                // only when data inited, drop will call
                if self.data_inited[entity][drop_info.0] {
                    self.storage
                        .get_mut(drop_info.0)
                        .unwrap()
                        .dealloc(*offset, drop_info.1);
                }
            }
        }
        self.free_slots.push(*offset);
        self.storage_offset.remove(entity);
    }
    fn get_storage_offset(&self, entity: &Entity) -> Option<usize> {
        if let Some(offset) = self.storage_offset.get(entity) {
            return Some(*offset);
        }
        None
    }
}

impl Drop for ArcheType {
    fn drop(&mut self) {
        println!("drop archetype={}", self.archetype_id);
        for offset in self.storage_offset.clone() {
            println!("entity={}", offset.0);
            self.remove_entity(&offset.0, true);
        }
    }
}
struct Storage {
    elem_num: usize,
    elem_size: usize,
    chunk: *mut u8,
}

impl Storage {
    fn new<T>() -> Storage {
        let elem_size = std::alloc::Layout::array::<T>(1).unwrap().size();
        Storage::from_elem_size(elem_size)
        // let reserve_elem = 16;
        // let layout = std::alloc::Layout::array::<T>(reserve_elem).unwrap();
        // unsafe {
        //     let chunk = std::alloc::alloc(layout);
        //     Storage { elem_num: reserve_elem, elem_size, chunk }
        // }
    }
    fn from_elem_size(elem_size: usize) -> Storage {
        let reserve_elem = 16;
        let layout = std::alloc::Layout::array::<u8>(reserve_elem * elem_size).unwrap();
        unsafe {
            let chunk = std::alloc::alloc(layout);
            Storage {
                elem_num: reserve_elem,
                elem_size,
                chunk,
            }
        }
    }
    fn insert(&mut self, offset: usize) {
        let new_size = offset * self.elem_size;
        if offset >= self.elem_num {
            let old_layout =
                std::alloc::Layout::array::<u8>(self.elem_size * self.elem_num).unwrap();
            let new_layout = std::alloc::Layout::array::<u8>(new_size * 2).unwrap();
            unsafe {
                let new_ptr = std::alloc::realloc(self.chunk, old_layout, new_layout.size());
                self.chunk = new_ptr;
                self.elem_num = new_size * 2;
            }
        }
        // unsafe {
        //     std::ptr::write(self.chunk.add(start_pos) as *mut T, data);
        // }
        //*(self.chunk + start_pos) = data;
    }
    fn get_ptr(&self, offset: usize) -> *const u8 {
        unsafe { self.chunk.add(offset * self.elem_size) }
    }
    fn get_mut_ptr(&self, offset: usize) -> *mut u8 {
        unsafe { self.chunk.add(offset * self.elem_size) }
    }
    fn write<T>(&self, offset: usize, data: T) {
        unsafe {
            let dst = self.chunk.add(offset * self.elem_size) as *mut T;
            std::ptr::write(dst, data);
            // std::ptr::copy(src, dst, elem_num * self.elem_size);
        }
    }
    fn get<T>(&self, offset: usize) -> Option<&T> {
        unsafe { (self.chunk.add(offset * self.elem_size) as *const T).as_ref() }
    }
    fn dealloc(&mut self, offset: usize, drop_func: &fn(*const u8)) {
        unsafe {
            drop_func(self.chunk.add(offset * self.elem_size));
        }
    }
}

impl Drop for Storage {
    fn drop(&mut self) {
        unsafe {
            let layout = Layout::array::<u8>(self.elem_num * self.elem_size).unwrap();
            std::alloc::dealloc(self.chunk, layout);
        }
    }
}

pub type ComponentId = TypeId;

#[derive(Debug, Clone)]
pub struct ComponentSet(pub HashSet<ComponentId>);

impl ComponentSet {
    pub fn new() -> ComponentSet {
        let comp_set: HashSet<ComponentId> = HashSet::new();
        ComponentSet(comp_set)
    }
}

impl PartialEq for ComponentSet {
    fn eq(&self, other: &ComponentSet) -> bool {
        self.0.is_subset(&other.0) && other.0.is_subset(&self.0)
    }
}

impl Eq for ComponentSet {}

impl Hash for ComponentSet {
    fn hash<H>(&self, component: &mut H)
    where
        H: Hasher,
    {
        let mut a: Vec<&ComponentId> = self.0.iter().collect();
        a.sort();
        for s in a.iter() {
            s.hash(component);
        }
    }
}

#[macro_export]
macro_rules! archetype {
    ($($ty: ty),* $(,)?) => {
        {
            // let tuple_type = TypeId::of::<($($ty,)*)>();
            let mut comp_set = ComponentSet(HashSet::new());
            $(comp_set.0.insert(TypeId::of::<$ty>());)*
            let mut arche_type = ArcheType::new(comp_set);
            $(arche_type.add_component::<$ty>();)*
            arche_type
        }
    };
}

pub struct EntityManager {
    next_entity: Entity,
    arche_type_map: HashMap<ArcheTypeId, ArcheType>,
    entity_arche_map: HashMap<Entity, ArcheTypeId>,
}

impl EntityManager {
    pub fn new() -> EntityManager {
        EntityManager {
            next_entity: 0,
            arche_type_map: HashMap::new(),
            entity_arche_map: HashMap::new(),
        }
    }
    pub fn create_entity(&mut self, archetype: ArcheType) -> Entity {
        self.create_entities(archetype, 1)[0]
    }
    pub fn create_entities(&mut self, archetype: ArcheType, num: usize) -> Vec<Entity> {
        let archetype_id = archetype.archetype_id.borrow();
        let key = archetype_id.clone();
        if !self.arche_type_map.contains_key(archetype_id) {
            self.arche_type_map.insert(archetype_id.clone(), archetype);
        }
        let mut entities = vec![];
        for i in 0..num {
            let entity = self.next_entity + i as u64;
            entities.push(entity);
            // add entity to archetype
            self.arche_type_map
                .get_mut(&key)
                .unwrap()
                .add_entity(&entity);
            self.entity_arche_map.insert(entity, key.clone());
        }
        self.next_entity += num as u64;
        entities
    }
    pub fn get_component<T: Component + 'static>(&self, entity: &Entity) -> Option<&T> {
        if let Some(archetype_id) = self.entity_arche_map.get(&entity) {
            let arche_type = self.arche_type_map.get(archetype_id).unwrap();
            return arche_type.get_component::<T>(entity);
        }
        None
    }
    pub fn set_component<T: Component + 'static>(&mut self, entity: &Entity, data: T) {
        if let Some(archetype_id) = self.entity_arche_map.get(&entity) {
            let arche_type = self.arche_type_map.get_mut(archetype_id).unwrap();
            arche_type.set_component::<T>(entity, data);
        }
    }
    pub fn add_component<T: Component + 'static>(&mut self, entity: &Entity) {
        if !self.has_component::<T>(entity) {
            if self.entity_arche_map.contains_key(entity) {
                let archetype_id = *self.entity_arche_map.get(&entity).unwrap();
                let mut new_comp_set = self
                    .arche_type_map
                    .get(&archetype_id)
                    .unwrap()
                    .component_set
                    .clone();
                new_comp_set.0.insert(TypeId::of::<T>());
                let new_archetype_id = ArcheTypeMap::get_archetype_id(&new_comp_set);

                if self.arche_type_map.contains_key(&new_archetype_id) {
                    // new archetype already exist
                    // immutable borrow first to update inited component
                    let old_archetype = self.arche_type_map.get(&archetype_id).unwrap();
                    let old_offset = old_archetype.get_storage_offset(entity).unwrap();
                    let mut inited_comp = HashSet::new();
                    let mut old_offset_map = HashMap::new();
                    // prepare other component storage
                    for (comp_id, storage) in old_archetype.storage.iter() {
                        // if data is inited, clone data to new archetype
                        if old_archetype.data_inited[entity][comp_id] {
                            // FIXME: need to update data inited for new archetype, can not borrow mutable here
                            inited_comp.insert(comp_id.clone());
                            old_offset_map.insert(comp_id.clone(), storage.get_ptr(old_offset));
                        }
                    }
                    // mmutable borrow next, move data from old arche to new
                    let new_archetype = self.arche_type_map.get_mut(&new_archetype_id).unwrap();
                    new_archetype.add_entity(entity);
                    let new_offset = new_archetype.get_storage_offset(entity).unwrap();
                    let type_to_init = new_archetype.data_inited.get_mut(entity).unwrap();
                    for (comp_id, storage) in new_archetype.storage.iter() {
                        if inited_comp.contains(comp_id) {
                            let new_storage = new_archetype.storage.get(comp_id).unwrap();
                            new_archetype.move_funcs.get(comp_id).unwrap()(
                                new_storage.get_mut_ptr(new_offset),
                                old_offset_map[comp_id],
                            );
                            type_to_init.insert(comp_id.clone(), true);
                        } else {
                            type_to_init.insert(comp_id.clone(), false);
                        }
                    }
                    // remove entity from old archetype
                    self.arche_type_map
                        .get_mut(&archetype_id)
                        .unwrap()
                        .remove_entity(entity, false);
                    // add entity to new archetype
                    *self.entity_arche_map.get_mut(entity).unwrap() = new_archetype_id;
                } else {
                    // new archetype not exist
                    let mut new_archetype = ArcheType::new(new_comp_set);
                    let old_archetype = self.arche_type_map.get(&archetype_id).unwrap();
                    let old_offset = old_archetype.get_storage_offset(entity).unwrap();
                    // copy drop and clone function to new archetype
                    new_archetype.drop_funcs = old_archetype.drop_funcs.clone();
                    new_archetype.move_funcs = old_archetype.move_funcs.clone();
                    // init storage and drop function of new component
                    new_archetype.add_component::<T>();
                    new_archetype.add_entity(entity);
                    // offset is valid after add_entity
                    let new_offset = new_archetype.get_storage_offset(entity).unwrap();
                    // prepare other component storage
                    for (comp_id, storage) in old_archetype.storage.iter() {
                        let mut new_storage = Storage::from_elem_size(storage.elem_size);
                        new_storage.insert(new_offset);
                        // if data is inited, clone data to new archetype
                        let type_to_init = new_archetype.data_inited.get_mut(entity).unwrap();
                        if old_archetype.data_inited[entity][comp_id] {
                            // mark new data is inited
                            // let type_to_init = new_archetype.data_inited.get_mut(entity).unwrap();
                            new_archetype.move_funcs.get(comp_id).unwrap()(
                                new_storage.get_mut_ptr(new_offset),
                                storage.get_ptr(old_offset),
                            );
                            type_to_init.insert(comp_id.clone(), true);
                        } else {
                            type_to_init.insert(comp_id.clone(), false);
                        }
                        new_archetype.storage.insert(comp_id.clone(), new_storage);
                    }
                    // remove entity from old archetype
                    self.arche_type_map
                        .get_mut(&archetype_id)
                        .unwrap()
                        .remove_entity(entity, false);
                    // add entity to new archetype
                    self.arche_type_map.insert(new_archetype_id, new_archetype);
                    *self.entity_arche_map.get_mut(entity).unwrap() = new_archetype_id;
                }
            }
        }
    }
    pub fn remove_component<T: Component + 'static>(&mut self, entity: &Entity) {
        if self.has_component::<T>(entity) {
            if self.entity_arche_map.contains_key(entity) {
                let archetype_id = *self.entity_arche_map.get(&entity).unwrap();
                let mut new_comp_set = self
                    .arche_type_map
                    .get(&archetype_id)
                    .unwrap()
                    .component_set
                    .clone();
                let removed_comp_id = TypeId::of::<T>();
                new_comp_set.0.remove(&removed_comp_id);
                let new_archetype_id = ArcheTypeMap::get_archetype_id(&new_comp_set);

                if self.arche_type_map.contains_key(&new_archetype_id) {
                    // new archetype already exist
                    // immutable borrow first to update inited component
                    let old_archetype = self.arche_type_map.get(&archetype_id).unwrap();
                    let old_offset = old_archetype.get_storage_offset(entity).unwrap();
                    let mut inited_comp = HashSet::new();
                    let mut old_offset_map = HashMap::new();
                    // prepare other component storage
                    for (comp_id, storage) in old_archetype.storage.iter() {
                        // if data is inited, clone data to new archetype
                        if old_archetype.data_inited[entity][comp_id] && *comp_id != removed_comp_id
                        {
                            // FIXME: need to update data inited for new archetype, can not borrow mutable here
                            inited_comp.insert(comp_id.clone());
                            old_offset_map.insert(comp_id.clone(), storage.get_ptr(old_offset));
                        }
                    }
                    // mmutable borrow next, move data from old arche to new
                    let new_archetype = self.arche_type_map.get_mut(&new_archetype_id).unwrap();
                    new_archetype.add_entity(entity);
                    let new_offset = new_archetype.get_storage_offset(entity).unwrap();

                    let type_to_init = new_archetype.data_inited.get_mut(entity).unwrap();
                    for (comp_id, storage) in new_archetype.storage.iter() {
                        if inited_comp.contains(comp_id) {
                            let new_storage = new_archetype.storage.get(comp_id).unwrap();
                            new_archetype.move_funcs.get(comp_id).unwrap()(
                                new_storage.get_mut_ptr(new_offset),
                                old_offset_map[comp_id],
                            );
                            type_to_init.insert(comp_id.clone(), true);
                        } else {
                            type_to_init.insert(comp_id.clone(), false);
                        }
                    }
                    // remove entity from old archetype
                    self.arche_type_map
                        .get_mut(&archetype_id)
                        .unwrap()
                        .remove_entity(entity, false);
                    // add entity to new archetype
                    *self.entity_arche_map.get_mut(entity).unwrap() = new_archetype_id;
                } else {
                    // new archetype not exist
                    let mut new_archetype = ArcheType::new(new_comp_set);
                    let old_archetype = self.arche_type_map.get(&archetype_id).unwrap();
                    let old_offset = old_archetype.get_storage_offset(entity).unwrap();
                    // copy drop and clone function to new archetype
                    new_archetype.drop_funcs = old_archetype.drop_funcs.clone();
                    new_archetype.move_funcs = old_archetype.move_funcs.clone();
                    new_archetype.drop_funcs.remove(&removed_comp_id);
                    new_archetype.move_funcs.remove(&removed_comp_id);
                    // init storage and drop function of new component
                    // new_archetype.add_component::<T>();
                    new_archetype.add_entity(entity);
                    // offset is valid after add_entity
                    let new_offset = new_archetype.get_storage_offset(entity).unwrap();
                    // prepare other component storage
                    for (comp_id, storage) in old_archetype.storage.iter() {
                        let mut new_storage = Storage::from_elem_size(storage.elem_size);
                        new_storage.insert(new_offset);
                        // if data is inited, clone data to new archetype
                        let type_to_init = new_archetype.data_inited.get_mut(entity).unwrap();
                        if *comp_id != removed_comp_id {
                            if old_archetype.data_inited[entity][comp_id] {
                                // mark new data is inited
                                let type_to_init =
                                    new_archetype.data_inited.get_mut(entity).unwrap();
                                new_archetype.move_funcs.get(comp_id).unwrap()(
                                    new_storage.get_mut_ptr(new_offset),
                                    storage.get_ptr(old_offset),
                                );
                                type_to_init.insert(comp_id.clone(), true);
                            } else {
                                type_to_init.insert(comp_id.clone(), false);
                            }
                        }
                        new_archetype.storage.insert(comp_id.clone(), new_storage);
                    }
                    // remove entity from old archetype
                    self.arche_type_map
                        .get_mut(&archetype_id)
                        .unwrap()
                        .remove_entity(entity, false);
                    // add entity to new archetype
                    self.arche_type_map.insert(new_archetype_id, new_archetype);
                    *self.entity_arche_map.get_mut(entity).unwrap() = new_archetype_id;
                }
            }
        }
    }
    pub fn has_component<T: Component + 'static>(&self, entity: &Entity) -> bool {
        if let Some(archetype_id) = self.entity_arche_map.get(entity) {
            let arche_type = self.arche_type_map.get(archetype_id).unwrap();
            return arche_type.has_component::<T>();
        }
        false
    }
    pub fn remove_entity(&mut self, entity: &Entity) {
        if let Some(archetype) = self.entity_arche_map.get(entity) {
            self.arche_type_map
                .get_mut(archetype)
                .unwrap()
                .remove_entity(entity, true);
        }
    }
    pub fn archetype(&self, entity: &Entity) -> Option<&ArcheType> {
        if let Some(archetype_id) = self.entity_arche_map.get(entity) {
            return self.arche_type_map.get(archetype_id);
        }
        None
    }
}

#[cfg(test)]
mod tests {
    use crate::ecs::entity::{self, ArcheType, ComponentSet, EntityManager};
    use crate::ecs::component::Component;
    use vmacro::Component;
    use std::{
        alloc::Layout,
        any::{Any, TypeId},
        collections::HashSet,
        hash::Hash,
    };

    #[derive(Debug)]
    struct A {
        a: String,
    }
    impl Drop for A {
        fn drop(&mut self) {
            println!("drop A");
        }
    }
    #[derive(Debug)]
    struct B {
        b: i32,
    }
    impl Drop for B {
        fn drop(&mut self) {
            println!("drop B");
        }
    }
    #[derive(Debug)]
    struct C {
        c: f32,
    }
    impl Drop for C {
        fn drop(&mut self) {
            println!("drop C");
        }
    }
    #[test]
    fn test_create_entity() {
        let mut manager = EntityManager::new();
        let entity1 = manager.create_entity(archetype!(A, B));
        let entity2 = manager.create_entity(archetype!(A, B, C));
        assert_eq!(entity1, 0);
        assert_eq!(entity2, 1);
        assert_eq!(manager.has_component::<A>(&entity1), true);
        assert_eq!(manager.has_component::<B>(&entity1), true);
        assert_eq!(manager.has_component::<i32>(&entity1), false);
        manager.set_component::<A>(
            &entity1,
            A {
                a: String::from("aaa"),
            },
        );
        manager.set_component::<B>(&entity1, B { b: 12 });

        manager.set_component::<A>(
            &entity2,
            A {
                a: String::from("bbb"),
            },
        );
        // add component
        manager.add_component::<C>(&entity1);
        manager.set_component::<C>(&entity1, C { c: 5.0 });
        // remove component
        manager.remove_component::<C>(&entity1);
        assert_eq!(
            manager.archetype(&entity1).unwrap().archetype_id,
            archetype!(A, B).archetype_id
        );
        println!("component C={:?}", manager.get_component::<C>(&entity1));

        println!("component A={:?}", manager.get_component::<A>(&entity1));
        println!(
            "archetype ab={}, ba={}",
            archetype!(A, B).archetype_id,
            archetype!(B, A).archetype_id
        );
        println!(
            "archetype a={}, b={}",
            archetype!(A).archetype_id,
            archetype!(B).archetype_id
        );
    }
}
