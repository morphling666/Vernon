pub trait Skill {
    fn level_up(&mut self);
}

pub struct AttackEnhance {
    enhance: u32,
    level: u32,
}

impl Skill for AttackEnhance {
    fn level_up(&mut self) {
        self.enhance *= 2;
        self.level += 1
    }
}
