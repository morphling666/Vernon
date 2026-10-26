#include "world/world.h"

#include <random>
#include <unordered_set>

namespace vernon::world {
namespace {

u64 splitmix64(u64 &state) {
    u64 z = (state += 0x9E3779B97F4A7C15ULL);
    z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ULL;
    z = (z ^ (z >> 27)) * 0x94D049BB133111EBULL;
    return z ^ (z >> 31);
}

bool hasPolicy(const TableBase &rows, RelationPolicy policy) {
    const Option<RelationPolicy> held = rows.policy();
    return held && *held == policy;
}

u64 entropySeed() {
    std::random_device device;
    return (static_cast<u64>(device()) << 32) | device();
}

} // namespace

World::World(WorldOptions options) : id_state_(options.seed ? *options.seed : entropySeed()) {}

Entity World::create() { return allocate(nextId()); }

Result<Entity, std::string> World::create(StableId id) {
    if (id == 0) {
        return Err(std::string("an entity's stable id must be nonzero"));
    }
    if (ids_.count(id) != 0) {
        return Err("stable id " + std::to_string(id) + " already names an entity");
    }
    return Ok(allocate(id));
}

Result<Unit, std::string> World::destroy(Entity entity) {
    if (!alive(entity)) {
        return Err(describe(entity) + " is not alive to destroy");
    }
    requireNotIterating("destroy");
    refreshDerivations();
    destroying_ = true;
    std::vector<Entity> doomed{entity};
    std::unordered_set<Entity> dooming{entity};
    for (usize at = 0; at < doomed.size(); ++at) {
        for (const TableBase *rows : order_) {
            if (!hasPolicy(*rows, RelationPolicy::Cascade)) {
                continue;
            }
            for (const Entity source : *rows->sourcesOf(doomed[at])) {
                if (dooming.insert(source).second) {
                    doomed.push_back(source);
                }
            }
        }
    }
    // Before anything is erased, so a detach reads the world as it was.
    for (const Entity target : doomed) {
        for (TableBase *rows : order_) {
            const Option<RelationPolicy> policy = rows->policy();
            if (!policy || *policy == RelationPolicy::Cascade) {
                continue;
            }
            // Copied: unlinking a source edits the list.
            const std::vector<Entity> sources = *rows->sourcesOf(target);
            for (const Entity source : sources) {
                if (dooming.count(source) != 0) {
                    continue;
                }
                if (*policy == RelationPolicy::Unlink) {
                    rows->erase(source, tick_);
                } else {
                    rows->detach(*this, source, tick_);
                }
            }
        }
    }
    // Sources before their targets, so every erased relation still finds its target's source list.
    for (auto at = doomed.rbegin(); at != doomed.rend(); ++at) {
        for (TableBase *rows : order_) {
            rows->erase(*at, tick_);
        }
        Slot &slot = slots_[at->index];
        ids_.erase(slot.id);
        slot.alive = false;
        slot.id = 0;
        // A slot whose generation would wrap is retired, so no stale entity can ever match a later one.
        if (slot.generation != npos) {
            ++slot.generation;
            slot.next_free = free_head_;
            free_head_ = at->index;
        }
    }
    destroying_ = false;
    return Ok(unit);
}

void World::refreshDerivations() const {
    for (const auto &derivation : derivations_) {
        refresh(*derivation);
    }
}

void World::refresh(DerivationBase &derivation) const {
    if (iterating_ != 0 || destroying_ || derivation.refreshing_ || !derivation.stale(*this, derivation.refreshed_)) {
        return;
    }
    // Derived components are a cache of their inputs, so refreshing them on a const read changes nothing a reader can
    // tell apart.
    World &self = const_cast<World &>(*this);
    derivation.refreshing_ = true;
    derivation.refresh(self);
    derivation.refreshing_ = false;
    // Advancing past the refresh tick makes every later change to an input newer than it.
    derivation.refreshed_ = self.tick_++;
}

Option<std::vector<std::string>> World::derivationInputs(std::string_view type) const {
    for (const auto &derivation : derivations_) {
        const std::vector<std::string> outputs = derivation->outputs();
        if (std::find(outputs.begin(), outputs.end(), type) != outputs.end()) {
            return derivation->inputs();
        }
    }
    return none;
}

bool World::alive(Entity entity) const {
    return entity.valid() && entity.index < slots_.size() && slots_[entity.index].alive &&
           slots_[entity.index].generation == entity.generation;
}

Option<StableId> World::id(Entity entity) const {
    if (!alive(entity)) {
        return none;
    }
    return slots_[entity.index].id;
}

Result<Unit, std::string> World::setId(Entity entity, StableId id) {
    if (!alive(entity)) {
        return Err(describe(entity) + " is not alive to take an id");
    }
    if (id == 0) {
        return Err(std::string("an entity's stable id must be nonzero"));
    }
    Slot &slot = slots_[entity.index];
    if (slot.id == id) {
        return Ok(unit);
    }
    if (ids_.count(id) != 0) {
        return Err("stable id " + std::to_string(id) + " already names an entity");
    }
    ids_.erase(slot.id);
    ids_.emplace(id, entity.index);
    slot.id = id;
    return Ok(unit);
}

Option<Entity> World::find(StableId id) const {
    const auto found = ids_.find(id);
    if (found == ids_.end()) {
        return none;
    }
    return Entity{found->second, slots_[found->second].generation};
}

std::vector<Entity> World::entities() const {
    std::vector<Entity> living;
    living.reserve(ids_.size());
    for (u32 index = 0; index < slots_.size(); ++index) {
        if (slots_[index].alive) {
            living.push_back(Entity{index, slots_[index].generation});
        }
    }
    return living;
}

void World::defer(std::function<void(World &)> action) {
    if (iterating_ == 0) {
        action(*this);
        return;
    }
    deferred_.push_back(std::move(action));
}

void World::requireNotIterating(const char *operation) const {
    if (iterating_ != 0) {
        VERNON_PANIC("{} while iterating the world moves table rows; defer it", operation);
    }
}

void World::runDeferred() {
    // An action iterating the world ends an outermost iteration of its own, which must not rerun the queue.
    if (running_deferred_) {
        return;
    }
    running_deferred_ = true;
    for (usize at = 0; at < deferred_.size(); ++at) {
        const std::function<void(World &)> action = std::move(deferred_[at]);
        action(*this);
    }
    deferred_.clear();
    running_deferred_ = false;
}

StableId World::nextId() {
    for (;;) {
        const StableId id = splitmix64(id_state_);
        if (id != 0 && ids_.count(id) == 0) {
            return id;
        }
    }
}

Entity World::allocate(StableId id) {
    u32 index = free_head_;
    if (index != npos) {
        free_head_ = slots_[index].next_free;
    } else {
        if (slots_.size() >= npos) {
            VERNON_PANIC("the world's entity space is exhausted");
        }
        index = static_cast<u32>(slots_.size());
        slots_.emplace_back();
    }
    Slot &slot = slots_[index];
    slot.alive = true;
    slot.id = id;
    slot.next_free = npos;
    ids_.emplace(id, index);
    return Entity{index, slot.generation};
}

Result<Unit, std::string> World::validate() const {
    usize free_count = 0;
    for (u32 index = free_head_; index != npos; index = slots_[index].next_free) {
        if (index >= slots_.size() || ++free_count > slots_.size()) {
            return Err(std::string("world free list is corrupt"));
        }
        if (slots_[index].alive) {
            return Err("world free list holds living entity " + std::to_string(index));
        }
    }
    usize living = 0;
    usize retired = 0;
    for (usize index = 0; index < slots_.size(); ++index) {
        const Slot &slot = slots_[index];
        if (slot.generation == 0) {
            return Err("entity slot " + std::to_string(index) + " has generation 0");
        }
        if (!slot.alive) {
            retired += slot.generation == npos ? 1U : 0U;
            continue;
        }
        ++living;
        const auto found = ids_.find(slot.id);
        if (slot.id == 0 || found == ids_.end() || found->second != index) {
            return Err("entity slot " + std::to_string(index) + " does not round-trip through its stable id");
        }
    }
    if (living != ids_.size() || living + free_count + retired != slots_.size()) {
        return Err(std::string("world entity accounting is inconsistent"));
    }
    if (iterating_ == 0 && !deferred_.empty()) {
        return Err(std::string("world holds deferred actions outside an iteration"));
    }
    for (const TableBase *rows : order_) {
        auto valid = rows->validate(*this, tick_);
        if (!valid) {
            return valid;
        }
    }
    for (const auto &[name, queue] : event_queues_) {
        auto valid = queue->validate(name);
        if (!valid) {
            return valid;
        }
    }
    return Ok(unit);
}

} // namespace vernon::world
