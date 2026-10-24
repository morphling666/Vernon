#ifndef VERNON_WORLD_TESTS_WORLD_OPS_H
#define VERNON_WORLD_TESTS_WORLD_OPS_H

#include "world/derivation.h"
#include "world/trait.h"
#include "world/world.h"

#include <algorithm>
#include <iterator>
#include <map>
#include <set>
#include <string>
#include <tuple>
#include <vector>

namespace vernon::world::testing {

struct Health {
    i32 points{};
};

/// A relation whose sources survive their target losing it.
struct Watches {
    static constexpr RelationPolicy policy = RelationPolicy::Unlink;
    static constexpr bool acyclic = false;

    Entity watched;

    Entity target() const { return watched; }
};

/// A relation whose sources keep it unlinked, remembering their leader's health, when their leader is destroyed.
struct Follows {
    static constexpr RelationPolicy policy = RelationPolicy::Detach;
    static constexpr bool acyclic = false;

    Entity leader;
    i32 last_seen{};

    Entity target() const { return leader; }
    void detach(const World &world, Entity) {
        const auto health = world.get<Health>(leader);
        last_seen = health ? health->get().points : -1;
        leader = Entity{};
    }
};

struct Parent {
    static constexpr RelationPolicy policy = RelationPolicy::Cascade;
    static constexpr bool acyclic = true;

    Entity parent;

    Entity target() const { return parent; }
};

/// The entities whose health is at least 128.
class Healthy : public Trait<Healthy, Reads<Health>> {
public:
    using Trait::Trait;

    static Result<Unit, std::string> accepts(const Access &access) {
        if (access.get<Health>().points < 128) {
            return Err(std::string("is weak"));
        }
        return Ok(unit);
    }
};

/// A copy of each entity's health, derived by `Mirroring`.
struct Mirrored {
    static constexpr bool derived = true;
    i32 points{};
};

class Mirroring : public Derivation<Mirroring, Reads<Health>, Writes<Mirrored>> {
public:
    explicit Mirroring(World &world) : health_(world.cursor<Health>()) {}

    void update(Context &context) {
        const Changes changes = context.changes(health_);
        for (const Entity entity : changes.removed) {
            if (context.alive(entity) && !context.has<Health>(entity)) {
                context.remove<Mirrored>(entity).expect("a derivation writes the outputs of living entities");
            }
        }
        for (const auto *list : {&changes.added, &changes.changed}) {
            for (const Entity entity : *list) {
                context.set(entity, Mirrored{context.get<Health>(entity)->get().points})
                    .expect("a derivation writes the outputs of living entities");
            }
        }
    }

private:
    ChangeCursor<Health> health_;
};

class ByteReader {
public:
    ByteReader(const u8 *data, usize size) : data_(data), size_(size) {}

    bool empty() const { return position_ >= size_; }
    u8 byte() { return empty() ? 0 : data_[position_++]; }

private:
    const u8 *data_;
    usize size_;
    usize position_{};
};

/// Replays a byte stream as world operations against a model of every entity's components, and of the `Health` changes
/// a cursor must report: destroying cascades down `Parent`, unlinks `Watches` and detaches `Follows`, relations reject
/// dead targets and `Parent` cycles, a read reports what was added, written and removed since the previous one, and
/// the `Healthy` members and the `Mirrored` derived components stay current with no call to keep them so.
class WorldOpRunner {
public:
    WorldOpRunner() { world_.addDerivation<Mirroring>(); }

    Result<Unit, std::string> run(const u8 *data, usize size) {
        ByteReader reader(data, size);
        while (!reader.empty()) {
            auto step = apply(reader);
            if (!step) {
                return step;
            }
            auto checked = check();
            if (!checked) {
                return checked;
            }
        }
        return Ok(unit);
    }

private:
    enum class Op : u8 {
        Create,
        Destroy,
        Emplace,
        Set,
        Write,
        Remove,
        Link,
        Unlink,
        Watch,
        Follow,
        Read,
        DeferDestroy,
        Count
    };

    struct Model {
        Option<i32> health;
        Entity parent;
        Entity watched;
        Option<Follows> follows;
    };

    static constexpr usize max_entities = 48;

    static Result<Unit, std::string> fail(const std::string &message) { return Err("world oracle: " + message); }

    Entity pick(ByteReader &reader) const {
        if (model_.empty()) {
            return Entity{};
        }
        auto at = model_.begin();
        std::advance(at, reader.byte() % model_.size());
        return at->first;
    }

    static bool before(Entity left, Entity right) {
        return left.index != right.index ? left.index < right.index : left.generation < right.generation;
    }
    using EntitySet = std::set<Entity, decltype(&before)>;

    Result<Unit, std::string> apply(ByteReader &reader) {
        const auto op = static_cast<Op>(reader.byte() % static_cast<u8>(Op::Count));
        const Entity entity = pick(reader);
        const auto value = static_cast<i32>(reader.byte());
        switch (op) {
        case Op::Create:
            if (model_.size() < max_entities) {
                model_[world_.create()] = Model{};
            }
            return Ok(unit);
        case Op::Destroy:
            return destroy(entity);
        case Op::Emplace:
            return emplace(entity, value);
        case Op::Set:
            if (!entity.valid()) {
                return Ok(unit);
            }
            if (!model_[entity].health) {
                return emplace(entity, value);
            }
            model_[entity].health = value;
            written_.insert(entity);
            return expectOk(world_.set(entity, Health{value}), "set");
        case Op::Write: {
            auto health = world_.write<Health>(entity);
            if (health.has_value() != (entity.valid() && model_[entity].health.has_value())) {
                return fail("write finds health exactly when the model has it");
            }
            if (health) {
                health->get().points = value;
                model_[entity].health = value;
                written_.insert(entity);
            }
            return Ok(unit);
        }
        case Op::Remove:
            if (entity.valid() && model_[entity].health) {
                model_[entity].health.reset();
                removed_.insert(entity);
                added_.erase(entity);
                written_.erase(entity);
            }
            return entity.valid() ? expectOk(world_.remove<Health>(entity), "remove") : Ok(unit);
        case Op::Link:
            return link(entity, pick(reader));
        case Op::Unlink:
            if (entity.valid()) {
                model_[entity].parent = Entity{};
                return expectOk(world_.remove<Parent>(entity), "unlink");
            }
            return Ok(unit);
        case Op::Watch: {
            const Entity target = pick(reader);
            if (!entity.valid()) {
                return Ok(unit);
            }
            model_[entity].watched = target;
            return expectOk(world_.set(entity, Watches{target}), "watch");
        }
        case Op::Follow: {
            const Entity leader = pick(reader);
            if (!entity.valid()) {
                return Ok(unit);
            }
            model_[entity].follows = Follows{leader, value};
            return expectOk(world_.set(entity, Follows{leader, value}), "follow");
        }
        case Op::Read:
            return read();
        case Op::DeferDestroy: {
            if (!entity.valid() || !model_[entity].health) {
                return Ok(unit);
            }
            std::vector<Entity> doomed;
            world_.each<Health>([&](Entity visited, const Health &) {
                if (visited == entity) {
                    world_.defer([&doomed, visited](World &world) {
                        world.destroy(visited).expect("a deferred destroy finds its entity alive");
                        doomed.push_back(visited);
                    });
                }
            });
            if (doomed != std::vector<Entity>{entity}) {
                return fail("a destroy deferred during each runs once when it ends");
            }
            forget(entity);
            return Ok(unit);
        }
        case Op::Count:
            break;
        }
        return Ok(unit);
    }

    static Result<Unit, std::string> expectOk(Result<Unit, std::string> result, const char *operation) {
        return result ? Ok(unit) : fail(std::string(operation) + " failed: " + result.unwrap_err());
    }

    Result<Unit, std::string> emplace(Entity entity, i32 value) {
        if (!entity.valid()) {
            return Ok(unit);
        }
        const bool had = model_[entity].health.has_value();
        auto emplaced = world_.emplace(entity, Health{value});
        if (emplaced.is_ok() == had) {
            return fail("emplace succeeds exactly when the entity lacks health");
        }
        if (!had) {
            model_[entity].health = value;
            added_.insert(entity);
        }
        return Ok(unit);
    }

    Result<Unit, std::string> link(Entity child, Entity parent) {
        if (!child.valid()) {
            return Ok(unit);
        }
        bool cycle = false;
        for (Entity at = parent; at.valid() && !cycle; at = model_[at].parent) {
            cycle = at == child;
        }
        auto linked = world_.set(child, Parent{parent});
        if (linked.is_ok() == cycle) {
            return fail("linking succeeds exactly when it closes no cycle");
        }
        if (!cycle) {
            model_[child].parent = parent;
        }
        return Ok(unit);
    }

    Result<Unit, std::string> destroy(Entity entity) {
        if (!entity.valid()) {
            return Ok(unit);
        }
        auto destroyed = world_.destroy(entity);
        if (!destroyed) {
            return fail("destroying a living entity failed: " + destroyed.unwrap_err());
        }
        if (world_.destroy(entity)) {
            return fail("a destroyed entity is destroyed again");
        }
        forget(entity);
        return Ok(unit);
    }

    /// Drops `entity` and its descendants from the model, the watches on any of them, and detaches their followers.
    void forget(Entity entity) {
        std::vector<Entity> doomed{entity};
        for (usize at = 0; at < doomed.size(); ++at) {
            for (const auto &[candidate, model] : model_) {
                if (model.parent == doomed[at]) {
                    doomed.push_back(candidate);
                }
            }
        }
        for (auto &[candidate, model] : model_) {
            const bool doomed_leader = model.follows && model.follows->leader.valid() &&
                                       std::find(doomed.begin(), doomed.end(), model.follows->leader) != doomed.end();
            if (doomed_leader && std::find(doomed.begin(), doomed.end(), candidate) == doomed.end()) {
                model.follows->last_seen = model_.at(model.follows->leader).health.value_or(-1);
                model.follows->leader = Entity{};
            }
        }
        for (const Entity gone : doomed) {
            if (model_[gone].health) {
                removed_.insert(gone);
            }
            added_.erase(gone);
            written_.erase(gone);
            model_.erase(gone);
        }
        for (auto &[candidate, model] : model_) {
            if (std::find(doomed.begin(), doomed.end(), model.watched) != doomed.end()) {
                model.watched = Entity{};
            }
        }
    }

    Result<Unit, std::string> read() {
        const Changes changes = world_.changes(cursor_);
        EntitySet written(before);
        for (const Entity entity : written_) {
            if (added_.count(entity) == 0) {
                written.insert(entity);
            }
        }
        const auto same = [](const std::vector<Entity> &reported, const EntitySet &expected) {
            return EntitySet(reported.begin(), reported.end(), before) == expected &&
                   reported.size() == expected.size();
        };
        for (const auto &[name, reported, expected] :
             {std::tuple{"added", &changes.added, &added_}, std::tuple{"changed", &changes.changed, &written},
              std::tuple{"removed", &changes.removed, &removed_}}) {
            if (!same(*reported, *expected)) {
                return fail(std::string("a cursor read reports ") + std::to_string(reported->size()) + " " + name +
                            " rows where the model has " + std::to_string(expected->size()));
            }
        }
        added_.clear();
        written_.clear();
        removed_.clear();
        return Ok(unit);
    }

    Result<Unit, std::string> check() {
        auto valid = world_.validate();
        if (!valid) {
            return fail(valid.unwrap_err());
        }
        if (world_.size() != model_.size()) {
            return fail("the world holds " + std::to_string(world_.size()) + " entities, the model " +
                        std::to_string(model_.size()));
        }
        for (const auto &[entity, model] : model_) {
            const auto health = world_.get<Health>(entity);
            if (!world_.alive(entity) || health.has_value() != model.health.has_value() ||
                (health && health->get().points != *model.health)) {
                return fail(describe(entity) + " disagrees with the model's health");
            }
            const auto mirrored = world_.get<Mirrored>(entity);
            if (mirrored.has_value() != model.health.has_value() ||
                (mirrored && mirrored->get().points != *model.health)) {
                return fail(describe(entity) + "'s mirrored health is stale");
            }
            const auto parent = world_.get<Parent>(entity);
            const auto watched = world_.get<Watches>(entity);
            if ((parent ? parent->get().parent : Entity{}) != model.parent ||
                (watched ? watched->get().watched : Entity{}) != model.watched) {
                return fail(describe(entity) + " disagrees with the model's relations");
            }
            const auto follows = world_.get<Follows>(entity);
            if (follows.has_value() != model.follows.has_value() ||
                (follows && (follows->get().leader != model.follows->leader ||
                             follows->get().last_seen != model.follows->last_seen))) {
                return fail(describe(entity) + " disagrees with the model's follows");
            }
            EntitySet children(before);
            for (const auto &[candidate, other] : model_) {
                if (other.parent == entity) {
                    children.insert(candidate);
                }
            }
            const std::vector<Entity> &sources = world_.sources<Parent>(entity);
            if (EntitySet(sources.begin(), sources.end(), before) != children || sources.size() != children.size()) {
                return fail(describe(entity) + " lists children the model does not");
            }
        }
        return checkHealthy();
    }

    Result<Unit, std::string> checkHealthy() {
        EntitySet expected(before);
        for (const auto &[entity, model] : model_) {
            if (model.health && *model.health >= 128) {
                expected.insert(entity);
            }
        }
        std::vector<Entity> members;
        Healthy::each(world_, [&](const Healthy &healthy) { members.push_back(healthy.entity()); });
        if (EntitySet(members.begin(), members.end(), before) != expected || members.size() != expected.size()) {
            return fail("Healthy has " + std::to_string(members.size()) + " members where the model has " +
                        std::to_string(expected.size()));
        }
        const TraitChanges changes = world_.changes(healthy_cursor_);
        EntitySet entered(before);
        EntitySet left(before);
        std::set_difference(expected.begin(), expected.end(), healthy_.begin(), healthy_.end(),
                            std::inserter(entered, entered.end()), before);
        std::set_difference(healthy_.begin(), healthy_.end(), expected.begin(), expected.end(),
                            std::inserter(left, left.end()), before);
        if (EntitySet(changes.entered.begin(), changes.entered.end(), before) != entered ||
            EntitySet(changes.left.begin(), changes.left.end(), before) != left ||
            changes.entered.size() != entered.size() || changes.left.size() != left.size()) {
            return fail("a Healthy cursor reports entering and leaving the model does not");
        }
        healthy_ = std::move(expected);
        return Ok(unit);
    }

    World world_{WorldOptions{1}};
    ChangeCursor<Health> cursor_{world_.cursor<Health>()};
    TraitCursor<Healthy> healthy_cursor_{Healthy::cursor(world_)};
    // The Healthy members at the last check.
    EntitySet healthy_{before};
    std::map<Entity, Model, decltype(&before)> model_{before};
    // The Health changes since the last read: emplaced and still present, written, and removed.
    EntitySet added_{before};
    EntitySet written_{before};
    EntitySet removed_{before};
};

} // namespace vernon::world::testing

#endif
