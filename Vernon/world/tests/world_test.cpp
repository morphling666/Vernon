#include "world/derivation.h"
#include "world/owned_by.h"
#include "world/trait.h"
#include "world/world.h"

#include <gtest/gtest.h>

#include <algorithm>
#include <string>
#include <vector>

namespace vernon::world {
namespace {

struct Health {
    i32 points{};
};

struct Name {
    std::string text;
};

/// A relation whose sources survive their target losing it.
struct Watches {
    static constexpr RelationPolicy policy = RelationPolicy::Unlink;
    static constexpr bool acyclic = false;

    Entity watched;

    Entity target() const { return watched; }
};

/// A relation whose sources stay and remember their leader's health when it is destroyed.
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

void expectValid(const World &world) {
    auto valid = world.validate();
    EXPECT_TRUE(valid) << valid.unwrap_err();
}

std::vector<Entity> sorted(std::vector<Entity> entities) {
    std::sort(entities.begin(), entities.end(), [](Entity left, Entity right) { return left.index < right.index; });
    return entities;
}

TEST(WorldTest, DestroyedEntitiesStayDeadWhenTheirSlotIsReused) {
    World world({7});
    const Entity first = world.create();
    const StableId first_id = *world.id(first);
    ASSERT_TRUE(world.destroy(first));
    const Entity second = world.create();
    EXPECT_EQ(second.index, first.index);
    EXPECT_FALSE(world.alive(first));
    EXPECT_TRUE(world.alive(second));
    EXPECT_FALSE(world.id(first));
    EXPECT_FALSE(world.find(first_id));
    EXPECT_EQ(*world.find(*world.id(second)), second);
    EXPECT_FALSE(world.destroy(first));
    EXPECT_FALSE(world.alive(Entity{}));
    expectValid(world);
}

TEST(WorldTest, StableIdsFollowTheSeedAndLoadedIdsAreKept) {
    World left({42});
    World right({42});
    EXPECT_EQ(*left.id(left.create()), *right.id(right.create()));

    auto loaded = left.create(1234);
    ASSERT_TRUE(loaded) << loaded.unwrap_err();
    EXPECT_EQ(*left.find(1234), loaded.unwrap());
    EXPECT_FALSE(left.create(1234));
    EXPECT_FALSE(left.create(0));
    expectValid(left);
}

TEST(WorldTest, AnEntityTakesAnUnusedIdInPlaceOfItsOwn) {
    World world({7});
    const Entity first = world.create();
    const Entity second = world.create();
    const StableId drawn = *world.id(first);
    ASSERT_TRUE(world.setId(first, 99));
    EXPECT_EQ(*world.id(first), 99U);
    EXPECT_EQ(*world.find(99), first);
    EXPECT_FALSE(world.find(drawn));
    EXPECT_TRUE(world.setId(first, 99));
    EXPECT_FALSE(world.setId(second, 99));
    EXPECT_FALSE(world.setId(second, 0));
    ASSERT_TRUE(world.destroy(second));
    EXPECT_FALSE(world.setId(second, 100));
    expectValid(world);
}

TEST(WorldTest, ComponentsAreTypedValuesOfLivingEntities) {
    World world({1});
    const Entity entity = world.create();
    ASSERT_TRUE(world.emplace(entity, Health{10}));
    EXPECT_FALSE(world.emplace(entity, Health{20}));
    EXPECT_EQ(world.get<Health>(entity)->get().points, 10);
    EXPECT_FALSE(world.get<Name>(entity));

    world.write<Health>(entity)->get().points = 5;
    ASSERT_TRUE(world.set(entity, Name{"cubit"}));
    EXPECT_EQ(world.get<Health>(entity)->get().points, 5);
    EXPECT_EQ(world.get<Name>(entity)->get().text, "cubit");
    expectValid(world);

    ASSERT_TRUE(world.remove<Health>(entity));
    EXPECT_FALSE(world.has<Health>(entity));
    ASSERT_TRUE(world.destroy(entity));
    EXPECT_FALSE(world.emplace(entity, Health{1}));
    EXPECT_FALSE(world.set(entity, Health{1}));
    EXPECT_FALSE(world.remove<Health>(entity));
    expectValid(world);
}

TEST(WorldTest, EachVisitsEntitiesHavingEveryListedType) {
    World world({1});
    std::vector<Entity> both;
    for (i32 at = 0; at < 6; ++at) {
        const Entity entity = world.create();
        ASSERT_TRUE(world.emplace(entity, Health{at}));
        if (at % 2 == 0) {
            ASSERT_TRUE(world.emplace(entity, Name{std::to_string(at)}));
            both.push_back(entity);
        }
    }
    std::vector<Entity> visited;
    world.each<Health, Name>([&](Entity entity, const Health &health, const Name &name) {
        EXPECT_EQ(std::to_string(health.points), name.text);
        visited.push_back(entity);
    });
    EXPECT_EQ(sorted(visited), sorted(both));
}

TEST(WorldTest, ChangeCursorsReportAddsWritesAndRemovesSinceTheirLastRead) {
    World world({1});
    const Entity kept = world.create();
    const Entity dropped = world.create();
    ASSERT_TRUE(world.emplace(kept, Health{1}));
    ASSERT_TRUE(world.emplace(dropped, Health{2}));
    ChangeCursor<Health> cursor = world.cursor<Health>();

    Changes changes = world.changes(cursor);
    EXPECT_EQ(sorted(changes.added), sorted({kept, dropped}));
    EXPECT_TRUE(changes.changed.empty());

    changes = world.changes(cursor);
    EXPECT_TRUE(changes.added.empty() && changes.changed.empty() && changes.removed.empty());

    world.write<Health>(kept)->get().points = 3;
    ASSERT_TRUE(world.destroy(dropped));
    expectValid(world);
    changes = world.changes(cursor);
    EXPECT_EQ(changes.changed, std::vector<Entity>{kept});
    EXPECT_EQ(changes.removed, std::vector<Entity>{dropped});
    EXPECT_TRUE(changes.added.empty());

    // Reading is a fence: a write right after a read shows in the next one.
    (void)world.get<Health>(kept);
    EXPECT_TRUE(world.changes(cursor).changed.empty());
    ASSERT_TRUE(world.set(kept, Health{4}));
    EXPECT_EQ(world.changes(cursor).changed, std::vector<Entity>{kept});

    ASSERT_TRUE(world.remove<Health>(kept));
    ASSERT_TRUE(world.emplace(kept, Health{5}));
    changes = world.changes(cursor);
    EXPECT_EQ(changes.removed, std::vector<Entity>{kept});
    EXPECT_EQ(changes.added, std::vector<Entity>{kept});
    expectValid(world);
}

TEST(WorldTest, EachCursorReadsAtItsOwnPaceAndClosedCursorsKeepNoLog) {
    World world({1});
    const Entity first = world.create();
    const Entity second = world.create();
    ASSERT_TRUE(world.emplace(first, Health{1}));
    ASSERT_TRUE(world.emplace(second, Health{2}));
    ChangeCursor<Health> fast = world.cursor<Health>();
    (void)world.changes(fast);
    {
        ChangeCursor<Health> slow = world.cursor<Health>();
        (void)world.changes(slow);
        ASSERT_TRUE(world.remove<Health>(first));
        EXPECT_EQ(world.changes(fast).removed, std::vector<Entity>{first});
        ASSERT_TRUE(world.remove<Health>(second));
        EXPECT_EQ(world.changes(fast).removed, std::vector<Entity>{second});
        EXPECT_EQ(sorted(world.changes(slow).removed), sorted({first, second}));
        expectValid(world);
    }
    ChangeCursor<Health> moved = std::move(fast);
    EXPECT_TRUE(world.changes(moved).removed.empty());
    expectValid(world);
}

TEST(WorldTest, DestroyingAnOwnerDestroysItsPartsAndUnlinksWatchers) {
    World world({1});
    const Entity root = world.create();
    const Entity part = world.create();
    const Entity subpart = world.create();
    const Entity watcher = world.create();
    ASSERT_TRUE(world.emplace(part, OwnedBy{root}));
    ASSERT_TRUE(world.emplace(subpart, OwnedBy{part}));
    ASSERT_TRUE(world.emplace(watcher, Watches{subpart}));
    ASSERT_TRUE(world.emplace(watcher, Health{1}));
    EXPECT_EQ(world.sources<OwnedBy>(root), std::vector<Entity>{part});
    expectValid(world);

    ASSERT_TRUE(world.destroy(root));
    EXPECT_FALSE(world.alive(part));
    EXPECT_FALSE(world.alive(subpart));
    EXPECT_TRUE(world.alive(watcher));
    EXPECT_FALSE(world.has<Watches>(watcher));
    EXPECT_TRUE(world.has<Health>(watcher));
    EXPECT_TRUE(world.sources<OwnedBy>(root).empty());
    expectValid(world);
}

TEST(WorldTest, DetachedRelationsStayUnlinkedAndReadTheWorldBeforeTheDestroy) {
    World world({1});
    const Entity leader = world.create();
    const Entity follower = world.create();
    const Entity doomed_follower = world.create();
    ASSERT_TRUE(world.emplace(leader, Health{7}));
    ASSERT_TRUE(world.emplace(follower, Follows{leader}));
    ASSERT_TRUE(world.emplace(doomed_follower, Follows{leader}));
    ASSERT_TRUE(world.emplace(doomed_follower, OwnedBy{leader}));
    ChangeCursor<Follows> cursor = world.cursor<Follows>();
    (void)world.changes(cursor);

    ASSERT_TRUE(world.destroy(leader));
    EXPECT_FALSE(world.alive(doomed_follower));
    const Follows &kept = world.get<Follows>(follower)->get();
    EXPECT_FALSE(kept.leader.valid());
    EXPECT_EQ(kept.last_seen, 7);
    EXPECT_EQ(world.changes(cursor).changed, std::vector<Entity>{follower});
    expectValid(world);
}

TEST(WorldTest, UnlinkedRelationsAreInNoSourceList) {
    World world({1});
    const Entity leader = world.create();
    const Entity follower = world.create();
    ASSERT_TRUE(world.emplace(follower, Follows{}));
    expectValid(world);

    ASSERT_TRUE(world.set(follower, Follows{leader}));
    EXPECT_EQ(world.sources<Follows>(leader), std::vector<Entity>{follower});
    ASSERT_TRUE(world.set(follower, Follows{}));
    EXPECT_TRUE(world.sources<Follows>(leader).empty());
    expectValid(world);
    ASSERT_TRUE(world.destroy(leader));
    EXPECT_EQ(world.get<Follows>(follower)->get().last_seen, 0);
}

TEST(WorldTest, RelationsRejectDeadTargetsAndCycles) {
    World world({1});
    const Entity owner = world.create();
    const Entity part = world.create();
    const Entity dead = world.create();
    ASSERT_TRUE(world.destroy(dead));
    EXPECT_FALSE(world.emplace(part, OwnedBy{dead}));
    ASSERT_TRUE(world.emplace(part, OwnedBy{owner}));
    EXPECT_FALSE(world.emplace(owner, OwnedBy{part}));
    EXPECT_FALSE(world.emplace(owner, OwnedBy{owner}));
    ASSERT_TRUE(world.emplace(owner, Watches{owner}));
    expectValid(world);

    const Entity other = world.create();
    ASSERT_TRUE(world.set(part, OwnedBy{other}));
    EXPECT_TRUE(world.sources<OwnedBy>(owner).empty());
    EXPECT_EQ(world.sources<OwnedBy>(other), std::vector<Entity>{part});
    expectValid(world);
}

TEST(WorldTest, StructuralChangesWhileIteratingWaitForTheIterationToEnd) {
    World world({1});
    for (i32 at = 0; at < 3; ++at) {
        ASSERT_TRUE(world.emplace(world.create(), Health{at}));
    }
    usize visited = 0;
    world.each<Health>([&](Entity entity, const Health &) {
        ++visited;
        world.defer([entity](World &later) { ASSERT_TRUE(later.destroy(entity)); });
        EXPECT_EQ(world.size(), 3U);
    });
    EXPECT_EQ(visited, 3U);
    EXPECT_EQ(world.size(), 0U);
    expectValid(world);
}

TEST(WorldDeathTest, EmplacingWhileIteratingPanics) {
    World world({1});
    ASSERT_TRUE(world.emplace(world.create(), Health{1}));
    EXPECT_DEATH(world.each<Health>([&](Entity, const Health &) { (void)world.emplace(world.create(), Health{2}); }),
                 "defer it");
}

class Creature : public Trait<Creature, Reads<Health, const Name>> {
public:
    using Trait::Trait;

    static Creature spawn(World &world, std::string name, i32 points) {
        const Entity entity = world.create();
        world.emplace(entity, Health{points}).expect("a new entity takes health");
        world.emplace(entity, Name{std::move(name)}).expect("a new entity takes a name");
        return cast(world, entity).expect("a new creature is one");
    }

    void hurt(i32 damage) { write<Health>().points -= damage; }
    bool dead() const { return get<Health>().points <= 0; }
    const std::string &name() const { return get<Name>().text; }
};

/// A creature below its full health of 10, decided at run time.
class Wounded : public Trait<Wounded, Reads<>, Creature> {
public:
    using Trait::Trait;

    static Result<Unit, std::string> accepts(const Access &access) {
        if (access.get<Health>().points >= 10) {
            return Err(std::string("is unhurt"));
        }
        return Ok(unit);
    }

    i32 missing() const { return 10 - get<Health>().points; }
};

struct Tag {};

/// A wounded creature that is also tagged, taking the wounded test from its base.
class TaggedPatient : public Trait<TaggedPatient, Reads<const Tag>, Wounded> {
public:
    using Trait::Trait;
};

static_assert(Creature::byPresence(), "a trait without accepts is decided by presence");
static_assert(!Wounded::byPresence(), "a trait with accepts reads values");
static_assert(!TaggedPatient::byPresence(), "a trait refining one with accepts reads values");

struct A {
    i32 value{};
};
struct B {};
struct C {};
struct D {};
struct E {};

/// An entity with A, B and C, and A's value 1, with or without D, but never with E.
class Gadget : public Trait<Gadget, Reads<A, B, C, Optional<D>, Optional<E>>> {
public:
    using Trait::Trait;

    static Result<Unit, std::string> accepts(const Access &access) {
        if (access.has<E>()) {
            return Err(std::string("has an E"));
        }
        if (access.get<A>().value != 1) {
            return Err(std::string("has an A other than 1"));
        }
        return Ok(unit);
    }

    bool extended() const { return has<D>(); }
    void bump() const { ++write<A>().value; }
};

class TraitTest : public ::testing::Test {
protected:
    Entity make(i32 value, bool d, bool e) {
        const Entity entity = world_.create();
        world_.emplace(entity, A{value}).expect("a new entity takes an A");
        world_.emplace(entity, B{}).expect("a new entity takes a B");
        world_.emplace(entity, C{}).expect("a new entity takes a C");
        if (d) {
            world_.emplace(entity, D{}).expect("a new entity takes a D");
        }
        if (e) {
            world_.emplace(entity, E{}).expect("a new entity takes an E");
        }
        return entity;
    }

    std::vector<Entity> gadgets() {
        std::vector<Entity> members;
        Gadget::each(world_, [&](const Gadget &gadget) { members.push_back(gadget.entity()); });
        return sorted(members);
    }

    World world_{WorldOptions{1}};
};

TEST_F(TraitTest, TraitsAcceptEntitiesByAnyRunTimeRule) {
    const Entity plain = make(1, false, false);
    const Entity extended = make(1, true, false);
    const Entity with_e = make(1, false, true);
    const Entity other_value = make(2, true, false);

    EXPECT_FALSE(Gadget::cast(world_, plain).unwrap().extended());
    Gadget gadget = Gadget::cast(world_, extended).unwrap();
    EXPECT_TRUE(gadget.extended());
    EXPECT_EQ(Gadget::cast(world_, with_e).unwrap_err(), describe(with_e) + " has an E");
    EXPECT_EQ(Gadget::cast(world_, other_value).unwrap_err(), describe(other_value) + " has an A other than 1");
    const Entity bare = world_.create();
    EXPECT_EQ(Gadget::cast(world_, bare).unwrap_err(), describe(bare) + " has no " + typeName<A>());

    gadget.bump();
    EXPECT_EQ(gadget.get<A>().value, 2);
    EXPECT_FALSE(Gadget::cast(world_, extended));
}

TEST_F(TraitTest, MembersFollowChangesToTheComponentsATraitReads) {
    const Entity plain = make(1, false, false);
    const Entity extended = make(1, true, false);
    const Entity with_e = make(1, false, true);
    TraitCursor<Gadget> cursor = Gadget::cursor(world_);
    EXPECT_EQ(sorted(world_.changes(cursor).entered), sorted({plain, extended}));
    EXPECT_EQ(gadgets(), sorted({plain, extended}));

    ASSERT_TRUE(world_.remove<E>(with_e));
    ASSERT_TRUE(world_.emplace(plain, E{}));
    world_.write<A>(extended)->get().value = 2;
    EXPECT_EQ(gadgets(), std::vector<Entity>{with_e});
    TraitChanges changes = world_.changes(cursor);
    EXPECT_EQ(changes.entered, std::vector<Entity>{with_e});
    EXPECT_EQ(sorted(changes.left), sorted({plain, extended}));

    ASSERT_TRUE(world_.destroy(with_e));
    changes = world_.changes(cursor);
    EXPECT_TRUE(changes.entered.empty());
    EXPECT_EQ(changes.left, std::vector<Entity>{with_e});
    EXPECT_TRUE(gadgets().empty());
}

/// An entity with a B, a C or both.
class Part : public Trait<Part, Reads<AnyOf<B, C>>> {
public:
    using Trait::Trait;
};

TEST_F(TraitTest, AnyOfNeedsOneOfItsComponents) {
    const Entity b = world_.create();
    ASSERT_TRUE(world_.emplace(b, B{}));
    const Entity both = make(1, false, false);
    const Entity bare = world_.create();
    ASSERT_TRUE(world_.emplace(bare, A{}));
    EXPECT_TRUE(Part::cast(world_, b));
    EXPECT_TRUE(Part::cast(world_, both));
    EXPECT_EQ(Part::cast(world_, bare).unwrap_err(),
              describe(bare) + " has none of " + typeName<B>() + ", " + typeName<C>());

    std::vector<Entity> parts;
    Part::each(world_, [&](const Part &part) { parts.push_back(part.entity()); });
    EXPECT_EQ(sorted(parts), sorted({b, both}));
    ASSERT_TRUE(world_.remove<B>(both));
    ASSERT_TRUE(world_.remove<B>(b));
    parts.clear();
    Part::each(world_, [&](const Part &part) { parts.push_back(part.entity()); });
    EXPECT_EQ(parts, std::vector<Entity>{both});
}

TEST(WorldTest, TraitsWithoutAcceptsViewEntitiesHavingTheirComponents) {
    World world({1});
    Creature cubit = Creature::spawn(world, "cubit", 3);
    const Entity rock = world.create();
    ASSERT_TRUE(world.emplace(rock, Name{"rock"}));
    EXPECT_EQ(Creature::cast(world, rock).unwrap_err(), describe(rock) + " has no " + typeName<Health>());

    ChangeCursor<Health> cursor = world.cursor<Health>();
    (void)world.changes(cursor);
    cubit.hurt(5);
    EXPECT_TRUE(cubit.dead());
    EXPECT_EQ(world.changes(cursor).changed, std::vector<Entity>{cubit.entity()});

    std::vector<std::string> names;
    Creature::each(world, [&](const Creature &creature) { names.push_back(creature.name()); });
    EXPECT_EQ(names, std::vector<std::string>{"cubit"});
}

TEST(WorldTest, RefiningTraitsNarrowTheirBaseAndInheritItsHelpers) {
    World world({1});
    Creature cubit = Creature::spawn(world, "cubit", 4);
    const Creature tank = Creature::spawn(world, "tank", 10);
    EXPECT_FALSE(Wounded::cast(world, world.create()));
    EXPECT_EQ(Wounded::cast(world, tank.entity()).unwrap_err(), describe(tank.entity()) + " is unhurt");

    std::vector<std::string> wounded;
    Wounded::each(world, [&](const Wounded &creature) {
        EXPECT_EQ(creature.missing(), 6);
        wounded.push_back(creature.name());
    });
    EXPECT_EQ(wounded, std::vector<std::string>{"cubit"});

    Wounded::cast(world, cubit.entity()).unwrap().hurt(1);
    ASSERT_TRUE(world.set(tank.entity(), Health{9}));
    wounded.clear();
    Wounded::each(world, [&](const Wounded &creature) { wounded.push_back(creature.name()); });
    std::sort(wounded.begin(), wounded.end());
    EXPECT_EQ(wounded, (std::vector<std::string>{"cubit", "tank"}));
    EXPECT_EQ(Wounded::cast(world, cubit.entity()).unwrap().missing(), 7);

    ASSERT_TRUE(world.emplace(cubit.entity(), Tag{}));
    ASSERT_TRUE(world.emplace(tank.entity(), Tag{}));
    EXPECT_EQ(TaggedPatient::cast(world, cubit.entity()).unwrap().missing(), 7);
    ASSERT_TRUE(world.set(tank.entity(), Health{10}));
    EXPECT_EQ(TaggedPatient::cast(world, tank.entity()).unwrap_err(), describe(tank.entity()) + " is unhurt");
    std::vector<std::string> patients;
    TaggedPatient::each(world, [&](const TaggedPatient &patient) { patients.push_back(patient.name()); });
    EXPECT_EQ(patients, std::vector<std::string>{"cubit"});
}

struct Doubled {
    static constexpr bool derived = true;
    i32 points{};
};

struct Quadrupled {
    static constexpr bool derived = true;
    i32 points{};
};

class Doubling : public Derivation<Doubling, Reads<Health>, Writes<Doubled>> {
public:
    explicit Doubling(World &world) : health_(world.cursor<Health>()) {}

    void update(Context &context) {
        ++updates;
        const Changes changes = context.changes(health_);
        for (const Entity entity : changes.removed) {
            if (context.alive(entity) && !context.has<Health>(entity)) {
                context.remove<Doubled>(entity).expect("a derivation writes the outputs of living entities");
            }
        }
        for (const auto *list : {&changes.added, &changes.changed}) {
            for (const Entity entity : *list) {
                context.set(entity, Doubled{2 * context.get<Health>(entity)->get().points})
                    .expect("a derivation writes the outputs of living entities");
            }
        }
    }

    usize updates{0};

private:
    ChangeCursor<Health> health_;
};

class Quadrupling : public Derivation<Quadrupling, Reads<Doubled>, Writes<Quadrupled>> {
public:
    explicit Quadrupling(World &world) : doubled_(world.cursor<Doubled>()) {}

    void update(Context &context) {
        const Changes changes = context.changes(doubled_);
        for (const auto *list : {&changes.added, &changes.changed}) {
            for (const Entity entity : *list) {
                context.set(entity, Quadrupled{2 * context.get<Doubled>(entity)->get().points})
                    .expect("a derivation writes the outputs of living entities");
            }
        }
    }

private:
    ChangeCursor<Doubled> doubled_;
};

i32 doubled(const World &world, Entity entity) { return world.get<Doubled>(entity)->get().points; }

TEST(WorldTest, DerivationsKeepTheirOutputsCurrentWithoutBeingScheduled) {
    World world({1});
    Doubling &doubling = world.addDerivation<Doubling>();
    const Entity entity = world.create();
    ASSERT_TRUE(world.emplace(entity, Health{3}));
    EXPECT_EQ(doubled(world, entity), 6);
    EXPECT_EQ(doubled(world, entity), 6);
    EXPECT_EQ(doubling.updates, 1U);

    world.write<Health>(entity)->get().points = 5;
    EXPECT_EQ(doubled(world, entity), 10);
    EXPECT_EQ(doubling.updates, 2U);

    ASSERT_TRUE(world.remove<Health>(entity));
    EXPECT_FALSE(world.has<Doubled>(entity));
    expectValid(world);
}

TEST(WorldTest, DerivedComponentsReadDuringAnIterationAreAsOfItsStart) {
    World world({1});
    world.addDerivation<Doubling>();
    const Entity first = world.create();
    const Entity second = world.create();
    ASSERT_TRUE(world.emplace(first, Health{1}));
    ASSERT_TRUE(world.emplace(second, Health{2}));
    world.each<Health>([&](Entity entity, const Health &) {
        world.write<Health>(entity)->get().points += 10;
        EXPECT_EQ(doubled(world, entity), 2 * (world.get<Health>(entity)->get().points - 10));
    });
    EXPECT_EQ(doubled(world, first), 22);
    EXPECT_EQ(doubled(world, second), 24);
}

TEST(WorldTest, DerivationsOfDerivedComponentsRefreshTheirInputsFirst) {
    World world({1});
    world.addDerivation<Quadrupling>();
    world.addDerivation<Doubling>();
    const Entity entity = world.create();
    ASSERT_TRUE(world.emplace(entity, Health{1}));
    EXPECT_EQ(world.get<Quadrupled>(entity)->get().points, 4);
    ASSERT_TRUE(world.set(entity, Health{3}));
    EXPECT_EQ(world.get<Quadrupled>(entity)->get().points, 12);
}

TEST(WorldDeathTest, ADerivedComponentHasOneDerivation) {
    World world({1});
    world.addDerivation<Doubling>();
    EXPECT_DEATH(world.addDerivation<Doubling>(), "already derived");
}

} // namespace
} // namespace vernon::world
