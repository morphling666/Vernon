#include "world/derivation.h"
#include "world/schedule.h"
#include "world/world.h"

#include <gtest/gtest.h>

#include <chrono>
#include <functional>
#include <string>
#include <thread>
#include <vector>

namespace vernon::world {
namespace {

struct Vigor {
    i32 points{};
};

struct Armor {
    i32 points{};
};

struct Boosted {
    static constexpr bool derived = true;
    i32 points{};
};

class Boosting : public Derivation<Boosting, Reads<Vigor>, Writes<Boosted>> {
public:
    explicit Boosting(World &world) : vigor_(world.cursor<Vigor>()) {}

    void update(Context &context) {
        const Changes changes = context.changes(vigor_);
        for (const auto *list : {&changes.added, &changes.changed}) {
            for (const Entity entity : *list) {
                context.set(entity, Boosted{context.get<Vigor>(entity)->get().points + 1})
                    .expect("a boosted entity is alive");
            }
        }
    }

private:
    ChangeCursor<Vigor> vigor_;
};

using Log = std::vector<std::string>;

/// Logs its name and its clock's time on each run.
template <typename Self, typename R, typename W = Writes<>> class Logged : public System<Self, R, W> {
public:
    Logged(World &, Log &log, Option<Duration> fixed_step = none) : System<Self, R, W>(fixed_step), log_(&log) {}

    Result<Unit, std::string> run(typename System<Self, R, W>::Context &, const Clock &clock) {
        log_->push_back(typeName<Self>() + "@" + std::to_string(clock.time.count()));
        return Ok(unit);
    }

private:
    Log *log_;
};

class VigorWriter : public Logged<VigorWriter, Reads<>, Writes<Vigor>> {
    using Logged::Logged;
};
class OtherVigorWriter : public Logged<OtherVigorWriter, Reads<>, Writes<Vigor>> {
    using Logged::Logged;
};
class LaterVigorWriter : public Logged<LaterVigorWriter, Reads<>, Writes<Vigor>> {
public:
    using After = world::After<VigorWriter>;
    using Logged::Logged;
};
class VigorReader : public Logged<VigorReader, Reads<const Vigor>> {
    using Logged::Logged;
};
class BoostedReader : public Logged<BoostedReader, Reads<const Boosted>> {
    using Logged::Logged;
};
class ArmorFromVigor : public Logged<ArmorFromVigor, Reads<const Vigor>, Writes<Armor>> {
    using Logged::Logged;
};
class VigorFromArmor : public Logged<VigorFromArmor, Reads<const Armor>, Writes<Vigor>> {
    using Logged::Logged;
};
class VigorFromLaterArmor : public Logged<VigorFromLaterArmor, Reads<const Armor>, Writes<Vigor>> {
public:
    using After = world::After<ArmorFromVigor>;
    using Logged::Logged;
};
class Spawner : public Logged<Spawner, Structural> {
    using Logged::Logged;
};
class Stepper : public Logged<Stepper, Reads<>, Writes<Armor>> {
public:
    static constexpr Phase phase = Phase::Fixed;
    using Logged::Logged;
};
class SlowStepper : public Logged<SlowStepper, Reads<>, Writes<Armor>> {
public:
    static constexpr Phase phase = Phase::Fixed;
    using Logged::Logged;

    Result<Unit, std::string> run(System<SlowStepper, Reads<>, Writes<Armor>>::Context &context, const Clock &clock) {
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
        return Logged::run(context, clock);
    }
};
class Controller : public Logged<Controller, Reads<const Armor>, Writes<Vigor>> {
public:
    static constexpr Phase phase = Phase::Fixed;
    Controller(World &world, Log &log) : Logged(world, log, Duration{0.1}) {}
};
struct Planning {};
struct Control {};

class Steerer : public Logged<Steerer, Reads<>> {
public:
    using In = world::In<Control>;
    using Logged::Logged;
};
class Planner : public Logged<Planner, Reads<>> {
public:
    using In = world::In<Planning>;
    using Logged::Logged;
};
class Sensor : public Logged<Sensor, Reads<>> {
public:
    using Before = world::Before<Planning>;
    using Logged::Logged;
};
/// Data orders it after `VigorWriter`; its set order overrides that.
class EarlyVigorReader : public Logged<EarlyVigorReader, Reads<const Vigor>> {
public:
    using In = world::In<Planning>;
    using Logged::Logged;
};
class ControlledWriter : public Logged<ControlledWriter, Reads<>, Writes<Vigor>> {
public:
    using In = world::In<Control>;
    using Logged::Logged;
};

class Presenter : public Logged<Presenter, Reads<const Vigor>> {
public:
    static constexpr Phase phase = Phase::Present;
    using Logged::Logged;
};

class Failing : public System<Failing, Reads<>> {
public:
    explicit Failing(World &) {}
    Result<Unit, std::string> run(Context &, const Clock &) { return Err(std::string("broke")); }
};

/// Removes `target` from `schedule` when it runs.
class Remover : public System<Remover, Reads<>> {
public:
    Remover(World &, Schedule &schedule, const SystemBase *&target) : schedule_(&schedule), target_(&target) {}
    Result<Unit, std::string> run(Context &, const Clock &) {
        schedule_->remove(**target_);
        return Ok(unit);
    }

private:
    Schedule *schedule_;
    const SystemBase *const *target_;
};

/// A system declared at run time, as a binding declares one.
class Declared : public SystemBase {
public:
    Declared(SystemDeclaration declaration, std::function<void(World *)> body)
        : declaration_(std::move(declaration)), body_(std::move(body)) {}
    SystemDeclaration declaration() const override { return declaration_; }
    Result<Unit, std::string> execute(World *world, const Clock &) override {
        body_(world);
        return Ok(unit);
    }

private:
    SystemDeclaration declaration_;
    std::function<void(World *)> body_;
};

struct Hit {
    i32 strength{};
};

template <i32 Strength> class Swinging : public System<Swinging<Strength>, Reads<>, Writes<Events<Hit>>> {
public:
    using Context = typename System<Swinging<Strength>, Reads<>, Writes<Events<Hit>>>::Context;
    explicit Swinging(World &) {}
    Result<Unit, std::string> run(Context &context, const Clock &) {
        context.publish(Hit{Strength});
        return Ok(unit);
    }
};

class FixedSwinging : public System<FixedSwinging, Reads<>, Writes<Events<Hit>>> {
public:
    static constexpr Phase phase = Phase::Fixed;
    explicit FixedSwinging(World &) : System(Duration{0.25}) {}
    Result<Unit, std::string> run(Context &context, const Clock &) {
        context.publish(Hit{9});
        return Ok(unit);
    }
};

template <i32 Tag> class HitCounting : public System<HitCounting<Tag>, Reads<const Events<Hit>>> {
public:
    using Context = typename System<HitCounting<Tag>, Reads<const Events<Hit>>>::Context;
    HitCounting(World &world, std::vector<i32> &seen) : hits_(world.eventCursor<Hit>()), seen_(&seen) {}
    Result<Unit, std::string> run(Context &context, const Clock &) {
        context.events(hits_, [this](const Hit &hit) { seen_->push_back(hit.strength); });
        return Ok(unit);
    }

private:
    EventCursor<Hit> hits_;
    std::vector<i32> *seen_;
};
using HitCounter = HitCounting<0>;

template <typename S> std::string ran(f64 time) { return typeName<S>() + "@" + std::to_string(time); }

TEST(ScheduleTest, WritersRunBeforeReadersWhateverTheOrderAdded) {
    World world({1});
    Schedule schedule;
    Log log;
    ASSERT_TRUE(schedule.add<VigorReader>(world, log));
    ASSERT_TRUE(schedule.add<VigorWriter>(world, log));
    ASSERT_TRUE(schedule.run(Duration{0.5}));
    EXPECT_EQ(log, (Log{ran<VigorWriter>(0.5), ran<VigorReader>(0.5)}));
}

TEST(ScheduleTest, ReadingADerivedTypeReadsItsDerivationsInputs) {
    World world({1});
    world.addDerivation<Boosting>();
    Schedule schedule;
    Log log;
    ASSERT_TRUE(schedule.add<BoostedReader>(world, log));
    ASSERT_TRUE(schedule.add<VigorWriter>(world, log));
    EXPECT_EQ(schedule.order(Phase::Frame),
              (std::vector<std::string>{typeName<VigorWriter>(), typeName<BoostedReader>()}));
}

TEST(ScheduleTest, ADerivedReadNeedsADerivationDerivingIt) {
    World world({1});
    Schedule schedule;
    Log log;
    auto added = schedule.add<BoostedReader>(world, log);
    ASSERT_FALSE(added);
    EXPECT_EQ(added.unwrap_err(), typeName<BoostedReader>() + " reads " + typeName<Boosted>() +
                                      ", which no derivation of its world derives");
    EXPECT_TRUE(schedule.order(Phase::Frame).empty());
}

TEST(ScheduleTest, SystemsNothingOrdersRunInTheOrderAdded) {
    World world({1});
    Schedule schedule;
    Log log;
    ASSERT_TRUE(schedule.add<VigorReader>(world, log));
    ASSERT_TRUE(schedule.add<Presenter>(world, log));
    ASSERT_TRUE(schedule.add<ArmorFromVigor>(world, log));
    EXPECT_EQ(schedule.order(Phase::Frame),
              (std::vector<std::string>{typeName<VigorReader>(), typeName<ArmorFromVigor>()}));
}

TEST(ScheduleTest, TwoWritersOfOneTypeNeedAnOrder) {
    World world({1});
    Schedule schedule;
    Log log;
    ASSERT_TRUE(schedule.add<VigorWriter>(world, log));
    auto other = schedule.add<OtherVigorWriter>(world, log);
    ASSERT_FALSE(other);
    EXPECT_EQ(other.unwrap_err(), typeName<VigorWriter>() + " and " + typeName<OtherVigorWriter>() + " both write " +
                                      typeName<Vigor>() + "; an After declaration orders them");
    ASSERT_TRUE(schedule.add<LaterVigorWriter>(world, log));
    EXPECT_EQ(schedule.order(Phase::Frame),
              (std::vector<std::string>{typeName<VigorWriter>(), typeName<LaterVigorWriter>()}));
}

TEST(ScheduleTest, SystemsReadingWhatTheOtherWritesNeedAnOrder) {
    World world({1});
    Schedule schedule;
    Log log;
    ASSERT_TRUE(schedule.add<ArmorFromVigor>(world, log));
    auto cyclic = schedule.add<VigorFromArmor>(world, log);
    ASSERT_FALSE(cyclic);
    EXPECT_NE(cyclic.unwrap_err().find(typeName<VigorFromArmor>() + " writes " + typeName<Vigor>()), std::string::npos);
    ASSERT_TRUE(schedule.add<VigorFromLaterArmor>(world, log));
    EXPECT_EQ(schedule.order(Phase::Frame),
              (std::vector<std::string>{typeName<ArmorFromVigor>(), typeName<VigorFromLaterArmor>()}));
}

TEST(ScheduleTest, SystemsOfOtherWorldsDoNotOrderEachOther) {
    World first({1});
    World second({2});
    Schedule schedule;
    Log log;
    ASSERT_TRUE(schedule.add<VigorReader>(first, log));
    ASSERT_TRUE(schedule.add<VigorWriter>(second, log));
    ASSERT_TRUE(schedule.add<OtherVigorWriter>(first, log));
    EXPECT_EQ(
        schedule.order(Phase::Frame),
        (std::vector<std::string>{typeName<VigorWriter>(), typeName<OtherVigorWriter>(), typeName<VigorReader>()}));
}

TEST(ScheduleTest, AStructuralSystemIsABarrier) {
    World world({1});
    Schedule schedule;
    Log log;
    ASSERT_TRUE(schedule.add<VigorReader>(world, log));
    ASSERT_TRUE(schedule.add<Spawner>(world, log));
    ASSERT_TRUE(schedule.add<VigorWriter>(world, log));
    EXPECT_EQ(schedule.order(Phase::Frame),
              (std::vector<std::string>{typeName<VigorReader>(), typeName<Spawner>(), typeName<VigorWriter>()}));
}

TEST(ScheduleTest, FixedSystemsRunOncePerWholeStepUpToTheBound) {
    World world({1});
    Schedule schedule(ScheduleOptions{Duration{0.25}, 4});
    Log log;
    ASSERT_TRUE(schedule.add<Presenter>(world, log));
    ASSERT_TRUE(schedule.add<VigorReader>(world, log));
    ASSERT_TRUE(schedule.add<Stepper>(world, log));
    ASSERT_TRUE(schedule.run(Duration{0.6}));
    EXPECT_EQ(log, (Log{ran<Stepper>(0.25), ran<Stepper>(0.5), ran<VigorReader>(0.6), ran<Presenter>(0.6)}));
    log.clear();
    ASSERT_TRUE(schedule.run(Duration{0.4}));
    EXPECT_EQ(log, (Log{ran<Stepper>(0.75), ran<Stepper>(1.0), ran<VigorReader>(1.0), ran<Presenter>(1.0)}));
    log.clear();
    // Ten seconds hold 40 steps; the bound runs 4 and drops the rest.
    ASSERT_TRUE(schedule.run(Duration{10.0}));
    EXPECT_EQ(log, (Log{ran<Stepper>(1.25), ran<Stepper>(1.5), ran<Stepper>(1.75), ran<Stepper>(2.0),
                        ran<VigorReader>(11.0), ran<Presenter>(11.0)}));
    log.clear();
    ASSERT_TRUE(schedule.run(Duration{0.1}));
    EXPECT_EQ(log, (Log{ran<VigorReader>(11.1), ran<Presenter>(11.1)}));
}

TEST(ScheduleTest, FixedStepsBeyondTheBudgetAreDroppedNotOwed) {
    World world({1});
    ScheduleOptions options{Duration{0.25}, 8};
    options.fixed_budget = Duration{0.005};
    Schedule schedule(options);
    Log log;
    ASSERT_TRUE(schedule.add<SlowStepper>(world, log));
    // A second holds 4 steps; the first one spends the budget.
    ASSERT_TRUE(schedule.run(Duration{1.0}));
    EXPECT_EQ(log, (Log{ran<SlowStepper>(0.25)}));
    log.clear();
    ASSERT_TRUE(schedule.run(Duration{0.25}));
    EXPECT_EQ(log, (Log{ran<SlowStepper>(1.25)}));
}

TEST(ScheduleTest, FixedSystemsStepAtTheirOwnRatesInTheOrderOfTheirTimes) {
    World world({1});
    Schedule schedule(ScheduleOptions{Duration{0.25}, 8});
    Log log;
    ASSERT_TRUE(schedule.add<Controller>(world, log));
    ASSERT_TRUE(schedule.add<Stepper>(world, log));
    ASSERT_TRUE(schedule.run(Duration{0.5}));
    // At 0.5 both step, the writer of Armor before its reader.
    EXPECT_EQ(log, (Log{ran<Controller>(0.1), ran<Controller>(0.2), ran<Stepper>(0.25), ran<Controller>(0.3),
                        ran<Controller>(0.4), ran<Stepper>(0.5), ran<Controller>(0.5)}));
}

TEST(ScheduleTest, AFixedStepChangesFromTheLastStepOn) {
    World world({1});
    Schedule schedule;
    Log log;
    auto controller = schedule.add<Controller>(world, log);
    ASSERT_TRUE(controller);
    ASSERT_TRUE(schedule.run(Duration{0.25}));
    ASSERT_TRUE(schedule.setFixedStep(controller.unwrap().get(), Duration{0.25}));
    ASSERT_TRUE(schedule.run(Duration{0.5}));
    EXPECT_EQ(log, (Log{ran<Controller>(0.1), ran<Controller>(0.2), ran<Controller>(0.45), ran<Controller>(0.7)}));

    auto reader = schedule.add<VigorReader>(world, log);
    ASSERT_TRUE(reader);
    auto refused = schedule.setFixedStep(reader.unwrap().get(), Duration{0.25});
    ASSERT_FALSE(refused);
    EXPECT_EQ(refused.unwrap_err(), typeName<VigorReader>() + " is not a fixed system");
}

TEST(ScheduleTest, OnlyAFixedSystemDeclaresAFixedStep) {
    World world({1});
    Schedule schedule;
    SystemDeclaration declaration;
    declaration.name = "Paced";
    declaration.fixed_step = Duration{0.1};
    auto added = schedule.add(std::make_unique<Declared>(declaration, [](World *) {}), &world);
    ASSERT_FALSE(added);
    EXPECT_EQ(added.unwrap_err(), "Paced declares a fixed step but runs in the frame phase");
}

TEST(ScheduleTest, SetsOrderSystemsThatNameNoOtherSystem) {
    World world({1});
    Schedule schedule;
    Log log;
    ASSERT_TRUE(schedule.add<Steerer>(world, log));
    ASSERT_TRUE(schedule.add<Planner>(world, log));
    ASSERT_TRUE(schedule.add<Sensor>(world, log));
    EXPECT_EQ(schedule.order(Phase::Frame),
              (std::vector<std::string>{typeName<Steerer>(), typeName<Sensor>(), typeName<Planner>()}));
    ASSERT_TRUE((schedule.orderSets<Planning, Control>()));
    EXPECT_EQ(schedule.order(Phase::Frame),
              (std::vector<std::string>{typeName<Sensor>(), typeName<Planner>(), typeName<Steerer>()}));
}

TEST(ScheduleTest, ASetOrderOverridesTheOrderOfData) {
    World world({1});
    Schedule schedule;
    Log log;
    ASSERT_TRUE((schedule.orderSets<Planning, Control>()));
    ASSERT_TRUE(schedule.add<ControlledWriter>(world, log));
    ASSERT_TRUE(schedule.add<EarlyVigorReader>(world, log));
    EXPECT_EQ(schedule.order(Phase::Frame),
              (std::vector<std::string>{typeName<EarlyVigorReader>(), typeName<ControlledWriter>()}));
}

TEST(ScheduleTest, OrderingSetsBothWaysFailsAndKeepsTheFirstOrder) {
    World world({1});
    Schedule schedule;
    Log log;
    ASSERT_TRUE(schedule.add<Steerer>(world, log));
    ASSERT_TRUE(schedule.add<Planner>(world, log));
    ASSERT_TRUE((schedule.orderSets<Planning, Control>()));
    auto reversed = schedule.orderSets<Control, Planning>();
    ASSERT_FALSE(reversed);
    EXPECT_EQ(reversed.unwrap_err(),
              typeName<Steerer>() + " and " + typeName<Planner>() + " are each ordered before the other");
    EXPECT_EQ(schedule.order(Phase::Frame), (std::vector<std::string>{typeName<Planner>(), typeName<Steerer>()}));
    EXPECT_TRUE(schedule.add<Sensor>(world, log));
}

TEST(ScheduleTest, ARunConditionSkipsItsSetAndOrdersAsARead) {
    World world({1});
    Schedule schedule;
    Log log;
    bool armed = false;
    ASSERT_TRUE(schedule.add<Steerer>(world, log));
    ASSERT_TRUE(schedule.add<Stepper>(world, log, Duration{0.25}));
    ASSERT_TRUE((schedule.runIf<Control, Reads<const Vigor>>(world, [&](const auto &) { return armed; })));
    ASSERT_TRUE((schedule.runIf<Stepper, Reads<>>(world, [&](const auto &) { return armed; })));
    ASSERT_TRUE(schedule.add<VigorWriter>(world, log));
    EXPECT_EQ(schedule.order(Phase::Frame), (std::vector<std::string>{typeName<VigorWriter>(), typeName<Steerer>()}));

    ASSERT_TRUE(schedule.run(Duration{0.5}));
    EXPECT_EQ(log, (Log{ran<VigorWriter>(0.5)}));
    log.clear();
    armed = true;
    // The skipped steps were consumed: the stepper does not catch up on 0.25 and 0.5.
    ASSERT_TRUE(schedule.run(Duration{0.25}));
    EXPECT_EQ(log, (Log{ran<Stepper>(0.75), ran<VigorWriter>(0.75), ran<Steerer>(0.75)}));
}

TEST(ScheduleTest, ARunConditionIsCheckedAsAReadOnlySystem) {
    World world({1});
    Schedule schedule;
    Log log;
    ASSERT_TRUE(schedule.add<Steerer>(world, log));
    SystemDeclaration reads_vigor;
    reads_vigor.reads = {typeName<Vigor>()};
    ASSERT_TRUE(schedule.runIf(typeName<Control>(), reads_vigor, &world, [](World *on) -> Result<bool, std::string> {
        if (auto read = checkRead(*on, typeName<Armor>()); !read) {
            return Err(std::move(read).unwrap_err());
        }
        return Ok(true);
    }));
    const std::string condition = "the condition on " + typeName<Control>();
    auto ran = schedule.run(Duration{0.1});
    ASSERT_FALSE(ran);
    EXPECT_EQ(ran.unwrap_err(), condition + ": " + condition + " reads " + typeName<Armor>() + " without declaring it");
    EXPECT_TRUE(log.empty());

    SystemDeclaration writes;
    writes.writes = {typeName<Vigor>()};
    auto refused = schedule.runIf(typeName<Control>(), writes, &world, [](World *) { return Ok(true); });
    ASSERT_FALSE(refused);
    EXPECT_EQ(refused.unwrap_err(), condition + " writes, but a run condition only reads");
}

TEST(EventsTest, EventsAreKeptUntilEveryOpenCursorReadThem) {
    World world({1});
    world.publish(Hit{0});
    auto first = world.eventCursor<Hit>();
    std::vector<i32> seen;
    const auto record = [&](const Hit &hit) { seen.push_back(hit.strength); };
    {
        auto second = world.eventCursor<Hit>();
        world.publish(Hit{1});
        world.publish(Hit{2});
        EXPECT_EQ(world.events(first, record), 2U);
        ASSERT_TRUE(world.validate());
        // An event published while reading comes in the next read.
        world.events(second, [&](const Hit &hit) {
            record(hit);
            if (hit.strength == 1) {
                world.publish(Hit{3});
            }
        });
        EXPECT_EQ(world.events(second, record), 1U);
        ASSERT_TRUE(world.validate());
    }
    EXPECT_EQ(world.events(first, record), 1U);
    EXPECT_EQ(seen, (std::vector<i32>{1, 2, 1, 2, 3, 3}));
    EXPECT_TRUE(world.validate());
}

TEST(ScheduleTest, PublishersRunBeforeTheReadersOfTheirEvents) {
    World world({1});
    Schedule schedule;
    std::vector<i32> seen;
    ASSERT_TRUE(schedule.add<HitCounter>(world, seen));
    ASSERT_TRUE(schedule.add<Swinging<1>>(world));
    ASSERT_TRUE(schedule.add<Swinging<2>>(world));
    ASSERT_TRUE(schedule.add<FixedSwinging>(world));
    EXPECT_EQ(schedule.order(Phase::Frame),
              (std::vector<std::string>{typeName<Swinging<1>>(), typeName<Swinging<2>>(), typeName<HitCounter>()}));
    ASSERT_TRUE(schedule.run(Duration{0.5}));
    EXPECT_EQ(seen, (std::vector<i32>{9, 9, 1, 2}));
}

TEST(ScheduleTest, AReaderARunConditionSkipsKeepsItsEvents) {
    World world({1});
    Schedule schedule;
    std::vector<i32> seen;
    std::vector<i32> seen_by_other;
    bool armed = false;
    ASSERT_TRUE(schedule.add<HitCounter>(world, seen));
    ASSERT_TRUE(schedule.add<HitCounting<1>>(world, seen_by_other));
    ASSERT_TRUE(schedule.add<Swinging<1>>(world));
    ASSERT_TRUE((schedule.runIf<HitCounter, Reads<>>(world, [&](const auto &) { return armed; })));
    ASSERT_TRUE(schedule.run(Duration{0.1}));
    EXPECT_TRUE(seen.empty());
    EXPECT_EQ(seen_by_other, (std::vector<i32>{1}));
    armed = true;
    ASSERT_TRUE(schedule.run(Duration{0.1}));
    EXPECT_EQ(seen, (std::vector<i32>{1, 1}));
    EXPECT_TRUE(world.validate());
}

TEST(ScheduleTest, PublishingTakesADeclaration) {
    World world({1});
    Schedule schedule;
    SystemDeclaration declaration;
    declaration.name = "Swinger";
    const std::string hits = eventName<Hit>();
    std::vector<std::string> outcomes;
    ASSERT_TRUE(schedule.add(std::make_unique<Declared>(declaration,
                                                        [&](World *on) {
                                                            auto published = checkPublish(*on, hits);
                                                            outcomes.push_back(published ? "ok"
                                                                                         : published.unwrap_err());
                                                        }),
                             &world));
    declaration.name = "DeclaredSwinger";
    declaration.publishes = {hits};
    ASSERT_TRUE(schedule.add(std::make_unique<Declared>(declaration,
                                                        [&](World *on) {
                                                            auto published = checkPublish(*on, hits);
                                                            outcomes.push_back(published ? "ok"
                                                                                         : published.unwrap_err());
                                                        }),
                             &world));
    ASSERT_TRUE(schedule.run(Duration{0.1}));
    EXPECT_EQ(outcomes, (std::vector<std::string>{"Swinger publishes " + hits + " without declaring it", "ok"}));
}

TEST(ScheduleTest, AFailingSystemStopsTheRunNamingIt) {
    World world({1});
    Schedule schedule;
    Log log;
    ASSERT_TRUE(schedule.add<Failing>(world));
    ASSERT_TRUE(schedule.add<Presenter>(world, log));
    auto ran_once = schedule.run(Duration{0.1});
    ASSERT_FALSE(ran_once);
    EXPECT_EQ(ran_once.unwrap_err(), typeName<Failing>() + ": broke");
    EXPECT_TRUE(log.empty());
}

TEST(ScheduleTest, ASystemRemovedDuringARunStopsRunningAndGoesAfterIt) {
    World world({1});
    Schedule schedule;
    Log log;
    const SystemBase *target = nullptr;
    ASSERT_TRUE(schedule.add<Remover>(world, schedule, target));
    auto reader = schedule.add<VigorReader>(world, log);
    ASSERT_TRUE(reader);
    target = &reader.unwrap().get();
    ASSERT_TRUE(schedule.run(Duration{0.1}));
    EXPECT_TRUE(log.empty());
    EXPECT_EQ(schedule.order(Phase::Frame), (std::vector<std::string>{typeName<Remover>()}));
}

TEST(ScheduleTest, ClearingRestartsTheClock) {
    World world({1});
    Schedule schedule;
    Log log;
    ASSERT_TRUE(schedule.add<VigorReader>(world, log));
    ASSERT_TRUE(schedule.run(Duration{0.5}));
    schedule.clear();
    EXPECT_TRUE(schedule.order(Phase::Frame).empty());
    EXPECT_EQ(schedule.clock().time.count(), 0.0);
    ASSERT_TRUE(schedule.add<VigorReader>(world, log));
    ASSERT_TRUE(schedule.run(Duration{0.25}));
    EXPECT_EQ(log.back(), ran<VigorReader>(0.25));
}

/// Keeps the clock of its last run, and pauses the game clock of `control` when told to.
class Pauser : public System<Pauser, Reads<>, Writes<TimeControl>> {
public:
    Pauser(World &, Entity control, Clock &seen, bool &pause) : control_(control), seen_(&seen), pause_(&pause) {}

    Result<Unit, std::string> run(Context &context, const Clock &clock) {
        *seen_ = clock;
        if (*pause_) {
            TimeControl control = context.get<TimeControl>(control_)->get();
            control.paused = true;
            return context.set(control_, control);
        }
        return Ok(unit);
    }

private:
    Entity control_;
    Clock *seen_;
    bool *pause_;
};

TEST(ScheduleTest, TheGameClockFollowsItsTimeControl) {
    World world({1});
    const Entity control = world.create();
    ASSERT_TRUE(world.set(control, TimeControl{0.5, false}));
    Schedule schedule(ScheduleOptions{Duration{0.25}, 8});
    ASSERT_TRUE(schedule.setTimeControl(world, control));
    Log log;
    ASSERT_TRUE(schedule.add<Stepper>(world, log));
    ASSERT_TRUE(schedule.add<VigorReader>(world, log));
    ASSERT_TRUE(schedule.run(Duration{1.0}));
    EXPECT_EQ(log, (Log{ran<Stepper>(0.25), ran<Stepper>(0.5), ran<VigorReader>(0.5)}));
    log.clear();

    ASSERT_TRUE(world.set(control, TimeControl{0.5, true}));
    ASSERT_TRUE(schedule.run(Duration{1.0}));
    EXPECT_EQ(log, (Log{ran<VigorReader>(0.5)}));
    EXPECT_EQ(schedule.clock().step.count(), 0.0);
    EXPECT_EQ(schedule.clock().real_step.count(), 1.0);
    log.clear();

    // Resuming keeps the scale and steps nothing the pause held.
    ASSERT_TRUE(world.set(control, TimeControl{0.5, false}));
    ASSERT_TRUE(schedule.run(Duration{0.5}));
    EXPECT_EQ(log, (Log{ran<Stepper>(0.75), ran<VigorReader>(0.75)}));
    EXPECT_EQ(schedule.clock().real_time.count(), 2.5);
}

TEST(ScheduleTest, ASystemPausingTheGameClockPausesItFromTheNextRun) {
    World world({1});
    const Entity control = world.create();
    ASSERT_TRUE(world.set(control, TimeControl{}));
    Schedule schedule(ScheduleOptions{Duration{0.25}, 8});
    ASSERT_TRUE(schedule.setTimeControl(world, control));
    Log log;
    Clock seen;
    bool pause = true;
    ASSERT_TRUE(schedule.add<Stepper>(world, log));
    ASSERT_TRUE(schedule.add<Pauser>(world, control, seen, pause));
    ASSERT_TRUE(schedule.run(Duration{0.25}));
    EXPECT_EQ(log, (Log{ran<Stepper>(0.25)}));
    EXPECT_EQ(seen.step.count(), 0.25);
    log.clear();

    pause = false;
    ASSERT_TRUE(schedule.run(Duration{0.5}));
    EXPECT_TRUE(log.empty());
    EXPECT_EQ(seen.time.count(), 0.25);
    EXPECT_EQ(seen.step.count(), 0.0);
    EXPECT_EQ(seen.real_time.count(), 0.75);
    EXPECT_EQ(seen.real_step.count(), 0.5);
}

TEST(ScheduleTest, AnUnreadableTimeControlFailsTheRunRunningNothing) {
    World world({1});
    const Entity control = world.create();
    Schedule schedule;
    Log log;
    ASSERT_TRUE(schedule.add<VigorReader>(world, log));
    ASSERT_TRUE(schedule.setTimeControl(world, control));
    auto missing = schedule.run(Duration{0.5});
    ASSERT_FALSE(missing);
    EXPECT_EQ(missing.unwrap_err(), "the time control's entity is dead or holds no TimeControl");

    ASSERT_TRUE(world.set(control, TimeControl{-1.0, false}));
    auto negative = schedule.run(Duration{0.5});
    ASSERT_FALSE(negative);
    EXPECT_EQ(negative.unwrap_err(), "the time scale -1.000000 is negative or not finite");
    EXPECT_TRUE(log.empty());
    EXPECT_EQ(schedule.clock().real_time.count(), 0.0);

    ASSERT_TRUE(world.destroy(control));
    EXPECT_FALSE(schedule.setTimeControl(world, control));
    // Clearing forgets the time control, so the game clock follows the real one again.
    schedule.clear();
    ASSERT_TRUE(schedule.add<VigorReader>(world, log));
    ASSERT_TRUE(schedule.run(Duration{0.5}));
    EXPECT_EQ(log, (Log{ran<VigorReader>(0.5)}));
}

TEST(ScheduleTest, RunTimeChecksFollowTheRunningSystemsDeclaration) {
    World world({1});
    World other({2});
    const std::string vigor = typeName<Vigor>();
    const std::string armor = typeName<Armor>();
    EXPECT_TRUE(checkWrite(world, vigor));
    EXPECT_TRUE(checkStructural(world));
    EXPECT_TRUE(checkEffect());

    std::vector<std::string> failures;
    const auto record = [&](Result<Unit, std::string> checked) {
        failures.push_back(checked ? "ok" : checked.unwrap_err());
    };
    SystemDeclaration declared;
    declared.name = "probe";
    declared.reads = {vigor};
    declared.writes = {armor};
    Schedule schedule;
    ASSERT_TRUE(schedule.add(std::make_unique<Declared>(declared,
                                                        [&](World *on) {
                                                            record(checkRead(*on, vigor));
                                                            record(checkRead(*on, armor));
                                                            record(checkWrite(*on, armor));
                                                            record(checkWrite(*on, vigor));
                                                            record(checkRead(other, vigor));
                                                            record(checkStructural(*on));
                                                            record(checkEffect());
                                                        }),
                             &world));
    ASSERT_TRUE(schedule.run(Duration{0.1}));
    EXPECT_EQ(failures, (std::vector<std::string>{"ok", "ok", "ok", "probe writes " + vigor + " without declaring it",
                                                  "probe reaches a world it does not run on",
                                                  "probe reaches its whole world, as creating or destroying "
                                                  "entities does, but is not structural",
                                                  "probe acts outside the process in the frame phase, before the "
                                                  "present one"}));
    EXPECT_FALSE(runningSystem());
}

TEST(ScheduleTest, AStructuralSystemMayDoAnythingOnItsWorld) {
    World world({1});
    std::vector<bool> passed;
    SystemDeclaration declared;
    declared.name = "spawner";
    declared.structural = true;
    Schedule schedule;
    ASSERT_TRUE(schedule.add(std::make_unique<Declared>(declared,
                                                        [&](World *on) {
                                                            passed.push_back(
                                                                checkWrite(*on, typeName<Vigor>()).is_ok());
                                                            passed.push_back(checkStructural(*on).is_ok());
                                                            passed.push_back(checkEffect().is_ok());
                                                        }),
                             &world));
    ASSERT_TRUE(schedule.run(Duration{0.1}));
    EXPECT_EQ(passed, (std::vector<bool>{true, true, true}));
}

TEST(ScheduleTest, APresentSystemWritesNothing) {
    World world({1});
    SystemDeclaration declared;
    declared.name = "sink";
    declared.phase = Phase::Present;
    declared.writes = {typeName<Vigor>()};
    Schedule schedule;
    auto added = schedule.add(std::make_unique<Declared>(declared, [](World *) {}), &world);
    ASSERT_FALSE(added);
    EXPECT_EQ(added.unwrap_err(),
              "sink is a present system, which writes no component, publishes no event and creates no entity");
}

} // namespace
} // namespace vernon::world
