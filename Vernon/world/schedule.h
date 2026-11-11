#ifndef VERNON_WORLD_SCHEDULE_H
#define VERNON_WORLD_SCHEDULE_H

#include "utils/common.hpp"
#include "world/access.h"

#include <array>
#include <functional>
#include <memory>
#include <string>
#include <string_view>
#include <type_traits>
#include <utility>
#include <vector>

namespace vernon::world {

/// When in a schedule's run a system runs: `Fixed` systems step the world, each at its own fixed rate, `Frame` systems
/// once per run, then `Present` systems, which write no component, push the world out of the process.
enum class Phase : u8 { Fixed, Frame, Present };

/// A schedule's time as a system sees it, since its first run. `time` is the game time the current step brings the
/// world to and `step` its length, the fixed step for a `Fixed` system and the run's game step otherwise; gameplay
/// reads them. `real_time` and `real_step` are the run's on the real clock, which pausing and the time scale leave
/// alone.
struct Clock {
    Duration time{0};
    Duration step{0};
    Duration real_time{0};
    Duration real_step{0};
};

/// How a schedule's game clock follows its real one: by `scale` times the real step, or not at all while `paused`.
struct TimeControl {
    static constexpr std::string_view type_name = "vernon:TimeControl";

    f64 scale{1.0};
    bool paused{false};
};

/// Orders a system after the systems or sets `Ss` of its phase, as a member `using After = world::After<Ss...>`, a set
/// meaning each of its systems; this orders two systems writing one type, or breaks a cycle of their reads and writes,
/// and overrides the order their data implies.
template <typename... Ss> struct After {};
/// Orders a system before the systems or sets `Ss` of its phase, as a member `using Before = world::Before<Ss...>`; see
/// `After`.
template <typename... Ss> struct Before {};
/// Puts a system in the sets `Ss`, as a member `using In = world::In<Ss...>`. A set is a label, any type, that orders
/// and run conditions name instead of the systems in it, so a plugin's system orders against another plugin's set
/// without naming its classes.
template <typename... Ss> struct In {};

/// Declares, as a system's reads, that it creates or destroys entities: it runs on the whole world and orders as
/// reading and writing every type of it, a barrier.
struct Structural {};

/// A system as a schedule orders it. `reads` includes `writes`.
struct SystemDeclaration {
    std::string name;
    Phase phase{Phase::Frame};
    /// The step of a `Fixed` system; none takes the schedule's.
    Option<Duration> fixed_step;
    std::vector<std::string> reads;
    std::vector<std::string> writes;
    /// The event names it publishes; reads lists those it reads. Systems publishing one name do not conflict.
    std::vector<std::string> publishes;
    /// The derived types among `reads`, each of which a derivation of the system's world must derive.
    std::vector<std::string> derived;
    bool structural{false};
    /// The sets the system is in.
    std::vector<std::string> sets;
    /// The systems or sets it runs after, and before.
    std::vector<std::string> after;
    std::vector<std::string> before;
};

/// What a schedule runs; systems derive from `System`, bindings from this.
class SystemBase {
public:
    virtual ~SystemBase() = default;
    SystemBase() = default;
    SystemBase(const SystemBase &) = delete;
    SystemBase &operator=(const SystemBase &) = delete;

    virtual SystemDeclaration declaration() const = 0;
    /// Runs the system on `world`, null for a system declaring no world.
    virtual Result<Unit, std::string> execute(World *world, const Clock &clock) = 0;
};

namespace detail {

template <typename S, typename = void> struct PhaseOf : std::integral_constant<Phase, Phase::Frame> {};
template <typename S> struct PhaseOf<S, std::void_t<decltype(S::phase)>> : std::integral_constant<Phase, S::phase> {};
template <typename S, typename = void> struct AfterOf {
    using type = After<>;
};
template <typename S> struct AfterOf<S, std::void_t<typename S::After>> {
    using type = typename S::After;
};
template <typename S, typename = void> struct BeforeOf {
    using type = Before<>;
};
template <typename S> struct BeforeOf<S, std::void_t<typename S::Before>> {
    using type = typename S::Before;
};
template <typename S, typename = void> struct InOf {
    using type = In<>;
};
template <typename S> struct InOf<S, std::void_t<typename S::In>> {
    using type = typename S::In;
};

template <template <typename...> class List, typename... Ss> std::vector<std::string> names(List<Ss...>) {
    return {typeName<Ss>()...};
}

template <typename... Cs> std::vector<std::string> derivedNames(Reads<Cs...>) {
    std::vector<std::string> names;
    ((is_derived_v<std::remove_const_t<Cs>> ? names.push_back(typeName<std::remove_const_t<Cs>>()) : void()), ...);
    return names;
}

} // namespace detail

/// A system: what changes facts over time, or pushes the world out of the process. `Self` has
/// `Result<Unit, std::string> run(Context &, const Clock &)`, reaching its world only through the context, which reads
/// the components `R` and `W` list and writes those of `W`, facts only. With `R` being `Structural`, `run` takes the
/// whole `World &` instead. `Self` may declare `static constexpr Phase phase`, `Frame` by default, `using In`, `After`
/// and `Before`; a `Fixed` one may pass its step to the constructor, the schedule's by default. A
/// schedule builds it from its world and the arguments `add` passes, so its constructor opens its cursors as a
/// derivation's does.
template <typename Self, typename R, typename W = Writes<>> class System : public SystemBase {
public:
    using Context = std::conditional_t<std::is_same_v<R, Structural>, World, Access<R, W>>;

    SystemDeclaration declaration() const override {
        constexpr Phase phase = detail::PhaseOf<Self>::value;
        static_assert(phase != Phase::Present || std::is_same_v<W, Writes<>>, "a present system writes no component");
        SystemDeclaration declared;
        declared.name = typeName<Self>();
        declared.phase = phase;
        declared.fixed_step = fixed_step_;
        if constexpr (std::is_same_v<R, Structural>) {
            static_assert(phase != Phase::Present, "a present system creates and destroys no entity");
            static_assert(std::is_same_v<W, Writes<>>, "a structural system writes every type; it lists none");
            declared.structural = true;
        } else {
            declared.reads = Context::readNames();
            declared.writes = Context::writeNames();
            declared.publishes = Context::publishNames();
            declared.derived = detail::derivedNames(R{});
        }
        declared.sets = detail::names(typename detail::InOf<Self>::type{});
        declared.after = detail::names(typename detail::AfterOf<Self>::type{});
        declared.before = detail::names(typename detail::BeforeOf<Self>::type{});
        return declared;
    }

protected:
    System() = default;
    explicit System(Option<Duration> fixed_step) : fixed_step_(fixed_step) {}

private:
    Option<Duration> fixed_step_;

    Result<Unit, std::string> execute(World *world, const Clock &clock) override {
        if constexpr (std::is_same_v<R, Structural>) {
            return static_cast<Self &>(*this).run(*world, clock);
        } else {
            Context context(*world);
            return static_cast<Self &>(*this).run(context, clock);
        }
    }
};

struct ScheduleOptions {
    /// The step of `Fixed` systems declaring none.
    Duration fixed_step{0.02};
    /// The most steps one `Fixed` system takes in one run; its time beyond them is dropped rather than spiral.
    u32 max_fixed_steps{8};
    /// The wall-clock time one run may spend on `Fixed` steps: once they took it, no further step starts and the rest
    /// of the run's time is dropped, so a simulation slower than real time slows down instead of spiralling (each
    /// late frame owing more steps). The first due step always runs. `none` keeps runs independent of the wall clock.
    Option<Duration> fixed_budget;
};

/// Runs systems on their worlds over time, in an order derived from what they declare: within a phase, explicit orders
/// (`After`, `Before`, `orderSets`) first, then a system writing a type runs before every system reading it, reading a
/// derived type reading its derivation's inputs and a system reading what its run conditions read, and systems nothing
/// orders run in the order added. A world is used by one schedule at a time.
class Schedule {
public:
    explicit Schedule(ScheduleOptions options = {});
    Schedule(const Schedule &) = delete;
    Schedule &operator=(const Schedule &) = delete;
    ~Schedule();

    /// Adds system `S`, built from `world` and `args`, to run on `world`. Fails, adding nothing, when it reads a
    /// derived type no derivation of the world derives, or when it writes a type another system of its phase writes, or
    /// closes a cycle, unless `After` orders them; the message names the systems.
    template <typename S, typename... Args>
    Result<std::reference_wrapper<S>, std::string> add(World &world, Args &&...args) {
        static_assert(std::is_base_of_v<SystemBase, S>, "a system derives from System");
        auto system = std::make_unique<S>(world, std::forward<Args>(args)...);
        S &added = *system;
        auto inserted = insert(std::move(system), &world);
        if (!inserted) {
            return Err(std::move(inserted).unwrap_err());
        }
        return Ok(std::ref(added));
    }

    /// Adds a system built elsewhere, as a binding does, to run on `world`, which may be null when it declares no
    /// access; see the other `add`.
    Result<std::reference_wrapper<SystemBase>, std::string> add(std::unique_ptr<SystemBase> system, World *world);

    /// Destroys the system, at the end of the run if one is running.
    void remove(const SystemBase &system);

    /// Destroys every system now and restarts the clock.
    void clear();

    /// Changes the step of the `Fixed` system, from its last step on, also from within a run.
    Result<Unit, std::string> setFixedStep(const SystemBase &system, Duration step);

    /// Changes `ScheduleOptions::fixed_budget`, also from within a run.
    void setFixedBudget(Option<Duration> budget) { options_.fixed_budget = budget; }
    /// Changes `ScheduleOptions::max_fixed_steps`, also from within a run.
    void setMaxFixedSteps(u32 steps) { options_.max_fixed_steps = steps; }

    /// Makes the game clock follow the `TimeControl` of `entity`, read at the start of each run; until then it follows
    /// the real clock.
    Result<Unit, std::string> setTimeControl(const World &world, Entity entity);

    /// Orders the sets `Ss` one after another: each system of a set, in every phase, before each of the next. Fails,
    /// ordering nothing, when that closes a cycle with the orders already given.
    template <typename... Ss> Result<Unit, std::string> orderSets() { return orderSets({typeName<Ss>()...}); }
    Result<Unit, std::string> orderSets(std::vector<std::string> sets);

    /// Runs the system or set `Target`, including systems added later, only while `condition`, a pure function over
    /// an `Access<R>` of `world`, holds, each time one of its systems would run; a skipped `Fixed` system's step is
    /// consumed. The condition orders as one more read of each system it guards. Fails, adding nothing, when it reads
    /// a derived type no derivation of `world` derives, or its reads close a cycle.
    template <typename Target, typename R, typename F> Result<Unit, std::string> runIf(World &world, F condition) {
        using Context = Access<R, Writes<>>;
        SystemDeclaration declaration;
        declaration.reads = Context::readNames();
        declaration.derived = detail::derivedNames(R{});
        return runIf(typeName<Target>(), std::move(declaration), &world,
                     [condition = std::move(condition)](World *on) -> Result<bool, std::string> {
                         const Context context(*on);
                         return Ok(static_cast<bool>(condition(context)));
                     });
    }
    /// A condition declared at run time, as a binding declares one; `declaration` gives its reads only, and `world`
    /// may be null when it reads nothing. A condition's error fails the run.
    Result<Unit, std::string> runIf(std::string target, SystemDeclaration declaration, World *world,
                                    std::function<Result<bool, std::string>(World *)> condition);

    /// Advances the real clock by `step` and the game clock as its `TimeControl` says: runs each `Fixed` system once
    /// per whole step of its own the game time since its last run holds, up to `max_fixed_steps`, the steps of all of
    /// them in the order of their times and, at one time, in the phase's order; then the `Frame` systems, then the
    /// `Present` ones. Fails, running nothing, when the `TimeControl` cannot be read or its scale is negative or not
    /// finite, and stops at the first system that fails, naming it.
    Result<Unit, std::string> run(Duration step);

    /// The names of the systems of `phase` in the order they run.
    std::vector<std::string> order(Phase phase) const;

    const Clock &clock() const { return clock_; }

private:
    struct Entry;
    struct Condition {
        std::string target;
        World *world{nullptr};
        /// Named for the condition, with its reads.
        SystemDeclaration declaration;
        std::function<Result<bool, std::string>(World *)> test;
    };

    Result<std::reference_wrapper<SystemBase>, std::string> insert(std::unique_ptr<SystemBase> system, World *world);
    /// The run order of `phase`'s systems, with `added` among them when not null.
    Result<std::vector<Entry *>, std::string> planPhase(Phase phase, Entry *added) const;
    /// Plans every phase again after a change of orders or conditions.
    Result<Unit, std::string> replan();
    Result<std::vector<usize>, std::string> plan(const std::vector<Entry *> &systems) const;
    bool explicitlyBefore(const Entry &first, const Entry &second) const;
    /// The factor of the real step the game clock advances by this run.
    Result<f64, std::string> gameScale() const;
    Result<Unit, std::string> runFixed();
    Result<Unit, std::string> runPhase(Phase phase, const Clock &clock);
    Result<Unit, std::string> runEntry(Entry &entry, const Clock &clock);
    bool isRemoved(const Entry &entry) const;
    void applyRemovals();

    ScheduleOptions options_;
    Clock clock_;
    struct TimeSource {
        const World *world;
        Entity entity;
    };
    Option<TimeSource> time_control_;
    // In the order added.
    std::vector<std::unique_ptr<Entry>> systems_;
    std::vector<Condition> conditions_;
    // Each set of a pair before the other.
    std::vector<std::pair<std::string, std::string>> set_orders_;
    // Per phase, the systems in run order.
    std::array<std::vector<Entry *>, 3> order_;
    std::vector<const SystemBase *> removed_;
    bool running_{false};
};

/// The system a schedule is running on this thread and the world it runs on, for checks a binding makes at run time;
/// none between systems.
struct RunningSystem {
    const SystemDeclaration *declaration;
    World *world;
};
Option<RunningSystem> runningSystem();

/// Whether the running system, if any, may read, or write, the type named `type` of `world`: it declares the type, or
/// is structural on that world.
Result<Unit, std::string> checkRead(const World &world, std::string_view type);
Result<Unit, std::string> checkWrite(const World &world, std::string_view type);
/// Whether the running system, if any, may publish the events named `name` on `world`.
Result<Unit, std::string> checkPublish(const World &world, std::string_view name);
/// Whether the running system, if any, may reach the whole of `world`, as creating and destroying entities does: it is
/// structural on that world.
Result<Unit, std::string> checkStructural(const World &world);
/// Whether the running system, if any, may act outside the process: it is a present or structural system.
Result<Unit, std::string> checkEffect();

} // namespace vernon::world

#endif
