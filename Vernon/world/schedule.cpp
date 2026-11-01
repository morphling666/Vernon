#include "schedule.h"

#include <algorithm>
#include <chrono>
#include <cmath>

namespace vernon::world {
namespace {

thread_local Option<RunningSystem> running_system;

/// Marks a system as running on this thread for as long as it lives.
class RunningScope {
public:
    explicit RunningScope(RunningSystem running) { running_system = running; }
    RunningScope(const RunningScope &) = delete;
    RunningScope &operator=(const RunningScope &) = delete;
    ~RunningScope() { running_system = none; }
};

bool contains(const std::vector<std::string> &names, std::string_view name) {
    return std::find(names.begin(), names.end(), name) != names.end();
}

/// The first type both lists name, if any.
Option<std::string> common(const std::vector<std::string> &a, const std::vector<std::string> &b) {
    for (const std::string &name : a) {
        if (contains(b, name)) {
            return name;
        }
    }
    return none;
}

std::string_view phaseName(Phase phase) {
    switch (phase) {
    case Phase::Fixed:
        return "fixed";
    case Phase::Frame:
        return "frame";
    case Phase::Present:
        break;
    }
    return "present";
}

/// What a system reads of one world, for ordering.
struct WorldReads {
    const World *world;
    std::vector<std::string> types;
};

/// `reads` with, for each derived type, the inputs of its derivation, transitively.
std::vector<std::string> expanded(const World *world, std::vector<std::string> reads) {
    for (usize at = 0; world != nullptr && at < reads.size(); ++at) {
        if (auto inputs = world->derivationInputs(reads[at])) {
            for (std::string &input : *inputs) {
                if (!contains(reads, input)) {
                    reads.push_back(std::move(input));
                }
            }
        }
    }
    return reads;
}

Result<Unit, std::string> checkDerived(const SystemDeclaration &declared, const World *world) {
    if (world == nullptr && !declared.reads.empty()) {
        return Err(declared.name + " reads components but runs on no world");
    }
    for (const std::string &type : declared.derived) {
        if (!world->derivationInputs(type)) {
            return Err(declared.name + " reads " + type + ", which no derivation of its world derives");
        }
    }
    return Ok(unit);
}

} // namespace

struct Schedule::Entry {
    std::unique_ptr<SystemBase> system;
    World *world{nullptr};
    SystemDeclaration declaration;
    /// A fixed system's timeline: its steps end at `origin + k * fixed_step` for k > 0, of which it has run `steps`;
    /// a change of its step restarts the timeline at its last step.
    Duration fixed_step{0};
    Duration origin{0};
    u64 steps{0};
    /// The steps it has run in the current run, against `max_fixed_steps`.
    u32 steps_this_run{0};

    /// Whether `name` names the system or one of its sets.
    bool isNamed(const std::string &name) const { return declaration.name == name || contains(declaration.sets, name); }
    Duration nextStepTime() const { return origin + static_cast<f64>(steps + 1) * fixed_step; }
    /// The steps whose end `time` reaches. The tolerance keeps whole steps, summed in floating point, from losing the
    /// last one.
    u64 stepsBy(Duration time) const {
        return static_cast<u64>(std::max(0.0, std::floor((time - origin) / fixed_step + 1e-9)));
    }
};

Schedule::Schedule(ScheduleOptions options) : options_(options) {
    VERNON_EXPECT(options_.fixed_step.count() > 0.0, "a schedule's fixed step is positive");
}

Schedule::~Schedule() = default;

Result<std::reference_wrapper<SystemBase>, std::string> Schedule::add(std::unique_ptr<SystemBase> system,
                                                                      World *world) {
    return insert(std::move(system), world);
}

Result<std::reference_wrapper<SystemBase>, std::string> Schedule::insert(std::unique_ptr<SystemBase> system,
                                                                         World *world) {
    if (running_) {
        return Err(std::string("systems are added between runs, not during one"));
    }
    auto entry = std::make_unique<Entry>();
    entry->declaration = system->declaration();
    entry->system = std::move(system);
    entry->world = world;
    SystemDeclaration &declared = entry->declaration;
    for (const std::string &written : declared.writes) {
        if (!contains(declared.reads, written)) {
            declared.reads.push_back(written);
        }
    }
    if (declared.phase == Phase::Present &&
        (declared.structural || !declared.writes.empty() || !declared.publishes.empty())) {
        return Err(declared.name +
                   " is a present system, which writes no component, publishes no event and creates no " + "entity");
    }
    if (declared.structural && !declared.publishes.empty()) {
        return Err(declared.name + " is structural, so it publishes every event and lists none");
    }
    if (declared.fixed_step && declared.phase != Phase::Fixed) {
        return Err(declared.name + " declares a fixed step but runs in the " + std::string(phaseName(declared.phase)) +
                   " phase");
    }
    if (declared.fixed_step && declared.fixed_step->count() <= 0.0) {
        return Err(declared.name + " declares a fixed step that is not positive");
    }
    entry->fixed_step = declared.fixed_step.value_or(options_.fixed_step);
    entry->origin = clock_.time;
    if (auto checked = checkDerived(declared, world); !checked) {
        return Err(std::move(checked).unwrap_err());
    }

    auto planned = planPhase(declared.phase, entry.get());
    if (!planned) {
        return Err(std::move(planned).unwrap_err());
    }
    order_[static_cast<usize>(declared.phase)] = std::move(planned).unwrap();
    SystemBase &added = *entry->system;
    systems_.push_back(std::move(entry));
    return Ok(std::ref(added));
}

Result<Unit, std::string> Schedule::orderSets(std::vector<std::string> sets) {
    if (running_) {
        return Err(std::string("sets are ordered between runs, not during one"));
    }
    for (usize i = 0; i < sets.size(); ++i) {
        if (std::find(sets.begin() + static_cast<std::ptrdiff_t>(i + 1), sets.end(), sets[i]) != sets.end()) {
            return Err("set " + sets[i] + " is ordered after itself");
        }
    }
    const usize given = set_orders_.size();
    for (usize i = 1; i < sets.size(); ++i) {
        set_orders_.emplace_back(sets[i - 1], sets[i]);
    }
    auto planned = replan();
    if (!planned) {
        set_orders_.resize(given);
    }
    return planned;
}

Result<Unit, std::string> Schedule::runIf(std::string target, SystemDeclaration declaration, World *world,
                                          std::function<Result<bool, std::string>(World *)> condition) {
    if (running_) {
        return Err(std::string("run conditions are added between runs, not during one"));
    }
    declaration.name = "the condition on " + target;
    if (declaration.structural || !declaration.writes.empty() || !declaration.publishes.empty()) {
        return Err(declaration.name + " writes, but a run condition only reads");
    }
    if (auto checked = checkDerived(declaration, world); !checked) {
        return checked;
    }
    conditions_.push_back(Condition{std::move(target), world, std::move(declaration), std::move(condition)});
    auto planned = replan();
    if (!planned) {
        conditions_.pop_back();
    }
    return planned;
}

Result<std::vector<Schedule::Entry *>, std::string> Schedule::planPhase(Phase phase, Entry *added) const {
    // Planned in the order added, so that systems nothing orders keep it.
    std::vector<Entry *> candidates;
    for (const auto &entry : systems_) {
        if (entry->declaration.phase == phase) {
            candidates.push_back(entry.get());
        }
    }
    if (added != nullptr) {
        candidates.push_back(added);
    }
    auto planned = plan(candidates);
    if (!planned) {
        return Err(std::move(planned).unwrap_err());
    }
    std::vector<Entry *> ordered;
    for (const usize index : planned.unwrap()) {
        ordered.push_back(candidates[index]);
    }
    return Ok(std::move(ordered));
}

Result<Unit, std::string> Schedule::replan() {
    std::array<std::vector<Entry *>, 3> orders;
    for (usize phase = 0; phase < orders.size(); ++phase) {
        auto planned = planPhase(static_cast<Phase>(phase), nullptr);
        if (!planned) {
            return Err(std::move(planned).unwrap_err());
        }
        orders[phase] = std::move(planned).unwrap();
    }
    order_ = std::move(orders);
    return Ok(unit);
}

bool Schedule::explicitlyBefore(const Entry &first, const Entry &second) const {
    const auto names = [](const Entry &entry, const std::vector<std::string> &listed) {
        return std::any_of(listed.begin(), listed.end(), [&](const std::string &name) { return entry.isNamed(name); });
    };
    return names(first, second.declaration.after) || names(second, first.declaration.before) ||
           std::any_of(set_orders_.begin(), set_orders_.end(),
                       [&](const auto &order) { return first.isNamed(order.first) && second.isNamed(order.second); });
}

Result<std::vector<usize>, std::string> Schedule::plan(const std::vector<Entry *> &systems) const {
    const usize count = systems.size();
    // Each system's reads per world: its own, then its run conditions'.
    std::vector<std::vector<WorldReads>> reads(count);
    for (usize index = 0; index < count; ++index) {
        const Entry &entry = *systems[index];
        reads[index].push_back(WorldReads{entry.world, expanded(entry.world, entry.declaration.reads)});
        for (const Condition &condition : conditions_) {
            if (entry.isNamed(condition.target)) {
                reads[index].push_back(
                    WorldReads{condition.world, expanded(condition.world, condition.declaration.reads)});
            }
        }
    }
    // Whether two systems reach a common world, a system on no world reaching every one.
    const auto meet = [&](usize i, usize j) {
        for (const WorldReads &a : reads[i]) {
            for (const WorldReads &b : reads[j]) {
                if (a.world == nullptr || b.world == nullptr || a.world == b.world) {
                    return true;
                }
            }
        }
        return false;
    };
    std::vector<std::vector<usize>> later(count);
    std::vector<usize> earlier(count, 0);
    const auto order = [&](usize first, usize second) {
        later[first].push_back(second);
        ++earlier[second];
    };
    for (usize i = 0; i < count; ++i) {
        for (usize j = i + 1; j < count; ++j) {
            const Entry &a = *systems[i];
            const Entry &b = *systems[j];
            const std::string &an = a.declaration.name;
            const std::string &bn = b.declaration.name;
            const bool a_first = explicitlyBefore(a, b);
            const bool b_first = explicitlyBefore(b, a);
            if (a_first && b_first) {
                return Err(an + " and " + bn + " are each ordered before the other");
            }
            if (a_first) {
                order(i, j);
                continue;
            }
            if (b_first) {
                order(j, i);
                continue;
            }
            if (a.declaration.structural || b.declaration.structural) {
                if (meet(i, j)) {
                    order(i, j);
                }
                continue;
            }
            // A barrier on `world` added between them already orders them as added there.
            const auto barred = [&](const World *world) {
                return std::any_of(systems.begin() + static_cast<std::ptrdiff_t>(i + 1),
                                   systems.begin() + static_cast<std::ptrdiff_t>(j), [&](const Entry *between) {
                                       return between->declaration.structural &&
                                              (between->world == nullptr || between->world == world);
                                   });
            };
            // The first type `writer` writes, or event name it publishes, that `reader` reads on the writer's world.
            const auto written = [&](const Entry &writer, usize reader) -> Option<std::string> {
                if (writer.world == nullptr || barred(writer.world)) {
                    return none;
                }
                for (const WorldReads &read : reads[reader]) {
                    if (read.world == writer.world) {
                        if (auto type = common(writer.declaration.writes, read.types)) {
                            return type;
                        }
                        if (auto name = common(writer.declaration.publishes, read.types)) {
                            return name;
                        }
                    }
                }
                return none;
            };
            if (a.world == b.world && a.world != nullptr && !barred(a.world)) {
                if (auto both = common(a.declaration.writes, b.declaration.writes)) {
                    return Err(an + " and " + bn + " both write " + *both + "; an After declaration orders them");
                }
            }
            const Option<std::string> a_to_b = written(a, j);
            const Option<std::string> b_to_a = written(b, i);
            if (a_to_b && b_to_a) {
                return Err(an + " writes " + *a_to_b + ", which " + bn + " reads, and " + bn + " writes " + *b_to_a +
                           ", which " + an + " reads; an After declaration orders them");
            }
            if (a_to_b) {
                order(i, j);
            } else if (b_to_a) {
                order(j, i);
            }
        }
    }
    // Kahn's algorithm, taking the earliest added ready system each time.
    std::vector<usize> result;
    std::vector<bool> done(count, false);
    while (result.size() < count) {
        usize next = count;
        for (usize index = 0; index < count; ++index) {
            if (!done[index] && earlier[index] == 0) {
                next = index;
                break;
            }
        }
        if (next == count) {
            std::string names;
            for (usize index = 0; index < count; ++index) {
                if (!done[index]) {
                    names += (names.empty() ? "" : ", ") + systems[index]->declaration.name;
                }
            }
            return Err("systems " + names + " order one another in a cycle of their orders, reads and writes");
        }
        done[next] = true;
        result.push_back(next);
        for (const usize after : later[next]) {
            --earlier[after];
        }
    }
    return Ok(std::move(result));
}

void Schedule::remove(const SystemBase &system) {
    removed_.push_back(&system);
    if (!running_) {
        applyRemovals();
    }
}

void Schedule::applyRemovals() {
    for (const SystemBase *system : removed_) {
        for (auto &phase : order_) {
            phase.erase(std::remove_if(phase.begin(), phase.end(),
                                       [&](const Entry *entry) { return entry->system.get() == system; }),
                        phase.end());
        }
        systems_.erase(std::remove_if(systems_.begin(), systems_.end(),
                                      [&](const auto &entry) { return entry->system.get() == system; }),
                       systems_.end());
    }
    removed_.clear();
}

void Schedule::clear() {
    VERNON_EXPECT(!running_, "a schedule is cleared between runs");
    for (auto &phase : order_) {
        phase.clear();
    }
    systems_.clear();
    removed_.clear();
    conditions_.clear();
    set_orders_.clear();
    clock_ = Clock{};
    time_control_ = none;
}

Result<Unit, std::string> Schedule::setTimeControl(const World &world, Entity entity) {
    if (running_) {
        return Err(std::string("the time control is set between runs, not during one"));
    }
    if (!world.alive(entity)) {
        return Err(std::string("the time control's entity is not alive"));
    }
    time_control_ = TimeSource{&world, entity};
    return Ok(unit);
}

Result<f64, std::string> Schedule::gameScale() const {
    if (!time_control_) {
        return Ok(1.0);
    }
    auto control = time_control_->world->get<TimeControl>(time_control_->entity);
    if (!control) {
        return Err(std::string("the time control's entity is dead or holds no TimeControl"));
    }
    const TimeControl &read = control->get();
    if (!std::isfinite(read.scale) || read.scale < 0.0) {
        return Err("the time scale " + std::to_string(read.scale) + " is negative or not finite");
    }
    return Ok(read.paused ? 0.0 : read.scale);
}

Result<Unit, std::string> Schedule::setFixedStep(const SystemBase &system, Duration step) {
    const auto found = std::find_if(systems_.begin(), systems_.end(),
                                    [&](const auto &entry) { return entry->system.get() == &system; });
    if (found == systems_.end()) {
        return Err(std::string("the system is not in the schedule"));
    }
    Entry &entry = **found;
    if (entry.declaration.phase != Phase::Fixed) {
        return Err(entry.declaration.name + " is not a fixed system");
    }
    if (step.count() <= 0.0) {
        return Err(entry.declaration.name + "'s fixed step is not positive");
    }
    entry.origin += static_cast<f64>(entry.steps) * entry.fixed_step;
    entry.steps = 0;
    entry.fixed_step = step;
    entry.declaration.fixed_step = step;
    return Ok(unit);
}

Result<Unit, std::string> Schedule::run(Duration step) {
    if (running_) {
        return Err(std::string("a schedule runs from within one of its systems"));
    }
    auto scale = gameScale();
    if (!scale) {
        return Err(std::move(scale).unwrap_err());
    }
    running_ = true;
    clock_.real_time += step;
    clock_.real_step = step;
    clock_.step = scale.unwrap() * step;
    clock_.time += clock_.step;
    Result<Unit, std::string> outcome = runFixed();
    if (outcome) {
        outcome = runPhase(Phase::Frame, clock_);
    }
    if (outcome) {
        outcome = runPhase(Phase::Present, clock_);
    }
    running_ = false;
    applyRemovals();
    return outcome;
}

Result<Unit, std::string> Schedule::runFixed() {
    const std::vector<Entry *> &fixed = order_[static_cast<usize>(Phase::Fixed)];
    for (Entry *entry : fixed) {
        entry->steps_this_run = 0;
    }
    // Steps ending within this tolerance of one another are at one time, and run in the phase's order.
    constexpr f64 same_time = 1e-9;
    const auto start = std::chrono::steady_clock::now();
    const auto spent = [&] {
        return options_.fixed_budget && std::chrono::duration<f64>(std::chrono::steady_clock::now() - start).count() >=
                                            options_.fixed_budget->count();
    };
    while (true) {
        Entry *next = nullptr;
        for (Entry *entry : fixed) {
            const bool due = !isRemoved(*entry) && entry->steps_this_run < options_.max_fixed_steps &&
                             entry->stepsBy(clock_.time) > entry->steps;
            if (due && (next == nullptr || entry->nextStepTime().count() < next->nextStepTime().count() - same_time)) {
                next = entry;
            }
        }
        if (next == nullptr) {
            break;
        }
        const Clock clock{next->nextStepTime(), next->fixed_step, clock_.real_time, clock_.real_step};
        ++next->steps;
        ++next->steps_this_run;
        auto ran = runEntry(*next, clock);
        if (!ran) {
            return ran;
        }
        if (spent()) {
            break;
        }
    }
    for (Entry *entry : fixed) {
        entry->steps = std::max(entry->steps, entry->stepsBy(clock_.time));
    }
    return Ok(unit);
}

Result<Unit, std::string> Schedule::runPhase(Phase phase, const Clock &clock) {
    for (Entry *entry : order_[static_cast<usize>(phase)]) {
        if (isRemoved(*entry)) {
            continue;
        }
        auto ran = runEntry(*entry, clock);
        if (!ran) {
            return ran;
        }
    }
    return Ok(unit);
}

Result<Unit, std::string> Schedule::runEntry(Entry &entry, const Clock &clock) {
    for (const Condition &condition : conditions_) {
        if (!entry.isNamed(condition.target)) {
            continue;
        }
        Result<bool, std::string> holds = [&] {
            const RunningScope scope(RunningSystem{&condition.declaration, condition.world});
            return condition.test(condition.world);
        }();
        if (!holds) {
            return Err(condition.declaration.name + ": " + std::move(holds).unwrap_err());
        }
        if (!holds.unwrap()) {
            return Ok(unit);
        }
    }
    Result<Unit, std::string> ran = [&] {
        const RunningScope scope(RunningSystem{&entry.declaration, entry.world});
        return entry.system->execute(entry.world, clock);
    }();
    if (!ran) {
        return Err(entry.declaration.name + ": " + std::move(ran).unwrap_err());
    }
    return Ok(unit);
}

bool Schedule::isRemoved(const Entry &entry) const {
    return std::find(removed_.begin(), removed_.end(), entry.system.get()) != removed_.end();
}

std::vector<std::string> Schedule::order(Phase phase) const {
    std::vector<std::string> names;
    for (const Entry *entry : order_[static_cast<usize>(phase)]) {
        names.push_back(entry->declaration.name);
    }
    return names;
}

Option<RunningSystem> runningSystem() { return running_system; }

namespace {

bool unrestricted(const RunningSystem &running, const World &world) {
    return running.declaration->structural && (running.world == nullptr || running.world == &world);
}

Result<Unit, std::string> checkDeclared(const World &world, std::string_view type,
                                        std::vector<std::string> SystemDeclaration::*list, std::string_view verb) {
    if (!running_system || unrestricted(*running_system, world)) {
        return Ok(unit);
    }
    const SystemDeclaration &declared = *running_system->declaration;
    if (running_system->world != &world) {
        return Err(declared.name + " reaches a world it does not run on");
    }
    if (!contains(declared.*list, type)) {
        return Err(declared.name + " " + std::string(verb) + " " + std::string(type) + " without declaring it");
    }
    return Ok(unit);
}

} // namespace

Result<Unit, std::string> checkRead(const World &world, std::string_view type) {
    return checkDeclared(world, type, &SystemDeclaration::reads, "reads");
}

Result<Unit, std::string> checkWrite(const World &world, std::string_view type) {
    return checkDeclared(world, type, &SystemDeclaration::writes, "writes");
}

Result<Unit, std::string> checkPublish(const World &world, std::string_view name) {
    return checkDeclared(world, name, &SystemDeclaration::publishes, "publishes");
}

Result<Unit, std::string> checkStructural(const World &world) {
    if (!running_system || unrestricted(*running_system, world)) {
        return Ok(unit);
    }
    return Err(running_system->declaration->name +
               " reaches its whole world, as creating or destroying entities does, but is not structural");
}

Result<Unit, std::string> checkEffect() {
    if (!running_system || running_system->declaration->structural ||
        running_system->declaration->phase == Phase::Present) {
        return Ok(unit);
    }
    return Err(running_system->declaration->name + " acts outside the process in the " +
               std::string(phaseName(running_system->declaration->phase)) + " phase, before the present one");
}

} // namespace vernon::world
