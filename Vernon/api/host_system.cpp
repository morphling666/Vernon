#include "api/host_system.h"

#include "api/access.h"
#include "api/c_values.h"
#include "api/components.h"
#include "api/generated/vernon_engine_api_impl.h"
#include "api/host_app.h"
#include "utils/format.hpp"

#include <nlohmann/json.hpp>

#include <optional>

namespace vernon::api {
namespace {

constexpr const char *system_key = "vernon_system";

/// The meta value `key` of the class as JSON; none without it. Meta values are JSON text (VernonDSL `vd.meta`).
Result<Option<nlohmann::json>, std::string> classMeta(const VhType &type, const char *key) {
    const char *text = vh_find_meta(type.meta, type.meta_count, key);
    if (text == nullptr) {
        return Ok(Option<nlohmann::json>{});
    }
    nlohmann::json value = nlohmann::json::parse(text, nullptr, false);
    if (value.is_discarded()) {
        return Err(utils::format("{}: meta {} is no JSON: {}", type.name, key, text));
    }
    return Ok(Option<nlohmann::json>(std::move(value)));
}

Result<std::string, std::string> metaString(const VhType &type, const char *key, const nlohmann::json &value) {
    if (!value.is_string()) {
        return Err(utils::format("{}: meta {} is {}, not a string", type.name, key, value.dump()));
    }
    return Ok(value.get<std::string>());
}

/// A meta value naming one or more systems or sets: a string, or a tuple of them.
Result<std::vector<std::string>, std::string> metaNames(const VhType &type, const char *key) {
    auto meta = classMeta(type, key);
    if (!meta) {
        return Err(std::move(meta).unwrap_err());
    }
    std::vector<std::string> names;
    if (!meta.unwrap()) {
        return Ok(std::move(names));
    }
    const nlohmann::json &value = *meta.unwrap();
    if (value.is_string()) {
        names.push_back(value.get<std::string>());
        return Ok(std::move(names));
    }
    if (!value.is_array()) {
        return Err(utils::format("{}: meta {} is {}, not a name or a tuple of names", type.name, key, value.dump()));
    }
    for (const nlohmann::json &item : value) {
        auto name = metaString(type, key, item);
        if (!name) {
            return Err(std::move(name).unwrap_err());
        }
        names.push_back(std::move(name).unwrap());
    }
    return Ok(std::move(names));
}

Result<world::Phase, std::string> phaseOf(const VhType &type) {
    auto meta = classMeta(type, system_key);
    if (!meta) {
        return Err(std::move(meta).unwrap_err());
    }
    if (!meta.unwrap()) {
        return Err(utils::format("{} is no system: it has no {} meta", type.name, system_key));
    }
    auto phase = metaString(type, system_key, *meta.unwrap());
    if (!phase) {
        return Err(std::move(phase).unwrap_err());
    }
    if (phase.unwrap() == "fixed") {
        return Ok(world::Phase::Fixed);
    }
    if (phase.unwrap() == "frame") {
        return Ok(world::Phase::Frame);
    }
    if (phase.unwrap() == "present") {
        return Ok(world::Phase::Present);
    }
    return Err(utils::format("{}: {} is {}, not fixed, frame or present", type.name, system_key, phase.unwrap()));
}

bool isNamed(const VhType *type, VhKind kind, const char *name) {
    return type != nullptr && type->kind == static_cast<u32>(kind) && type->name != nullptr &&
           std::strcmp(type->name, name) == 0;
}

/// The class's `run(self, access: Access, clock: Clock) -> None`, or a structural system's `run(self, world: World,
/// clock: Clock) -> None`, its Clock the engine's layout; a view's takes a `ui: Ui` last.
Result<const VhFunction *, std::string> runMethod(const VhType &type, bool view, bool structural) {
    const VhFunction *run = vh_find_method(&type, "run");
    const char *reached = structural ? "World" : "Access";
    const std::string signature = utils::format("run(self, {}: {}, clock: Clock{}) -> None",
                                                structural ? "world" : "access", reached, view ? "[, ui: Ui]" : "");
    const auto refused = [&type, &signature](std::string_view why) {
        return Err(utils::format("{}.run must be `{}`: {}", type.name, signature, why));
    };
    if (run == nullptr || run->address == nullptr) {
        return refused("the class has no public run method");
    }
    const bool takes_ui = view && run->param_count == 3;
    if ((run->param_count != 2 && !takes_ui) || run->result != nullptr) {
        return refused("it takes or returns something else");
    }
    if (!isNamed(run->params[0].type, VH_KIND_HANDLE, reached)) {
        return refused(structural ? "a structural system reaches the whole World"
                                  : "a system that is not structural reaches its world through its Access");
    }
    const VhType *clock = run->params[1].type;
    const VhType *engine_clock = libraryType("Clock");
    if (!isNamed(clock, VH_KIND_STRUCT, "Clock") || engine_clock == nullptr ||
        clock->layout_hash != engine_clock->layout_hash) {
        return refused("its second parameter is no Engine API Clock");
    }
    if (takes_ui && !isNamed(run->params[2].type, VH_KIND_HANDLE, "Ui")) {
        return refused("its third parameter is no Ui");
    }
    return Ok(run);
}

/// The component a call reaches, by schema Struct name: a generic accessor's bound Struct, or an accessor's
/// `accesses`; none for a call that accesses no component, as one moving a Host class instance in.
Result<Option<std::string>, std::string> accessedComponent(const VhCall &call) {
    if (call.type != nullptr) {
        if (call.type->kind != VH_KIND_STRUCT) {
            return Ok(Option<std::string>{});
        }
        return Ok(Option<std::string>(std::string(call.type->name)));
    }
    const char *accesses = vh_find_meta(call.meta, call.meta_count, "accesses");
    if (accesses == nullptr) {
        return Ok(Option<std::string>{});
    }
    nlohmann::json value = nlohmann::json::parse(accesses, nullptr, false);
    if (!value.is_string()) {
        return Err(utils::format("{}: meta accesses is {}, not a Struct name", call.symbol, accesses));
    }
    return Ok(Option<std::string>(value.get<std::string>()));
}

/// Whether a call reads the engine's viewport input: an input function names the ViewportInput events.
Result<bool, std::string> readsInputs(const VhCall &call) {
    const char *events = vh_find_meta(call.meta, call.meta_count, "events");
    if (events == nullptr) {
        return Ok(false);
    }
    nlohmann::json value = nlohmann::json::parse(events, nullptr, false);
    if (!value.is_string() || value.get<std::string>() != "ViewportInput") {
        return Err(utils::format("{}: meta events is {}, not \"ViewportInput\"", call.symbol, events));
    }
    return Ok(true);
}

const std::string &inputEventName() {
    static const std::string name = world::eventName<ui::ViewportInput>();
    return name;
}

} // namespace

Result<vh::Instance, std::string> newHostInstance(const VhType &type) {
    const std::string before = lastEngineError();
    std::optional<vh::Instance> made;
    if (const int32_t status = vh::Instance::create(type, made); status != 0) {
        return Err(hostFailure(utils::format("{}.__init__", type.name), status, before));
    }
    return Ok(std::move(*made));
}

bool isHostSystem(const VhType &type) {
    return type.kind == VH_KIND_CLASS && vh_find_meta(type.meta, type.meta_count, system_key) != nullptr;
}

namespace {

/// A Host system class as `HostSystem` runs it.
struct Declared {
    world::SystemDeclaration declaration;
    const VhFunction *run;
    bool takes_ui;
    bool reads_inputs;
};

Result<Declared, std::string> declare(const VhType &type) {
    world::SystemDeclaration declaration;
    declaration.name = type.name;
    auto phase = phaseOf(type);
    if (!phase) {
        return Err(std::move(phase).unwrap_err());
    }
    declaration.phase = phase.unwrap();
    for (const auto &[key, names] : {std::pair{"sets", &declaration.sets}, std::pair{"after", &declaration.after},
                                     std::pair{"before", &declaration.before}}) {
        auto read = metaNames(type, key);
        if (!read) {
            return Err(std::move(read).unwrap_err());
        }
        *names = std::move(read).unwrap();
    }
    auto structural = classMeta(type, "structural");
    if (!structural) {
        return Err(std::move(structural).unwrap_err());
    }
    if (structural.unwrap()) {
        if (!structural.unwrap()->is_boolean()) {
            return Err(utils::format("{}: meta structural is {}, not a bool", type.name, structural.unwrap()->dump()));
        }
        declaration.structural = structural.unwrap()->get<bool>();
    }
    auto run = runMethod(type, declaration.phase == world::Phase::Present, declaration.structural);
    if (!run) {
        return Err(std::move(run).unwrap_err());
    }
    auto fixed_step = classMeta(type, "fixed_step");
    if (!fixed_step) {
        return Err(std::move(fixed_step).unwrap_err());
    }
    if (fixed_step.unwrap()) {
        if (!fixed_step.unwrap()->is_number()) {
            return Err(utils::format("{}: meta fixed_step is {}, not seconds", type.name, fixed_step.unwrap()->dump()));
        }
        declaration.fixed_step = Duration(fixed_step.unwrap()->get<f64>());
    }

    std::vector<std::string> reads;
    std::vector<std::string> writes;
    bool reads_inputs = false;
    const VhFunction &method = *run.unwrap();
    for (u32 index = 0; index < method.call_count; ++index) {
        const VhCall &call = *vh_call_at(&method, index);
        auto inputs = readsInputs(call);
        if (!inputs) {
            return Err(std::move(inputs).unwrap_err());
        }
        reads_inputs = reads_inputs || inputs.unwrap();
        auto component = accessedComponent(call);
        if (!component) {
            return Err(std::move(component).unwrap_err());
        }
        if (component.unwrap()) {
            // A structural system reaches every component and lists none.
            if (!declaration.structural) {
                (call.effect == VH_EFFECT_READ ? reads : writes).push_back(*component.unwrap());
            }
            continue;
        }
        // The checks the Engine API makes at each call (api/impl/effects_impl.cpp), made once when the system is added.
        if (call.effect == VH_EFFECT_WRITE && !declaration.structural) {
            return Err(utils::format("{}.run calls {}, which creates or destroys entities, so the system is structural",
                                     type.name, call.symbol));
        }
        if (call.effect == VH_EFFECT_IO && !declaration.structural && declaration.phase != world::Phase::Present) {
            return Err(utils::format("{}.run calls {}, which acts outside the process, so the system is present or "
                                     "structural",
                                     type.name, call.symbol));
        }
    }
    if (auto declared = declareComponents(declaration, reads, writes); !declared) {
        return Err(std::move(declared).unwrap_err());
    }
    // A structural system reads every event of its world and lists none.
    if (reads_inputs && !declaration.structural) {
        declaration.reads.push_back(inputEventName());
    }
    const bool takes_ui = method.param_count == 3;
    return Ok(Declared{std::move(declaration), run.unwrap(), takes_ui, reads_inputs});
}

} // namespace

Result<world::SystemDeclaration, std::string> hostSystemDeclaration(const VhType &type) {
    auto declared = declare(type);
    if (!declared) {
        return Err(std::move(declared).unwrap_err());
    }
    return Ok(std::move(declared).unwrap().declaration);
}

HostSystem::HostSystem(Application &app, vh::Instance instance, world::SystemDeclaration declaration, const void *run,
                       bool view, VernonEngineWorld world)
    : app_(app), instance_(std::move(instance)), declaration_(std::move(declaration)), run_(run), view_(view),
      world_(world) {}

Result<std::unique_ptr<HostSystem>, std::string> HostSystem::create(Application &app, vh::Instance instance,
                                                                    world::World &world) {
    auto declared = declare(instance.type());
    if (!declared) {
        return Err(std::move(declared).unwrap_err());
    }
    Declared &made = declared.unwrap();
    std::unique_ptr<HostSystem> system(new HostSystem(app, std::move(instance), std::move(made.declaration),
                                                      made.run->address, made.takes_ui,
                                                      impl::handles::handle_of(world)));
    if (made.reads_inputs) {
        system->inputs_ = world.eventQueue<ui::ViewportInput>(inputEventName()).openCursor();
    }
    return Ok(std::move(system));
}

HostSystem::~HostSystem() {
    // The world may be destroyed first; its queues, the cursor among them, went with it.
    if (world::World *world = impl::handles::find(world_); world != nullptr && inputs_) {
        world->eventQueue<ui::ViewportInput>(inputEventName()).closeCursor(*inputs_);
    }
}

template <typename Reached>
int32_t HostSystem::call(Reached reached, const VernonEngineClock &clock, const HostRun &run) {
    void *self = instance_.data();
    void *address = const_cast<void *>(run_);
    return view_ ? reinterpret_cast<ViewRun<Reached>>(address)(self, reached, &clock, uiHandle(run))
                 : reinterpret_cast<Run<Reached>>(address)(self, reached, &clock);
}

Result<Unit, std::string> HostSystem::execute(world::World *world, const world::Clock &clock) {
    const VernonEngineClock seen{clock.time.count(), clock.step.count(), clock.real_time.count(),
                                 clock.real_step.count()};
    HostRun run;
    run.world = world;
    std::vector<ui::ViewportInput> inputs;
    if (inputs_) {
        world->eventQueue<ui::ViewportInput>(inputEventName())
            .read(*inputs_, [&inputs](const ui::ViewportInput &input) { inputs.push_back(input); });
        run.inputs = &inputs;
    }
    Option<ui::Ui> builder;
    std::vector<ui::Ui::Scope> open;
    if (view_) {
        GUI *gui = app_.getGUI();
        builder.emplace(gui != nullptr ? gui->host() : windowless_, *world);
        run.ui = &*builder;
        run.open = &open;
    }
    const std::string before = lastEngineError();
    int32_t status = 0;
    {
        HostRunScope current(run);
        status = declaration_.structural ? call(world_, seen, run) : call(systemAccess(), seen, run);
    }
    // Containers close innermost first, as their scopes would have.
    const usize left_open = open.size();
    while (!open.empty()) {
        open.pop_back();
    }
    // The schedule's error names the system.
    if (status != 0) {
        return Err(hostFailure("run", status, before));
    }
    if (left_open != 0) {
        return Err(utils::format("run left {} containers open; each ui_window needs a ui_end", left_open));
    }
    return Ok(unit);
}

} // namespace vernon::api
