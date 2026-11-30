# World design

The store of `specs/architecture.md` sections 7.1 and 7.2, migration step 4:
module `Vernon/world`, namespace `vernon::world`.

## Module boundary

- `Vernon/world` depends on `utils` and Eigen only, plus nlohmann_json for
  scene files. It must not depend on render, scene or physics, so a world
  runs headless and its tests link only the world. Other modules define
  their own component types (`MeshRenderer` in scene, `RigidBody` in
  physics).
- The world is the store: components, derivations and traits, all timeless. It
  never advances time; systems that do run in a `Schedule` over it (see
  "Systems and schedules"), which replaces `SystemGraph`
  (`arch/ecs/system.h`) in migration slice 5.

## Entities

- An entity is a dynamic set of components. `Entity` is a 32-bit index and
  a 32-bit generation; destroying an entity bumps its generation and frees
  the index, and generations start at 1, so a default `Entity` is never
  alive.
- Every entity has a `StableId`, a nonzero u64 kept in the entity table
  with a map back, so no entity lacks one. New ids come from the world's id
  stream, splitmix64 seeded by `WorldOptions::seed`: entropy by default,
  fixed by tests and replays. Scene files keep their ids.

## Components are C++ structs

- A component is a plain C++ type: default constructible, copyable and
  movable, without virtual functions or pointers into the world. There is
  no base class, macro or registration; a type's table is created the first
  time the world sees it. Snapshots (section 7.4) and undo copy components.
- Each type has its own typed table, so engine code reads and writes
  components through `world.get<T>`, `world.write<T>` and queries, never
  through a cast. Untyped tables exist only for types registered through
  the C API in step 6, which have no C++ type, and are reached only through
  it.
- How saved components name themselves and their fields is decided with
  serialization, which is not designed yet.
- Polymorphism over a closed set of types is a `std::variant` inside one
  component (`Collider` holds a sphere, box, capsule or convex hull) and
  `std::visit`. Open sets, types added by plugins, wait for step 6.

## Facts, derivations and traits

The world is a small incremental database. Facts are the authored
components: the only state saved, undone, replicated and edited.
Derivations derive components from facts and are kept current by the
store. Traits
are the kinds of thing an entity is, decided at run time by any logic and
kept as maintained member sets. ECS supplies the storage underneath; the
model above it is what removes the scheduling, staleness and lapsed-cast
bugs a plain ECS leaves to its users. Its sources are Datalog, Salsa and
differential dataflow, restricted to what stays cheap: per-entity
predicates over declared components, and derivations written as
incremental updates over change cursors.

Two layers, as in a database: the store says what the data is, and
programs change it over time.

- The store (`World`) holds components, the derivations that define
  derived components and the traits that index kinds of thing. All of it
  is declarative and timeless; the world keeps itself consistent but never
  advances time. A derivation belongs here because it is part of what its
  output means: without `TransformHierarchy`, `WorldFromLocal` means
  nothing. `world.addDerivation` is defining data, as SQL's
  `CREATE MATERIALIZED VIEW` is. It is not named `View`: a view is the
  UI's present system (specs/ui/design.md), and "derivation" matches the
  derived components it keeps, as a Datalog rule or a Nix derivation
  produces outputs from inputs and is redone when they change.
- Execution (`Schedule`) runs systems against a world on a clock:
  physics, animation, input, sinks that push to the GPU or the network.
  A schedule lives outside the world, so one world has as many schedules
  as it needs (the editor's without physics, play mode's with it, a fixed
  simulation tick, none in a test), as architecture.md section 7.6 asks.

Derivations, traits and systems declare what they touch with the same
`Reads<...>` and `Writes<...>` lists and reach the world through a
`Context` checked against them at compile time. A derivation writes only
derived components and takes no clock; a system writes only facts.

Compared with other engines: Unity DOTS (`World.Update`) and Flecs
(`ecs_progress`) keep systems in the world, so a world has one pipeline;
Bevy and Unreal Mass keep schedules apart from the store, as here. All
four compute derived data such as world transforms in a scheduled
system, so a read between that system's runs is stale (Bevy's
`PostUpdate` transform propagation), or, in Unreal's actor components,
propagate eagerly on every set. A derivation is neither: it refreshes on
read.

## Derivations

```cpp
struct WorldFromLocal {
    static constexpr bool derived = true;
    SpaceTransform transform;
};

class TransformHierarchy
    : public Derivation<TransformHierarchy, Reads<ParentFromLocal>, Writes<WorldFromLocal>> {
public:
    explicit TransformHierarchy(World &world); // opens its input cursors
    void update(Context &context);             // folds the changes since the last update
};

world.addDerivation<TransformHierarchy>();
```

- A component with `derived = true` is a derivation's output: `emplace`,
  `set`, `remove` and `write` of it do not compile, and only its
  derivation writes it, through the `Context` its `update` receives. One
  derivation derives each output; a second panics.
- A derivation is stale when one of its inputs changed after its last
  update. Reading an output (`get`, `has`, `changes`), starting the
  outermost `each`, and starting a `destroy` refresh the stale derivations
  first, so no reader sees a stale output and no system schedules a
  derivation. An input may be another derivation's output; that
  derivation refreshes before the staleness check. `refreshDerivations`
  moves the work to a chosen moment.
- Refreshes run on `const World &` reads too: derived components are a
  cache of their inputs. A world is therefore never a `const` object.
- Inside an iteration derivations do not refresh, since refreshing
  emplaces and removes rows: a visit reads derived components as of the
  iteration's start. During a destroy they do not either, so detaches read
  the world as it was.
- A refresh may add and remove output rows, so a reference to a derived
  component lasts only until the next read of that type.
- A derivation keeps state of its own (its cursors), unlike a trait.
- `Reads` and `Writes` replace `Inputs` and `Outputs` (slice 5), so a
  derivation, a trait and a system declare their data in one form. A
  derivation's `Writes` lists derived components only, a `static_assert`.

## Traits

An entity is a composition of components; a trait is a C++ class viewing
an entity as one kind of thing, holding that kind's behavior:

```cpp
class Body : public Trait<Body, Reads<AnyOf<RigidMotion, PointMotion, Articulation>>> {
public:
    using Trait::Trait;
};

class Camera : public Trait<Camera, Reads<const CameraLens, const WorldFromLocal>> {
public:
    using Trait::Trait;
    render::FrameView frameView(f64 aspect) const;
};

class FreeBody : public Trait<FreeBody, Reads<const BodyInertia, const ParentFromLocal>, Body> {
public:
    using Trait::Trait;
    // One kind of body, a positive mass, placed in world space by a rigid transform.
    static Result<Unit, std::string> accepts(const Access &access);
};

class Gadget : public Trait<Gadget, Reads<A, B, C, Optional<D>, Optional<E>>> {
public:
    using Trait::Trait;
    // A's value 1, never with E.
    static Result<Unit, std::string> accepts(const Access &access);
};
```

- `Trait<Self, Reads<...>, Base>` declares every component the trait
  reads and which it needs: a plain entry is needed, `Optional<T>` is read
  without being needed, `AnyOf<Ts...>` needs at least one of its
  components, and `const` makes any of them read-only. `Base` is the trait
  it refines, reading its base's components too. That declaration is what
  lets the store keep the trait current: a membership can change only
  when one of those components does.
- An entity is a member when every base takes it, it has what the
  trait's `Reads` needs, and, if the trait has a public static `accepts`,
  that takes it. `accepts` is any logic over the values of the components
  the trait and its bases read, returning why an entity is not one, and
  reads them through an `Access` that rejects any other at compile time.
  The store writes the reason a needed component is missing, naming its
  type, so `accepts` checks values only. `cast(world, entity)` checks now
  and returns the trait or the reason, prefixed by the entity.
- One class covers both kinds that earlier were `Trait` and `Aspect`: a
  separate presence-only class could not refine a base, a value trait
  could not say which components it needs, and every `accepts` began with
  hand-written presence checks.
- A trait refining no other needs a component (a `static_assert`):
  otherwise it would take entities with none of its components, which its
  index, fed by those components' changes, never sees.
- `Self::each(world, fn)` visits the members as of the call from an index
  the store keeps per trait, re-evaluating only the entities whose read
  components changed since. `Self::cursor(world)` and `world.changes`
  report the members that entered and left since the cursor's last read,
  net of what happened in between.
- `get`, `find`, `has` and `write` of the trait check the component
  against its reads at compile time; `write` rejects a `const` one and
  marks the component changed; `get` and `write` panic if the entity lacks
  it, for components `accepts` guarantees.
- A trait holds its world and entity and nothing else, so it copies
  freely, and state stays in components, where queries, the inspector,
  saving, undo, change tracking and Python see it. `TraitHandle::view`, the
  only way to build one, rejects a trait with members or virtual
  functions with a `static_assert`, and takes a token only `TraitHandle`
  makes, so no code builds a trait except through a cast or `each`.
- Inheritance is static: a refining trait reuses its bases' helpers and
  narrows their `accepts`, and an entity is a member of as many unrelated
  traits as it fits.
- The index evaluates through `admits`, which builds no message: a
  moving world changes `WorldFromLocal` on every moving entity each
  frame, and building a reason for every entity a trait over it rejects
  cost half of a 100k-entity frame (`VernonWorldBenchmark`). Only an
  `accepts` still builds one, for entities that have what the trait
  needs; `cast` alone pays for every message.
- A trait none of whose chain has an `accepts` is decided by presence
  alone (`byPresence`), so its index skips changed rows and re-evaluates
  only added and removed ones. The world tells a trait's own `accepts`
  from one inherited from its base by comparing the two functions, so a
  refining trait without one stays value-dependent when its base is.

## Systems and schedules

```cpp
class SkinAnimationSystem
    : public System<SkinAnimationSystem, Reads<>, Writes<ParentFromLocal>> {
public:
    explicit SkinAnimationSystem(World &world);  // opens its cursors, as a derivation does
    Result<Unit, std::string> run(const Context &context, const Clock &clock);
};

class ViewportSystem : public System<ViewportSystem, SceneViewport::Inputs> {
public:
    static constexpr Phase phase = Phase::Present;  // reads the world, writes the GPU tables
    Result<Unit, std::string> run(const Context &context, const Clock &clock);
};

class RobotControlSystem : public System<RobotControlSystem, Structural> {
public:
    static constexpr Phase phase = Phase::Fixed;
    using Before = world::Before<physics::PhysicsSystem>;
    Result<Unit, std::string> run(World &world, const Clock &clock);
};

Schedule play(ScheduleOptions{.fixed_step = 0.02s, .max_fixed_steps = 8});
play.add<physics::PhysicsSystem>(world, physics::PhysicsOptions{}, 1ms);
play.add<RobotControlSystem>(world);
play.add<SkinAnimationSystem>(world);
play.add<ViewportSystem>(world, std::move(viewport), camera);
play.run(frame_step);  // Result: the first failing system, named
```

- A system is what changes facts over time, or pushes the world out of
  the process. It declares every component it reads and writes; its
  `Context` lets it `get`, `find`, `has` and iterate (`each`, a trait's
  `each`) only what it declares, and `write`, `set`, `emplace` and
  `remove` only what `Writes` lists, at compile time. A trait it iterates
  must read nothing outside its declaration. `Writes` holds facts only:
  derived components belong to their derivation. `Reads` and `Writes` of
  a derivation or system take plain components; `Optional` and `AnyOf` are trait
  membership and do not compile there.
- The context is `Access<Reads<...>, Writes<...>>`, built from a `World &`
  and narrowing implicitly to any access touching no more, so engine
  helpers (`colliderBody`, `poseLinks`, `Skeleton::solveIK`,
  `RenderTables::synchronize`, `frameLighting`) take the narrowest access
  they need and a system or derivation passes its own. Only a
  derivation's access writes derived components. Editor code and tests outside a schedule pass
  the world itself.
- Creating and destroying entities touches every table (a destroy
  cascades through relations), so a system doing either declares
  `Structural` and orders as writing every type, a barrier: it runs on
  the whole `World &`, and no system is ordered across it by data. The
  editor's simulation is structural, because a robot controller is
  opaque C++ that may reach any of the world.
- A schedule is not bound to one world: `add<S>(world, args...)` builds
  `S(world, args...)` to run on that world, and systems on different
  worlds never conflict. A binding's system may declare no world; it then
  reads and writes nothing, unless it is structural, which makes it a
  barrier over every world. Adding fails, with a message naming the
  systems, rather than panicking; removal during a run waits for its end,
  and adding during one is an error.
- **One access model in C++, Host code and Python.** A system that is not
  structural receives what it may touch, never the world: a C++ system its
  `Context`, a Host or Python system an Engine API `Access`. A structural
  system receives the whole world in all three: `World &`, or the `World`
  handle. Host code and Python cannot narrow an access at compile time, so
  an `Access` reaches every component's calls (`access.get`, `set`, `has`,
  `entities`, `remove`, `alive`, `id`, `find`, and the component-specific
  accessors such as `name_set_value(access, ...)`), and the engine checks
  each against the running system's declaration.
- An `Access`'s bits name what it reaches. A system's is the address of
  its running declaration, so it is valid only during that run; one kept
  past the run, or used by another system, is refused. Outside a schedule,
  `world.access()` gives a whole world's access, the counterpart of passing
  `World &` to an `Access` in C++; it is refused, as every `World` call is,
  inside a run that is not structural. An access does not keep its world
  alive. The two kinds share one 64-bit handle rather than two types so
  that helpers take one `Access` whether a system or a tool calls them.
- Python systems declare their reads and writes by the Engine C API
  schema's component names (`api.ParentFromLocal`), which the binding maps
  to type names. They are checked at run time where the world is reached:
  while a system runs, a generated thunk refuses a component read (`get`,
  `has`) it does not declare and a write (`set`, `remove`) not in its
  writes, any `World` call unless it is structural, and an `io` function
  unless it is present or structural. `read` and `pure` functions taking
  no world are always allowed. Hand-written bindings (`PyPlanetActor`,
  `PyAnimatedModel`, `PyRobot`) ask the same checks. A Python exception or
  refusal fails the run, naming the system.
- A Python `System` holds no world: `add_system(app, world, system)` names
  it, as `add<S>(world)` does in C++, and `run(self, access, clock)`
  receives that world's access (`None` on no world), or `run(self, world,
  clock)` the world when structural. Python events stay Python objects on
  the system (`publish`, `events`), since only Python systems read them.
- Phases run in order each `run`: each `Fixed` system as many times as
  whole steps of its own fit the elapsed game time, then `Frame` once,
  then `Present` once. A `Present` system writes no component. A
  schedule keeps two clocks from its first run: the real one, which
  `run(step)` advances by `step`, and the game one (see "Pause and time
  scale"). A system's `Clock` carries both: `time` and `step` on the game
  clock, a `Fixed` system's own step for it, and `real_time` and
  `real_step` on the real one. A fixed frame step is so deterministic and
  no system reads the wall clock. A system running more than a bound of
  `Fixed` steps in one run drops the rest of its time rather than spiral.
- A `Fixed` system's step is the instance's, passed to `System`'s
  constructor (a robot controller at 1 kHz beside a planner at 10 Hz),
  the schedule's by default, and `setFixedStep` changes it at run time
  from its last step on. Steps of all `Fixed` systems run merged in the
  order of the times they end at, and steps ending at one time in the
  phase's order, so a writer at 0.5 s runs before its reader at 0.5 s
  and multi-rate control stays deterministic. The step is not a
  compile-time constant because a rate is configuration (a simulation's
  `dt`, a controller's rate), and the declaration is read once per add
  anyway. A gameplay period ("every 0.5 s, 3 times", a buff's duration)
  is not a fixed system: it is data with deadlines on the game clock,
  which a few generic systems process (see "Sets and run conditions").
- Within a phase, a system writing a type runs before every system
  reading it; reading a derived component reads its derivation's inputs,
  transitively, so a system reading `WorldFromLocal` runs after the
  systems writing `ParentFromLocal`. Two systems writing one type, or a
  cycle, are an error when the schedule is built, naming the systems,
  unless an explicit order (`After`, `Before`, a set order) orders
  them. Unordered systems run in the order added, so a schedule is
  deterministic. Derivations are never scheduled: they refresh when a system
  reads their outputs.
- A schedule's systems run on one thread for now, and a world is used by
  one schedule at a time. The declarations are what parallel execution
  needs (architecture.md section 7.5): systems with disjoint writes and no
  write another reads may run together.
- Rejected: `world.step()` with systems registered in the world (Unity,
  Flecs), because a world then has one pipeline and a test or the editor
  cannot hold a world that no simulation steps; derived components
  computed by scheduled systems (Unity, Bevy, Unreal Mass), because every
  read outside the schedule's order, from the editor, Python or a test,
  could be stale; and the `SystemGraph`, whose systems declare no data and
  are ordered by hand through `utils::Module` wiring.

## Sets and run conditions

```cpp
struct Sensing {};   // sets are empty types, or names from Python
struct Planning {};
struct Control {};

class Planner : public System<Planner, Reads<const Map>, Writes<Plan>> {
public:
    using In = world::In<Planning>;          // a plugin names only sets
    ...
};

robot.orderSets<Sensing, Planning, Control>();  // the application orders sets
robot.runIf<Control, Reads<const Armed>>(world, isArmed);  // over a set
robot.runIf<Planner, Reads<const Goal>>(world, hasGoal);   // or one system
```

- `After<S>` names a concrete system, so a plugin cannot order itself
  against another plugin without knowing its class. A set is a label a
  system joins (`In<Sets...>`, any number); `After` and `Before` take sets
  as well as systems, and mean every member of the set in the same
  phase. The application, not the plugins, orders sets against one
  another (`orderSets<A, B, C>()` chains them), so a planner plugin and a
  controller plugin never name each other. An order between sets is an
  order between each pair of their members; members of one set stay
  ordered by data and the order added.
- Explicit orders (`After`, `Before`, set orders) are what data cannot
  decide: two writers of one type, or a read-write cycle. They also
  override data order, as `After` does now. Explicit orders that close a
  cycle are an error when the schedule is built or the order given,
  naming the systems, and a refused order or condition is not kept.
- A run condition decides, each time its system or set would run,
  whether it runs: a pure function over an `Access<Reads<...>>` it
  declares, returning `bool`. Its reads join each guarded system's reads
  for ordering, so the system writing `Armed` runs before the condition
  over `Armed` is evaluated. Conditions over a set and over its members
  all hold for a member to run. A condition is checked as a read-only
  system while it runs: it cannot write, create entities or act outside
  the process, which keeps a skipped system a pure no-op for isolated
  systems (below) to roll back. A read a condition does not declare fails
  the run naming the condition. Python names sets by strings: a system's
  `sets`, `after` and `before`, and `application.order_sets`. Python has
  no run conditions; a Python system that should not act returns early.
- A skipped `Fixed` system's due steps are consumed, not banked: when it
  runs again it does not burst through the time it missed. Pausing
  gameplay is not a run condition, because a buff's deadline on the game
  clock must not expire while paused; it is a property of the clock (see
  "Pause and time scale").
- Gameplay timing is data, not scheduling. A buff is
  `Effect{expires_at, modifiers}`, a periodic action
  `Periodic{period, next_at, remaining}` (`remaining = 1` is "once"), a
  cooldown `Cooldown{ready_at}`, and a skill following an attack is an
  ability state machine advanced by an event ("swing hit"). A few generic
  systems process them against the game clock, as Unreal's Gameplay
  Ability System does, rather than one system, coroutine or timer object
  per instance. As components they save, replay deterministically on a
  fixed step, show in the editor, and roll back with an inverse write,
  which a suspended coroutine's stack cannot. The events that advance
  them are below.
- Rejected: user-defined phases. Phases are when a system runs relative
  to the clock and to side effects (`Present`), which the engine fixes;
  sets are how systems order within a phase, which the application
  configures. Bevy's schedule labels mix the two. Also rejected: ordering
  plugins by priority numbers (Unity's script execution order), which
  two plugins choosing independently collide on.

## Pause and time scale

```cpp
const Entity clock = world.create();
world.set(clock, TimeControl{.scale = 1.0, .paused = true});
play.setTimeControl(world, clock);  // read at the start of each run
```

- The game clock advances by the real step times `TimeControl::scale`,
  and not at all while `paused`. Gameplay reads it: `Fixed` steps follow
  it, so a step keeps its length and slow motion runs fewer of them per
  run, and deadlines (`Effect{expires_at}`, `Periodic{next_at}`,
  `Cooldown{ready_at}`) are on it, so none expires while paused. What
  follows the person rather than the game, a camera flying, the UI, tile
  streaming, reads the real clock. `Frame` and `Present` systems run
  every run, paused or not, with a game step of 0; a paused `Fixed`
  system steps nothing and has nothing due when the game resumes.
- Pause and scale are a fact, `TimeControl{scale, paused}`, on an entity
  the application points the schedule at; without one the game clock
  follows the real one. The schedule reads it at the start of each run,
  so a system writing it (the editor's Y and U keys) changes the clock
  from the next run. Python points it with
  `application.set_time_control(app, world, entity)` and writes
  `api.TimeControl` like any component. `paused` is apart from `scale` so resuming keeps the scale.
  A dead entity, a missing `TimeControl` or a scale that is negative or
  not finite fails the run.
- The editor edits paused: Y and U write `paused`, its simulation is a
  `Fixed` system the pause stops, and loading a robot is editing, done by
  its `Frame` system, so robots load while paused.
- Rejected: a schedule setter, because the system handling a key cannot
  reach the schedule, so the application would copy a flag into it after
  each run; and an event the schedule applies, a second way to write a
  fact.
- Open: game time is the schedule's, so a saved `Effect{expires_at}` is
  measured on reload against a game time restarting at 0. When scenes
  save gameplay state, game time moves into the world beside
  `TimeControl`.

## Events

```cpp
struct SwingHit { Entity attacker; f32 strength; };

class Sword : public System<Sword, Reads<const Pose>, Writes<Events<SwingHit>>> {
    Result<Unit, std::string> run(Context &context, const Clock &clock) {
        context.publish(SwingHit{attacker, 1.0F});  // any number of systems publish one type
        ...
    }
};

class Skills : public System<Skills, Reads<const Events<SwingHit>>, Writes<Ability>> {
public:
    explicit Skills(World &world) : hits_(world.eventCursor<SwingHit>()) {}
    Result<Unit, std::string> run(Context &context, const Clock &clock) {
        context.events(hits_, [&](const SwingHit &hit) { ... });
        ...
    }

private:
    EventCursor<SwingHit> hits_;
};
```

- An event is something that happens ("swing hit", "collision began"),
  where a component is a fact. A state change (an entity got a `Goal`)
  is not an event: a change cursor already reports it. Events live in
  the world, per name, so systems on one world exchange them and nothing
  outside the schedule calls back into a system.
- `Writes<Events<T>>` publishes and `Reads<const Events<T>>` reads,
  checked at compile time like components. The schedule orders every
  publisher of a name before its readers, and publishers of one name
  never conflict: they append in the order they run. An explicit order
  putting a reader first makes it read the events next run. A present
  system publishes nothing, nor does a run condition.
- Each reader holds an `EventCursor`, opened when it is built, and sees
  each event published after that exactly once, in the order published.
  An event is kept until every open cursor over its name has read it, and
  dropped as published while none is open, so a reader skipped by a run
  condition, or a `Frame` reader of `Fixed` steps, misses nothing, and
  memory is bounded by the slowest reader. A removed system's cursor
  closes and releases its events. Rejected: Bevy's double buffer, which
  drops events after two runs and so loses them for a reader skipped
  longer.
- Python events subclass `engine.system.Event` and are named by
  `__qualname__`; a system lists them in `reads` and `publishes`, calls
  `self.publish(event)` and `self.events(EventType)`, and the binding
  checks both against its declaration at run time (`checkPublish`,
  `checkRead`).
  The world keeps Python events as Python objects under their own names,
  apart from C++ ones.
- No callbacks between systems: a callback runs one system's code inside
  another's run, hides their dependence from the schedule and escapes
  the rollback of isolated systems. The UI's observer, `EventBundle`, is
  deleted; UI elements publish events too (specs/ui/design.md).
- Publishing appends, and isolated systems (below) undo it by
  truncating the queue to its length before the system ran.

## Isolated systems

```cpp
Schedule robot(world);
robot.add<StateEstimator>();
robot.add<Planner>(Isolated{.deadline = 5ms});   // a plugin's system
robot.add<Controller>();                          // reads Plan and SystemHealth
robot.add<ActuatorSink>(motors);                  // Present: reads committed commands only
```

- A system added `Isolated` either commits all its writes or none: a
  failure leaves every component as it was before it ran. Systems from
  plugins (step 6) and Python systems are always isolated; engine systems
  are trusted and pay nothing. A trusted system's `Context` holds no log,
  so its write path tests one pointer.
- Value writes go in place. The first `write` or `set` of a row in a run
  copies the old value into the run's undo log; later writes of that row
  log nothing. Emplace, remove, create and destroy go through `defer` and
  apply at commit, so an abort drops them, and no entity id or generation
  is ever restored.
- A run aborts when it returns an error, when an exception or a C API
  error reaches its boundary, when it overran its deadline (measured
  when it returns; a hung plugin needs a process of its own), or when a
  written row fails its component's check: a component may declare
  `static Result<void> check(const World &, Entity, const T &)` (a plan
  that is finite and inside joint limits), run on the isolated system's
  written rows before commit. An abort restores the logged values in
  reverse order as new writes stamped with the current tick: rollback
  moves forward, so derivations, trait indexes and render mirrors catch up
  through their cursors like after any write.
- The declarations make the log enough. A system reading what an isolated
  system writes is ordered after it, and only one system writes a type,
  so no other system sees an uncommitted value, and an abort never rolls
  back a second system. This is conservative two-phase locking: `Reads`
  and `Writes` are the locks, taken before the run.
- The schedule records each isolated system's outcome in a `SystemHealth`
  component on an entity it creates for that system: the tick of its last
  commit, or the tick and reason of its last abort. The schedule writes it
  for that system, so readers order after it. After an abort, its outputs
  hold their last committed values; a controller reads both and chooses
  its fallback (hold, slow down, stop). An output whose age matters
  carries the tick it was computed from.
- External effects happen only in `Present` sinks, after every commit, so
  hardware and the network never see a value an abort takes back. A sink
  that makes the outside match the world (the render mirror) can rerun
  harmlessly; a sink sending commands that cannot be undone (a sound, a
  network message) tags each with its tick and system, so a replay or a
  retry can tell it was sent.
- An isolated system slower than a tick runs on another thread, on a copy
  of its declared reads taken at tick N, and writes into a staging delta
  instead of the world; the delta commits, checked, at the schedule's next
  run after it finishes, carrying N. The same delta and copy are the wire
  format of a system run in a child process, which is the only isolation
  from a native plugin's memory faults: an in-process log cannot be
  trusted after a wild write. A dead child process is an abort.
- The undo log covers a failure the process survives. Surviving the
  process dying is a different log: snapshots (architecture.md section
  7.4) and the inputs recorded since, replayed with the schedule's
  deterministic clock. Writing the undo log to disk would add nothing.
- Rejected: hand-written inverse operations for component writes, since
  the inverse of a write is always its old value and a copy cannot be
  wrong (compensations are for effects outside the world, which often
  have none); staging deltas for in-process isolated systems, since a
  system reads its own writes and every read would check the overlay;
  transactions for every system, since physics writes every body each
  step and a game gains nothing from them.

## Tables

- One sparse set per type: dense entities, dense components, and a sparse
  index paged by 4096 entries allocated on first use. Archetypes are
  rejected (architecture.md section 7.1).
- The world keys a type's table, derivation and trait index by the
  type's name (`utils::TypeKey`) with its hash computed once per binary,
  not by `std::type_index`: MSVC's `type_info::hash_code` hashes the
  decorated name on every call, which made `each` cost 40 ns per row.
  Dense slot numbers were rejected: they differ between binaries, so a
  world could not cross a DLL boundary. `type_info` identity was rejected
  too: on Apple ARM64 a binary built with hidden visibility (the Python
  module) has RTTI unique to it, so its `type_info` and `hash_code` differ
  from the engine's for the same type; names agree on every platform.
  The AssetService keys providers the same way.
- Removal moves the last row into the hole, so references into a table are
  invalidated by adding or removing that type. While any `each` runs, the
  world rejects emplacing, removing and destroying with a panic; they go
  through `world.defer`, applied when the outermost iteration ends.
  `write` and `set` of an existing component move no rows and are allowed.
- Iteration follows dense order, deterministic for a given history of
  operations and never sorted. Output that must not depend on history
  (saving, the inspector's listing) sorts by `StableId`.

## Change ticks

- Each row keeps an `added` and a `changed` tick. `emplace` sets both;
  `write<T>` and `set<T>` set `changed`, and const access never marks.
  Ticks are per component, not per field; field ticks wait for region
  effects (section 7.5).
- Removing a component, or destroying its entity, logs the entity and tick
  in the type's removal log.
- A reader holds a `ChangeCursor<T>`; `changes(cursor)` reports the rows
  added, changed and removed since the cursor last read, then advances the
  world's tick, so a write after the read is seen by the next one. The log
  is trimmed to the oldest cursor, so a type nobody reads keeps no log.
- Finding changed rows scans the table, which suits thousands of entities;
  a per-table list of changed rows is the upgrade if a profile asks for it.
  A read of a table unchanged since the cursor's last read returns
  without scanning, so a still world costs its cursors nothing.

## Relations

- A relation is a component with a `target()` member returning an
  `Entity`, and static `policy` and `acyclic` members, so an entity has at
  most one target per relation type and nothing is registered. Relations
  with many targets per source wait for a consumer.
- A null target is an unlinked relation, in no reverse-index list: a
  relation carrying data meaningful without a target (a transform to world
  space) needs no second component for the unlinked case.
- The store keeps a reverse index from target to sources per relation type,
  maintained by every emplace, set, remove and destroy, so listing an
  entity's children costs their number.
- Destroying a target applies the policy: `Cascade` destroys the sources
  (`OwnedBy`, a site on its tile), `Unlink` removes the relation from them,
  and `Detach` calls the relation's `detach(const World &, Entity self)`,
  which nulls the target and may rewrite the relation's other fields, then
  marks it changed. Detaches run before anything is erased, so they read
  the world as it was; a source destroyed in the same cascade is not
  detached. An acyclic relation rejects a target that would close a cycle,
  naming the entities, and every relation rejects a dead target.
- Children are listed in the order they were linked; saving sorts them by
  id. An authored sibling order is a component of its own once the editor
  needs one.

## Access and errors

- `create`, `destroy`, `emplace<T>`, `set<T>`, `remove<T>`, `get<T>`
  (`ConstOptionRef`), `write<T>` (`OptionRef`), `has<T>`, and
  `each<A, B>(fn)` over entities having every listed type, driven by the
  smallest table. `each` passes const references, so a visit changes a
  component only through `write`, which marks it.
- A relation changes only through `set`, which keeps its reverse index;
  `write` of a relation does not compile.
- A user mistake is a `Result` error naming the entity and type: a dead
  entity, a duplicate `emplace`, a dead target, a cycle. A missing
  component is `none`.
- A world is used by one thread at a time; parallel systems wait for region
  effects (section 7.5) and snapshots (section 7.4).

## Ownership

- `OwnedBy` (`world/owned_by.h`) is the one relation the store ships: a
  cascading, acyclic composition link, so a part goes with its whole. It
  means nothing spatial. Where an entity sits is the scene's spatial parent
  inside `ParentFromLocal` (scene/design.md, "Transform hierarchy"), which
  may differ from the owner: a robot's tool is owned by the robot and sits
  on its gripper, a picked-up crate sits on the gripper and is owned by
  neither. One relation for both would make every reparent a change of
  ownership, and destroying a parent destroy what it merely carried.
- Editor selection follows ownership: selecting a whole selects its parts.

## Scene files

- A scene is `*.scene.json`: a format tag and version, the entities sorted
  by id, each with its components keyed by type name and their fields by
  name. Floats are the shortest decimal that round-trips at their own
  precision (`std::to_chars` of the f32 for f32 fields), with two-space
  indentation, LF line endings and a final newline, so saving an unchanged
  scene rewrites identical bytes. `.gitattributes` pins `*.scene.json` to
  LF; autocrlf would otherwise check them out with CRLF.
- An unknown type name or field is an error naming it; migrations come with
  hot reload (architecture.md section 9).
- `Entity` fields are saved as the target's id; a reference to an entity
  that is not saved is an error naming both.
- Entities tagged `Transient` (`PlanetActor` tiles and sites, editor
  helpers), what they own, and types without a `type_name` are not saved.
  Ownership carries it because a transient robot or ground is a tree of
  owned entities, all of which go with it.
- Mesh and material resources are records (scene/design.md, "Render
  records"), so a saved `MeshRenderer` names its records by id. A mesh record
  saves its source, and one without a source is a save error naming the
  entity. A prefab instance's records are its parts, spawned again on
  loading; any other record's source is a `ProceduralMesh` (a shape and its
  generator's sizes), whose geometry loading builds after every component
  is read.
- The file is `{"format": "vernon.scene", "version": 1, "entities": [...]}`,
  each entity `{"id", "components"}`. Structs are saved as their C value
  structs (api/design.md), every field written, so a `Transform` writes the
  fields its kind leaves zero and loading requires every field; vectors are
  inline arrays and matrices inline arrays of rows; enums are member names;
  a map is an object keyed by its decimal integer keys. Saving goes through
  `toC` and loading through `fromC`, so a file is checked as a C caller is.
- Loading makes every entity before reading any component, so references
  resolve in any order, and sets components through `World::set`, so a
  cycle in a file is the same error as from code.

## Prefab instances

A spawned prefab (a model or robot asset, scene/design.md) is saved as a
reference to its asset, not as the entities spawning made, so editing the
asset changes every scene placing it.

- `spawnInstance` (api module, as it reaches the physics and robotics
  importers) spawns under an entity holding `PrefabInstance{source}`,
  placed by its `ParentFromLocal`; `import_model` makes one. The prefab's
  nodes, skeletons and records are made under it and owned by it. Each
  entity spawning made is a part of the instance, which scene files do not
  save: loading spawns the instance again.
- **An animator poses an instance's skeletons while they last.** Spawning
  sets the runtime-only `PrefabSkeletons` (no type name, never saved) on the
  instance; `animator_create(world, instance)` binds the prefab's clips to
  those skeletons and keeps them. Each play or update checks the instance
  still holds the same skeletons, so a respawn (a scene load, a reimport)
  makes the animator an error instead of posing skeletons no longer drawn.
  Chosen over an animation component (clip playback state is not scene
  content yet) and over the old Python `AnimatedModel`, which owned its
  meshes outside the world.
- **The source** is a cooked asset id, or an import source (a file path and
  the import options) for `import_model` and `spawnRobot`, whose prefabs are
  transient. Loading imports it again. A cooked id is preferred where one
  exists, since an import source depends on the importer's version.
- **File paths are relative to the scene file**: `writeSceneFile` writes
  every `Path` field (an instance's model, a terrain's storage folder)
  relative to the file's directory, relating canonical paths
  (`std::filesystem::relative`) since Windows spells one place with
  differently cased drive letters, and keeps it absolute on another root;
  `readSceneFile` resolves a relative one against the file's directory. In
  a world the path stays as spawned. Chosen over paths relative to the
  project root, so a scene and the models beside it move together.
- **Parts keep derived ids**: a part's id is a hash (FNV-1a, then the
  splitmix64 finalizer) of its instance's id and the part's path, so a saved
  entity referring to a part (a camera on a gripper link) resolves after
  loading, and two loads derive the same ids. A reference to a part the
  asset no longer has is a load error naming the referring entity.
- **Part paths**: a node or bone part's path is the chain of names down the
  ownership from the instance, with `#k` after a name its k earlier
  siblings share and `#k` alone for an unnamed part. Records are pathed by
  their first use, `<renderer path>:mesh` or `<renderer path>:material<slot>`
  for the first renderer in path order drawing them, because records are
  named by asset id, and an import's ids hash where the file is and, through
  `std::hash`, differ between standard libraries.
- **Overrides**: saving spawns the instance afresh in a scratch world, at
  the instance's world pose, and compares each part's saved components with
  the fresh part's. Under the instance's `"parts"` it writes, keyed by part
  path, only the components that differ, `null` for one the part lost, and
  `null` for a destroyed part (the outermost only, as what it owned goes
  with it). Loading applies them after spawning; an override whose part
  path is gone is a load error naming it.
- **Load order**: an instance spawns once its `ParentFromLocal` and those of
  the entities whose space it is in have loaded, since a simulated part
  takes its world pose when spawned; a component referring to an id no
  entity has yet waits until a later instance spawns, and loading fails
  with its error when nothing more can spawn.
- Runtime state (joint positions, velocities, animation time) is not saved;
  a loaded instance starts at rest. Resuming a simulation is a snapshot's
  job (architecture.md section 7.4). A free body's pose is its
  `ParentFromLocal`, though, so a body moved by hand or by simulation saves
  as an override of where it is.
- Chosen over saving the spawned entities flat, which duplicates the asset
  in every scene and loses the link that lets asset edits propagate.
- The editor (applications/robot_simulator) opens a model or URDF from its
  asset browser as an instance (a URDF passively simulated), and opens a
  `.scene.json` in place of what scene files save: it destroys the entities
  neither transient nor owned, with what they own, then loads the file. Its
  camera is transient, and the LittleDog demo (Demo menu) spawns its robot
  and checker ground transient, because the walking controller and the
  ground's material have no saved source.
- **A terrain saves where its tiles are, never the tiles.** `PlanetTerrain`
  names the planet (storage folder, radius, levels, resolution) and the
  anchor (latitude, longitude, altitude); a `Terrain` runtime object draws
  it as a transient `PlanetActor` root owned by the entity, so the entity's
  transform places the anchor's east-north-up frame. The planet holds only
  recently used tiles in memory (LRU) and spills the rest to the storage
  folder, so Earth-sized terrain cannot be a scene's content; the folder is
  the asset. A `Terrain` rereads the component on each update: an anchor
  edit moves the root, a planet edit builds the planet anew. Chosen over a
  terrain system inside the world (the planet is not a component), and over
  a prefab-like instance (tiles change with the camera, not on load). The
  editor's `TerrainSystem` keeps one `Terrain` per terrain entity and
  updates it from the editor camera.
- **A terrain kind is a component and a backend; `Terrain` knows neither.**
  `Terrain` (`terrain/terrain.h`) picks the `TerrainBackend` of the one
  terrain component its entity holds from a list in `terrain.cpp`, the only
  place naming the kinds; each kind's file (`planet_terrain`,
  `landscape_terrain`) holds its component, its private backend and how it
  rebuilds on a field change. Kinds share tile drawing (`terrain_tiles.h`)
  and differ in their actor: `PlanetActor` places cube-sphere patches
  around an anchor, `LandscapeActor` places `TerrainSurface::Plane` patches
  in the entity's own frame. A future kind (a sculpted mesh terrain, as
  Unreal's) adds a component, a backend and one list entry, and the editor
  and API handle are unchanged. Chosen over one class switching on the
  component, which every new kind would have to reopen.
- **`Landscape` is the flat default ground.** A square of `length` meters
  on the entity's xy plane; tiles never baked are flat (a planet's are a
  few meters of noise), and it keeps baked tiles in its storage folder's
  `surface0` like a planet's faces, so the editor's Terrain button points
  it at `applications/robot/terrain_data` without a new folder. The server still bakes tiles into
  the folder through Python's `PyPlanet`, which draws nothing.

## Validation

`World::validate()` checks that the sparse and dense arrays and generations
agree, that ids map one-to-one to living entities, that every relation's
reverse index matches its targets, that targets are alive and acyclic
relations have no cycle, that no tick is ahead of the world's, and that
removal logs are ordered and trimmed to their cursors. Tests call it after
mutations, and `world_fuzz_target.cpp` runs random sequences of operations.

## Systems from plugins

Roadmap step 6 (architecture.md sections 8 and 9), on the VernonDSL Host
language (VernonDSL `specs/host/design.md`, with the planned features in
`plans/host_language.md`). `HostSystem` and Host applications
(`Vernon/api/host_system.h`, "Host applications") are implemented; plugins,
profiles, reload and the debugging items are planned.

### Three kinds of system behind `SystemBase`

The schedule only runs `SystemBase`; the kinds differ in the adapter:

| Kind | Development | Desktop release | Mobile and web |
|---|---|---|---|
| C++ `System<Self, R, W>` | compiled in | compiled in | compiled in |
| Host (`@vd.host` class) | CPython, through its reflection table | AOT object | AOT object, linked statically |
| Python (`engine.system.System`) | CPython, through nanobind | embedded interpreter | rejected when the app is built |

- **One `HostSystem` adapter**, over a `const VhModule *` and a class in it,
  in every mode. In development the table's method addresses are trampolines
  into the user's Python source (`HostModule.table`, passed to C++ as a
  pointer); in a release they are the AOT symbols. Ordering, access checks,
  errors and migration are then one code path, tested in development and
  shipped unchanged, and the engine never calls Host code through Python.
- **Python systems are for the Python ecosystem**: learned policies,
  notebooks, tools. They are supported on desktop, including releases, which
  embed the interpreter. They hold the GIL while they run, so they run on
  the main thread and never in parallel with each other.
- **Mobile and web run C++ and Host systems only**: both need code compiled
  ahead of time, and neither ships Python.

### A Host system

```python
@vd.host(meta=vd.meta(vernon_system="frame", sets=("Motion",)))
class Patrol:
    speed: f64 = 2.0

    def run(self, access: Access, clock: Clock) -> None:
        for rover in access.entities(ParentFromLocal):
            placed = access.get(rover, ParentFromLocal)
            access.set(rover, vd.replace(placed, ...))
```

- **A system is a class with a `vernon_system` meta key**, the phase:
  `"fixed"`, `"frame"` or `"present"`. `sets`, `after` and `before` take a
  name or a tuple of names, `fixed_step` a number, and `structural` a bool.
  The run method is `run(self, access: Access, clock: Clock) -> None`, or
  `run(self, world: World, clock: Clock) -> None` for a structural system;
  the adapter checks the signature against `structural`, so a stale `Clock`
  layout or a system reaching more than it declares fails registration.
- **Reads and writes come from reflection.** Each call in `run`'s call-site
  reflection, which reaches through helpers and methods, names a component:
  a generic call by its bound Struct, an accessor by its `accesses` meta. A
  `read` effect reads it and any other effect writes it, so there is no
  hand-written list to drift from the code.
- **Effects are checked at registration**, as `effects_impl.cpp` checks
  C++ systems: a `write` call that is not a component's (`entity_create`)
  requires `structural`, and an `io` call requires the present phase or
  `structural`. A structural system declares no components.
- **Entities are found through components.** Ids are random per process, so
  a system lists the entities with a component through
  `access.entities(T)`, in index order, which a loaded scene keeps.
- **State.** The adapter allocates the instance with the type's size and
  alignment, zeroed, calls the table's `init`, and calls `fini` on removal.
  Instance fields hold the system's own settings and history; world facts
  stay in components.
- **Errors.** A nonzero status from `run` fails the schedule's run, naming
  the system, the status and the engine's last error when the call set one,
  like a C++ system's `Err`. In Python mode, an exception that is not a
  `HostExecutionError` (one raised by a Python-bound extern) is kept by the
  module, whose `take_error()` returns it.

### Components across the boundary

- **Engine components** reach Host code through a Host module generated from
  the Engine C API schema (api/design.md slice 5): a `@vd.struct` per
  component and `@vd.extern`s over the C thunks, so one schema drives C++,
  the nanobind module and Host code.
- **Plugin-declared components** are `@vd.struct`s stored through the
  generic externs `get[T]`, `set[T]` and `has[T]`. Their tables are keyed by
  the descriptor's name and layout hash ("Tables"), so no C++ is generated
  per plugin type. A layout change migrates records (architecture.md
  section 9).

### Platform-specific parts are externs

Code that needs the Python ecosystem on desktop and a native equivalent
elsewhere goes behind an extern, not into a second system. A Host system
calls `policy_act(observation) -> action`. Development and desktop builds
bind it in Python (the extern registry accepts Python bindings) and run the
policy with torch; mobile and web bind a C++ implementation, such as an ONNX
runtime or a VernonDSL device Program. The gameplay code is the same on
every platform; only the binding differs.

### Host applications

```python
@vd.host
def main() -> None:
    app = Application.create()
    app.set_frame_step(option_f64("step", 0.0))
    world = World.create()
    app.add_system(world, Patrol(speed=option_f64("speed", 2.0)))
    for _ in range(option_i32("frames", 0)):
        app.update()
    app.destroy()


if __name__ == "__main__":
    main()
```

- **A Host app is a module with `main() -> None`**, which runs the same
  in Python mode, `python app.py`, as compiled. It makes the application
  (`Application.create()`), opens the window (`app.open_window`), makes
  the worlds, adds the systems in the order and with the configuration it
  chooses, runs (`app.run()` until the window closes, or `app.update()` per
  frame) and destroys the application. There is no app class: one holding
  the application holds nothing main's locals do not.
- **The application is an owned Engine API object.** `Application` is a
  handle over `vernon::Application`, created and destroyed like a world, so
  Python, Host code in Python mode and AOT Host code use the same one.
  Destroying it removes its systems and, when it has a window, destroys the
  viewports and terrains, which draw with the window's graphics runtime,
  before the window. Worlds outlive it.
- **Options are the command line.** `option_str`, `option_f64`,
  `option_i32` and `option_flag` read `--name value`, `--name=value` or a
  bare `--name`. The launcher passes its arguments; in Python mode
  `engine.api` passes `sys.argv` when imported. They replace setting an app
  class's fields from outside, which only the launcher could do.
- **`--frame-stats` reports the host's cost per frame.** It sets
  `Application::setFrameStats`, which the Editor's `--frame-stats` sets
  too. Every 300 `app.update()` calls print to stderr their mean wall time, the part the
  render graphs spent blocked retiring the frame they invoke into
  (`render::frameRetireWaitNanoseconds`), and the difference, which is the
  main thread's own work. The OpenGL retire wait spins, so thread CPU time
  cannot separate the two.
- **`--device opengl|vulkan` picks the graphics device.** `Application.create`
  sets the device preference from it, before `open_window` creates the
  device; the Editor takes the same option. OpenGL is the default.
- **`app.add_system(world, system)` moves a configured instance in.**
  The argument is a Host class instance (a VernonDSL instance move), which
  the `HostSystem` adapter then owns; the caller's copy is zeroed.
- **Python systems run in Python mode only.** `engine.application`'s
  `add_system(app, world, system)` adds a Python `System` to the same
  application, beside the Host systems, and `gui(app)` is the window
  Python views build into. A Host app that needs one in every build makes
  it a Host system or puts it behind an extern ("Platform-specific parts
  are externs").
- **A view is a present system taking a `Ui`**:
  `run(self, access: Access, clock: Clock, ui: Ui)`. `with ui.window(title,
  options):` brackets a window, closing it as its block exits, and
  `ui.viewport(...)` shows a viewport in it; a run that leaves a container
  open, as C callers of `ui_window` without `ui_end` can, fails. The `Ui` handle names the current run's
  builder, so a handle kept past the run is refused. Without a window the
  builder draws into a host that shows nothing.
- **Viewport input is read through externs** (`input_key_held`,
  `input_key_pressed`, `input_drag`, `input_wheel`, `input_extent`), which
  take the run's access and the viewport element's name. Their `events="ViewportInput"` meta makes
  the system read `ViewportInput`, so the adapter opens the cursor at
  registration, and the externs see only what the system received since
  its previous run. The per-run buffer, not a cursor in Host code, keeps
  Host code free of event types.
- **What main leaves goes at exit.** Host code keeps a handle as a plain
  value, which owns nothing, so once `main` returns the launcher destroys
  the applications left, then every other API object
  (`api::destroyApiObjects`): animators and terrains first, then the
  viewports and worlds they act on.
- **In development** importing the module is enough. The schema's
  `vd.library(..., binding="engine.api")` names the module binding its
  externs, which Python mode imports on the first call, and calling a
  `@vd.host` function from Python runs it in the module's runtime, so
  Python code and tests call Host functions such as one making a world.
- **After AOT the application is an executable.**
  `vernon_add_host_app(<name> SOURCE <file.py:asset> ID <id>)`
  (`cmake/VernonHostApp.cmake`) cooks the module for the CPU and links it
  with the generic launcher `Vernon/api/host_app_main.cpp`, which finds the
  module by id, sets the command line and calls its `main`.
- **Tests and examples.** `engine/tests/test_host_app.py` builds the patrol
  test program's world from Python with a Python system beside it, then
  runs its `main` as `python patrol.py` and as the `HostPatrolApp`
  executable, and compares the scenes the three save.
  `applications/robot/planet_walker_host.py` is `planet_walker.py` as a
  windowed Host app, run as `python planet_walker_host.py` or as the
  `PlanetWalker` executable, with the same options.

### Plugins and build profiles

A plugin is a directory with a `plugin.json` manifest:

- its name and version, and the Engine API schema hash it was built against;
- its Host and Python modules, and the systems each registers;
- its assets;
- the externs it implements, per profile;
- the profiles it supports.

The profiles:

- **development**: every system kind;
- **desktop**: C++, AOT Host systems, and Python systems in an embedded
  interpreter;
- **portable** (mobile and web): C++ and AOT Host systems.

The build fails, naming the plugin, profile and cause, when:

- a plugin is enabled for a profile it does not list;
- a Python system is enabled for the portable profile;
- a Host module calls an extern that nothing implements natively for that
  profile.

### Registration

- **In development** the application imports each plugin. Its Host modules
  load through `HostModule.load`, which binds every extern before anything
  runs, and their tables register with `HostSystem`. Its Python systems
  register through the existing binding.
- **In releases** the build compiles every enabled Host module to an object
  for the target, and generates a registration source that lists each
  plugin's name and `VhModule` table. It links statically into the
  application, which registers the list at startup.
- Loading plugins from shared libraries is the native-plugin tier of
  architecture.md section 8. It waits for the versioned function table.

### Hot reload

- **Reload happens between schedule runs**, never during one.
- **A Host system** reloads through `HostModule.reload`, and
  `Schedule::replace(old, new)` swaps it while keeping its identity and
  event cursors. `HostModule.migrate` (or `vh_migrate` for compiled code)
  moves the instance into the new layout. The declaration is read again,
  since reads, writes and orders may have changed, and the phase is
  replanned.
- **The engine calls Host code only through the plugin's table**, and caches
  no method address anywhere else. A reload is then a table swap, and
  reloading compiled code later (a shared library under `vh_migrate`)
  changes only the loader.
- **Python systems do not reload.** Re-importing a module and swapping an
  instance's callable lost its state and kept stale cursors, so the
  Python-mode loop is a restart, which a Host app's `main` makes cheap.

### Debugging

Development runs Host and Python systems in Python mode, so debugging
targets that first. Tracing inside compiled code comes later. An agent has
no panels to look at, so every item is reachable through the inspection
protocol (architecture.md section 9, item 7), and the editor's inspector
uses the same data.

- **System state is inspectable.** Instance fields live outside the store,
  so the protocol lists each system instance under its name, with its
  reflected fields as JSON (VernonDSL's reflection codec) and their
  `vd.meta`. Edits go through the same codec between schedule runs. The
  engine's conventional keys (`min`, `max`, `unit`, `default`, `tooltip`)
  bound edits and build inspector widgets when the author wrote them.
- **Failures carry the cause.** A failed `run` reports:
  - the system and the tick;
  - the instance's fields;
  - in Python mode, the kept Python exception, chained onto the
    `HostExecutionError` raised to Python, so the traceback points at the line
    that raised.
- **Writes are attributed.** Every component write records the writing
  system next to its change tick. "Why did this value change" then names a
  system and a tick, and the protocol can pause the schedule before the
  next write to a given component of an entity.
- **Python-mode Host systems run on the main thread**, like Python systems,
  because they hold the GIL.

### Determinism

The AOT build is authoritative. Python mode follows CPython and numpy and
differs in documented numeric details (VernonDSL `specs/host/language.md`,
"Python-mode differences"). So replays, goldens and the determinism
acceptance of architecture.md section 9 run compiled objects, and
development runs Python mode for its debugger.

## Python until step 6

Python has no binding of the world itself. It reaches a world only through
the objects that own content in it: a `PyScene` (its camera), and the
`PyRobot`s and `PyPlanetActor`s spawned into the scene's world. Generic
access to components waits for step 6: the Engine C API schema
(api/design.md) declares each bound component's fields, and the same
declarations generate the field descriptors scene files save by, so bound
and saved names are one decision. A hand-written binding by reflected field
names would fix those names before the schema does.

## Migration slices

1. **Store core**: entities and ids, typed tables, ticks and cursors,
   relations, aspects, `defer`, `validate` and the fuzz target, and the
   scene's transform hierarchy, tested headless. Deletes the archetype
   prototype and `FrameNode`.
2. **The component types of the consumers**: cameras and lights,
   `MeshRenderer`, skins, physics bodies and colliders. Reflection and scene
   files moved to step 6, where the API schema generates the field
   descriptors (api/design.md, "Components" and slice 2).
3. **The switch**, one consumer at a time with the full test suite green
   after each: `KinematicGraph` stops holding objects; rendering (the
   render bridge, keeping its mesh and material reference counts until
   step 5, the viewport, the loaders and skin animation); robots, one
   entity per link with its joint on the child link, together with the
   physics simulator, because the simulator keys a robot's state by its
   link objects and collides their colliders (first the dynamics model
   reads only the kinematic graph, then bodies, colliders and links move
   to the world at once, then the URDF loader and the robot users);
   `PlanetActor`; the editor and robot simulator; the Python
   scene. Then `Scene`, `Object`, `Primitive`, `ComponentGroup`, the
   geometry and collider component classes and the `utils::Transform`
   tree are deleted. Done. The deletion came before the Python scene and
   also removed the legacy camera, lights, IK and the unused cloth, elastic
   body and fluid solvers.
4. **Derived render state** (architecture.md, roadmap step 5): mesh and
   material resources become world records owned through `OwnedBy`, and a
   derivation derives render proxies from renderers, transforms, skins and
   selection; the per-viewport tables become counting-free mirrors
   (scene/design.md, "Render records"). Done.
5. **Systems and schedules** ("Systems and schedules"): `System`,
   `Schedule`, `Clock` and `Phase` in `Vernon/world`, and `Reads`/`Writes`
   for derivations. Then, one consumer at a time with the suite green: the
   physics `Simulation` becomes a `Fixed` system; `SkinAnimationSystem` a
   `Frame` one, taking the clock instead of `frameTime`; the viewport's
   `RenderTables::synchronize` a `Present` one; the editor's
   `SimulationSystem` and `ViewportSystem` wrappers and the Python
   `PySystem` (its reads and writes declared by component name, checked at
   run time at the binding) move to a `Schedule` the `Application` owns.
   Then `SystemGraph`, `SystemBase`, `FunctionSystem` and their
   `utils::Module` wiring are deleted. Done. The physics step is the
   `Fixed` `physics::PhysicsSystem`; the editor's structural
   `RobotControlSystem`, a `Fixed` system ordered before it, runs the
   robots' controllers, which are opaque to the schedule.
6. **Isolated systems** ("Isolated systems"): the undo log, deferred
   structural changes and commit checks for systems added `Isolated`,
   `SystemHealth`, and the Python `PySystem` made isolated; then threaded
   isolated systems with read copies and staging deltas. Child processes
   wait for plugins (step 6), and the snapshots and input log for process
   recovery for architecture.md section 7.4.
7. **Systems from plugins** ("Systems from plugins"), each leaving the
   suite green:
   1. `HostSystem` over a Host test program, as a development table and as
      a linked AOT executable, with its declaration from meta and call-site
      reflection, and failures chaining the Python exception. Done; failures
      do not report the instance's fields yet;
   2. the schema's Host module (api/design.md slice 5);
   3. plugin manifests, profiles and static registration, with the build
      checks;
   4. `Schedule::replace` and Host-system reload with migration;
   5. desktop releases with Python systems in an embedded interpreter.
