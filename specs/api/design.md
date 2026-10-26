# Engine C API design

Roadmap step 6 (architecture.md sections 8 and 10), draft. Every caller
outside the engine's C++ (Python, Host DSL, native plugins) goes through
one schema-defined C API. The schema generates the C declarations, the C++
thunks, the Python bindings, the Host extern declarations and the field
names scene files save, so bindings, binary and saved data cannot drift.
Step 6 builds, in order: generated Python bindings, then Host systems, then
native plugins. This document designs the first; the other two wait for
VernonDSL (`specs/future/host_language.md`) and are listed under "Later".

The schema contents, ABI rules and generated outputs follow the VernonDSL
Host language design ("C++ API schema", "ABI rules"), so the Host language
can consume this schema unchanged when it lands; this document records what
the engine adds.

## Module boundary

- `Vernon/api/`: the schema (`schema/*.py`), the handle tables and status
  plumbing (`api_runtime.h/.cpp`), the hand-written implementations the
  thunks call (`impl/*.cpp`) and the committed generated files
  (`generated/`). The generator is `frontend/python/engine/api_gen/`
  (`python -m engine.api_gen`), Python standard library only; it formats
  its outputs with the clang-format and ruff the project environment pins,
  so they are byte-identical to what the pre-commit hook would make.
- `api` depends on world, scene, render and the other engine modules; no
  engine module depends on `api`. Scene files (world/design.md) live in
  `api` too: the generated descriptors (`vernon_api_scene.cpp`) save a
  struct as its C value struct through `toC` and `fromC`, so a struct's
  saved names, layout and validation are its ABI's and are written once.
  Chosen over descriptors in each owning module, which would need a second
  `SpaceTransform` mapping in `scene` beside `transform_abi`; applications
  saving scenes link `VernonApi`.
- The Python extension stays one module, `libvcore`: a second extension
  linking VCore statically would duplicate every process-wide registry
  (geometry kinds, the AssetService), and objects of one could not be passed
  to the other.

## The schema

The schema is a set of Python-syntax declaration files that the generator
reads with `ast` and never imports or executes. Python syntax because the
Host DSL and the stubs use it and VernonDSL's type parser can read the same
annotations; not executing it keeps the generator deterministic and free of
engine imports.

```python
api("vernon", version=0)

World = handle("World", owned=True)
Viewport = handle("Viewport", owned=True)
Entity = handle("Entity", within=World)

@component(
    "vernon:CameraLens",
    cpp="vernon::CameraLens",
    header="scene/render_components.h",
)
class CameraLens:
    vertical_fov: f64
    z_near: f64
    z_far: f64

@function(effects="write")
def entity_create(world: World) -> Entity: ...

@function(effects="read")
def entity_alive(world: World, entity: Entity) -> bool: ...
```

It declares the API name and version, opaque handle types, value structs,
enums with fixed underlying types, components, and functions with effects
(`pure`, `read`, `write`, `io`). A declaration's C symbol is
`vernon_engine_v<version>_<name>`, its types are `VernonEngine<Name>` and
its constants `VERNON_ENGINE_<NAME>`: VernonDSL's runtime headers own the
bare `Vernon` prefix (`VernonStatus`), and a translation unit including
both must compile. Version 0 makes no compatibility promise; the versioned
function table for native plugins starts version 1.

## Generated outputs

From the schema, deterministically:

1. `generated/vernon_api.h`: the C header, with `extern "C"` declarations,
   value structs and `VERNON_ENGINE_API_SCHEMA_HASH`. It is plain C, so the
   checks need C++ and live in the thunks.
2. `generated/vernon_api_thunks.cpp`: thunks that resolve handles, call the
   implementation and turn its `Result` into a status, after
   `static_assert`s of every struct's size, alignment and offsets and of
   every component's `type_name`.
3. `generated/vernon_api_cpp.h`: the C++ signatures `impl/*.cpp`
   implements, so a schema change the implementation misses fails to
   compile.
4. `generated/vernon_api_python.h`: the Python-side classes (owned handle
   wrappers, value structs with Python field types) the binding and
   hand-written bindings taking generated handles share.
5. `generated/vernon_api_nanobind.cpp`: the binding of every C function
   into `libvcore.api`.
6. `generated/vernon_api.json`: the manifest (every declaration, layout,
   symbol, effect and the schema hash), from which the Host extern
   declarations and the interpreter's symbol registry are made.
7. `frontend/python/engine/api.py` and `api.pyi`: the `engine.api` module
   re-exporting `libvcore.api` after the hash check, and its type stubs.

Field descriptors for scene files (see "Components") are generated in
slice 2, with the scene files that read them.

Generated files are committed, as VernonDSL requires, so the C++ build needs
no generator step. A test reruns the generator and fails naming each file
that drifted; the CMake target `vernon_api_generate` rewrites them.

## C ABI

The ABI rules are VernonDSL's: fixed-width scalars and `bool`, fixed vectors
and matrices, value structs, fixed-type enums and opaque 64-bit handles; no
references, classes, STL types, exceptions or ownership transfer across the
boundary. The engine adds:

- **Every function returns `VernonEngineStatus`** (`OK`, `INVALID_HANDLE`,
  `INVALID_ARGUMENT`, `BUFFER_TOO_SMALL`, `FAILED`, `INTERNAL`) and writes
  its results through out-pointers. The message of the calling thread's
  last failure is read with `vernon_engine_v0_last_error`. Thunks catch every
  exception (allocation failure, third-party code) as `INTERNAL`; engine
  code itself returns `Result`.
- **Strings and spans.** Inputs are borrowed for the call (`VernonEngineStr`,
  UTF-8 data and size; `VernonEngineSpan_<T>`). Outputs go to a caller buffer: the
  function stores the size needed and returns `BUFFER_TOO_SMALL` when the
  buffer is short, and the caller retries once. `BUFFER_TOO_SMALL` leaves
  the last error as it was, so reading the last error retries the same way.
- **Effects.** Component reads are `read` and writes `write`; functions
  declare theirs, and the generator rejects a `pure` function taking a
  `World`, and a `write` function taking neither a `World` nor a handle
  that depends on one; through such a handle the thunk checks the world
  its C++ object gives by `world()`, so every world-dependent handle type
  exposes one. While a schedule runs a
  system, the thunks check each call's effects against its declaration
  (world/design.md, "Systems and schedules"). Region effects over
  component columns (architecture.md section 11) refine this when compiled
  systems need them.

## Handles

- **Owned handles** (`World`, `Viewport`, `Terrain`, `Animator`) index a handle table in
  the API runtime, 32 bits of slot and 32 of generation, so a stale or
  destroyed handle is `INVALID_HANDLE`, never a dangling pointer.
  `vernon_engine_v0_<name>_destroy` frees one; destroying a world first
  destroys the viewports drawing it and the terrains and animators in it. The table has a
  `validate()` (free list, generations, no live object in a free slot) that
  the API tests call after each mutation. Tables are leaked at process exit,
  so no static destructor order matters.
- **Graphics shutdown destroys the viewports left.** The device refuses to
  shut down while GPU resources live, and a viewport a caller never
  destroyed (or a Python object collected after the application) would
  outlive it. The first `viewport_create` registers a pre-shutdown hook
  that clears the viewport table; later destroys of those handles return
  `INVALID_HANDLE`. Chosen over making each caller destroy its viewports
  first, which Python's collection order cannot promise.
- **`Entity` is `within=World`**: its bits are the world's own
  `world::Entity` (index and generation) and it is always passed with its
  world, so it needs no table and the world detects a destroyed one.
- Hand-written bindings that remain during the migration take generated
  handles and resolve them through the API runtime's tables
  (`api::worldTable()`, `api::viewportTable()`), so Python never holds two
  representations of one world. A viewport is looked up by handle on each
  use, since graphics shutdown may have destroyed it.

## Components

The schema is where a component's saved and bound field names are decided,
which world/design.md left to serialization:

- A component declaration names its type name (the scene file key, equal to
  the C++ `T::type_name`, which the generated code `static_assert`s), its
  C++ type and header, and its fields with ABI types. The C++ struct stays
  the engine's; the generated descriptors take `&CameraLens::vertical_fov`,
  so a renamed or retyped member is a compile error, not silent drift.
- ABI types map to C++ types by a fixed table: scalars to themselves,
  `Vec3f`/`Vec3d` to Eigen vectors, `Quatd` to `Eigen::Quaterniond`,
  `Entity` to `world::Entity`, `Str` to `std::string`, `List[T]` to
  `std::vector`, `Map[K, V]` to `std::map`, and `SpaceTransform` to the
  transform type of `ParentFromLocal`. `field("fov", cpp="vertical_fov")`
  binds a member under another name; the schema name is the saved and bound
  one.
- A component whose fields are all fixed-size gets a C value struct and
  generated `get`, `set`, `has` and `remove`. Variable-size fields (`Str`,
  `List`, `Map`) are left out of the struct and reached through generated
  per-field accessors that follow the string and span rules.
- **Lists and maps.** `List[T]` and `Map[K, V]` hold fixed-size values other
  than owned handles, so containers do not nest and every element has a C
  layout. A map is a span of generated `VernonEngineEntry_<K>_<V>` structs
  (`key`, `value`) written in key order, and its keys are integers: an
  `Entity` key orders by index, which differs between processes, so saved
  files and results would change order from run to run. An input map
  repeating a key is `INVALID_ARGUMENT` naming the entry; a list or map
  result's capacity and size count elements or entries. The thunks convert
  element by element with a conversion the generator passes to the runtime
  templates (`fromCList`, `fromCMap`, `writeList`, `writeMap`), not by
  overload lookup inside them: a struct's `fromC` is declared in its convert
  header after the runtime, where a template cannot find it. Python takes
  and returns lists and dicts.
- **Enums of a C++ type.** `@enum(cpp=..., header=...)` binds a schema enum
  to an engine `enum class` (`MeshShape`), so components may hold it. The
  generated `fromC`/`toC` convert by value and the thunks `static_assert`
  each member's value, so a reordered C++ enum is a compile error; members
  map by name, `snake_case` in the schema to `PascalCase` in C++. Scene
  files save the member name, as for other enums.
- **`Path` is a `Str` naming a file.** It is a string in C, C++ and Python;
  only the scene codec differs, writing it relative to the scene file's
  directory (`writePath`) and resolving it against it (`readPathField`).
  A builtin type rather than a field option, since the schema declares
  fields by annotation only; it replaced a hand-written special case for
  `PrefabInstance.path`.
- Writes go through `World::set`, so relations keep their cycle and policy
  checks. Derived components are declared `derived=True` (checked against
  `world::is_derived_v`) and get only `get` and `has`, and are never saved.
- Scene files (world/design.md, "Scene files") read and write components
  through the generated descriptors, so a component is saveable exactly
  when the schema declares it, and its saved names are its bound names.

## Python

- `libvcore` moves from pybind11 to nanobind, which VernonDSL already uses
  and the Host interpreter's symbol registry expects. The generated binding
  wraps the C functions, not the C++ ones, so Python exercises the exact ABI
  the Host and plugins will. A non-`OK` status raises `vernon.VernonError`
  with the last error's message, out-parameters become return values, owned
  handles become classes whose destructor destroys them, and value structs
  become classes with fields.
- Python binds neither `*_destroy` nor `last_error`: an owned handle's
  lifetime is its Python object's, and errors arrive as exceptions. So a
  hand-written class keeping a generated handle alive (`keep_alive`) can
  hold the object it resolves to, which nothing else can destroy.
- Importing `engine.api` checks `libvcore.api.SCHEMA_HASH` against the
  generated module's, so a stale build fails at import naming both hashes.
- The hand-written classes not yet in the schema (GUI, application, events,
  robots, planets) are ported to nanobind inside the same module in slice
  1, and pybind11 leaves the dependencies with it; they shrink slice by
  slice.

## Slices

Each leaves the full suite green.

1. **Schema, generator and the world core.** The generator and its drift
   test; the API runtime with handle tables; `World` and `Entity` (create,
   destroy, alive, stable ids), `ParentFromLocal`, `WorldFromLocal`
   (derived), `CameraLens`, `Sunlight`, spawning a part and importing a
   model; a `Viewport` over a world and camera that renders offscreen.
   `libvcore` on nanobind with the hand-written classes ported and
   pybind11 removed. `PyScene` is deleted; its window becomes a
   hand-written `PyViewportWindow` taking a generated `Viewport`. Headless
   Python tests build a world, spawn and read components back; rendering a
   viewport needs the graphics runtime an application starts, so the C API
   tests cover it.
2. **Scene files** on the generated descriptors: save and load of the
   slice 1 components, byte-identical resave, and unknown names and unsaved
   entity references as errors naming them (world/design.md).
3. **Content**: `MeshRenderer`, mesh and material records, skins, robots
   (URDF import, joint state) and the planet actor through the schema;
   `PyRobot`, `PyPlanetActor`, `PyPlanet` and `PyLandscape` are deleted.
4. **Application and GUI**: callbacks across the ABI as a function pointer
   plus a `void *` context, registered and unregistered explicitly; the
   remaining hand-written bindings are deleted.
5. **Host extern declarations** emitted from the manifest, as data the Host
   language consumes when it lands, with a test that every function has a
   symbol, a signature and an effect.

## Later

- **Host systems** (`@vd.host`), once the VernonDSL Host language exists:
  its interpreter calls the nanobind functions through the manifest's symbol
  registry, and AOT objects link the same thunks.
- **Registration through the API**: component types without a C++ type
  (untyped tables, world/design.md), systems with declared effects,
  geometry kinds and their frame halves, importers and frame features.
- **Native plugins**: a versioned function table with `struct_size`, a
  context pointer and reserved slots, which also allows hot reload; it
  starts API version 1.

## Rejected alternatives

- **C++ as the schema source** (components carrying `constexpr` field
  lists, a dump tool emitting the schema): the C++ build would need a
  bootstrap stage before the generated files exist, and functions would
  still need a declaration format of their own.
- **TOML or another data format**: function signatures read worse than in
  Python syntax, and the Host DSL and stubs would need a second type
  vocabulary.
- **Binding the C++ implementations to Python directly**: one layer fewer,
  but the C ABI would go unexercised until the Host language lands, and the
  interpreter's symbol registry could not reuse the bindings.
- **Content before scene files**: content slices would bind field names
  before saving fixes them, which is the ordering world/design.md avoided.
