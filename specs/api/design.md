# Engine C API design

Roadmap step 6 (architecture.md sections 8 and 10). Every caller outside the
engine's C++ (Python, Host DSL, native plugins) goes through one
schema-defined C API. The schema is a VernonDSL Host library module, and
VernonDSL's own binding generator (`python -m vernon_dsl.bindgen`, VernonDSL
`specs/host/bindgen.md`) makes the C header, the C++ thunks, the nanobind
module and the type stubs from it, so bindings and binary cannot drift. The
engine writes the implementations and nothing generated.

## Module boundary

- `Vernon/api/`: the schema (`schema/vernon.py`), the implementations the
  thunks call (`impl/*.cpp`), the component registry (`components.cpp`), the
  C value conversions (`c_values.h/.cpp`), scene files (`scene_file.cpp`)
  and the committed bindgen outputs (`generated/`).
- Bindgen comes from the VernonDSL the build uses: CMake runs it with
  `VERNON_DSL_SOURCE_DIR/python` on `PYTHONPATH` when that cache variable is
  set, else with the installed `vernon-lang`. Vernon has no generator of its
  own; what bindgen cannot express is either added to bindgen, generically,
  or written by hand in `Vernon/api`. Chosen after an engine-side generator
  (`engine.api_gen`) had grown a second runtime, handle tables and Python
  classes beside VernonDSL's, which every call site had to include.
- `api` depends on world, scene, render and the other engine modules; no
  engine module depends on `api`. Scene files (world/design.md) live in
  `api` too, so a component's saved names are its schema names and are
  written once; applications saving scenes link `VernonApi`.
- The Python extension stays one module, `libvcore`: a second extension
  linking the engine's archives would duplicate every process-wide registry
  (geometry kinds, the AssetService), and objects of one could not be passed
  to the other. `libvcore` compiles the generated nanobind file with
  `VERNON_ENGINE_NANOBIND_HOSTED`, which drops its `NB_MODULE`, and calls
  `vernon_engine_v0_nanobind` on the submodule `libvcore.api`.

## The schema

Every declaration is VernonDSL's own; the schema invents none, so Host code
imports it unchanged and bindgen generates from it. Engine-only facts are
`vd.meta` entries bindgen reads (`cpp`, `header`, `convert`, `depends_on`,
`destroys`, `cpp_namespace`, `effect_check`) or carries for the engine:
`component` and `derived` on Structs, which a test checks against the
registry, and `accesses` on accessor externs, which the effect check reads.
Every entry has a reader; one with none would state a fact nothing keeps
true.

```python
vd.library("vernon_engine", version=0,
           meta=vd.meta(cpp_namespace="vernon::api::impl",
                        effect_check="allow"))

@vd.handle(c_type="VernonEngineWorld",
           meta=vd.meta(cpp="vernon::world::World", header="world/world.h"))
class World: ...

@vd.struct(shared=True, c_type="VernonEngineCameraLens",
           meta=vd.meta(component="vernon:CameraLens"))
class CameraLens:
    vertical_fov: f64
    z_near: f64
    z_far: f64

@vd.handle(c_type="VernonEngineAccess")
class Access:
    @vd.extern(effects="read", abi="status")
    def get(self, entity: Entity, type: type[T]) -> T: ...

    @vd.extern(effects="write", abi="status")
    def set(self, entity: Entity, value: T) -> None: ...
```

- The library name and version make every symbol
  `vernon_engine_v<version>_<name>`. Version 0 makes no compatibility
  promise; the versioned function table for native plugins starts at
  version 1.
- **Handles with a table** (`World`, `Viewport`, `Terrain`, `Animator`) are
  bindgen handle tables of their `cpp` type: 32 bits of slot and 32 of
  generation, so a stale handle is `vh::kInvalidHandle`, never a dangling
  pointer. A `depends_on="World"` handle is destroyed with its world. Each
  has a `destroys=` extern so Host code can release what it creates.
- **`Entity` is a value handle** (`convert="convert"`): its bits are the
  world's own `world::Entity`, generation in the high 32 bits and index in
  the low, with 0 the invalid entity, and it is always passed with its
  world or an access to it, so it needs no table and the world detects a
  destroyed one.
- **`Access` is an unowned handle** (like `Ui`) to what a caller may touch
  (world/design.md, "Systems and schedules"). Its bits are the running
  system's declaration address, low bit clear, or a world's handle bits
  shifted up with the low bit set, which `World.access()` returns;
  `api/access.cpp` (`systemAccess`, `accessedWorld`) encodes and resolves
  them. Every component call takes an access; only calls reaching the
  whole world (`entity_create`, `entity_destroy`, `spawn_part`,
  `import_model`, `scene_save`, the `create` of world-bound handles) take
  the `World`.
- **A component is a Struct of its fixed-size fields** whose meta names it
  (`component=` its scene file key, or `derived=True`). Each `str`, `list`
  or `dict` field is reached through its accessor externs,
  `<component>_get_<field>` and `<component>_set_<field>`, whose
  `accesses=` names the component's Struct. Which `str` fields name files
  is the registry's (`path` fields, see "Components"), since only the scene
  codec treats them differently. A component of variable fields alone
  (`Name`) is an empty Struct. Chosen over a `@component` decorator, which
  VernonDSL would have to know about: components are engine semantics, and
  VernonDSL stays free of them.
- **Generic component methods** on `Access`: `get`, `set`, `has`,
  `entities` and `remove`, over `T = TypeVar("T")`, beside the entity
  queries `alive`, `id` and `find`. The getters take the component's
  Struct as `type: type[T]`; `set` takes only the value, whose Struct type
  binds `T`, so a call names the component once:
  `access.set(entity, CameraLens(...))`. The C function
  (`vernon_engine_v0_access_get` and so on) receives the Struct's
  `const VhType *` descriptor in both forms and the value as the bytes of
  its fixed fields. They are the only per-component calls for fixed
  fields, in C, Python and Host code alike. Methods rather than free
  functions because they are the access's own operations; the
  component-specific accessors stay free functions taking an `Access`,
  since they belong to their component.

## Generated outputs

`generate` writes, into `Vernon/api/generated/`:

1. `vernon_engine_api.h`: the plain C header, including VernonDSL's
   `vernon_host/reflect.h` (from `Vernon::HostHeaders`) for `VhList`,
   `VhStrArg`, `VhSpan`, `VhAllocator` and `VhType`, and
   `VERNON_ENGINE_V0_SCHEMA`, VernonDSL's identity of the schema.
2. `vernon_engine_api_impl.h`: the C++ signatures `impl/*.cpp` implements
   (`vh::Result<T>`, `vh::Status`, `vh::Span<T>`), so a schema change the
   implementation misses fails to compile, and `impl::handles::find` /
   `destroy_all`.
3. `vernon_engine_api_thunks.cpp`: the `extern "C"` thunks, the handle
   tables, the cascades and the type descriptors (`vernon_engine_v0_types`).
4. `vernon_engine_api_nanobind.cpp`: the Python module.

and, with `--pyi`, the module's stubs to `frontend/python/engine/api.pyi`,
beside the `engine.api` that re-exports the module, where editors find them.

Generated files are committed, so the C++ build needs no generator step. The
`ApiGeneratedUpToDate` test runs `bindgen check` with the same arguments and
fails naming each file that drifted, the stub included; the CMake target
`vernon_api_generate` rewrites them.

## C ABI

The ABI is bindgen's: fixed-width scalars, `bool`, fixed vectors and
matrices as C arrays (a 3x3 matrix is `double[9]`, row-major), value
structs, `int32_t` enums with `VernonEngine<Enum>_<member>` constants and
64-bit handles. Every function returns an `int32_t` status, 0 or
`vh::kFailed`, `vh::kInvalidHandle`, `vh::kOutOfMemory`,
`VH_STATUS_OUT_OF_MEMORY`; `vernon_engine_v0_last_error` copies the calling
thread's last message. Owned `str`, `list` and `dict` results fill an empty
`VhList` from the caller's allocator.

- **`Transform` stays a C struct** with a `kind` and the fields of every
  kind, converted by hand in `c_values.cpp` (`toC`, `fromC`), rather than a
  `convert` value: its conversion can fail (an unknown kind, a rotation that
  is not one), and a `convert` cannot.
- **Effects.** While a schedule runs a system, calls are checked against its
  declaration (world/design.md, "Systems and schedules"). Every non-pure
  thunk asks bindgen's effect check, `impl::allow` (`impl/effects_impl.cpp`),
  with the call's `VhCall` and the object of its first table handle:
  - a component access, a generic call (`call.type` set) or an accessor
    (`accesses` meta), passes, and the registry checks the component's
    type name (`checkRead`, `checkWrite`);
  - an access names its world: a system's must be the running system's,
    and a world's (`World.access()`) needs a structural system, as does
    any other call taking a `World`, the handle's own or, for a Terrain or
    Animator, the one it draws or poses (`checkStructural`);
  - an `io` call needs a present or structural system (`checkEffect`).

  Chosen over a check in each implementation, which a new function could
  forget: the rule reads the effect the schema declares, so it holds for
  every function. A destroyer asks before its object leaves the table, so
  a refused destroy leaves the handle live.
- **Graphics shutdown destroys the viewports left.** The device refuses to
  shut down while GPU resources live, and a viewport a caller never
  destroyed (or a Python object collected after the application) would
  outlive it. The first `viewport_create` registers a pre-shutdown hook
  running `handles::destroy_all<VernonEngineViewport>()`; later destroys of
  those handles are `vh::kInvalidHandle`. Chosen over making each caller
  destroy its viewports first, which Python's collection order cannot
  promise.

## Components

`components.cpp` holds one registry entry per component, in schema order:
a `Schema<Row>` naming the schema Struct, its C struct and a tuple of field
descriptors (`fixed`, `variable`, `path`) pointing at the C++ and C
members. The registry drives:

- the generic externs, which match the descriptor by name and layout hash
  (`lookup`), so a Struct of another revision is refused as "no component
  to get/set/query/remove";
- the component effect checks, by the row's `world::typeName<Row>()`;
- the variable-field accessors;
- the scene codecs (`sceneComponents()`), so a component is saveable
  exactly when the registry lists it, under its schema field names;
- `boundComponent(name)`, which Python systems use to declare their reads
  and writes by schema name.

`ApiTest.TheSchemaAndTheRegistryNameTheSameComponents` checks the two
directions against the library's descriptors: a Struct whose meta names a
component (`component=` or `derived=True`) has a registry entry of that type
name and derivation, a Struct without one has none, and every entry has a
Struct.

Rules the registry enforces:

- Writes go through `World::set`, so relations keep their cycle and policy
  checks. Derived components are read-only and never saved.
- Enum fields are validated against the library's own descriptor
  (`libraryType`), and scene files save the member name.
- A `dict` input repeating a key fails naming the entry; maps are written
  in key order, with integer keys, since an `Entity` key would order by
  index and change between processes.
- **A `path` field is a `str` naming a file.** It is a string in C, C++ and
  Python; only the scene codec differs, writing it relative to the scene
  file's directory and resolving it against it.

## Python

- `engine.api` re-exports `libvcore.api`, which also exports
  `HostExecutionError`, and `engine/api.pyi` types it. On import it
  compares `libvcore.api.vh_schema` with `library_identity` of the
  checkout's schema, so a stale build fails naming both.
- A failed call raises `HostExecutionError` with the last error's message;
  handles are classes compared by bits; Structs are classes with fields,
  and tensors are flat lists.
- Hand-written bindings (GUI, events, robots) take generated handles and
  resolve them with `api::impl::handles::find`, so Python never holds two
  representations of one world. A viewport is looked up on each use, since
  graphics shutdown may have destroyed it.
- **Host code in Python mode** imports the schema module, whose
  `vd.library(..., binding="engine.api")` names the module binding it: the
  first call of one of its externs imports `engine.api` and binds it
  through `ExternRegistry.bind_module`, the addresses `vh_symbols()` lists
  under `vh_schema`, so Host code declared against another revision fails
  to bind. `engine/tests/test_host_engine.py` runs such a program.
- **The application is an API object**, so Python makes, runs and destroys
  it with the `app_*` functions as Host code does. `engine.application`
  adds only what plain Python needs over the handle: Python systems
  (`libvcore.add_python_system` and the like, which take the GIL to call
  them, since a Host caller in Python mode reaches the schedule through
  ctypes, which releases it) and the `PyGUI` Python views build into.

## Migration to VernonDSL bindings

1. VernonDSL, done: `vd.library`, `meta=` on externs and handles with
   `VhCall` metadata, the computed schema identity,
   `ExternRegistry.bind_module` and `@vd.enum` IntEnums.
2. VernonDSL, done: the level 1 generator (VernonDSL
   `specs/host/bindgen.md`), with the effect check, value-bound generic
   externs and stub placement this API uses.
3. Vernon, done: the schema is a Host library module, the header, thunks,
   nanobind module and stub are bindgen's outputs, the implementation is
   the functions `vernon_engine_api_impl.h` declares, and `engine.api_gen`
   is gone.
4. Vernon, done: the `HostSystem` adapter, with reads and writes derived
   from the metadata in call-site reflection (world/design.md, "Systems
   from plugins"): a generic call's bound Struct, or an accessor's
   `accesses`. For it the schema adds `Clock`, the `run` method's time,
   `Access`, what the `run` method reaches, and `Access.entities`, since
   entity ids are random per process.
   Host applications, a module whose `main()` makes the application, opens
   the window and adds configured systems and views, run in Python mode or
   as AOT executables linking the same thunks. For them the schema adds the
   owned `Application` and the `Ui` handles, the `app_*`, `ui_*`,
   `input_*` and `option_*` functions, and the `Key` and `MouseButton`
   enums.

## Later

- **Plugins and reload** for Host systems: world/design.md, "Systems from
  plugins".
- **Registration through the API**: component types without a C++ type,
  systems with declared effects, geometry kinds, importers and frame
  features.
- **Native plugins**: a versioned function table, which also allows hot
  reload; it starts API version 1.

## Rejected alternatives

- **An engine-side generator** (`engine.api_gen`, until this revision): it
  duplicated VernonDSL's handle tables, status codes and Python classes,
  generated per-component `get`/`set`/`has`/`remove` functions, and made
  every caller include its runtime header.
- **Per-component C functions for fixed fields**: four functions per
  component, which the generic externs and the registry replace.
- **C++ as the schema source** (components carrying `constexpr` field
  lists, a dump tool emitting the schema): the C++ build would need a
  bootstrap stage before the generated files exist.
- **Binding the C++ implementations to Python directly**: the C ABI would
  go unexercised, and Host code could not reuse the bindings.
- **Content before scene files**: content slices would bind field names
  before saving fixes them, which is the ordering world/design.md avoided.
