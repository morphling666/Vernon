# Engine module layout

## Ownership

- `asset` owns only the generic asset service;
- `backends` own the process's devices: the Engine Runtime
  (`backend::Runtime`), each device's HAL device and runtime context
  (`DeviceRuntime`), device buffers, and the OpenGL loader and bootstrap;
- `program` owns the Program model over those devices: assets, bindings,
  invocations, recordings, graphs and the Program asset provider;
- `render` owns textures, materials, the render scene and the FrameGraph;
- `app` composes runtimes and asset providers.

## Layers

A module includes only modules on lines above its own:

```text
utils                                types, containers, serialization, log
math  geometry  world  asset         world: the ECS and transform_hierarchy
backends  network  pcg               backends: devices; network: async HTTP; no Program types
program                              Programs on the backends' devices
physics  animation
render
scene                                World <-> render bridge (records, proxies, viewport)
model  robotics  terrain             model: import, cook, prefabs; terrain: tile runtime
editor  app  api  bindings           tools/: executables; testing/: shared test helpers
```

- `pcg/` holds the native operators of Python's `engine.pcg`: the terrain
  tile data and generator (`terrain/`), planar layout (`layout/`) and
  building and road meshes (`mesh/`). It includes no scene or render types
  and knows no game content: labels name meshes only through the app's prop
  catalog, which the top-level `terrain/` reads when it streams and draws
  the tiles.
- `layout/` and `mesh/` are in `vernon::pcg`. `pcg/terrain/` stays in
  `vernon`: its `Planet`, `Landscape` and `TerrainTile` are the terrain tile
  data model every terrain user shares, not PCG operators.
- `transform_hierarchy` is in `world/` so `physics` and `animation` need no
  `scene`; `prefab_physics` is in `model/` because it builds physics from a
  `Model` (model -> animation -> physics would otherwise cycle).
- `math/optimization/` holds the programs the solvers take; robot-specific
  constraints are `robotics/planning/robot_constraints`.
- `backends/` keeps its name: VernonDSL's headers own the `rhi/` include
  prefix.

Each directory has a static CMake target with explicit public and private
dependencies, and each source compiles into exactly one of them.
`VernonEngine` aggregates them with the cooked built-ins for applications,
tests and the Python module.

A process holds exactly one copy of each process-wide state (the Runtime, the
AssetService, the registries), so the engine's archives link into exactly one
image: each executable, or `libvcore`, links them itself. No shared library
holds a copy beside an executable that links the archives too. Mobile and
wasm apps, which link the engine as a shared image, get `VCore`: the module
archives whole and the API, and nothing else.

## Source layout

```text
Vernon/
  asset/      asset_handle, asset_provider, asset_service
  backends/   backend, runtime, device_runtime, device_buffer
    OpenGL/   opengl_bootstrap, gl3/ or gles3/ loader
  program/
    core/     program_asset, program_binding, program_invocation,
              program_recording, program_graph, program_provider
  render/
    texture/  texture, texture_storage, texture_resource, sampler_cache
      asset/  texture_asset, texture_artifact, texture_compiler, texture_cook,
              texture_asset_provider
    material/
      asset/  material_asset, material_binding, material_provider,
              surface_material
    scene/    render_scene, geometry_table
    frame/    frame_graph, render_graph and the passes
    light/, camera, readback, render_asset_providers
  app/        asset_bootstrap, ui/
```

Render directories are feature folders: a feature's runtime type, storage,
binding, and its `asset/` pipeline live together, so `asset/` means the same
thing under every feature and retiring a feature removes one folder. Targets
cut across feature folders by dependency instead; for example
`texture/asset/` minus its provider is `VernonTextureAssetFormat`, which the
offline texture cooker links without the GPU. `render_asset_providers.*`
stays at the render root because registration composes every feature rather
than belonging to one.

## CMake targets

Arrows point from a consumer to a dependency.

```text
VernonUtils --------------> VernonSerialization
VernonMath ---------------> VernonUtils
VernonGeometry -----------> VernonSurfaceMesh, VernonUtils
VernonPcg ----------------> VernonGeometry
VernonBackendOpenGL ------> Vernon::Runtime, VernonSystemLibraries
VernonBackendRuntime -----> Vernon::Runtime
VernonBackendGraphics ----> VernonBackendRuntime, VernonBackendOpenGL
VernonNetwork ------------> VernonUtils
VernonProgramCore --------> VernonAsset, VernonBackendRuntime
VernonRenderResource -----> Vernon::Runtime            (interface)
VernonRenderDevice -------> VernonRenderResource, VernonBackendGraphics
VernonTextureAssetFormat -> VernonRenderResource
VernonRenderScene --------> VernonSurfaceMesh
VernonRenderMaterial -----> VernonProgramCore, VernonRenderDevice
VernonRenderFrame --------> VernonRenderMaterial, VernonRenderScene
VernonRender -------------> VernonRenderFrame, VernonTextureAssetFormat
VernonPhysics ------------> VernonGeometry, VernonMath, VernonProgramCore,
                            VernonWorld
VernonAnimation ----------> VernonPhysics, VernonWorld
VernonScene --------------> VernonAsset, VernonRender, VernonWorld
VernonModel --------------> VernonAnimation, VernonGeometry, VernonPhysics,
                            VernonRender, VernonScene
VernonRobotics -----------> VernonMath, VernonModel, VernonPhysics
VernonTerrain ------------> VernonModel, VernonPcg, VernonScene
VernonApp ----------------> VernonImGui, VernonModel, VernonPhysics,
                            VernonRender
VernonEditor -------------> VernonApp, VernonModel, VernonScene
VernonEngine -------------> every module above, VernonBuiltinAssets
                                                       (interface)
VernonApi ----------------> VernonEngine
```

Rules:

1. `VernonAsset` depends only on utility and platform code.
2. `VernonBackendRuntime` includes no Program header: a Program binding of a
   device buffer (`program::table`) is the Program layer's. It links no SDL or
   GL loader; `VernonBackendGraphics` creates and destroys the graphics device
   with them.
3. `VernonProgramCore` does not depend on render, scene, editor, or a native
   graphics backend. It exposes backend-neutral HAL objects (`VernonHal.h`),
   and its provider runs each Program copy on the device
   `backend::Runtime::deviceRuntimeFor` gives its target.
4. `VernonRenderResource` contains no Program, scene, or GL loader includes.
5. Only `backends/` includes the GL loader. Render, scene, editor and
   applications use HAL objects and Programs; tests that assert native
   state are the only exception.
6. Source lists are explicit. Recursive or cross-module globs hide accidental
   dependencies. Every target sets its own include directories.

## Asset ownership

`Vernon/asset` remains a small, centralized service kernel. Concrete providers
stay with the module that owns their runtime type and disk format:

- texture and material providers live in the `asset/` folder of their render
  feature;
- `ProgramProvider` lives under `program/core`;
- future mesh or scene providers live with geometry or scene.

Render provider registration does not register Program providers.
`app/asset_bootstrap` composes `addRenderAssetProviders` and
`addProgramAssetProviders`, then supplies mount roots. Graphics-backed
providers are initialized only after `backend::Runtime`; asset shutdown
precedes Runtime shutdown.
