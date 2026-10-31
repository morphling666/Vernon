# Engine module layout

## Ownership

- `asset` owns only the generic asset service;
- `program` owns the Program model: assets, bindings, invocations, recordings
  and graphs over VernonRuntime;
- `backends` own the Engine Runtime (`backend::Runtime`) and the OpenGL
  loader and bootstrap;
- `render` owns textures, materials, the render scene and the FrameGraph;
- `app` composes runtimes and asset providers.

## Layers

A module includes only modules on lines above its own:

```text
utils                                types, containers, serialization, log
math  geometry  world  asset         world: the ECS and transform_hierarchy
backends  program  physics  animation  pcg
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

Each directory has a CMake target with explicit public and private
dependencies. `VCore` aggregates them for applications and the Python module
and compiles no duplicate copies of their sources.

## Source layout

```text
Vernon/
  asset/      asset_handle, asset_provider, asset_service
  program/
    core/     program_asset, program_binding, program_invocation,
              program_recording, program_graph, program_provider,
              program_runtime
  backends/   backend, runtime
    OpenGL/   opengl_bootstrap, gl3/ or gles3/ loader
  render/
    texture/  texture, texture_storage, texture_resource, sampler_cache
      asset/  texture_asset, texture_artifact, texture_compiler, texture_cook,
              texture_asset_provider
    material/
      asset/  material_asset, material_binding, material_provider,
              surface_material
    scene/    render_scene, geometry_table
    frame/    frame_graph, render_graph, device_buffer and the passes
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
VernonProgramCore --------> VernonAsset, Vernon::Runtime, Vernon::RHI
VernonBackendOpenGL ------> Vernon::RHI
VernonBackendRuntime -----> VernonBackendOpenGL, VernonProgramCore
VernonRenderResource -----> Vernon::RHI                (interface)
VernonRenderDevice -------> VernonRenderResource, VernonBackendRuntime
VernonTextureAssetFormat -> VernonRenderResource
VernonRenderScene
VernonRenderMaterial -----> VernonProgramCore, VernonRenderDevice
VernonRenderFrame --------> VernonRenderMaterial, VernonRenderScene
VCore --------------------> all of the above
```

Rules:

1. `VernonAsset` depends only on utility and platform code.
2. `VernonProgramCore` does not depend on render, scene, editor, or a native
   graphics backend. It exposes backend-neutral VernonRHI resource handles.
3. `VernonRenderResource` contains no Program, scene, or GL loader includes.
4. Only `backends/` includes the GL loader. Render, scene, editor and
   applications use VernonRHI handles and Programs; tests that assert native
   state are the only exception.
5. Source lists are explicit. Recursive or cross-module globs hide accidental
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
