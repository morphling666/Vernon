# Pipeline and Sampling Architecture Cleanup

This plan covers the recently added shader sampling, pipeline runtime, and
Engine `PipelineBindingSet` path across these repositories:

- Engine: `C:/Users/12825/backup/Vernon`
- DSL/runtime: `C:/Users/12825/VernonDSL`

Preserve the public sampling behavior and the persistent-binding architecture.
Texture replacement may change resolution unless reflection explicitly
constrains its shape. Do not retain compatibility paths that the current
schema-2, invocation-ABI-3 pipeline no longer uses.

## 1. Make shader sampling contracts explicit

- Add one Python contract module used by
  `python/vernon_dsl/intrinsics.py`, `compiler.py`, and `module_graph.py` for
  builtin types, device-only operations, sampling overloads, and stage rules.
  Reject unsupported compute implicit-LOD sampling instead of emitting
  invalid or ambiguous graphics semantics.
- Extract generated-interface planning from `_FunctionEmitter`. One AST
  analysis should determine implicit samplers, generated builtins, binding
  allocation, and sampler mode; signature emission and call lowering should
  consume that result rather than independently detecting overloads.
- Keep the combined-image runtime model, but document and verify that sampler
  SSA is binding provenance rather than an independently loaded SPIR-V value.
- Isolate the unavoidable `OpImageQuerySizeLod` binary fixup from
  `source/lib/VernonCompiler.cpp`. Use unique marker operands, validate the
  image, LOD, result IDs, and expected replacement count, and fail compilation
  on any mismatch. Test that ordinary `OpImage`/`OpIAdd` sequences are never
  rewritten.

## 2. Normalize reflection and invocation preparation

- Emit only `sampled_texture_bindings`. Remove singular legacy pairing fields
  and fallback parsing from `pipeline_compile.py`, `VernonCompiler.cpp`, and
  `VernonRuntime.cpp`.
- Restrict internal parameters to two validated contracts: a paired implicit
  sampler and `resolution`. Remove unused marker aliases such as
  `vernon.compiler_generated`, validate pairing while cooking and loading, and
  add `Variant::validate()` invariants.
- Split the monolithic graphics invoke implementation into manifest
  validation, a backend-neutral `PlannedGraphicsInvocation`, and OpenGL/Vulkan
  encoders under `source/lib/runtime/`. The common planner owns argument
  lookup, attachment validation, effective resolution, sampled-resource
  pairing, and vertex/instance count inference.
- Replace Python's string/tuple mini-ABI and JSON-side parameter re-planning in
  `runtime.py` and `source/python/native_module.cpp` with typed native argument
  builders backed by loaded-pipeline reflection.

## 3. Stop rebuilding Vulkan state every invocation

- Cache the default implicit `VkSampler` on the runtime context.
- Cache descriptor-set layouts and pipeline layouts on the resolved pipeline.
  Cache graphics pipelines by render-pass compatibility, topology, vertex
  layout, and push-constant layout.
- Keep descriptor writes, command recording, and attachment-dependent
  framebuffer work per invocation.
- Add an instrumented two-invocation test proving sampler, layout, and pipeline
  creation is reused while changed textures, samplers, viewport resolution,
  and attachments are still observed.

## 4. Simplify Engine binding ownership

- Move complete Engine-to-runtime descriptor construction into
  `Vernon/render/runtime_texture_bridge.{h,cpp}`, including dimension, format,
  extent, and actual mip count. Use it for sampled bind, update, and
  render-target import.
- Refactor `PipelineBindingSet` to private state with one slot-indexed binding
  record per reflected parameter. Each record owns its host value, retained
  Engine resource, and imported runtime handle. Remove the parallel ownership
  vectors and linear slot searches.
- Implement `PipelineBindingSet::validate()` and run it after mutations in
  debug and test builds.
- Hide OpenGL sampler names and creation behind the importer implementation.
  Reuse an imported sampler when a replacement texture has the same sampler
  descriptor; recreate it only when sampler state changes.
- Validate texture kind, dimension, and reflected format constraints. Permit
  different extents unless the reflected parameter has a static shape.
- Consolidate the two cubemap replacement paths in `render_pass.cpp`. Remove
  unused PRT/environment fields and includes from `render_pass.h`, and store
  skybox vertices as immutable shared data. Preserve the persistent
  `PipelineBindingSet` versus transient `PipelineInvocation` boundary.

## 5. Retire obsolete paths and finalize assets

- Remove the ignored cooker `--compiler` option, thin planner wrappers, and
  legacy `shader.json` deletion from `shader_asset_cli.py` and
  `shader_assets.py`.
- Remove the unused Engine `CompiledShaderBundle` parser/registry, its tests,
  and its negative fixtures.
- Remove the stale runtime `pipeline.bundle` directory loader and schema-1
  test conversion. (The legacy GLSL `ShaderLibrary` was later deleted with
  the legacy GL path.)
- Finalize deletion of `Vernon/shaders/cube_map.{vert,frag}`. Keep
  `frontend/python/engine/render/shader/cube_map.py` as source of truth and
  retain the ABI-3 cooked asset under
  `assets/builtin/shaders/cube_map/`.
- Re-cook CPU and CUDA test fixtures to remove stale `OFFSET` feature metadata.
- Replace superseded migration claims with concise current contracts in
  `VernonDSL/specs/compiler/design.md`,
  `VernonDSL/specs/runtime/design.md`, and `Vernon/specs/render/design.md`.

## 6. Verification

- Add frontend/compiler tests for stage policy, generated binding collisions,
  multiple texture queries, marker false positives, and canonical reflection.
- Add runtime tests for internal-parameter validation, implicit/explicit
  sampler pairing, resolution, MRT, and Vulkan cache reuse.
- Add Engine GL-context tests for 2D/3D/cube bind and update, sampler
  reuse/replacement, dynamic extent replacement, and ownership invariants.
  Strengthen the cubemap integration test with a pixel assertion where output
  is deterministic.
- Re-cook affected assets, build both repositories from `windows_build`, run
  targeted CTest and Python suites, then run the full non-GUI test suites and
  `git diff --check`.
- Leave GUI verification manual.

## Implementation order

1. Consolidate shader contracts and harden `texture_size` lowering.
2. Normalize reflection and extract common invocation planning.
3. Add Vulkan state caching.
4. Refactor Engine binding ownership and the texture bridge.
5. Remove obsolete paths, finalize assets and docs, and verify both repos.
