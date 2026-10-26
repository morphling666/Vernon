# Engine Program module

## Scope

The Engine Program module is the C++ integration layer over VernonRuntime. It
does not own compiler transforms, automatic differentiation algorithms, command
scheduling, or backend code. Those remain in VernonDSL/VernonRuntime.

Compute, graphics, and autodiff use one executable lifecycle:

```text
ProgramAsset
  -> ProgramExecutable
  -> ProgramInstance
  -> ProgramInvocation
  -> execute
  -> commit or rollback
```

Kernel, graphics pipeline, Module, and VJP are all cooked Programs. Engine does
not expose backend-shaped invocation facades for them.

## Module split

### Program Core

Target: `VernonProgramCore`

Path: `Vernon/program/core`

Responsibilities:

- load and resolve Program bundles;
- own shared runtime context lifetime;
- reflect parameters, boundaries, and derivative groups;
- own `ProgramTensor` and `ProgramTensorView`;
- maintain persistent generic scalar, tensor, and provider-resource bindings;
- implement common invocation begin/bind/execute/commit/rollback logic;
- own `ProgramProvider` and backend runtime selection interfaces.

Program Core may depend on the generic Asset module and VernonRuntime. It must
not depend on render, scene, editor, GLAD, or a concrete graphics backend.

An OpenGL runtime is supplied through an injected resolver owned by graphics
bootstrap. `ProgramProvider` must not include or call `GraphicsRuntime`
directly. CPU and CUDA contexts remain provider-owned lazy contexts.

### Program Graph and autodiff

`ProgramGraph` directly wraps VernonRuntime's Program graph linker. Each
`ProgramNode` is one cooked Program bundle, regardless of whether that bundle
contains a kernel, graphics pipeline, Module, or VJP. Graph composition exports
boundaries and connects values or storage versions before resolving one
executable.

The unified invocation wraps VernonRuntime's derivative ABI:

- query whether an executable contains Program autodiff;
- reflect primal, cotangent, gradient, and derivative-group boundaries;
- configure checkpoint policy and memory budget;
- execute a forward invocation while retaining a pullback;
- own `VernonPullback` through move-only RAII;
- bind cotangents and gradient destinations and apply a pullback;
- report mutation/submission outcomes without silently retrying work.

`ProgramPullback` may outlive the forward invocation because the Runtime owns
its retained state. It retains the shared Program runtime context until native
pullback destruction. Applying the same pullback repeatedly is allowed only
when permitted by the Runtime contract and must be covered by tests.

The Engine must not recreate reverse scheduling, tape layout, checkpointing,
or gradient accumulation. Standalone VJP Programs return a program pullback.
A runtime-linked graph has node-local pullbacks and no synthetic whole-graph
autodiff ABI.

## Binding API

Common bindings are represented independently of a concrete Engine resource:

```text
scalar/value
host tensor view
persistent Program tensor
provider resource reference
```

RHI-backed bindings use backend-neutral buffer, image-view, sampler, index, and
color-target descriptors. Program Core never includes Engine Render types.

Persistent binding identity belongs to the binding record. Updating a binding
increments its revision. Aliased reflected parameters share their source
binding identity. Control tokens are derived from complete relevant payloads:

- compute dispatch token: explicit grid controls;
- render-pass token: attachment identity, location, load/store operations, and
  render extent;
- draw token: vertex/index ranges, instance count, topology, and index resource;
- dynamic-state token: complete dynamic-state value.

A token match permits Runtime reuse; it must never cause a changed resource or
value to reuse an older staged binding.

## Public facade shape

Names are illustrative; behavior and ownership are normative:

```cpp
class ProgramBindingSet;
class ProgramInvocation;

class ProgramGraph;
class ProgramNode;

class ProgramPullback {
public:
    ProgramPullback(ProgramPullback &&) noexcept;
    ProgramPullback &operator=(ProgramPullback &&) noexcept;
    ~ProgramPullback();

    Result<Unit, std::string> apply(const ProgramBindingSet &cotangents,
                                    const PullbackApplyOptions &options = {});
};

class ProgramInvocation {
public:
    explicit ProgramInvocation(const ProgramBindingSet &);
    void setComputeGrid(u32 x, u32 y = 1, u32 z = 1);
    Result<Unit, std::string> target(ProgramColorTargetBinding,
                                     usize graphics_node = 0);
    Result<ProgramInvocationResult, std::string>
    invoke(const ProgramInvocationOptions &options = {});
};
```

## Tests

### Core

- manifest discovery and duplicate IDs;
- typed variant resolution;
- parameter and alias reflection;
- persistent binding update and cache-token behavior;
- tensor shape, stride, offset, access, and runtime-context validation;
- runtime lifetime retained by assets, executables, tensors, and pullbacks.

### Invocation and graph

- CPU AOT compute invocation;
- CUDA invocation when the capability is available;
- explicit 1D/2D/3D grid controls;
- dynamic tensor shape with one reusable executable;
- repeated invocation after scalar/tensor binding updates;
- mutable publication and failure rollback.
- composition of kernel, pipeline, Module, and VJP Program nodes;
- value and storage edges plus exported graph boundaries;
- executable autodiff capability and boundary reflection;
- forward invocation returning a move-only pullback;
- node-local pullbacks from a linked graph;
- pullback application with explicit cotangent and gradient bindings;
- repeated apply according to the Runtime contract;
- checkpoint policy and memory-budget validation;
- finite-difference comparison for a small CPU fixture;
- CUDA behavior parity when available;
- pullback destruction after the originating invocation and provider shutdown.

### Graphics integration

- texture/image-view/sampler mapping;
- render target replacement after framebuffer resize;
- binding cache invalidation when a resource identity changes;
- draw and dynamic control cache identity;
- CubeMap Program integration on a real graphics context.

Fixtures live under:

```text
Vernon/program/tests/assets/programs/
  compute/
  autodiff/
  graphics/
```

Cooked fixtures are complete VernonDSL outputs. Vernon Engine tests do not
compile DSL source during a normal CMake build.

## Migration constraints

1. Preserve the existing Program manifest and Runtime C ABI.
2. Do not move VernonDSL autodiff source into Vernon Engine.
3. Do not couple CPU/CUDA Program tests to graphics runtime initialization.
4. Keep graphics integration tests separate from headless Program tests.
5. Record any new cross-module dependency here before adding it to CMake.
