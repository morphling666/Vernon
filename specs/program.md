# Engine Program module

## Scope

The Engine Program module is the C++ integration layer over VernonRuntime. It
does not own compiler transforms, automatic differentiation algorithms, command
scheduling, or backend code. Those remain in VernonDSL/VernonRuntime.

Compute, graphics, and autodiff use one executable lifecycle, on VernonDSL's
linked schedules (VernonDSL `specs/runtime/architecture_v2.md`):

```text
ProgramAsset
  -> ProgramExecutable
  -> ProgramSchedule or ProgramVjpSchedule   (linked once)
  -> ProgramBindingSet + ProgramInvocation   (per call: bindings, grid, targets, draws)
  -> ProgramInvocation::call                 (asynchronous; ProgramScheduleCall or ProgramPullback)
```

Kernel, graphics pipeline, Module, and VJP are all cooked Programs. Engine does
not expose backend-shaped invocation facades for them. A schedule is linked
once per executable and a call only writes its argument record, so the Engine
plans nothing per call.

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
- link schedules and write their argument records from the bindings;
- own `ProgramProvider` and backend runtime selection interfaces.

Program Core may depend on the generic Asset module and VernonRuntime. It must
not depend on render, scene, editor, GLAD, or a concrete graphics backend.

Physics depends on Program Core: `BatchPhysics` runs a cooked physics Step
through `ProgramAsset`, `ProgramBindingSet` and `ProgramSchedule`. Program Core
knows nothing of physics.

An OpenGL runtime is supplied through an injected resolver owned by graphics
bootstrap. `ProgramProvider` must not include or call `GraphicsRuntime`
directly. CPU and CUDA contexts remain provider-owned lazy contexts.

### Program ids are directories

A Program's id is its bundle's directory under an asset root: the cook writes
the Program `a/b/name` to `<root>/a/b/name/name.program.json`, and the bundle's
own id must equal it, which loading checks. Mounting a root therefore only
lists its bundles, and the first load of an id reads its copies in mount order
and loads the first one cooked for a backend the provider runs; the copies for
other graphics backends live under their own roots with the same id.

Chosen over loading every bundle at mount: a bundle is one JSON document of
several MB for the physics and deformable Programs, which the runtime parses
twice (once for its target, once to load), and the engine's roots hold about
270 MB across three backends. Eager mounting cost every Application about 5.5 s,
paid by each GUI test, for Programs it mostly never ran. Chosen over a cooked
id index because the path already is the index, and one more cooked file per
root would have to be kept in step with every cook rule. An id cooked for two
targets of one kind (the test `tests/scale` for the CPU and CUDA) needs a root
per target.

### Program Graph and autodiff

`ProgramGraph` directly wraps VernonRuntime's Program graph linker. Each
`ProgramNode` is one cooked Program bundle, regardless of whether that bundle
contains a kernel, graphics pipeline, Module, or VJP. Graph composition exports
boundaries and connects values or storage versions before resolving one
executable.

`ProgramVjpSchedule` wraps VernonDSL's linked VJP (`vernonScheduleLinkVjp`)
on the CPU and CUDA:

- `ProgramVjpSchedule::link` links a Program's forward and backward graphs
  once; it fails for a Program the linked VJP does not pass yet;
- `ProgramInvocation::call(ProgramVjpSchedule &)` runs the forward graph and
  returns a move-only `ProgramPullback`, which owns the call's residual block
  and retains the bindings the backward graph reads again;
- `ProgramPullback::apply` takes a cotangent per differentiated output and a
  gradient per differentiated input, each in boundary slot order, as the
  backward schedule's slots name them (`vernonScheduleSlotBoundary`,
  `vernonScheduleVjpSlotRole`), and waits for the backward call;
- destroying a pullback waits for its last call before releasing the block.

A composed `ProgramGraph` has one pullback for the whole graph: VernonDSL links
its nodes' backward graphs in reverse order, each node's input gradient feeding
the cotangent of the output it reads. Rejected: per-node pullbacks the caller
chains, which made every intermediate cotangent a caller buffer and a separate
call.

The Engine must not recreate reverse scheduling, tape layout, residual
planning, or gradient accumulation.

## Binding API

Common bindings are represented independently of a concrete Engine resource:

```text
scalar/value
host tensor view
persistent Program tensor
provider resource reference
```

HAL-backed bindings use backend-neutral buffer, image-view, sampler, index, and
color-target descriptors. Program Core never includes Engine Render types.

A call writes every bound parameter's `VernonProgramArgument` into the
schedule's record at the offset of its ARGUMENT slot; an output that
republishes an input's Storage shares the input's name and takes its binding,
and the `__grid_*` parameters take the invocation's grid. Nothing is cached
across calls by binding identity: the record is the whole call, so a changed
value or resource can never reuse a stale one.

## Public facade shape

Names are illustrative; behavior and ownership are normative:

```cpp
class ProgramBindingSet;
class ProgramInvocation;

class ProgramGraph;
class ProgramNode;

class ProgramSchedule {
public:
    static Result<std::unique_ptr<ProgramSchedule>, std::string>
    link(std::shared_ptr<ProgramExecutable> program);
};

class ProgramVjpSchedule {
public:
    static Result<std::unique_ptr<ProgramVjpSchedule>, std::string>
    link(std::shared_ptr<ProgramExecutable> program);
};

class ProgramScheduleCall {   // retains what the call bound until wait()
public:
    Result<Unit, std::string> wait();
};

class ProgramPullback {       // owns the call's residuals
public:
    Result<Unit, std::string> wait();
    Result<Unit, std::string> apply(const std::vector<ProgramTensorView> &cotangents,
                                    const std::vector<ProgramTensorView> &gradients);
};

class ProgramInvocation {
public:
    explicit ProgramInvocation(const ProgramBindingSet &);
    void setComputeGrid(u32 x, u32 y = 1, u32 z = 1);
    Result<Unit, std::string> target(ProgramColorTargetBinding,
                                     usize graphics_node = 0);
    Result<ProgramScheduleCall, std::string> call(ProgramSchedule &);
    Result<ProgramPullback, std::string> call(ProgramVjpSchedule &);
};
```

## Tests

### Core

- manifest discovery and duplicate IDs;
- typed variant resolution;
- parameter and alias reflection;
- persistent binding update between calls of one schedule;
- tensor shape, stride, offset, access, and runtime-context validation;
- runtime lifetime retained by assets, executables, tensors, and pullbacks.

### Calls and graph

- CPU AOT compute calls of a linked schedule;
- CUDA calls when the capability is available;
- explicit 1D/2D/3D grid controls;
- dynamic tensor shape with one linked schedule;
- repeated calls after scalar/tensor binding updates;
- composition of kernel, pipeline, Module, and VJP Program nodes;
- value and storage edges plus exported graph boundaries;
- a composed compute graph linked per node on the CPU and CUDA;
- a forward call returning a move-only pullback, for a bundle Program and for
  a composed graph;
- pullback application with explicit cotangent and gradient views;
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
