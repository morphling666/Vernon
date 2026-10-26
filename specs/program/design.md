# Program design

## Runtime graph ownership

Engine `ProgramGraph` is a lifetime-safe wrapper over VernonRuntime's graph
linker. Each `ProgramNode` identifies one cooked Program bundle, so a node may
contain a single kernel, a graphics pipeline, a multi-stage Module, or a VJP
Program. Engine does not duplicate graph scheduling with `utils::DirectedGraph`.

Resolving a graph produces one executable and keeps the native graph alive
through every instance and invocation created from that executable.

## Autodiff boundary

A standalone VJP Program may return a program-level pullback. A runtime-linked
ProgramGraph has no whole-graph autodiff ABI: differentiated children return
node-local pullbacks after commit. Reverse propagation and cotangent fan-in
across nodes must either be driven explicitly by the caller or cooked as one
VJP Module.

## Resource boundary

Program Core accepts backend-neutral VernonRHI handles and layout descriptors.
It does not depend on Engine Render resource classes. Render resources expose
their existing RHI handles at call sites; no Program Render bridge target is
required.
