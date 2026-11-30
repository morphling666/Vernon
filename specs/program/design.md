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

## Device roles and cooked copies

A Program runs on one of three device roles (`backend::DeviceRole`): the host
CPU, the graphics device the windows render with, or the compute device (CUDA).
The roles and their devices are the backends' (`backend::Runtime`), below the
Program layer; the Program provider loads a copy on the device
`backend::Runtime::deviceRuntimeFor` gives its target.
Each device that runs a Program cooks its own copy under the same id:
`builtin/` for the CPU and OpenGL, `<target>/builtin/` for Vulkan, DirectX 12,
Metal and CUDA. `cmake/VernonCookVariants.cmake` derives the copies from
VernonDSL's backend resolution (`VernonBackends.cmake`), so the platform rules
live once, in VernonDSL. The caller names the role it loads for, because a
graphics and a compute copy of one id are both loadable in one process; the
role keeps physics on CUDA from silently binding a Vulkan copy, or the reverse.
The graphics role also accepts CPU copies, as a frame runs CPU Programs beside
its device's.

Builds cook every device the platform runs by default and the process picks one
with `--device`; `VERNON_GRAPHICS_BACKEND` sets only the device used when no
flag is given (Vulkan on Windows). `VERNON_RUNTIME_BACKENDS=SELECTED` cooks a
single graphics device's copies, for iterating on Programs; asking such a build for an uncooked device fails at the flag rather
than at the first Program load.

Physics cooks f32 copies for every owned graphics device and for CUDA, and
none for OpenGL; a process on OpenGL steps physics on the host.

## Resource boundary

Program Core accepts backend-neutral VernonRHI handles and layout descriptors.
It does not depend on Engine Render resource classes. Render resources expose
their existing RHI handles at call sites; no Program Render bridge target is
required.
