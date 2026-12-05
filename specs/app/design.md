# Arch Design Records

## Application owns the process's services

An `Application` starts the graphics device its config names (`backend::Runtime`; none for cpu or cuda, whose
devices the process creates on first use), then the asset service, then its window, and shuts them down in reverse.
Starting fails while another application runs, so a process runs one at a time. Its device comes from the config;
the Engine API's `application_create`, and so Python's `Application.create()`, fill it from `--device`, and
`engine.application.application(device)` sets that for code that is not a Host app, such as training and tests.

Everything stepping on the application's devices borrows it: physics worlds (`libvcore.physics.Worlds(app, scene,
worlds, device)`) take an `Application::DeviceHold`, and destroying the application through the Engine API fails
while one lives, instead of freeing storages under them. There is no separate physics engine object holding its own
devices and asset service: two owners of one process-wide `Runtime` disagreed about which device was the graphics
one and which asset providers were registered. Native tests and `cook_models` start `Runtime` and the asset service
directly; `Runtime` is the reusable layer and `Application` one owner of it.

## Frame clock

`SystemGraph` owns the frame time; systems read it through `SystemBase::frameTime()` and must not sample
the wall clock themselves. By default each frame advances by the wall-clock time since the previous
frame. `setFixedFrameStep` advances every frame by a fixed step instead, which makes animation and
fixed updates independent of how long frames take.

`AppTestEnvironment` uses a fixed 1/60 s step. Golden images of animated scenes used to depend on
frame durations: the clip was sampled at wall-clock seconds since the first update, so a stall in one
of the captured frames moved the pose past the golden tolerance. With the fixed step, a capture after
N frames always samples the clip at (N - 1)/60 s.
