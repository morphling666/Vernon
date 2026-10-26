# Arch Design Records

## Frame clock

`SystemGraph` owns the frame time; systems read it through `SystemBase::frameTime()` and must not sample
the wall clock themselves. By default each frame advances by the wall-clock time since the previous
frame. `setFixedFrameStep` advances every frame by a fixed step instead, which makes animation and
fixed updates independent of how long frames take.

`AppTestEnvironment` uses a fixed 1/60 s step. Golden images of animated scenes used to depend on
frame durations: the clip was sampled at wall-clock seconds since the first update, so a stall in one
of the captured frames moved the pose past the golden tolerance. With the fixed step, a capture after
N frames always samples the clip at (N - 1)/60 s.
