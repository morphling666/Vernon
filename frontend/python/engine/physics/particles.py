"""The particle DoF kind of deformables (architecture.md 3.1): a position and a velocity per vertex, with an inverse
mass and a pinned flag. A pinned vertex, or one of inverse mass 0, is an attachment: it keeps the position the host
gives it and has no velocity.

Its kernels run a lane per particle. `predict_particles` starts a substep and `integrate_particles` ends it; a
position solver (`vbd.py`) moves `x` between them.
"""

from __future__ import annotations

from typing import Annotated

import vernon_dsl as vd

from .spatial import REAL

PARTICLE_LANES = 64

# Settings shared by the particle kernels and the block descent solve.
SET_STEP = 0
SET_GRAVITY = 1
SET_PLANE_NORMAL = 4
SET_PLANE_OFFSET = 7
SET_CONTACT_STIFFNESS = 8
SET_CONTACT_RADIUS = 9
SET_FRICTION = 10
SET_FRICTION_SPEED = 11
# Nonzero when the ground plane collides.
SET_CONTACT = 12
# `exp(-drag h)`: air drag `dv/dt = -drag v`, the mass-proportional half of Rayleigh damping, over a substep.
SET_DECAY = 13
SET_CONTACT_QUERY = 14
# The spectral radius estimate of the solver's Chebyshev acceleration, 0 for none.
SET_CHEBYSHEV = 15
PARTICLE_SETTINGS = 16


@vd.params
class ParticleState:
    x: vd.TensorView[REAL, (vd.dyn, 3), vd.read_write]
    v: vd.TensorView[REAL, (vd.dyn, 3), vd.read_write]
    # The position at the substep's start.
    previous: vd.TensorView[REAL, (vd.dyn, 3), vd.read_write]
    # The inertial target `x + h v + h^2 g` of the substep, with `v` decayed by air drag; a position solver may
    # move it by constant forces of the substep.
    inertial: vd.TensorView[REAL, (vd.dyn, 3), vd.read_write]
    # The last substep's acceleration, which sets the next substep's initial guess.
    acceleration: vd.TensorView[REAL, (vd.dyn, 3), vd.read_write]
    # A position solver's position two iterations back, which its Chebyshev acceleration extrapolates from.
    lagged: vd.TensorView[REAL, (vd.dyn, 3), vd.read_write]


@vd.params
class ParticleModel:
    inverse_mass: vd.TensorView[REAL, (vd.dyn,), vd.read]
    pinned: vd.TensorView[vd.i32, (vd.dyn,), vd.read]


@vd.func
def fixed(model, i):
    return model.pinned[i] != 0 or model.inverse_mass[i] <= 0.0


@vd.kernel(workgroup_size=(PARTICLE_LANES, 1, 1))
def predict_particles(
    state: ParticleState,
    model: ParticleModel,
    settings: vd.TensorView[REAL, (vd.dyn,), vd.read],
    count: vd.u32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """The inertial target and the initial guess of VBD (Chen et al. 2024, section 3.6): the guess takes gravity
    only as far as the last substep's acceleration followed it, clamped to [0, 1], so a resting vertex starts where
    it rests rather than a substep's fall below it."""
    i = gid[0]
    if i < count:
        h = settings[SET_STEP]
        x = state.x[i]
        state.previous[i] = x
        if fixed(model, i):
            state.inertial[i] = x
        else:
            v = settings[SET_DECAY] * state.v[i]
            g = vd.Vector(
                [
                    settings[SET_GRAVITY],
                    settings[SET_GRAVITY + 1],
                    settings[SET_GRAVITY + 2],
                ]
            )
            gg = vd.dot(g, g)
            share = gg * 0.0
            if gg > 0.0:
                share = vd.clamp(
                    vd.dot(state.acceleration[i], g) / gg, 0.0, 1.0
                )
            state.inertial[i] = x + h * v + h * h * g
            state.x[i] = x + h * v + h * h * share * g


@vd.kernel(workgroup_size=(PARTICLE_LANES, 1, 1))
def integrate_particles(
    state: ParticleState,
    model: ParticleModel,
    settings: vd.TensorView[REAL, (vd.dyn,), vd.read],
    count: vd.u32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """The velocity from the substep's positions, `(x - x_start) / h`."""
    i = gid[0]
    if i < count:
        h = settings[SET_STEP]
        v = (state.x[i] - state.previous[i]) / h
        if fixed(model, i):
            v = v * 0.0
        state.acceleration[i] = (v - state.v[i]) / h
        state.v[i] = v
