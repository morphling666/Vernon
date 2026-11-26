"""Quadruped reward terms beyond legged_gym's velocity task, as functions of a batch's tensors, and the feet's gait
phases they read. `VernonVecEnv` gathers the tensors; a term's weight lives in `RewardScales`.

The terms follow Isaac Lab's legged rewards (`legged_lab.mdp.rewards`, the ANYmal-D and Spot configurations): the
feet's slide, stumble and swing clearance, the trot's diagonal synchrony (Spot's `GaitReward`) and the spread of
the feet's air and contact times, the base's height, the hips' deviation, contacts of a foot's link above its sphere,
the joints' mechanical power and standing still under a zero command. Every term is per world and positive; its
weight's sign makes it a reward or a penalty.
"""

from __future__ import annotations

import torch

# A foot stumbles when the horizontal force on it exceeds this many times the vertical (legged_gym's, Isaac Lab's).
STUMBLE_RATIO = 5.0
# Spot's swing clearance weighs a foot's height error by tanh(this x its horizontal speed in m/s), so a planted foot
# is not held to the swing height and a swinging one is, most at mid-swing where it moves fastest.
SWING_SPEED = 2.0
# Spot's gait synchrony: phase-time errors are capped at this (s) and scaled by `GAIT_STD` (s^2).
GAIT_MAX_ERROR = 0.2
GAIT_STD = 0.1
# Air and contact times above this (s) count as this in their variance, so a foot held still does not dominate it.
PHASE_CAP = 0.5
# A foot's link touches with more than its sphere when it is in contact while its sphere's lowest point is this far
# (m) above the ground under the sphere's center: its shin is on the ground, or the sphere's side meets a riser.
SHIN_CLEARANCE = 0.02
# Commands slower than this (m/s and rad/s, as one norm) ask the robot to stand.
STILL_COMMAND = 0.1


class FeetPhases:
    """Per world and foot, whether the foot is in contact and how long it has been in its phase, and the durations
    of its last swing and stance. A contact counts over this step or the last, as legged_gym's does, since one
    step's contact flickers on uneven ground, so a stance holds one step longer than the raw contacts and a swing one
    shorter. A swing and the stance after it add up to the gait's cycle. `apex` is the highest the foot's sphere has cleared the ground in the current swing; `last_apex` that
    of the last swing."""

    def __init__(self, worlds: int, feet: int, device: torch.device) -> None:
        def zeros():
            return torch.zeros(worlds, feet, device=device)

        self.contact = torch.zeros(
            worlds, feet, dtype=torch.bool, device=device
        )
        self.raw = torch.zeros_like(self.contact)
        self.air_time, self.contact_time = zeros(), zeros()
        self.last_air_time, self.last_contact_time = zeros(), zeros()
        self.apex, self.last_apex = zeros(), zeros()
        self.landed = torch.zeros_like(self.contact)
        self.lifted = torch.zeros_like(self.contact)

    def reset(self, ids: torch.Tensor) -> None:
        for state in vars(self).values():
            state[ids] = False if state.dtype == torch.bool else 0.0

    def update(
        self, contact: torch.Tensor, clearance: torch.Tensor, dt: float
    ) -> None:
        """`contact` is this step's raw contact per foot, `clearance` the height of each foot's sphere's lowest
        point over the ground under it."""
        touching = contact | self.raw
        self.raw = contact
        self.landed = touching & (self.air_time > 0.0)
        self.lifted = ~touching & (self.contact_time > 0.0)
        self.last_air_time = torch.where(
            self.landed, self.air_time, self.last_air_time
        )
        self.last_contact_time = torch.where(
            self.lifted, self.contact_time, self.last_contact_time
        )
        self.last_apex = torch.where(self.landed, self.apex, self.last_apex)
        self.air_time = torch.where(touching, 0.0, self.air_time + dt)
        self.contact_time = torch.where(touching, self.contact_time + dt, 0.0)
        self.apex = torch.where(
            touching, 0.0, torch.maximum(self.apex, clearance)
        )
        self.contact = touching


def feet_air_time(
    phases: FeetPhases, threshold: float, cap: float | None
) -> torch.Tensor:
    """legged_gym's: each landing foot's swing time beyond `threshold`, the swing capped at `cap` when given (Isaac
    Lab's Spot caps it, so that longer swings earn no more)."""
    swing = phases.last_air_time
    if cap is not None:
        swing = swing.clamp(max=cap)
    return ((swing - threshold) * phases.landed).sum(dim=1)


def feet_slide(
    contact: torch.Tensor, foot_velocity: torch.Tensor
) -> torch.Tensor:
    """The horizontal speed of the feet in contact, summed."""
    return (foot_velocity[..., 0:2].norm(dim=-1) * contact).sum(dim=1)


def feet_stumble(foot_force: torch.Tensor) -> torch.Tensor:
    """Whether any foot is pushed sideways harder than `STUMBLE_RATIO` times upward: it hits a riser or an
    obstacle's side."""
    horizontal = foot_force[..., 0:2].norm(dim=-1)
    return (
        (horizontal > STUMBLE_RATIO * foot_force[..., 2].abs())
        .any(dim=1)
        .float()
    )


def swing_clearance(
    clearance: torch.Tensor, foot_velocity: torch.Tensor, target: float
) -> torch.Tensor:
    """Spot's foot clearance: each foot's squared error from the `target` height, weighed by how fast it moves
    horizontally."""
    speed = foot_velocity[..., 0:2].norm(dim=-1)
    return ((clearance - target) ** 2 * torch.tanh(SWING_SPEED * speed)).sum(
        dim=1
    )


def trot(
    phases: FeetPhases, diagonals: tuple[tuple[int, int], tuple[int, int]]
) -> torch.Tensor:
    """Spot's gait reward for a trot, in (0, 1]: the feet of each diagonal pair (`diagonals`, two pairs of foot
    indices) share their phase times, and each foot of one diagonal is in the phase opposite the other's feet."""
    air, stance = phases.air_time, phases.contact_time

    def error(x, y):
        return ((x - y) ** 2).clamp(max=GAIT_MAX_ERROR**2)

    def sync(a, b):
        return torch.exp(
            -(error(air[:, a], air[:, b]) + error(stance[:, a], stance[:, b]))
            / GAIT_STD
        )

    def opposed(a, b):
        return torch.exp(
            -(error(air[:, a], stance[:, b]) + error(stance[:, a], air[:, b]))
            / GAIT_STD
        )

    (a, b), (c, d) = diagonals
    reward = sync(a, b) * sync(c, d)
    for first in (a, b):
        for second in (c, d):
            reward = reward * opposed(first, second)
    return reward


def phase_overrun(phases: FeetPhases, longest: float) -> torch.Tensor:
    """How far each foot's current swing or stance has run past `longest` (s), summed. Capping the air-time reward
    stops paying for long phases, but does not make them cost: a policy trotted at 1.3 Hz at 0.5 m/s with it."""
    return (
        (phases.air_time + phases.contact_time - longest)
        .clamp(min=0.0)
        .sum(dim=1)
    )


def air_time_variance(phases: FeetPhases) -> torch.Tensor:
    """Isaac Lab's Spot: the variance over the feet of their last swing and stance times, so the feet step alike."""
    return phases.last_air_time.clamp(max=PHASE_CAP).var(
        dim=1
    ) + phases.last_contact_time.clamp(max=PHASE_CAP).var(dim=1)


def base_height(height: torch.Tensor, target: float) -> torch.Tensor:
    return (height - target) ** 2


def joint_deviation(offsets: torch.Tensor) -> torch.Tensor:
    """The joints' L1 distance from their stance angles."""
    return offsets.abs().sum(dim=1)


def shin_contact(
    link_force: torch.Tensor, clearance: torch.Tensor, threshold: float
) -> torch.Tensor:
    """How many feet's links touch the ground above their spheres: in contact by more than `threshold` (N) while
    the sphere clears the ground under it by `SHIN_CLEARANCE`."""
    touching = link_force.norm(dim=-1) > threshold
    return (touching & (clearance > SHIN_CLEARANCE)).float().sum(dim=1)


def energy(torques: torch.Tensor, joint_velocity: torch.Tensor) -> torch.Tensor:
    """The joints' mechanical power, positive and negative work alike (W)."""
    return (torques * joint_velocity).abs().sum(dim=1)


def still(commands: torch.Tensor) -> torch.Tensor:
    return commands.norm(dim=1) < STILL_COMMAND


def stand_still(commands: torch.Tensor, offsets: torch.Tensor) -> torch.Tensor:
    """Under a zero command, the joints' L1 distance from their stance."""
    return offsets.abs().sum(dim=1) * still(commands)
