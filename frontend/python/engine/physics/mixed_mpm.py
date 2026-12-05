"""Mixed MPM for granular continua (architecture.md 7.3; design.md, Continuum, Mixed MPM): the NumPy reference step.

Daviet and Bertails-Descoubes (SIGGRAPH 2016) and Daviet et al. (ACM TOG 2026), discretized as Newton's
`SolverImplicitMPM` does: trilinear (Q1) velocity on the grid's nodes, constant (P0) stress per cell, and Coulomb
cones for the colliders at the material points near them (Newton's `pic` collider basis). One implicit step solves the nodes'
velocities, the cells' stresses, the cones' impulses and the responding systems' velocities as one discrete Coulomb
friction problem, by Anderson-accelerated Gauss-Seidel warm-started from the points' stresses.

The unknowns are impulses: a cell's `h lambda` (stress times the step) and a cone's impulse. A system is one unknown
block, a velocity vector `qd` of its own dofs with inertia `A`, and moves its frames by Jacobians, as in the explicit
solve (`continuum_contact.py`, Bodies in the solve): a free body, an articulation's tree or a body held to some dofs.

Nodes and cells are numbered in the block grid's order (`continuum.py`): by the 4 x 4 x 4 block of their shifted
coordinates, then by their lane within it.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import TYPE_CHECKING, Sequence

import numpy as np

from .continuum import AXIS_BITS, MAT_A, MAT_KIND, NODE_SHIFT, SAND
from .continuum_cook import CookedContinuum
from .template import ACT_CONTROL, ACT_GEAR, ACT_KP, ACT_KV, MotorControl

# The Program cooker imports this module for its constants without scipy; only the host reference solves.
if TYPE_CHECKING:
    import scipy.sparse as sp

SQRT2 = float(np.sqrt(2.0))
SQRT3 = float(np.sqrt(3.0))
SQRT6 = float(np.sqrt(6.0))

# A material point is a cone from this many spacings outside a surface inward (Newton's activation distance).
CONTACT_REACH = 0.25
# Marks the warm-start keys of cones held at nodes, `(node key << 6) | shape`, apart from those held at material points,
# `(point << 6) | shape`.
NODE_CONTACT = 1 << 62
# The least node mass, as a share of the heaviest point's.
LIGHTEST = 1e-6

CORNERS = np.array(
    [[(a >> 0) & 1, (a >> 1) & 1, (a >> 2) & 1] for a in range(8)],
    dtype=np.int64,
)


def stress_basis() -> np.ndarray:
    """An orthonormal basis of symmetric 3x3 tensors in the Frobenius product: `I / sqrt(3)` first, then 5
    deviatoric tensors, so a tensor's first coordinate is its trace over `sqrt(3)` and the norm of the other five
    is the norm of its deviator."""
    e = np.zeros((6, 3, 3))
    e[0] = np.eye(3) / SQRT3
    e[1] = np.diag([1.0, -1.0, 0.0]) / SQRT2
    e[2] = np.diag([1.0, 1.0, -2.0]) / SQRT6
    for r, (i, j) in enumerate(((0, 1), (0, 2), (1, 2)), start=3):
        e[r, i, j] = e[r, j, i] = 1.0 / SQRT2
    return e


BASIS = stress_basis()


def cone_slope(friction_angle: float) -> float:
    """The slope `|lambda_T| <= slope lambda_N` of the Drucker-Prager cone matching Mohr-Coulomb at `friction_angle`
    (degrees) in plane strain without dilation, in `stress_basis` coordinates."""
    return float(np.sqrt(6.0) * np.sin(np.radians(friction_angle)) / 3.0)


def project_cone(r: np.ndarray, mu: np.ndarray) -> np.ndarray:
    """The Euclidean projections of `r` (b, d) onto the cones `|r_T| <= mu r_N`."""
    rn = r[:, 0]
    tangent = np.linalg.norm(r[:, 1:], axis=1)
    out = r.copy()
    below = tangent <= -rn / np.maximum(mu, 1e-300)
    out[below] = 0.0
    above = ~below & (tangent > mu * rn)
    scale = (rn[above] + mu[above] * tangent[above]) / (1.0 + mu[above] ** 2)
    out[above, 0] = scale
    out[above, 1:] = (mu[above] * scale / np.maximum(tangent[above], 1e-300))[
        :, None
    ] * r[above, 1:]
    return out


def step_sizes(w: np.ndarray) -> np.ndarray:
    """Each local block's step `rho`, the inverse of a bound on its largest eigenvalue (its largest Gershgorin row
    sum)."""
    return 1.0 / np.abs(w).sum(axis=2).max(axis=1)


def local_step(
    gamma: np.ndarray,
    current: np.ndarray,
    mu: np.ndarray,
    rho: np.ndarray,
    bilateral: np.ndarray | None = None,
    normal_inverse: np.ndarray | None = None,
) -> np.ndarray:
    """One projected step of `b` local blocks (b, d: normal first, then tangential) on De Saxce's fixed point
    `r = proj_K(r - rho (u + mu |u_T| e_N))` from their impulses `current` at velocities `gamma`. Its fixed points
    are exactly Coulomb's law with `|r_T| <= mu r_N`, sliding opposite to `u_T`. A bilateral block holds `u_N = 0`
    with no friction, by a Newton step on its normal through `normal_inverse` (1 over its block's `W_NN`).

    Not the exact local solve: Gauss-Seidel with exact local solves of the 6D law cycles where the material flows
    under a pushed plate (design.md, Mixed MPM), and the projection converges."""
    shifted = gamma.copy()
    shifted[:, 0] += mu * np.linalg.norm(gamma[:, 1:], axis=1)
    r = project_cone(current - rho[:, None] * shifted, mu)
    if bilateral is not None and bilateral.any():
        r[bilateral] = 0.0
        r[bilateral, 0] = (
            current[bilateral, 0]
            - gamma[bilateral, 0] * normal_inverse[bilateral]
        )
    return r


# ---- colliders --------------------------------------------------------------------------------------------------------


@dataclass
class Frame:
    """A moving frame colliders attach to: its origin and rotation where the step starts. A frame of a system
    (`system` >= 0) moves by `jacobian` (6, the system's dofs: the origin's linear velocity, then the angular
    velocity) times the system's velocity; any other frame moves at `velocity` (linear, then angular)."""

    position: np.ndarray
    rotation: np.ndarray = field(default_factory=lambda: np.eye(3))
    system: int = -1
    jacobian: np.ndarray | None = None
    velocity: np.ndarray = field(default_factory=lambda: np.zeros(6))


@dataclass
class System:
    """One unknown block of the solve: `inertia` (n, n), symmetric positive definite, and `velocity` (n), the
    system's velocity at the step's end without the material."""

    inertia: np.ndarray
    velocity: np.ndarray


def drive_inertia(actuators: np.ndarray, h: float) -> np.ndarray:
    """The diagonal (dofs) an articulation's drives add to its system's inertia over a step `h`: `gear^2 (h kv +
    h^2 kp)` for a position drive, `gear^2 h kv` for a velocity drive, from `actuators` (dofs, ACT_FIELDS).

    They are the rigid step's own linearization of its drives (kernels.motor_drive), but a drive at its effort limit,
    which has no stiffness there, is still counted. Without them the material meets limp joints within the solve, and
    each step's drive pushes back what the material moved: LittleDog standing on 3 cm cells sank 77 mm into the bed
    and kept sinking, against 31 mm with them (design.md, Mixed MPM)."""
    control = actuators[:, ACT_CONTROL]
    gear2 = actuators[:, ACT_GEAR] ** 2
    position = gear2 * (h * actuators[:, ACT_KV] + h * h * actuators[:, ACT_KP])
    velocity = gear2 * h * actuators[:, ACT_KV]
    return np.where(
        control == MotorControl.POSITION,
        position,
        np.where(control == MotorControl.VELOCITY, velocity, 0.0),
    )


@dataclass
class Shape:
    """An analytic collider in its frame (-1 for the world): `plane` (the local z = 0 plane, outside along +z),
    `box` (half extents), `sphere` (radius), `capsule` (radius, half length along z) or `cylinder` (radius, half
    height along z), placed at `position` and `rotation` in its frame. A bilateral shape holds the normal velocity at
    zero with no friction, a symmetry plane."""

    kind: str
    size: Sequence[float] = ()
    frame: int = -1
    position: np.ndarray = field(default_factory=lambda: np.zeros(3))
    rotation: np.ndarray = field(default_factory=lambda: np.eye(3))
    friction: float = 0.5
    bilateral: bool = False


def local_distance(
    kind: str, size: np.ndarray, x: np.ndarray
) -> tuple[np.ndarray, np.ndarray]:
    """The signed distance of the local points `x` (n, 3) from a shape's surface, positive outside, and the outward
    unit normal of the nearest surface point."""
    if kind == "plane":
        return x[:, 2].copy(), np.tile([0.0, 0.0, 1.0], (len(x), 1))
    if kind == "sphere":
        length = np.linalg.norm(x, axis=1)
        normal = np.where(
            length[:, None] > 0.0,
            x / np.maximum(length, 1e-300)[:, None],
            [0.0, 0.0, 1.0],
        )
        return length - size[0], normal
    if kind == "capsule":
        axis = np.zeros_like(x)
        axis[:, 2] = np.clip(x[:, 2], -size[1], size[1])
        d, n = local_distance("sphere", size[:1], x - axis)
        return d, n
    if kind == "box":
        return _box_distance(np.asarray(size, dtype=np.float64), x)
    if kind == "cylinder":
        radial = np.linalg.norm(x[:, :2], axis=1)
        outward = np.where(
            radial[:, None] > 0.0,
            x[:, :2] / np.maximum(radial, 1e-300)[:, None],
            [1.0, 0.0],
        )
        flat = np.stack([radial, x[:, 2]], axis=1)
        d, n2 = _box_distance(
            np.array([size[0], size[1]]), flat, signed_first=False
        )
        normal = np.concatenate([outward * n2[:, :1], n2[:, 1:]], axis=1)
        return d, normal
    raise ValueError(f"unknown collider kind {kind!r}")


def _box_distance(
    half: np.ndarray, x: np.ndarray, signed_first: bool = True
) -> tuple[np.ndarray, np.ndarray]:
    """A box's signed distance and outward normal in any dimension; with `signed_first` False the first coordinate is
    a nonnegative radius."""
    q = np.abs(x) - half
    sign = np.where(x >= 0.0, 1.0, -1.0)
    if not signed_first:
        sign[:, 0] = 1.0
    outside = np.maximum(q, 0.0)
    out = np.linalg.norm(outside, axis=1)
    inside = np.minimum(q.max(axis=1), 0.0)
    normal = np.zeros_like(x)
    far = out > 0.0
    normal[far] = sign[far] * outside[far] / out[far, None]
    deepest = np.argmax(q, axis=1)
    rows = np.flatnonzero(~far)
    normal[rows, deepest[rows]] = sign[rows, deepest[rows]]
    return out + inside, normal


def shape_pose(
    shape: Shape, frames: Sequence[Frame]
) -> tuple[np.ndarray, np.ndarray]:
    if shape.frame < 0:
        return np.asarray(shape.rotation, dtype=np.float64), np.asarray(
            shape.position, dtype=np.float64
        )
    frame = frames[shape.frame]
    rotation = frame.rotation @ shape.rotation
    return rotation, frame.position + frame.rotation @ shape.position


def shape_distance(
    shape: Shape, frames: Sequence[Frame], x: np.ndarray
) -> tuple[np.ndarray, np.ndarray]:
    """The world points' signed distances from the shape and its outward normals in world coordinates."""
    rotation, origin = shape_pose(shape, frames)
    d, n = local_distance(
        shape.kind,
        np.asarray(shape.size, dtype=np.float64),
        (x - origin) @ rotation,
    )
    return d, n @ rotation.T


def skew(r: np.ndarray) -> np.ndarray:
    """Cross-product matrices of the rows of `r` (n, 3): `skew(r) @ w = r x w`."""
    s = np.zeros(r.shape[:-1] + (3, 3))
    s[..., 0, 1], s[..., 0, 2] = -r[..., 2], r[..., 1]
    s[..., 1, 0], s[..., 1, 2] = r[..., 2], -r[..., 0]
    s[..., 2, 0], s[..., 2, 1] = -r[..., 1], r[..., 0]
    return s


def tangent_frames(n: np.ndarray) -> np.ndarray:
    """Rows (normal, tangent, tangent) of an orthonormal frame per unit normal."""
    helper = np.where(
        np.abs(n[:, :1]) < 0.9, [[1.0, 0.0, 0.0]], [[0.0, 1.0, 0.0]]
    )
    t1 = np.cross(n, helper)
    t1 /= np.linalg.norm(t1, axis=1, keepdims=True)
    return np.stack([n, t1, np.cross(n, t1)], axis=1)


# ---- the step ---------------------------------------------------------------------------------------------------------


@dataclass(frozen=True)
class MixedOptions:
    """The solve takes at most `iterations` Gauss-Seidel sweeps, each mixed with the `anderson` sweeps before it
    (0 for plain sweeps), and stops early once a sweep changes the nodes' mass-weighted RMS velocity by less than
    `tolerance` times `|g| h`, after at least `least_iterations`. A cell whose points fill less than `packing` of the
    part of it outside the colliders compresses freely until they do (Newton's `critical_fraction`); at 0 no cell
    compresses."""

    gravity: tuple[float, float, float] = (0.0, 0.0, -9.81)
    iterations: int = 500
    tolerance: float = 0.0
    least_iterations: int = 1
    packing: float = 0.0
    anderson: int = 5


ANDERSON_REGULARIZATION = 1e-10


def anderson_weights(normal: np.ndarray, rhs: np.ndarray) -> np.ndarray:
    """Anderson's least-squares weights from the normal equations `DF^T DF` and `DF^T f`, damped by
    `ANDERSON_REGULARIZATION` times their largest diagonal so repeated or vanishing differences stay solvable."""
    damping = ANDERSON_REGULARIZATION * max(
        float(np.max(np.diag(normal))), 1e-300
    )
    return np.linalg.solve(normal + damping * np.eye(len(rhs)), rhs)


@dataclass
class Solve:
    """One step's solve: the nodes' flat velocities `u` (from `free`, the velocities without any impulse) and masses,
    the cells' impulses `h lambda` and what their local steps read, colored by parity, the cone batches in their
    groups' order, and the systems' velocities (from `qd_free`, without any impulse); the sweeps leave their count and
    their residuals over `scale` (`|g| h`)."""

    u: np.ndarray
    free: np.ndarray
    node_mass: np.ndarray
    impulse: np.ndarray
    cell_nodes: np.ndarray
    b_cell: np.ndarray
    offsets: np.ndarray
    cell_slope: np.ndarray
    cell_rho: np.ndarray
    parity: np.ndarray
    colors: list
    b_matrix: sp.csr_matrix
    batches: list
    qd: list
    qd_free: list
    scale: float
    iterations: int = 0
    history: list = field(default_factory=list)


def _pack(c: np.ndarray) -> np.ndarray:
    """Block-grid keys of shifted integer coordinates (n, 3): the block's key, then the lane within the block."""
    c = c.astype(np.int64)
    block = c >> 2
    lane = c & 3
    key = (
        block[:, 0]
        | (block[:, 1] << AXIS_BITS)
        | (block[:, 2] << (2 * AXIS_BITS))
    )
    return (key << 6) | lane[:, 0] | (lane[:, 1] << 2) | (lane[:, 2] << 4)


def _unpack(key: np.ndarray) -> np.ndarray:
    mask = (1 << AXIS_BITS) - 1
    block = key >> 6
    lane = key & 63
    out = np.empty((len(key), 3), dtype=np.int64)
    for axis in range(3):
        out[:, axis] = (((block >> (axis * AXIS_BITS)) & mask) << 2) | (
            (lane >> (2 * axis)) & 3
        )
    return out


@dataclass
class StepReport:
    """What one step did: the sweeps it ran, the last sweep's RMS change of the nodes' velocities over `|g| h`,
    the counts of cells, nodes and cones, and per shape its impulse on the material's opposite (the force times
    `h` that the material exerted on the shape) and the torque of that about the shape's frame origin."""

    iterations: int
    residual: float
    cells: int
    nodes: int
    contacts: int
    impulses: np.ndarray
    torques: np.ndarray
    history: list[float]


class MixedWorld:
    """Granular material points stepped by Mixed MPM. Each step takes the colliders' shapes and frames where the step
    starts and the systems that respond, and leaves the systems' solved velocities in `systems[i].velocity`."""

    def __init__(
        self,
        cooked: CookedContinuum,
        options: MixedOptions | None = None,
        origin=None,
    ):
        kinds = cooked.materials[:, MAT_KIND]
        if not np.all(kinds == SAND):
            raise ValueError("Mixed MPM steps granular material only")
        self.cooked = cooked
        self.options = MixedOptions() if options is None else options
        self.spacing = float(cooked.spacing)
        self.origin = np.asarray(
            cooked.origin if origin is None else origin, dtype=np.float64
        )
        self.positions = cooked.positions.copy()
        self.velocities = cooked.velocities.copy()
        self.affine = np.zeros((cooked.points, 3, 3))
        # Each point's stress `lambda = -sigma` in `stress_basis` coordinates, the next step's warm start.
        self.stress = np.zeros((cooked.points, 6))
        # The last step's cone forces in world coordinates by `contact_key`, ascending, the next step's warm start.
        self.contact_keys = np.zeros(0, dtype=np.int64)
        self.contact_forces = np.zeros((0, 3))
        angle = np.degrees(np.arcsin(cooked.materials[:, MAT_A]))
        self.slope = np.array([cone_slope(a) for a in angle])[cooked.material]

    # -- grid -------------------------------------------------------------------------------------------------------

    def _grid(self):
        dx = self.spacing
        scaled = (self.positions - self.origin) / dx
        base = np.floor(scaled).astype(np.int64)
        f = scaled - base
        cell_keys, point_cell = np.unique(
            _pack(base + NODE_SHIFT), return_inverse=True
        )
        cell_coords = _unpack(cell_keys)
        corner_keys = _pack(
            (cell_coords[:, None, :] + CORNERS[None]).reshape(-1, 3)
        )
        node_keys, corner_node = np.unique(corner_keys, return_inverse=True)
        cell_nodes = corner_node.reshape(-1, 8)
        # Trilinear weights and their gradients over each point's cell corners.
        g = np.where(CORNERS[None] == 1, f[:, None, :], 1.0 - f[:, None, :])
        weights = g.prod(axis=2)
        grads = np.empty(g.shape)
        slope = np.where(CORNERS == 1, 1.0, -1.0) / dx
        for s in range(3):
            others = [t for t in range(3) if t != s]
            grads[:, :, s] = (
                slope[None, :, s] * g[:, :, others[0]] * g[:, :, others[1]]
            )
        return point_cell, cell_coords, cell_nodes, node_keys, weights, grads

    def _collider_volume(
        self,
        cell_coords: np.ndarray,
        shapes: Sequence[Shape],
        frames: Sequence[Frame],
    ) -> np.ndarray:
        """Each cell's volume inside unilateral shapes, from 8 samples at its quarter points. Uncounted, a footing's
        cells read as half empty and the material under it compresses into room the footing fills."""
        dx = self.spacing
        quarter = 0.25 + 0.5 * CORNERS
        samples = (
            (cell_coords - NODE_SHIFT)[:, None, :] + quarter[None]
        ) * dx + self.origin
        flat = samples.reshape(-1, 3)
        inside = np.zeros(len(flat), dtype=bool)
        for shape in shapes:
            if not shape.bilateral:
                inside |= shape_distance(shape, frames, flat)[0] < 0.0
        return inside.reshape(-1, 8).mean(axis=1) * dx**3

    # -- step -------------------------------------------------------------------------------------------------------

    def step(
        self,
        h: float,
        shapes: Sequence[Shape] = (),
        frames: Sequence[Frame] = (),
        systems: Sequence[System] = (),
    ) -> StepReport:
        dx = self.spacing
        options = self.options
        gravity = np.asarray(options.gravity, dtype=np.float64)
        x, v, mass, volume = (
            self.positions,
            self.velocities,
            self.cooked.mass,
            self.cooked.volume,
        )
        point_cell, cell_coords, cell_nodes, node_keys, weights, grads = (
            self._grid()
        )
        cells, nodes = len(cell_coords), len(node_keys)
        node_coords = (_unpack(node_keys) - NODE_SHIFT) * dx + self.origin
        point_nodes = cell_nodes[point_cell]

        # Lumped mass and APIC momentum, then the free velocity.
        flat_nodes = point_nodes.ravel()
        mw = (mass[:, None] * weights).ravel()
        node_mass = np.bincount(flat_nodes, mw, nodes)
        offset = node_coords[point_nodes] - x[:, None, :]
        carried = v[:, None, :] + np.einsum("pij,paj->pai", self.affine, offset)
        momentum = np.stack(
            [
                np.bincount(flat_nodes, mw * carried[:, :, k].ravel(), nodes)
                for k in range(3)
            ],
            axis=1,
        )
        # A point on a cell's face weighs nothing on the corners across the cell; a node only such points reach keeps
        # a floor of mass, so it stays finite and moves freely with the cell's stress.
        node_mass = np.maximum(node_mass, LIGHTEST * mass.max())
        inverse_mass = 1.0 / node_mass
        u = momentum * inverse_mass[:, None] + h * gravity
        u_flat = u.ravel()
        inverse_mass3 = np.repeat(inverse_mass, 3)

        # Cells: the strain operator, its offsets and Delassus blocks.
        summed = np.zeros((cells, 8, 3))
        np.add.at(summed, point_cell, volume[:, None, None] * grads)
        b_cell = np.einsum("rst,cat->cras", BASIS, summed)
        filled = np.bincount(point_cell, volume, cells)
        offsets = np.zeros((cells, 6))
        if options.packing > 0.0:
            room = (
                options.packing
                * (dx**3 - self._collider_volume(cell_coords, shapes, frames))
                - filled
            )
            offsets[:, 0] = np.maximum(room, 0.0) / (SQRT3 * h)
        w_cell = np.einsum(
            "cras,cqas,ca->crq", b_cell, b_cell, inverse_mass[cell_nodes]
        )
        cell_slope = (
            np.bincount(point_cell, volume * self.slope, cells) / filled
        )
        warm = np.zeros((cells, 6))
        np.add.at(warm, point_cell, volume[:, None] * self.stress)
        impulse = h * warm / filled[:, None]
        rows = (
            (
                6 * np.arange(cells)[:, None, None, None]
                + np.arange(6)[None, :, None, None]
            )
            .repeat(8, 2)
            .repeat(3, 3)
        )
        cols = np.broadcast_to(
            (
                3 * cell_nodes[:, None, :, None]
                + np.arange(3)[None, None, None, :]
            ),
            rows.shape,
        )
        import scipy.sparse as sp

        b_matrix = sp.csr_matrix(
            (b_cell.ravel(), (rows.ravel(), cols.ravel())),
            shape=(6 * cells, 3 * nodes),
        )
        cell_rho = step_sizes(w_cell)
        parity = (
            (cell_coords[:, 0] & 1)
            | ((cell_coords[:, 1] & 1) << 1)
            | ((cell_coords[:, 2] & 1) << 2)
        )
        colors = []
        for color in range(8):
            members = np.flatnonzero(parity == color)
            if len(members) == 0:
                continue
            take = (6 * members[:, None] + np.arange(6)).ravel()
            block = b_matrix[take]
            colors.append((members, block, block.T.tocsr()))
        free = u_flat.copy()
        # Internal stress moves no momentum: each point's corner gradients sum to zero.
        u_flat += inverse_mass3 * (b_matrix.T @ impulse.ravel())

        contacts = self._contacts(
            h,
            point_cell,
            cell_coords,
            point_nodes,
            weights,
            node_keys,
            node_coords,
            inverse_mass,
            shapes,
            frames,
            systems,
        )
        qd = [np.array(s.velocity, dtype=np.float64) for s in systems]
        qd_free = [q.copy() for q in qd]
        for batch in contacts["batches"]:
            if len(self.contact_keys) == 0:
                break
            found = np.minimum(
                np.searchsorted(self.contact_keys, batch["key"]),
                len(self.contact_keys) - 1,
            )
            known = self.contact_keys[found] == batch["key"]
            if not known.any():
                continue
            world = np.zeros((len(known), 3))
            world[known] = h * self.contact_forces[found[known]]
            batch["impulse"] = np.einsum("bij,bj->bi", batch["frame"], world)
            batch["impulse"][:, 0] = np.maximum(batch["impulse"][:, 0], 0.0)
            batch["impulse"][batch["bilateral"], 1:] = 0.0
            world = np.einsum("bji,bj->bi", batch["frame"], batch["impulse"])
            u_flat += inverse_mass3 * (batch["scatter"] @ world.ravel())
            self._push_systems(batch, world, qd)

        solve = Solve(
            u=u_flat,
            free=free,
            node_mass=node_mass,
            impulse=impulse,
            cell_nodes=cell_nodes,
            b_cell=b_cell,
            offsets=offsets,
            cell_slope=cell_slope,
            cell_rho=cell_rho,
            parity=parity,
            colors=colors,
            b_matrix=b_matrix,
            batches=contacts["batches"],
            qd=qd,
            qd_free=qd_free,
            scale=np.linalg.norm(gravity) * h if np.any(gravity) else 1.0,
        )
        self._iterate(solve)
        u_flat, impulse, qd, iterations, history = (
            solve.u,
            solve.impulse,
            solve.qd,
            solve.iterations,
            solve.history,
        )
        for s, system in enumerate(systems):
            system.velocity = qd[s]
        u = u_flat.reshape(-1, 3)
        impulses = np.zeros((len(shapes), 3))
        torques = np.zeros((len(shapes), 3))
        keys, forces = [np.zeros(0, dtype=np.int64)], [np.zeros((0, 3))]
        for batch in contacts["batches"]:
            world = np.einsum("bji,bj->bi", batch["frame"], batch["impulse"])
            np.add.at(impulses, batch["shape"], -world)
            np.add.at(torques, batch["shape"], -np.cross(batch["arm"], world))
            keys.append(batch["key"])
            forces.append(world / h)
        keys = np.concatenate(keys)
        order = np.argsort(keys, kind="stable")
        self.contact_keys, self.contact_forces = (
            keys[order],
            np.concatenate(forces)[order],
        )

        # Points take the grid's velocity and gradient, move, and keep their cell's stress for the next step.
        self.velocities = np.einsum("pa,pai->pi", weights, u[point_nodes])
        self.affine = np.einsum("pai,paj->pij", u[point_nodes], grads)
        self.positions = x + h * self.velocities
        self.stress = impulse[point_cell] / h
        self._project_out(h, shapes, frames, systems)
        return StepReport(
            iterations=iterations,
            residual=history[-1] if history else 0.0,
            cells=cells,
            nodes=nodes,
            contacts=sum(len(b["nodes"]) for b in contacts["batches"]),
            impulses=impulses,
            torques=torques,
            history=history,
        )

    def _iterate(self, solve: Solve) -> None:
        """The sweeps: each runs the cells' colors, then the cones' groups, then mixes with the sweeps before it."""
        options = self.options
        batches = solve.batches
        inverse_mass3 = np.repeat(1.0 / solve.node_mass, 3)
        total_mass = solve.node_mass.sum()
        u_flat, impulse, qd = solve.u, solve.impulse, solve.qd
        past_x, past_g = [], []
        for iterations in range(1, options.iterations + 1):
            solve.iterations = iterations
            before = u_flat.copy()
            x_now = np.concatenate(
                [impulse.ravel()] + [b["impulse"].ravel() for b in batches]
            )
            for members, block, transposed in solve.colors:
                gamma = (block @ u_flat).reshape(-1, 6) + solve.offsets[members]
                current = impulse[members]
                solved = local_step(
                    gamma,
                    current,
                    solve.cell_slope[members],
                    solve.cell_rho[members],
                )
                u_flat += inverse_mass3 * (
                    transposed @ (solved - current).ravel()
                )
                impulse[members] = solved
            pending = []
            for i, batch in enumerate(batches):
                pending.append(
                    (batch, self._solve_batch(batch, u_flat, inverse_mass3, qd))
                )
                if (
                    i + 1 == len(batches)
                    or batches[i + 1]["group"] != batch["group"]
                ):
                    for done, change in pending:
                        self._push_systems(done, change, qd)
                    pending = []
            # The sweep's own change is the fixed-point residual; the mix can land next to the last iterate anywhere.
            change = (u_flat - before).reshape(-1, 3)
            if options.anderson:
                past_x.append(x_now)
                past_g.append(
                    np.concatenate(
                        [impulse.ravel()]
                        + [b["impulse"].ravel() for b in batches]
                    )
                )
                del (
                    past_x[: -(options.anderson + 1)],
                    past_g[: -(options.anderson + 1)],
                )
                if len(past_x) > 1:
                    u_flat[:] = self._anderson_mix(
                        past_x, past_g, solve, inverse_mass3
                    )
            residual = float(
                np.sqrt(
                    (solve.node_mass * (change**2).sum(axis=1)).sum()
                    / total_mass
                )
                / solve.scale
            )
            solve.history.append(residual)
            if (
                iterations >= options.least_iterations
                and residual < options.tolerance
            ):
                break

    @staticmethod
    def _anderson_mix(past_x, past_g, solve: Solve, inverse_mass3):
        """Replaces the last sweep's impulses by Anderson's mix (type II) of the sweeps `past_g` from `past_x`, and
        rebuilds the velocities from them. The mix can leave the cones, so each block is projected back onto its
        own; the velocities come from the impulses alone, since the sweep's incremental updates hold only for the
        impulses it produced."""
        f = [g - x for g, x in zip(past_g, past_x, strict=True)]
        df = np.stack([f[j + 1] - f[j] for j in range(len(f) - 1)], axis=1)
        dg = np.stack(
            [past_g[j + 1] - past_g[j] for j in range(len(f) - 1)], axis=1
        )
        mixed = past_g[-1] - dg @ anderson_weights(df.T @ df, df.T @ f[-1])
        impulse, qd = solve.impulse, solve.qd
        at = impulse.size
        impulse[:] = project_cone(mixed[:at].reshape(-1, 6), solve.cell_slope)
        u_flat = solve.free + inverse_mass3 * (
            solve.b_matrix.T @ impulse.ravel()
        )
        for s in range(len(qd)):
            qd[s][:] = solve.qd_free[s]
        for batch in solve.batches:
            n = batch["impulse"].size
            part = mixed[at : at + n].reshape(-1, 3)
            at += n
            projected = project_cone(part, batch["mu"])
            projected[batch["bilateral"]] = 0.0
            projected[batch["bilateral"], 0] = part[batch["bilateral"], 0]
            batch["impulse"] = projected
            world = np.einsum("bji,bj->bi", batch["frame"], projected)
            u_flat += inverse_mass3 * (batch["scatter"] @ world.ravel())
            MixedWorld._push_systems(batch, world, qd)
        return u_flat

    def _contacts(
        self,
        h,
        point_cell,
        cell_coords,
        point_nodes,
        weights,
        node_keys,
        node_coords,
        inverse_mass,
        shapes,
        frames,
        systems,
    ):
        dx = self.spacing
        batches = []
        # A unilateral shape takes a cone at each material point within reach, holding the point's interpolated
        # velocity, with the gap from the point's cube of volume to the surface. Cones at node-lattice points (Newton's
        # S2 basis) hold node velocities with the nodes' gaps: a plate rode on node layers up to a cell inside it, the
        # next layer engaged only when the base reached it, and a 6 cm plate on a 3 cm grid sank a cell at a time to
        # 3.5 times Terzaghi's depth without settling, and with no cell compressing (`packing` 0) still 1.4 to 2.8
        # times on 3 to 1.5 cm cells, against 0.8 to 1.2 at the points. Taking the gap from the material for lattice
        # cones instead let the nodes a cell beyond the rim hold the plate, several times too stiff.
        # A point takes a cone for every shape within reach, so the ground does not hide a body touching the same
        # point.
        found = []
        for s, shape in enumerate(shapes):
            if shape.bilateral:
                continue
            d, n = shape_distance(shape, frames, self.positions)
            near = np.flatnonzero(d < CONTACT_REACH * dx)
            found.append((near, np.full(len(near), s), d[near], n[near]))
        active = (
            np.concatenate([f[0] for f in found])
            if found
            else np.zeros(0, dtype=np.int64)
        )
        if len(active):
            owner = np.concatenate([f[1] for f in found])
            gap = np.concatenate([f[2] for f in found])
            normal = np.concatenate([f[3] for f in found])
            # Cones in one cell share its 8 nodes and cells of one parity share none. A group is a parity: its batches
            # take the cells' cones by rank, so on the device a lane runs one cell's cones in order and a dispatch the
            # group. The systems take a group's impulses after its last batch.
            cell = point_cell[active]
            order = np.lexsort((owner, active, cell))
            active, owner, gap, normal, cell = (
                active[order],
                owner[order],
                gap[order],
                normal[order],
                cell[order],
            )
            _, first, count = np.unique(
                cell, return_index=True, return_counts=True
            )
            rank = np.arange(len(active)) - np.repeat(first, count)
            coords = cell_coords[cell]
            parity = (
                (coords[:, 0] & 1)
                | ((coords[:, 1] & 1) << 1)
                | ((coords[:, 2] & 1) << 2)
            )
            for color in range(8):
                for r in range(int(rank.max()) + 1):
                    chosen = np.flatnonzero((parity == color) & (rank == r))
                    if len(chosen) == 0:
                        continue
                    pick = active[chosen]
                    batches.append(
                        self._batch(
                            h,
                            point_nodes[pick],
                            weights[pick],
                            self.positions[pick],
                            normal[chosen],
                            gap[chosen],
                            owner[chosen],
                            (pick.astype(np.int64) << 6) | owner[chosen],
                            inverse_mass,
                            shapes,
                            frames,
                            systems,
                            group=color,
                            cells=cell[chosen],
                        )
                    )
        # A bilateral shape, a symmetry plane, holds the normal velocity of the nodes on it. Held at the material
        # points, four points on each cell face constrained mixes of the nodes on the plane and a layer in, the
        # neighbouring cells' constraints were redundant, and opposing impulses grew without bound in their null space.
        group = 8
        for s, shape in enumerate(shapes):
            if not shape.bilateral:
                continue
            d, n = shape_distance(shape, frames, node_coords)
            near = np.flatnonzero(np.abs(d) < CONTACT_REACH * dx)
            if len(near) == 0:
                continue
            nodes = np.zeros((len(near), 8), dtype=np.int64)
            nodes[:] = near[:, None]
            pair = np.zeros((len(near), 8))
            pair[:, 0] = 1.0
            batches.append(
                self._batch(
                    h,
                    nodes,
                    pair,
                    node_coords[near],
                    n[near],
                    np.zeros(len(near)),
                    np.full(len(near), s),
                    NODE_CONTACT | (node_keys[near] << 6) | s,
                    inverse_mass,
                    shapes,
                    frames,
                    systems,
                    group=group,
                    cells=np.full(len(near), -1),
                )
            )
            group += 1
        MixedWorld._step_sizes(batches, systems)
        return {"batches": batches}

    @staticmethod
    def _step_sizes(batches, systems):
        """Each cone's step and normal inverse from its Delassus block. A group's cones all see the systems' velocity
        from before the group, so each system's part is bounded as if all its cones in the group pushed at once."""
        groups = np.array([b["group"] for b in batches], dtype=np.int64)
        for g in np.unique(groups):
            members = [batches[i] for i in np.flatnonzero(groups == g)]
            share = sum(
                np.bincount(
                    b["system"][b["system"] >= 0], minlength=len(systems)
                )
                for b in members
            )
            for batch in members:
                w_world = batch["node_part"][:, None, None] * np.eye(3)
                if batch["jacobian"] is not None:
                    moving = batch["system"] >= 0
                    w_world[moving] += (
                        share[batch["system"][moving], None, None]
                        * batch["system_part"][moving]
                    )
                w_local = np.einsum(
                    "bij,bjk,blk->bil", batch["frame"], w_world, batch["frame"]
                )
                batch["rho"] = step_sizes(w_local)
                batch["normal_inverse"] = 1.0 / w_local[:, 0, 0]

    @staticmethod
    def _batch(
        h,
        nodes,
        pair,
        position,
        normal,
        gap,
        shape_index,
        key,
        inverse_mass,
        shapes,
        frames,
        systems,
        group,
        cells,
    ):
        """A batch of cones that share no node: each holds the velocity `sum pair[a] u[nodes[a]]` at `position`, the
        cones of `cells` (-1 for none) in `group`."""
        k = len(key)
        frame = tangent_frames(normal)
        surface = np.zeros((k, 3))
        system = np.full(k, -1)
        arms = np.zeros((k, 3))
        jac = None
        dofs = max((len(s.velocity) for s in systems), default=0)
        if dofs:
            jac = np.zeros((k, 3, dofs))
        for s, shape in enumerate(shapes):
            mine = np.flatnonzero(shape_index == s)
            if len(mine) == 0 or shape.frame < 0:
                continue
            f = frames[shape.frame]
            arm = position[mine] - f.position
            arms[mine] = arm
            if f.system >= 0:
                system[mine] = f.system
                jf = np.asarray(f.jacobian, dtype=np.float64)
                n = jf.shape[1]
                jac[mine, :, :n] = jf[None, :3, :] - np.einsum(
                    "bij,jn->bin", skew(arm), jf[3:, :]
                )
            else:
                surface[mine] = f.velocity[:3] + np.cross(f.velocity[3:], arm)
        # Per cone `A^-1 J^T`, the system's velocity change per world impulse, and `J A^-1 J^T`, its Delassus part.
        gain = None if jac is None else np.zeros((k, dofs, 3))
        system_part = np.zeros((k, 3, 3))
        for s, sysm in enumerate(systems):
            mine = np.flatnonzero(system == s)
            if len(mine) == 0:
                continue
            n = len(sysm.velocity)
            gain[mine, :n] = np.einsum(
                "nm,bim->bni", np.linalg.inv(sysm.inertia), jac[mine, :, :n]
            )
            system_part[mine] = np.einsum(
                "bin,bnj->bij", jac[mine, :, :n], gain[mine, :n]
            )
        cols = 3 * nodes[:, :, None] + np.arange(3)
        rows = np.broadcast_to(
            3 * np.arange(k)[:, None, None] + np.arange(3), cols.shape
        )
        vals = np.broadcast_to(pair[:, :, None], cols.shape)
        import scipy.sparse as sp

        g = sp.csr_matrix(
            (vals.ravel(), (rows.ravel(), cols.ravel())),
            shape=(3 * k, 3 * len(inverse_mass)),
        )
        return {
            "key": key,
            "group": group,
            "cells": cells,
            "nodes": nodes,
            "pair": pair,
            "gather": g,
            "scatter": g.T.tocsr(),
            "frame": frame,
            "node_part": (pair**2 * inverse_mass[nodes]).sum(axis=1),
            "system_part": system_part,
            "gain": gain,
            "mu": np.array([shapes[i].friction for i in shape_index]),
            "bilateral": np.array([shapes[i].bilateral for i in shape_index]),
            "approach": np.maximum(gap, 0.0) / h,
            "surface": surface,
            "system": system,
            "jacobian": jac,
            "shape": shape_index,
            "arm": arms,
            "impulse": np.zeros((k, 3)),
        }

    @staticmethod
    def _solve_batch(batch, u_flat, inverse_mass3, qd):
        """One local step of the batch's cones; returns their world impulses' change for the systems to take."""
        relative = (batch["gather"] @ u_flat).reshape(-1, 3) - batch["surface"]
        system = batch["system"]
        moving = np.flatnonzero(system >= 0)
        for s in np.unique(system[moving]):
            mine = moving[system[moving] == s]
            n = len(qd[s])
            relative[mine] -= np.einsum(
                "bin,n->bi", batch["jacobian"][mine, :, :n], qd[s]
            )
        gamma = np.einsum("bij,bj->bi", batch["frame"], relative)
        gamma[:, 0] += batch["approach"]
        current = batch["impulse"]
        solved = local_step(
            gamma,
            current,
            batch["mu"],
            batch["rho"],
            batch["bilateral"],
            batch["normal_inverse"],
        )
        change = np.einsum("bji,bj->bi", batch["frame"], solved - current)
        u_flat += inverse_mass3 * (batch["scatter"] @ change.ravel())
        batch["impulse"] = solved
        return change

    @staticmethod
    def _push_systems(batch, world, qd):
        """The systems take the opposite of the world impulses `world` the batch's cones give the material."""
        system = batch["system"]
        moving = np.flatnonzero(system >= 0)
        for s in np.unique(system[moving]):
            mine = moving[system[moving] == s]
            n = len(qd[s])
            qd[s] -= np.einsum(
                "bni,bi->n", batch["gain"][mine, :n], world[mine]
            )

    def _project_out(self, h, shapes, frames, systems):
        """Moves points that end inside a shape, where it is at the step's end, to its surface, and removes their
        velocity into it."""
        if not shapes:
            return
        moved = []
        for f in frames:
            if f.system >= 0:
                velocity = np.asarray(f.jacobian) @ systems[f.system].velocity
            else:
                velocity = np.asarray(f.velocity)
            moved.append(
                Frame(
                    position=f.position + h * velocity[:3],
                    rotation=f.rotation,
                    velocity=velocity,
                )
            )
        for shape in shapes:
            d, n = shape_distance(shape, moved, self.positions)
            inside = d < 0.0
            if not inside.any():
                continue
            self.positions[inside] -= d[inside, None] * n[inside]
            surface = np.zeros((int(inside.sum()), 3))
            if shape.frame >= 0:
                f = moved[shape.frame]
                surface = f.velocity[:3] + np.cross(
                    f.velocity[3:], self.positions[inside] - f.position
                )
            into = np.einsum(
                "pi,pi->p", self.velocities[inside] - surface, n[inside]
            )
            self.velocities[inside] -= (
                np.minimum(into, 0.0)[:, None] * n[inside]
            )
