"""Facade windows drawn as the rooms behind them by interior mapping (van Dongen, "Interior Mapping: A New Technique
for Rendering Realistic Buildings", CGI 2008): the view ray through a pane is cast into a box room behind it, and the
room's wall, floor or ceiling it meets is shaded where it meets it. No geometry or texture is needed per room.

The facade grammar (Vernon/pcg/mesh/building_mesh.cpp) lays a pane's uv out as its room's front wall: x from 0 to 1
across the bay the window stands in and y from 0 to 1 up its floor, plus twice the window's variant in x, a whole
number in [0, 64), which picks the room's colors, its furniture and its curtains or blinds.
"""

from __future__ import annotations

from typing import Annotated

import vernon_dsl as vd

from .common import xyz
from .shading import DefaultLit
from .surface import (
    GEOMETRY_DATA,
    SurfaceContext,
    SurfaceInputs,
    VertexContext,
    VertexInputs,
)

# The pane's front plane holds the curtains and blinds this far into the room, as a fraction of its depth.
CURTAIN_DEPTH = 0.03
GLASS_ROUGHNESS = 0.06


@vd.struct(shared=True)
class WindowParams:
    # xyz: a room's width (along the wall), height and depth in meters; w: the share of the light outside that
    # lights the room behind its curtains, which is dimmer than the facade.
    room: vd.Vector[vd.f32, 4]


@vd.func
def modulo(value: vd.f32, divisor: vd.f32) -> vd.f32:
    return value - divisor * vd.floor(value / divisor)


@vd.func
def pick(
    index: vd.f32,
    a: vd.Vector[vd.f32, 3],
    b: vd.Vector[vd.f32, 3],
    c: vd.Vector[vd.f32, 3],
    d: vd.Vector[vd.f32, 3],
) -> vd.Vector[vd.f32, 3]:
    """One of four colors by an index in [0, 4)."""
    result = a
    if index > 0.5:
        result = b
    if index > 1.5:
        result = c
    if index > 2.5:
        result = d
    return result


@vd.func
def exit_distance(origin: vd.f32, direction: vd.f32) -> vd.f32:
    """How far along a ray across a unit slab it leaves the slab."""
    wall = 0.0
    if direction > 0.0:
        wall = 1.0
    step = direction
    if vd.abs(step) < 1e-5:
        step = 1e-5
    return vd.max((wall - origin) / step, 0.0)


@vd.func
def room_color(
    cell: vd.Vector[vd.f32, 2], ray: vd.Vector[vd.f32, 3], variant: vd.f32
) -> vd.Vector[vd.f32, 3]:
    """The color the ray from `cell` on the front wall meets in a unit room, along `ray` in room units."""
    walls = vd.floor(modulo(variant, 4.0))
    furniture = vd.floor(modulo(vd.floor(variant / 4.0), 4.0))
    wall = pick(
        walls,
        vd.Vector([0.86, 0.82, 0.74]),
        vd.Vector([0.80, 0.84, 0.86]),
        vd.Vector([0.88, 0.80, 0.70]),
        vd.Vector([0.78, 0.82, 0.72]),
    )
    floor = pick(
        furniture,
        vd.Vector([0.50, 0.36, 0.24]),
        vd.Vector([0.62, 0.48, 0.34]),
        vd.Vector([0.42, 0.42, 0.44]),
        vd.Vector([0.56, 0.40, 0.30]),
    )
    sofa = pick(
        modulo(furniture + walls, 4.0),
        vd.Vector([0.30, 0.38, 0.52]),
        vd.Vector([0.56, 0.30, 0.26]),
        vd.Vector([0.36, 0.46, 0.34]),
        vd.Vector([0.62, 0.54, 0.40]),
    )
    tx = exit_distance(cell[0], ray[0])
    ty = exit_distance(cell[1], ray[1])
    tz = 1.0 / vd.max(ray[2], 1e-3)
    t = vd.min(tx, vd.min(ty, tz))
    hit = vd.Vector([cell[0], cell[1], 0.0]) + ray * t
    color = wall * 0.9
    if t == tz:
        color = wall * 0.78
        # A sofa or a cabinet against the back wall, and a picture over it.
        if hit[1] < 0.3 and hit[0] > 0.18 and hit[0] < 0.72:
            color = sofa * 0.8
        if hit[1] > 0.45 and hit[1] < 0.65 and hit[0] > 0.34 and hit[0] < 0.56:
            color = (
                pick(walls, sofa, floor, vd.Vector([0.9, 0.88, 0.8]), sofa)
                * 0.9
            )
    elif t == ty:
        if ray[1] < 0.0:
            color = floor * (0.8 + 0.2 * modulo(vd.floor(hit[0] * 8.0), 2.0))
        else:
            color = vd.Vector([0.95, 0.94, 0.90])
    # Light falls off into the room from the window.
    return color * (1.0 - 0.7 * hit[2])


@vd.func
def front_plane(
    cell: vd.Vector[vd.f32, 2],
    ray: vd.Vector[vd.f32, 3],
    variant: vd.f32,
    behind: vd.Vector[vd.f32, 3],
) -> vd.Vector[vd.f32, 3]:
    """`behind` seen past the curtains or blinds just inside the pane."""
    style = vd.floor(modulo(vd.floor(variant / 16.0), 4.0))
    shift = CURTAIN_DEPTH / vd.max(ray[2], 1e-3)
    x = cell[0] + ray[0] * shift
    y = cell[1] + ray[1] * shift
    cloth = pick(
        modulo(variant, 4.0),
        vd.Vector([0.92, 0.88, 0.78]),
        vd.Vector([0.70, 0.36, 0.32]),
        vd.Vector([0.52, 0.62, 0.70]),
        vd.Vector([0.86, 0.78, 0.52]),
    )
    color = behind
    # Curtains part around the bay's middle by an amount the variant sets; the pane shows their inner edges.
    opening = 0.08 + 0.03 * modulo(variant, 3.0)
    # Cloth behind glass, lit from one side only, reads a little darker than the wall outside.
    folds = 0.62 + 0.14 * vd.sin(x * 90.0)
    if style == 1.0 and vd.abs(x - 0.5) > opening:
        color = cloth * folds
    if style == 2.0 and x - 0.5 < -opening * 0.5:
        color = cloth * folds
    # Blinds let down from the head to a height the variant sets, in slats.
    drop = 0.68 - 0.05 * modulo(variant, 4.0)
    if style == 3.0 and y > drop:
        color = vd.Vector([0.90, 0.88, 0.82]) * (0.64 + 0.1 * vd.sin(y * 260.0))
    return color


@vd.params
class WindowSurface:
    params: Annotated[WindowParams, vd.uniform(set=3)]

    @vd.func
    def vertex(
        self, vertex: VertexInputs, context: VertexContext
    ) -> VertexInputs:
        return vertex

    @vd.func
    def surface(
        self,
        inputs: SurfaceInputs,
        geometry: GEOMETRY_DATA,
        context: SurfaceContext,
    ) -> DefaultLit:
        n = vd.normalize(inputs.normal)
        t = vd.normalize(
            xyz(inputs.tangent) - n * vd.dot(n, xyz(inputs.tangent))
        )
        b = vd.cross(n, t) * inputs.tangent[3]
        variant = vd.floor(inputs.uv[0] * 0.5)
        cell = vd.Vector([inputs.uv[0] - variant * 2.0, inputs.uv[1]])
        # The view ray into the wall, in room units: a unit cube spans the room.
        view = vd.normalize(inputs.position)
        room = self.params.room
        ray = vd.Vector(
            [
                vd.dot(view, t) / room[0],
                vd.dot(view, b) / room[1],
                -vd.dot(view, n) / room[2],
            ]
        )
        # The room is lit by its window, dimmer than the facade; curtains and blinds hang in that window's light.
        inside = front_plane(
            cell, ray, variant, room_color(cell, ray, variant) * room[3]
        )
        return DefaultLit(
            inside * xyz(inputs.color),
            0.0,
            GLASS_ROUGHNESS,
            n,
            1.0,
            vd.Vector([0.0, 0.0, 0.0]),
            1.0,
        )
