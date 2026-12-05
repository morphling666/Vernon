"""Helpers for the headless Blender scripts that build the stylized prop kit.

Conventions of every kit asset:
  - 1 Blender unit is 1 m, +Z up, the front faces -Y; exported Y-up, so the
    front is glTF +Z, the heading PlanetActor places a site along.
  - The pivot is on the ground (z = 0) at the footprint's center, or at the
    post of an asset that reaches out from one, such as a signpost.
  - Color lives in the linear COLOR_0 vertex colors, which multiply a white
    base color: gradients and baked occlusion cost no textures, and one
    material per surface response (roughness, emission) serves every hue.
    Only cutout foliage cards carry a texture, a neutral one the vertex
    colors tint, alpha masked.

Run a script with Blender's own Python:
  blender -b --factory-startup --python <script>.py -- [names] [--preview]
"""

from __future__ import annotations

import argparse
import json
import math
import random
import struct
import sys
from collections.abc import Callable, Iterable, Sequence
from pathlib import Path

import bmesh
import bpy
from mathutils import Euler, Matrix, Vector, noise

OUT_DIR = (
    Path(__file__).resolve().parent.parent
    / "assets"
    / "props"
    / "meshes"
    / "kit"
)

Rgb = tuple[float, float, float]
# Maps a world position and unit normal to a linear color.
Painter = Callable[[Vector, Vector], Rgb]


def parse_args(available: Iterable[str]) -> argparse.Namespace:
    argv = sys.argv[sys.argv.index("--") + 1 :] if "--" in sys.argv else []
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "names", nargs="*", help="assets to build; all by default"
    )
    parser.add_argument(
        "--preview", action="store_true", help="also render previews/<name>.png"
    )
    parser.add_argument("--out-dir", type=Path, default=OUT_DIR)
    args = parser.parse_args(argv)
    unknown = set(args.names) - set(available)
    if unknown:
        parser.error(
            f"unknown assets {sorted(unknown)}; choose from {sorted(available)}"
        )
    return args


def reset_scene() -> None:
    bpy.ops.wm.read_factory_settings(use_empty=True)
    _MATERIALS.clear()
    _MASKED.clear()
    _ENGINE.clear()


# --- color -----------------------------------------------------------------


def srgb(r: float, g: float, b: float) -> Rgb:
    """The linear color of an sRGB-encoded one."""

    def decode(c: float) -> float:
        return c / 12.92 if c <= 0.04045 else ((c + 0.055) / 1.055) ** 2.4

    return (decode(r), decode(g), decode(b))


def mix(a: Rgb, b: Rgb, t: float) -> Rgb:
    t = min(max(t, 0.0), 1.0)
    return (
        a[0] + (b[0] - a[0]) * t,
        a[1] + (b[1] - a[1]) * t,
        a[2] + (b[2] - a[2]) * t,
    )


def scale(c: Rgb, s: float) -> Rgb:
    return (c[0] * s, c[1] * s, c[2] * s)


def smoothstep(e0: float, e1: float, x: float) -> float:
    t = min(max((x - e0) / (e1 - e0), 0.0), 1.0)
    return t * t * (3.0 - 2.0 * t)


def flat(color: Rgb) -> Painter:
    return lambda _p, _n: color


def vertical(
    low: Rgb, high: Rgb, z0: float, z1: float, top_light: float = 0.0
) -> Painter:
    """low at z0 to high at z1; up-facing normals brighten by top_light."""

    def painter(p: Vector, n: Vector) -> Rgb:
        c = mix(low, high, smoothstep(z0, z1, p.z))
        return scale(c, 1.0 + top_light * max(n.z, 0.0))

    return painter


def foliage(
    dark: Rgb, light: Rgb, center: Vector, radius: float, z0: float, z1: float
) -> Painter:
    """A canopy's color: lighter toward its top and its sunlit outside, darker
    in the creases near its center, which stands in for ambient occlusion."""

    def painter(p: Vector, n: Vector) -> Rgb:
        height = smoothstep(z0, z1, p.z)
        outside = smoothstep(0.55, 1.0, (p - center).length / radius)
        sky = max(n.z, 0.0)
        jitter = 0.08 * noise.noise(p * 1.7)
        return mix(
            dark,
            light,
            0.1 + 0.45 * height + 0.25 * outside + 0.2 * sky + jitter,
        )

    return painter


def mossy(
    stone_dark: Rgb,
    stone_light: Rgb,
    moss: Rgb,
    z0: float,
    z1: float,
    moss_amount: float = 1.0,
) -> Painter:
    """Stone lighter toward its top, with moss on its up-facing faces."""

    def painter(p: Vector, n: Vector) -> Rgb:
        speckle = 0.5 + 0.5 * noise.noise(p * 3.0)
        stone = mix(
            stone_dark,
            stone_light,
            0.3 + 0.5 * smoothstep(z0, z1, p.z) + 0.2 * speckle,
        )
        cover = (
            smoothstep(0.6, 0.9, n.z + 0.25 * noise.noise(p * 2.0))
            * moss_amount
        )
        return mix(stone, moss, cover)

    return painter


def paint(obj: bpy.types.Object, painter: Painter) -> bpy.types.Object:
    mesh = obj.data
    attribute = mesh.color_attributes.get("Color") or mesh.color_attributes.new(
        "Color", "FLOAT_COLOR", "CORNER"
    )
    world = obj.matrix_world
    rotation = world.to_3x3().inverted().transposed()
    for loop in mesh.loops:
        p = world @ mesh.vertices[loop.vertex_index].co
        n = (rotation @ loop.normal).normalized()
        attribute.data[loop.index].color = (*painter(p, n), 1.0)
    mesh.color_attributes.active_color = attribute
    return obj


# --- materials -------------------------------------------------------------

_MATERIALS: dict[str, bpy.types.Material] = {}


# The engine material each named material derives from, which export_glb
# writes as its glTF extras.vernon_material; the rest derive from default_lit.
_ENGINE: dict[str, str] = {}


def material(
    name: str,
    roughness: float = 0.8,
    emission: Rgb | None = None,
    emission_strength: float = 1.0,
    engine: str | None = None,
) -> bpy.types.Material:
    """A white Principled material whose base color is the vertex colors.
    engine names the engine material it derives from, such as
    materials/grass for one that sways in the wind; the kit's pivots on the
    ground are what the wind bends plants about."""
    if engine is not None:
        _ENGINE[name] = engine
    if name in _MATERIALS:
        return _MATERIALS[name]
    mat = bpy.data.materials.new(name)
    # The engine culls back faces, so the glTF says single-sided.
    mat.use_backface_culling = True
    if mat.node_tree is None:
        mat.use_nodes = True
    nodes = mat.node_tree.nodes
    bsdf = nodes["Principled BSDF"]
    colors = nodes.new("ShaderNodeVertexColor")
    colors.layer_name = "Color"
    mat.node_tree.links.new(colors.outputs["Color"], bsdf.inputs["Base Color"])
    bsdf.inputs["Roughness"].default_value = roughness
    if emission is not None:
        bsdf.inputs["Emission Color"].default_value = (*emission, 1.0)
        bsdf.inputs["Emission Strength"].default_value = emission_strength
    _MATERIALS[name] = mat
    return mat


# The alpha cutoff and linear base color factor of each masked material, by
# name, which export_glb writes into the glTF: the exporter neither infers
# MASK from a texture's alpha nor exports a factor beside the vertex colors.
_MASKED: dict[str, tuple[float, Rgb]] = {}


def image(name: str, pixels) -> bpy.types.Image:
    """A packed RGBA image from an (height, width, 4) array of sRGB-encoded
    values whose first row is the bottom one, where UV v = 0 samples."""
    height, width, _ = pixels.shape
    img = bpy.data.images.new(name, width, height, alpha=True)
    img.alpha_mode = "STRAIGHT"
    img.pixels.foreach_set(pixels.astype("float32").ravel())
    img.pack()
    return img


def masked_material(
    name: str,
    texture: bpy.types.Image,
    roughness: float = 0.8,
    cutoff: float = 0.5,
    tint: Rgb = (1.0, 1.0, 1.0),
    engine: str | None = None,
) -> bpy.types.Material:
    """A material cut out by the texture's alpha, its color the texture times
    the vertex colors times tint, its base color factor, which an engine
    material instance can override to recolor the asset. Blender shows it
    untinted."""
    if name in _MATERIALS:
        return _MATERIALS[name]
    mat = material(name, roughness, engine=engine)
    nodes, links = mat.node_tree.nodes, mat.node_tree.links
    bsdf = nodes["Principled BSDF"]
    tex = nodes.new("ShaderNodeTexImage")
    tex.image = texture
    multiply = nodes.new("ShaderNodeMix")
    multiply.data_type = "RGBA"
    multiply.blend_type = "MULTIPLY"
    multiply.inputs["Factor"].default_value = 1.0
    rgba_in = [s for s in multiply.inputs if s.type == "RGBA"]
    links.new(tex.outputs["Color"], rgba_in[0])
    colors = next(n for n in nodes if n.type == "VERTEX_COLOR")
    links.new(colors.outputs["Color"], rgba_in[1])
    links.new(
        [s for s in multiply.outputs if s.type == "RGBA"][0],
        bsdf.inputs["Base Color"],
    )
    links.new(tex.outputs["Alpha"], bsdf.inputs["Alpha"])
    _MASKED[name] = (cutoff, tint)
    return mat


# --- meshes ----------------------------------------------------------------


def _object(
    name: str, bm: bmesh.types.BMesh, mat: bpy.types.Material, smooth: bool
) -> bpy.types.Object:
    for face in bm.faces:
        face.smooth = smooth
    mesh = bpy.data.meshes.new(name)
    bm.to_mesh(mesh)
    bm.free()
    mesh.materials.append(mat)
    obj = bpy.data.objects.new(name, mesh)
    bpy.context.scene.collection.objects.link(obj)
    return obj


def apply_modifiers(obj: bpy.types.Object) -> bpy.types.Object:
    """Bakes the object's modifier stack into its mesh."""
    depsgraph = bpy.context.evaluated_depsgraph_get()
    evaluated = obj.evaluated_get(depsgraph)
    mesh = bpy.data.meshes.new_from_object(
        evaluated, preserve_all_data_layers=True, depsgraph=depsgraph
    )
    old = obj.data
    obj.modifiers.clear()
    obj.data = mesh
    if old.users == 0:
        bpy.data.meshes.remove(old)
    return obj


def bevel(
    obj: bpy.types.Object, width: float, segments: int = 1
) -> bpy.types.Object:
    """Rounds the hard edges, keeping the faces between them flat-shaded."""
    mod = obj.modifiers.new("Bevel", "BEVEL")
    mod.width = width
    mod.segments = segments
    mod.limit_method = "ANGLE"
    mod.angle_limit = math.radians(35.0)
    mod.harden_normals = True
    for poly in obj.data.polygons:
        poly.use_smooth = True
    obj.modifiers.new("WeightedNormal", "WEIGHTED_NORMAL").keep_sharp = True
    return apply_modifiers(obj)


def _place(
    obj: bpy.types.Object, center: Sequence[float], rotation: Sequence[float]
) -> bpy.types.Object:
    # Setting matrix_world, not location, so it is current before the
    # depsgraph next evaluates, which bounds() and finish() rely on.
    obj.matrix_world = Matrix.LocRotScale(
        Vector(center), Euler(rotation).to_quaternion(), None
    )
    return obj


def box(
    name: str,
    size: Sequence[float],
    center: Sequence[float],
    mat: bpy.types.Material,
    rotation: Sequence[float] = (0.0, 0.0, 0.0),
    rounding: float = 0.03,
) -> bpy.types.Object:
    bm = bmesh.new()
    bmesh.ops.create_cube(bm, size=1.0)
    bmesh.ops.scale(bm, vec=Vector(size), verts=bm.verts)
    obj = _place(_object(name, bm, mat, smooth=False), center, rotation)
    return bevel(obj, rounding) if rounding > 0.0 else obj


def cylinder(
    name: str,
    radius: float,
    depth: float,
    center: Sequence[float],
    mat: bpy.types.Material,
    sides: int = 12,
    top_radius: float | None = None,
    rotation: Sequence[float] = (0.0, 0.0, 0.0),
    rounding: float = 0.02,
) -> bpy.types.Object:
    """A capped cylinder, or a frustum with top_radius, along local Z."""
    bm = bmesh.new()
    bmesh.ops.create_cone(
        bm,
        cap_ends=True,
        segments=sides,
        radius1=radius,
        radius2=radius if top_radius is None else top_radius,
        depth=depth,
    )
    obj = _place(_object(name, bm, mat, smooth=False), center, rotation)
    return bevel(obj, rounding) if rounding > 0.0 else obj


def blob(
    name: str,
    center: Sequence[float],
    radii: Sequence[float],
    mat: bpy.types.Material,
    seed: int,
    bumps: float = 0.12,
    frequency: float = 1.4,
    subdivisions: int = 3,
    floor: float | None = None,
) -> bpy.types.Object:
    """A smooth noise-displaced ellipsoid; floor flattens it below that
    height."""
    bm = bmesh.new()
    bmesh.ops.create_icosphere(bm, subdivisions=subdivisions, radius=1.0)
    offset = Vector((seed * 7.31, seed * 3.17, seed * 5.53))
    for v in bm.verts:
        d = v.co.normalized()
        r = 1.0 + bumps * noise.noise(d * frequency + offset)
        v.co = Vector(
            (d.x * r * radii[0], d.y * r * radii[1], d.z * r * radii[2])
        )
        if floor is not None:
            v.co.z = max(v.co.z, floor - center[2])
    return _place(_object(name, bm, mat, smooth=True), center, (0.0, 0.0, 0.0))


def tube(
    name: str,
    points: Sequence[Sequence[float]],
    radii: Sequence[float],
    mat: bpy.types.Material,
    sides: int = 8,
) -> bpy.types.Object:
    """A capped tube swept through points with a radius per point; a zero last
    radius ends it in a point."""
    bm = bmesh.new()
    pts = [Vector(p) for p in points]
    rings: list[list[bmesh.types.BMVert]] = []
    side = None
    for i, (p, r) in enumerate(zip(pts, radii, strict=True)):
        forward = (
            pts[min(i + 1, len(pts) - 1)] - pts[max(i - 1, 0)]
        ).normalized()
        # Transporting the previous ring's side keeps the tube from twisting.
        if side is None:
            helper = (
                Vector((1.0, 0.0, 0.0))
                if abs(forward.x) < 0.9
                else Vector((0.0, 1.0, 0.0))
            )
            side = forward.cross(helper).normalized()
        else:
            side = (side - forward * side.dot(forward)).normalized()
        up = forward.cross(side)
        if r <= 1e-4:
            rings.append([bm.verts.new(p)])
            continue
        rings.append(
            [
                bm.verts.new(p + (side * math.cos(a) + up * math.sin(a)) * r)
                for a in (2.0 * math.pi * k / sides for k in range(sides))
            ]
        )
    for a, b in zip(rings, rings[1:], strict=False):
        if len(b) == 1:
            for k in range(sides):
                bm.faces.new((a[k], a[(k + 1) % sides], b[0]))
        else:
            for k in range(sides):
                bm.faces.new(
                    (a[k], a[(k + 1) % sides], b[(k + 1) % sides], b[k])
                )
    bm.faces.new(list(reversed(rings[0])))
    if len(rings[-1]) > 1:
        bm.faces.new(rings[-1])
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    return _object(name, bm, mat, smooth=True)


def prism(
    name: str,
    outline: Sequence[Sequence[float]],
    depth: float,
    mat: bpy.types.Material,
    origin: Sequence[float] = (0.0, 0.0, 0.0),
    plane: str = "xz",
    rounding: float = 0.03,
) -> bpy.types.Object:
    """Extrudes a 2D outline. plane="xz" faces the front and extrudes toward +Y
    from origin.y; plane="xy" is a footprint extruded up from origin.z."""
    bm = bmesh.new()
    if plane == "xz":
        verts = [bm.verts.new((u, 0.0, v)) for u, v in outline]
        offset = Vector((0.0, depth, 0.0))
    else:
        verts = [bm.verts.new((u, v, 0.0)) for u, v in outline]
        offset = Vector((0.0, 0.0, depth))
    face = bm.faces.new(verts)
    extruded = bmesh.ops.extrude_face_region(bm, geom=[face])
    moved = [g for g in extruded["geom"] if isinstance(g, bmesh.types.BMVert)]
    bmesh.ops.translate(bm, verts=moved, vec=offset)
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    obj = _place(_object(name, bm, mat, smooth=False), origin, (0.0, 0.0, 0.0))
    return bevel(obj, rounding) if rounding > 0.0 else obj


def ground(obj: bpy.types.Object) -> bpy.types.Object:
    """Flattens what reaches below the ground onto it, such as a leaning
    trunk's tilted first ring."""
    world = obj.matrix_world
    local = world.inverted()
    for v in obj.data.vertices:
        p = world @ v.co
        if p.z < 0.0:
            v.co = local @ Vector((p.x, p.y, 0.0))
    return obj


def settle(obj: bpy.types.Object) -> bpy.types.Object:
    """Lowers the part onto the ground, as after fuse's smoothing has shrunk
    its foot off it."""
    lo, _hi = bounds(obj)
    obj.matrix_world = Matrix.Translation((0.0, 0.0, -lo.z)) @ obj.matrix_world
    return obj


def triangles(obj: bpy.types.Object) -> int:
    return sum(len(p.vertices) - 2 for p in obj.data.polygons)


def decimate(obj: bpy.types.Object, target_tris: int) -> bpy.types.Object:
    tris = triangles(obj)
    if tris > target_tris:
        mod = obj.modifiers.new("Decimate", "DECIMATE")
        mod.ratio = target_tris / tris
        apply_modifiers(obj)
    return obj


def fuse(
    name: str,
    parts: list[bpy.types.Object],
    voxel: float,
    smooth: int = 6,
    target_tris: int | None = None,
) -> bpy.types.Object:
    """One watertight surface around overlapping parts: voxel remeshed, then
    smoothed so the seams between them read as soft creases, then decimated to
    target_tris. The first part's material is kept. Paint after fusing: the
    remesh drops the vertex colors."""
    obj = join(name, parts)
    remesh = obj.modifiers.new("Remesh", "REMESH")
    remesh.mode = "VOXEL"
    remesh.voxel_size = voxel
    if smooth > 0:
        relax = obj.modifiers.new("Smooth", "SMOOTH")
        relax.factor = 0.6
        relax.iterations = smooth
    apply_modifiers(obj)
    if target_tris is not None:
        decimate(obj, target_tris)
    for poly in obj.data.polygons:
        poly.use_smooth = True
    return obj


def join(name: str, parts: list[bpy.types.Object]) -> bpy.types.Object:
    if len(parts) > 1:
        with bpy.context.temp_override(
            active_object=parts[0],
            selected_editable_objects=parts,
            object=parts[0],
        ):
            bpy.ops.object.join()
    joined = parts[0]
    joined.name = name
    joined.data.name = name
    return joined


def finish(name: str, separate: Sequence[str] = ()) -> bpy.types.Object:
    """Joins every mesh in the scene into the asset, its transform applied,
    but the objects named in separate, which become child nodes of it, so
    the engine can address them by name (a tree's "leaves", to tint)."""
    meshes = [o for o in bpy.data.objects if o.type == "MESH"]
    # Joining removes the joined objects, so the others are picked first.
    children = [o for o in meshes if o.name in separate]
    obj = join(name, [o for o in meshes if o.name not in separate])
    for part in [obj, *children]:
        part.data.transform(part.matrix_world)
        part.matrix_world = Matrix.Identity(4)
        if part is not obj:
            part.parent = obj
    return obj


def parts(obj: bpy.types.Object) -> list[bpy.types.Object]:
    """The asset's object and its child nodes."""
    return [obj, *obj.children_recursive]


def around(
    rng: random.Random, count: int, radius: float, jitter: float = 0.35
) -> list[tuple[float, float, float]]:
    """count (x, y, angle) spread around a circle of radius, jittered inward."""
    points = []
    for i in range(count):
        a = 2.0 * math.pi * (i + rng.uniform(-jitter, jitter)) / count
        r = radius * rng.uniform(0.6, 1.0)
        points.append((r * math.cos(a), r * math.sin(a), a))
    return points


# --- checks and output ------------------------------------------------------


def bounds(obj: bpy.types.Object) -> tuple[Vector, Vector]:
    pts = [obj.matrix_world @ v.co for v in obj.data.vertices]
    lo = Vector(
        (min(p.x for p in pts), min(p.y for p in pts), min(p.z for p in pts))
    )
    hi = Vector(
        (max(p.x for p in pts), max(p.y for p in pts), max(p.z for p in pts))
    )
    return lo, hi


def validate(
    obj: bpy.types.Object, max_tris: int, tolerance: float = 0.03
) -> None:
    """The conventions above, a triangle budget, and colors on every corner."""
    nodes = parts(obj)
    corners = [bounds(o) for o in nodes]
    lo = Vector([min(c[0][i] for c in corners) for i in range(3)])
    hi = Vector([max(c[1][i] for c in corners) for i in range(3)])
    if abs(lo.z) > tolerance:
        raise RuntimeError(
            f"{obj.name}: lowest point z={lo.z:.3f}, expected the ground at 0"
        )
    size = hi - lo
    if not (lo.x < 0.0 < hi.x and lo.y < 0.0 < hi.y):
        raise RuntimeError(
            f"{obj.name}: the pivot lies outside the footprint {lo} .. {hi}"
        )
    tris = sum(triangles(o) for o in nodes)
    if tris > max_tris:
        raise RuntimeError(
            f"{obj.name}: {tris} triangles, over its budget of {max_tris}"
        )
    for o in nodes:
        colors = o.data.color_attributes.get("Color")
        if colors is None or len(colors.data) != len(o.data.loops):
            raise RuntimeError(f"{o.name}: a part was never painted")
    print(
        f"[kit] {obj.name}: tris={tris} "
        f"size=({size.x:.2f}, {size.y:.2f}, {size.z:.2f}) m "
        f"nodes={[o.name for o in nodes]} "
        f"materials={[m.name for o in nodes for m in o.data.materials]}"
    )


def export_glb(obj: bpy.types.Object, out_dir: Path) -> Path:
    out_dir.mkdir(parents=True, exist_ok=True)
    path = out_dir / f"{obj.name}.glb"
    bpy.ops.object.select_all(action="DESELECT")
    for o in parts(obj):
        o.select_set(True)
    bpy.ops.export_scene.gltf(
        filepath=str(path),
        export_format="GLB",
        use_selection=True,
        export_apply=True,
        export_yup=True,
        export_vertex_color="ACTIVE",
        export_normals=True,
        export_texcoords=bool(_MASKED),
    )
    if _MASKED or _ENGINE:
        _patch_materials(path)
    return path


def _patch_materials(path: Path) -> None:
    """Rewrites the GLB's JSON chunk so the masked materials are alpha masked
    with their base color factors, and the materials with an engine material
    name it."""
    data = path.read_bytes()
    (json_length,) = struct.unpack_from("<I", data, 12)
    document = json.loads(data[20 : 20 + json_length])
    exported = {mat.get("name") for mat in document.get("materials", [])}
    for mat in document.get("materials", []):
        name = mat.get("name")
        if name in _MASKED:
            cutoff, tint = _MASKED[name]
            mat["alphaMode"] = "MASK"
            mat["alphaCutoff"] = cutoff
            pbr = mat.setdefault("pbrMetallicRoughness", {})
            pbr["baseColorFactor"] = [*tint, 1.0]
        if name in _ENGINE:
            mat.setdefault("extras", {})["vernon_material"] = _ENGINE[name]
    # reset_scene clears the records, so they are this asset's.
    if not set(_MASKED) <= exported:
        raise RuntimeError(
            f"{path.name}: masked materials "
            f"{sorted(set(_MASKED) - exported)} not exported"
        )
    encoded = json.dumps(document, separators=(",", ":")).encode()
    encoded += b" " * (-len(encoded) % 4)
    rest = data[20 + json_length :]
    out = struct.pack("<III", 0x46546C67, 2, 12 + 8 + len(encoded) + len(rest))
    out += struct.pack("<II", len(encoded), 0x4E4F534A) + encoded + rest
    path.write_bytes(out)


def render_preview(
    obj: bpy.types.Object, path: Path, resolution: int = 384
) -> Path:
    """A three-quarter view under a warm sun and a blue sky, like the
    viewer's."""
    scene = bpy.context.scene
    lo, hi = bounds(obj)
    extent = max(hi.x - lo.x, hi.y - lo.y, hi.z - lo.z)
    target = Vector((0.0, 0.0, (hi.z - lo.z) * 0.45))
    camera_data = bpy.data.cameras.new("PreviewCamera")
    camera_data.type = "ORTHO"
    camera_data.ortho_scale = extent * 1.5
    camera = bpy.data.objects.new("PreviewCamera", camera_data)
    scene.collection.objects.link(camera)
    camera.location = (
        target + Vector((-1.0, -1.3, 0.8)).normalized() * extent * 4.0
    )
    camera.rotation_euler = (
        (target - camera.location).to_track_quat("-Z", "Y").to_euler()
    )
    scene.camera = camera

    sun_data = bpy.data.lights.new("Sun", "SUN")
    sun_data.energy = 3.0
    sun_data.color = (1.0, 0.95, 0.85)
    sun = bpy.data.objects.new("Sun", sun_data)
    sun.rotation_euler = (math.radians(45.0), 0.0, math.radians(-40.0))
    scene.collection.objects.link(sun)
    ground_bm = bmesh.new()
    bmesh.ops.create_grid(
        ground_bm, x_segments=1, y_segments=1, size=extent * 4.0
    )
    ground = paint(
        _object(
            "PreviewGround", ground_bm, material("PreviewGround", 1.0), False
        ),
        flat(srgb(0.55, 0.70, 0.30)),
    )
    world = bpy.data.worlds.new("PreviewWorld")
    if world.node_tree is None:
        world.use_nodes = True
    background = world.node_tree.nodes["Background"]
    background.inputs["Color"].default_value = (*srgb(0.55, 0.72, 0.95), 1.0)
    background.inputs["Strength"].default_value = 0.8
    scene.world = world

    scene.render.engine = "CYCLES"
    scene.cycles.device = "CPU"
    scene.cycles.samples = 24
    scene.cycles.use_denoising = True
    scene.render.resolution_x = resolution
    scene.render.resolution_y = resolution
    scene.view_settings.view_transform = "AgX"
    scene.render.filepath = str(path)
    bpy.ops.render.render(write_still=True)
    for helper in (ground, sun, camera):
        bpy.data.objects.remove(helper)
    return path


Builder = Callable[[random.Random], tuple[bpy.types.Object, int]]


def build(builders: dict[str, Builder]) -> None:
    """Builds the assets named on the command line, or all of them. Each
    builder makes its parts in a fresh scene from a generator seeded by its
    name and returns the finished asset and its triangle budget."""
    args = parse_args(builders)
    for name in args.names or builders:
        reset_scene()
        seed = sum((i + 1) * ord(c) for i, c in enumerate(name))
        noise.seed_set(seed)
        obj, max_tris = builders[name](random.Random(seed))
        obj.name = name
        validate(obj, max_tris)
        path = export_glb(obj, args.out_dir)
        print(f"[kit] wrote {path} ({path.stat().st_size // 1024} KiB)")
        if args.preview and _MASKED:
            # Foliage cards light their back faces with the crown's normals,
            # which face away from them: Cycles renders those black.
            print(
                f"[kit] {name}: preview foliage in the engine with "
                f"`terrain_shot.py --views kit --kit {name}`"
            )
        elif args.preview:
            render_preview(obj, args.out_dir / "previews" / f"{name}.png")
