"""Context templates: pipelines specialized by a surface type (MATERIAL,
with GEOMETRY_DATA) and a geometry kind (GEOMETRY).

A surface type provides `vertex(VertexInputs, VertexContext) ->
VertexInputs` and `surface(SurfaceInputs, GEOMETRY_DATA, SurfaceContext)`
returning a shading model with `shade(Lighting, view_direction)`
(surface.py). A geometry kind provides `fetch() -> VertexInputs`.

Every material draw uses its surface's Program of the context; the
geometry-only depth and shadow Programs are the passes' own, which geometry
kinds without materials draw with.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Annotated

import vernon_dsl as vd

from .common import xyz
from .shadows import (
    ShadowCascade,
    ShadowConstants,
    cascade_transform,
    light_visibility,
)
from .surface import (
    GEOMETRY_DATA,
    Lighting,
    SurfaceContext,
    SurfaceInputs,
    VertexContext,
    VertexInputs,
)

MATERIAL = vd.specialization("MATERIAL", vd.type)
GEOMETRY = vd.specialization("GEOMETRY", vd.type)


@vd.struct(shared=True)
class ViewConstants:
    # View rotation times projection; the camera sits at the origin.
    view_projection: vd.Matrix[vd.f32, 4, 4]
    # f64 camera position split into f32 high and low parts (xyz).
    camera_high: vd.Vector[vd.f32, 4]
    camera_low: vd.Vector[vd.f32, 4]
    # x: the scene clock in seconds, wrapped to surface.TIME_PERIOD.
    time: vd.Vector[vd.f32, 4]
    # xyz: the camera position wrapped to surface.SPACE_PERIOD, which turns
    # camera-relative positions into precise wrapped world positions (the
    # stage contexts' world_position).
    camera_wrapped: vd.Vector[vd.f32, 4]
    # The previous frame's unjittered view_projection, of a camera at
    # -camera_motion from this one.
    previous_view_projection: vd.Matrix[vd.f32, 4, 4]
    # xyz: this frame's camera position minus the previous frame's.
    camera_motion: vd.Vector[vd.f32, 4]
    # The surface context's texture_bias.
    texture_bias: vd.f32


@vd.struct
class InstanceData:
    # f64 instance origin split into f32 high and low parts.
    origin_high: vd.Vector[vd.f32, 3]
    origin_low: vd.Vector[vd.f32, 3]
    # The rows of the model matrix's rotation and scale.
    row0: vd.Vector[vd.f32, 3]
    row1: vd.Vector[vd.f32, 3]
    row2: vd.Vector[vd.f32, 3]
    # Render proxy slot + 1 for a selectable proxy, 0 for one that cannot be
    # picked; 0 is also the ID target's clear value. The top bit is set for a
    # selected proxy (outline.py's SELECTED).
    object_id: vd.u32
    # 1 when the directional light's shadows darken this instance, else 0.
    receive_shadows: vd.u32
    # 1 when the instance's placement at the previous frame differs, else 0.
    moved: vd.u32


@vd.params
class Instances:
    # The instance's row of the instance table (instance_table.h). Each
    # batch binds its own range of the row lists culling writes, so a draw
    # covers only the visible instances without copying their data.
    row: Annotated[vd.u32, vd.attribute(divisor=1)]
    # RGBA32F with 256 rows per texture line: texels 0 to 4 of a row hold
    # origin_high, origin_low and the rows of rotation-scale (xyz), and
    # texels 5 to 9 the same at the previous frame.
    transforms: Annotated[
        vd.Texture["2d", vd.f32],  # noqa: F722
        vd.resource(set=1),
    ]
    # R32UI with 256 rows per texture line: texel 0 of a row holds
    # object_id; texel 1 holds receive_shadows in bit 0 and moved in bit 1.
    ids: Annotated[
        vd.Texture["2d", vd.u32],  # noqa: F722
        vd.resource(set=1),
    ]

    @vd.func
    def fetch(self) -> InstanceData:
        return self.placement(vd.i32(0))

    @vd.func
    def fetch_previous(self) -> InstanceData:
        return self.placement(vd.i32(5))

    @vd.func
    def placement(self, texel: vd.i32) -> InstanceData:
        line = vd.i32(self.row // vd.u32(256))
        first = vd.i32(self.row % vd.u32(256))
        floats = first * vd.i32(10) + texel
        uints = first * vd.i32(2)
        flags = vd.texture_load(self.ids, vd.Vector([uints + vd.i32(1), line]))[
            0
        ]
        return InstanceData(
            xyz(vd.texture_load(self.transforms, vd.Vector([floats, line]))),
            xyz(
                vd.texture_load(
                    self.transforms, vd.Vector([floats + vd.i32(1), line])
                )
            ),
            xyz(
                vd.texture_load(
                    self.transforms, vd.Vector([floats + vd.i32(2), line])
                )
            ),
            xyz(
                vd.texture_load(
                    self.transforms, vd.Vector([floats + vd.i32(3), line])
                )
            ),
            xyz(
                vd.texture_load(
                    self.transforms, vd.Vector([floats + vd.i32(4), line])
                )
            ),
            vd.texture_load(self.ids, vd.Vector([uints, line]))[0],
            flags & vd.u32(1),
            (flags >> vd.u32(1)) & vd.u32(1),
        )


@vd.func
def rotate_scale(
    instance: InstanceData, value: vd.Vector[vd.f32, 3]
) -> vd.Vector[vd.f32, 3]:
    return vd.Vector(
        [
            vd.dot(instance.row0, value),
            vd.dot(instance.row1, value),
            vd.dot(instance.row2, value),
        ]
    )


@vd.func
def transform_normal(
    instance: InstanceData, normal: vd.Vector[vd.f32, 3]
) -> vd.Vector[vd.f32, 3]:
    # The cofactor matrix, whose rows are these cross products, is the
    # inverse transpose times the determinant; undoing a negative
    # determinant's sign keeps the normal's direction once normalized.
    cofactor0 = vd.cross(instance.row1, instance.row2)
    cofactor1 = vd.cross(instance.row2, instance.row0)
    cofactor2 = vd.cross(instance.row0, instance.row1)
    result = vd.Vector(
        [
            vd.dot(cofactor0, normal),
            vd.dot(cofactor1, normal),
            vd.dot(cofactor2, normal),
        ]
    )
    if vd.dot(instance.row0, cofactor0) < 0.0:
        result = result * -1.0
    return result


@vd.func
def camera_relative(
    instance: InstanceData,
    view: ViewConstants,
    position: vd.Vector[vd.f32, 3],
) -> vd.Vector[vd.f32, 3]:
    # Subtracting high and low parts separately keeps planet-scale origins
    # out of f32 positions; only the small camera-relative offset is formed.
    high = instance.origin_high - xyz(view.camera_high)
    low = instance.origin_low - xyz(view.camera_low)
    return rotate_scale(instance, position) + (high + low)


@vd.func
def material_vertex(
    material: MATERIAL,
    vertex: VertexInputs,
    instance: InstanceData,
    view: ViewConstants,
) -> VertexInputs:
    # Every material context runs the vertex through this one call before
    # placing it, which keeps the depth prepass and forward's depth EQUAL
    # test in agreement.
    origin = (instance.origin_high - xyz(view.camera_high)) + (
        instance.origin_low - xyz(view.camera_low)
    )
    context = VertexContext(
        origin + xyz(view.camera_wrapped),
        instance.row0,
        instance.row1,
        instance.row2,
        view.time[0],
        origin,
    )
    return material.vertex(vertex, context)


@vd.struct
class SurfaceVaryings:
    position: Annotated[vd.Vector[vd.f32, 4], vd.builtin("position")]
    view_position: vd.Vector[vd.f32, 3]
    normal: vd.Vector[vd.f32, 3]
    tangent: vd.Vector[vd.f32, 4]
    uv: vd.Vector[vd.f32, 2]
    color: vd.Vector[vd.f32, 4]
    object_id: vd.u32
    receive_shadows: vd.u32
    # Clip positions in the previous frame of where the vertex was and of
    # where it would have been had it not moved; equal for a vertex that
    # did not move.
    previous_moved: vd.Vector[vd.f32, 4]
    previous_static: vd.Vector[vd.f32, 4]


@vd.struct
class SurfaceTargets:
    color: vd.Vector[vd.f32, 4]
    object_id: vd.u32
    # The texel's motion in texture coordinates beyond what reprojecting
    # its depth by the camera's motion gives, which post.py's temporal
    # resolve adds; 0 where nothing moved.
    object_motion: vd.Vector[vd.f32, 2]


@vd.func
def previous_clip(
    instance: InstanceData,
    view: ViewConstants,
    position: vd.Vector[vd.f32, 3],
) -> vd.Vector[vd.f32, 4]:
    relative = camera_relative(instance, view, position) + xyz(
        view.camera_motion
    )
    return vd.matmul(view.previous_view_projection, vd.Vector([relative, 1.0]))


@vd.func
def surface_varyings(
    vertex: VertexInputs,
    instance: InstanceData,
    view: ViewConstants,
    previous_moved: vd.Vector[vd.f32, 4],
    previous_static: vd.Vector[vd.f32, 4],
) -> SurfaceVaryings:
    position = camera_relative(instance, view, vertex.position)
    # Tangents lie in the surface, so they transform like positions, not
    # like normals.
    tangent = rotate_scale(instance, xyz(vertex.tangent))
    return SurfaceVaryings(
        vd.matmul(view.view_projection, vd.Vector([position, 1.0])),
        position,
        transform_normal(instance, vertex.normal),
        vd.Vector([tangent, vertex.tangent[3]]),
        vertex.uv,
        vertex.color,
        instance.object_id,
        instance.receive_shadows,
        previous_moved,
        previous_static,
    )


@vd.vertex
def surface_vertex(
    geometry: GEOMETRY,
    instances: Instances,
    view: Annotated[ViewConstants, vd.uniform()],
    material: MATERIAL,
) -> SurfaceVaryings:
    instance = instances.fetch()
    fetched = geometry.fetch()
    vertex = material_vertex(material, fetched, instance, view)
    previous_moved = vd.Vector([0.0, 0.0, 0.0, 1.0])
    previous_static = previous_moved
    if instance.moved != vd.u32(0) or geometry.deforms():
        # The material's displacement (wind) moves the previous point as
        # far as this one, so the motion leaves it out.
        displaced = geometry.fetch_previous_position() + (
            vertex.position - fetched.position
        )
        previous_moved = previous_clip(
            instances.fetch_previous(), view, displaced
        )
        previous_static = previous_clip(instance, view, vertex.position)
    return surface_varyings(
        vertex, instance, view, previous_moved, previous_static
    )


@vd.func
def object_motion(
    previous_moved: vd.Vector[vd.f32, 4],
    previous_static: vd.Vector[vd.f32, 4],
) -> vd.Vector[vd.f32, 2]:
    motion = vd.Vector([0.0, 0.0])
    # Behind the previous camera, the temporal resolve drops the history.
    if previous_moved[3] > 0.0 and previous_static[3] > 0.0:
        moved = (
            vd.Vector([previous_moved[0], previous_moved[1]])
            / (previous_moved[3])
        )
        still = (
            vd.Vector([previous_static[0], previous_static[1]])
            / (previous_static[3])
        )
        # Normalized device y = +1 is row 0 on every backend.
        motion = vd.Vector(
            [(moved[0] - still[0]) * 0.5, (still[1] - moved[1]) * 0.5]
        )
    return motion


@vd.fragment
def surface_fragment(
    view_position: Annotated[vd.Vector[vd.f32, 3], vd.varying()],
    normal: Annotated[vd.Vector[vd.f32, 3], vd.varying()],
    tangent: Annotated[vd.Vector[vd.f32, 4], vd.varying()],
    uv: Annotated[vd.Vector[vd.f32, 2], vd.varying()],
    color: Annotated[vd.Vector[vd.f32, 4], vd.varying()],
    object_id: Annotated[vd.u32, vd.varying()],
    receive_shadows: Annotated[vd.u32, vd.varying()],
    previous_moved: Annotated[vd.Vector[vd.f32, 4], vd.varying()],
    previous_static: Annotated[vd.Vector[vd.f32, 4], vd.varying()],
    material: MATERIAL,
    geometry_data: GEOMETRY_DATA,
    view: Annotated[ViewConstants, vd.uniform()],
    lighting: Annotated[Lighting, vd.uniform()],
    shadows: Annotated[ShadowConstants, vd.uniform()],
    shadow_map: Annotated[
        vd.Texture["2d", vd.f32],  # noqa: F722
        vd.resource(set=0, binding=0),
    ],
    # The sky light (sky_light.py): its irradiance coefficients and the cube
    # map it reflects.
    sky_irradiance: Annotated[
        vd.Texture["2d", vd.f32],  # noqa: F722
        vd.resource(set=0, binding=1),
    ],
    environment: Annotated[
        vd.Texture["cube", vd.f32],  # noqa: F821
        vd.resource(set=0, binding=2),
    ],
    environment_sampler: Annotated[vd.Sampler, vd.resource(set=0, binding=3)],
) -> SurfaceTargets:
    geometric_normal = vd.normalize(normal)
    surface = material.surface(
        SurfaceInputs(view_position, geometric_normal, tangent, uv, color),
        geometry_data,
        SurfaceContext(
            xyz(view.camera_wrapped), view.time[0], view.texture_bias
        ),
    )
    visibility = 1.0
    if receive_shadows != vd.u32(0):
        visibility = light_visibility(
            shadows,
            shadow_map,
            view_position,
            geometric_normal,
            xyz(lighting.direction),
        )
    # Shading models see the light that reaches this pixel.
    incident = Lighting(
        lighting.direction,
        lighting.radiance * visibility,
        lighting.ambient,
        lighting.environment,
    )
    return SurfaceTargets(
        surface.shade(
            incident,
            vd.normalize(view_position * -1.0),
            sky_irradiance,
            environment,
            environment_sampler,
        ),
        object_id,
        object_motion(previous_moved, previous_static),
    )


@vd.vertex
def depth_vertex(
    geometry: GEOMETRY,
    instances: Instances,
    view: Annotated[ViewConstants, vd.uniform()],
) -> Annotated[vd.Vector[vd.f32, 4], vd.builtin("position")]:
    # Must match surface_vertex's position expression for a surface whose
    # vertex() returns its input: forward tests depth EQUAL against the
    # prepass of geometry kinds drawn with it.
    vertex = geometry.fetch()
    position = camera_relative(instances.fetch(), view, vertex.position)
    return vd.matmul(view.view_projection, vd.Vector([position, 1.0]))


@vd.vertex
def material_depth_vertex(
    geometry: GEOMETRY,
    instances: Instances,
    view: Annotated[ViewConstants, vd.uniform()],
    material: MATERIAL,
) -> Annotated[vd.Vector[vd.f32, 4], vd.builtin("position")]:
    instance = instances.fetch()
    vertex = material_vertex(material, geometry.fetch(), instance, view)
    position = camera_relative(instance, view, vertex.position)
    return vd.matmul(view.view_projection, vd.Vector([position, 1.0]))


@vd.fragment
def depth_fragment() -> None:
    return


@vd.struct(shared=True)
class OpacityMaskConstants:
    # One-hot selector of the mask channel (r, g, b, a).
    channel: vd.Vector[vd.f32, 4]
    cutoff: vd.f32


@vd.params
class OpacityMask:
    # The standardized opacity mask of a Masked material; the texture's own
    # sampler samples it.
    constants: Annotated[OpacityMaskConstants, vd.uniform(set=3)]
    texture: Annotated[
        vd.Texture["2d", vd.f32],  # noqa: F722
        vd.resource(set=3),
    ]
    sampler: Annotated[vd.Sampler, vd.resource(set=3)]


@vd.struct
class MaskedDepthVaryings:
    position: Annotated[vd.Vector[vd.f32, 4], vd.builtin("position")]
    uv: vd.Vector[vd.f32, 2]
    # The vertex color's alpha, which scales the mask as it scales the
    # surface's alpha.
    alpha: vd.f32


@vd.vertex
def masked_depth_vertex(
    geometry: GEOMETRY,
    instances: Instances,
    view: Annotated[ViewConstants, vd.uniform()],
    material: MATERIAL,
) -> MaskedDepthVaryings:
    instance = instances.fetch()
    vertex = material_vertex(material, geometry.fetch(), instance, view)
    position = camera_relative(instance, view, vertex.position)
    return MaskedDepthVaryings(
        vd.matmul(view.view_projection, vd.Vector([position, 1.0])),
        vertex.uv,
        vertex.color[3],
    )


@vd.fragment
def masked_depth_fragment(
    uv: Annotated[vd.Vector[vd.f32, 2], vd.varying()],
    alpha: Annotated[vd.f32, vd.varying()],
    opacity_mask: OpacityMask,
) -> None:
    texel = vd.texture_sample(opacity_mask.texture, opacity_mask.sampler, uv)
    if vd.dot(texel, opacity_mask.constants.channel) * alpha < (
        opacity_mask.constants.cutoff
    ):
        vd.discard_fragment()
    return


@vd.func
def shadow_position(
    instances: Instances,
    cascade: ShadowCascade,
    view: ViewConstants,
    shadows: ShadowConstants,
    position: vd.Vector[vd.f32, 3],
) -> vd.Vector[vd.f32, 4]:
    return cascade_transform(
        shadows.casters,
        vd.i32(cascade.constants.index),
        camera_relative(instances.fetch(), view, position),
    )


@vd.vertex
def shadow_vertex(
    geometry: GEOMETRY,
    instances: Instances,
    cascade: ShadowCascade,
    view: Annotated[ViewConstants, vd.uniform()],
    shadows: Annotated[ShadowConstants, vd.uniform()],
) -> Annotated[vd.Vector[vd.f32, 4], vd.builtin("position")]:
    vertex = geometry.fetch()
    return shadow_position(instances, cascade, view, shadows, vertex.position)


@vd.vertex
def material_shadow_vertex(
    geometry: GEOMETRY,
    instances: Instances,
    cascade: ShadowCascade,
    view: Annotated[ViewConstants, vd.uniform()],
    shadows: Annotated[ShadowConstants, vd.uniform()],
    material: MATERIAL,
) -> Annotated[vd.Vector[vd.f32, 4], vd.builtin("position")]:
    vertex = material_vertex(
        material, geometry.fetch(), instances.fetch(), view
    )
    return shadow_position(instances, cascade, view, shadows, vertex.position)


@vd.vertex
def masked_shadow_vertex(
    geometry: GEOMETRY,
    instances: Instances,
    cascade: ShadowCascade,
    view: Annotated[ViewConstants, vd.uniform()],
    shadows: Annotated[ShadowConstants, vd.uniform()],
    material: MATERIAL,
) -> MaskedDepthVaryings:
    vertex = material_vertex(
        material, geometry.fetch(), instances.fetch(), view
    )
    return MaskedDepthVaryings(
        shadow_position(instances, cascade, view, shadows, vertex.position),
        vertex.uv,
        vertex.color[3],
    )


COLOR_TARGETS = vd.target_formats(
    colors={0: vd.rgba16_float, 1: vd.r32_uint, 2: vd.rg16_float},
    depth=vd.d32_float,
)
DEPTH_TARGETS = vd.target_formats(depth=vd.d32_float)
CULL_BACK = vd.RasterizationState(cull_mode=vd.CullMode.BACK)
TEST_ONLY = vd.DepthStencilState(
    depth_test=True,
    depth_write=False,
    depth_compare=vd.CompareOperation.LESS_EQUAL,
)


def _blended(
    source: vd.BlendFactor, destination: vd.BlendFactor
) -> dict[int, vd.ColorBlendState]:
    # The object ID and motion targets keep the opaque pass's: an integer
    # target cannot blend, and both describe the nearest opaque or masked
    # surface, which the temporal resolve reprojects.
    return {
        0: vd.ColorBlendState(
            enabled=True,
            source_color=source,
            destination_color=destination,
            source_alpha=vd.BlendFactor.ONE,
            destination_alpha=vd.BlendFactor.ONE_MINUS_SOURCE_ALPHA,
        ),
        1: vd.ColorBlendState(write_mask=vd.ColorWrite(0)),
        2: vd.ColorBlendState(write_mask=vd.ColorWrite(0)),
    }


FORWARD_STATE = vd.graphics_state(
    rasterization=CULL_BACK,
    depth_stencil=vd.DepthStencilState(
        depth_test=True,
        depth_write=False,
        depth_compare=vd.CompareOperation.EQUAL,
    ),
)
DEPTH_STATE = vd.graphics_state(
    rasterization=CULL_BACK,
    depth_stencil=vd.DepthStencilState(
        depth_test=True,
        depth_write=True,
        depth_compare=vd.CompareOperation.LESS,
    ),
)

forward = vd.pipeline(
    surface_vertex,
    surface_fragment,
    state=FORWARD_STATE,
    targets=COLOR_TARGETS,
)

TRANSLUCENT_STATE = vd.graphics_state(
    rasterization=CULL_BACK,
    depth_stencil=TEST_ONLY,
    color_blends=_blended(
        vd.BlendFactor.SOURCE_ALPHA, vd.BlendFactor.ONE_MINUS_SOURCE_ALPHA
    ),
)
ADDITIVE_STATE = vd.graphics_state(
    rasterization=CULL_BACK,
    depth_stencil=TEST_ONLY,
    color_blends=_blended(vd.BlendFactor.SOURCE_ALPHA, vd.BlendFactor.ONE),
)

translucent = vd.pipeline(
    surface_vertex,
    surface_fragment,
    state=TRANSLUCENT_STATE,
    targets=COLOR_TARGETS,
)

additive = vd.pipeline(
    surface_vertex,
    surface_fragment,
    state=ADDITIVE_STATE,
    targets=COLOR_TARGETS,
)

depth = vd.pipeline(
    depth_vertex,
    depth_fragment,
    state=DEPTH_STATE,
    targets=DEPTH_TARGETS,
)

material_depth = vd.pipeline(
    material_depth_vertex,
    depth_fragment,
    state=DEPTH_STATE,
    targets=DEPTH_TARGETS,
)

masked_depth = vd.pipeline(
    masked_depth_vertex,
    masked_depth_fragment,
    state=DEPTH_STATE,
    targets=DEPTH_TARGETS,
)

# Casters draw both faces, so open meshes cast. A d32_float constant bias unit
# is a mantissa step of the primitive's largest depth, far below a texel's
# depth span, so acne is fought with the slope bias and the receivers' normal
# offset.
SHADOW_STATE = vd.graphics_state(
    rasterization=vd.RasterizationState(
        cull_mode=vd.CullMode.NONE,
        depth_bias_slope=2.0,
    ),
    depth_stencil=vd.DepthStencilState(
        depth_test=True,
        depth_write=True,
        depth_compare=vd.CompareOperation.LESS,
    ),
)

shadow = vd.pipeline(
    shadow_vertex,
    depth_fragment,
    state=SHADOW_STATE,
    targets=DEPTH_TARGETS,
)

material_shadow = vd.pipeline(
    material_shadow_vertex,
    depth_fragment,
    state=SHADOW_STATE,
    targets=DEPTH_TARGETS,
)

masked_shadow = vd.pipeline(
    masked_shadow_vertex,
    masked_depth_fragment,
    state=SHADOW_STATE,
    targets=DEPTH_TARGETS,
)


@dataclass(frozen=True)
class Context:
    name: str
    # Specialized by MATERIAL and GEOMETRY_DATA, one bundle per surface;
    # every material context has one.
    surface_program: vd.Pipeline
    # Keyed by geometry kind only, one bundle for every surface; the pass's
    # own Program, for the contexts that have one.
    pass_program: vd.Pipeline | None = None


CONTEXTS = {
    context.name: context
    for context in (
        Context("forward", forward),
        Context("translucent", translucent),
        Context("additive", additive),
        Context("depth", material_depth, depth),
        Context("masked_depth", masked_depth),
        Context("shadow", material_shadow, shadow),
        Context("masked_shadow", masked_shadow),
    )
}
