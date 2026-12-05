from typing import Annotated

import vernon_dsl as vd

from .common import xyz
from .screen import fullscreen_vertex


@vd.fragment
def display_resolve_fragment(
    sceneColor: Annotated[
        vd.Texture["2d", vd.f32],  # noqa: F722
        vd.resource(set=0, binding=0),
    ],
) -> vd.Vector[vd.f32, 4]:
    # The display target has the scene extent, so fragment centers sample
    # texel centers exactly.
    coordinate = vd.fragment_coord().xy / vd.resolution()
    color = vd.texture_sample(sceneColor, coordinate, 0.0)
    return vd.Vector([xyz(color), 1.0])


display_resolve_asset = vd.program_asset(
    id="pipelines/display_resolve",
    program=vd.pipeline(
        fullscreen_vertex,
        display_resolve_fragment,
        targets=vd.target_formats(colors={0: vd.rgba8_unorm}),
    ),
    variants=({},),
)
