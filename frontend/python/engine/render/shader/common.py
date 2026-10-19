"""Generic helpers shared by the shader library."""

from __future__ import annotations

import vernon_dsl as vd

PI = 3.141592653589793


@vd.func
def xyz(value: vd.Vector[vd.f32, 4]) -> vd.Vector[vd.f32, 3]:
    return vd.Vector([value[0], value[1], value[2]])
