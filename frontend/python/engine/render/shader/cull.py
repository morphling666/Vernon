"""Instance culling for the scene passes, one kernel on every backend
(specs/render/gpu_scene.md section 8.2): cooked for the CPU, where the
device lacks compute shaders or device draw streams, and for the GPU
otherwise.

Each invocation is one instance of a visible item, a proxy the proxy tree
culled. It tests the instance's bounds against the volumes that see the item
and, for each batch it joins in a volume that sees it, takes a slot in the
batch's draw record and writes the instance's row there.

Coordinates are relative to the camera in f32: the planes, the item's
translation and so the placed bounds, which keeps their magnitudes small
near the camera where precision matters.

Rows land in a batch's range in the order invocations take their slots, so
the order of a batch's instances varies between frames and backends; the
opaque passes draw the same pixels in any order.
"""

from __future__ import annotations

from typing import Annotated

import vernon_dsl as vd

WORKGROUP = 64
# Items: first instance (or, with ACCEPT, the instance's row), instance count,
# volume mask | ACCEPT, proxy slot.
ITEM_FIELDS = 4
ACCEPT = 0x100
VOLUME_MASK = 0xFF
# Item transforms: the 3x3 linear map by rows, then the translation.
TRANSFORM_FIELDS = 12
# Bounds: the center, then the half extent, in the proxy's space.
BOUNDS_FIELDS = 6
PLANES_PER_VOLUME = 6
# A draw record is VkDrawIndexedIndirectCommand: index count, instance count,
# first index, base vertex, first instance.
RECORD_FIELDS = 5
RECORD_INSTANCES = 1
# The f32 rounding the placement and the plane test can accumulate, relative
# to the magnitudes involved: planes are loosened by it, so an instance the
# f64 test would keep is never culled.
SLACK = 8.0 * 1.1920929e-07


@vd.func
def _inside(
    planes: vd.TensorView[vd.f32, (vd.dyn, 4), vd.read],
    volume: vd.u32,
    center: vd.Vector[vd.f32, 3],
    half: vd.Vector[vd.f32, 3],
) -> vd.u32:
    """1 when the bounds lie on no plane's positive side; normals point out."""
    inside = vd.u32(1)
    for plane in range(PLANES_PER_VOLUME):
        row = volume * vd.u32(PLANES_PER_VOLUME) + vd.u32(plane)
        normal = vd.Vector([planes[row, 0], planes[row, 1], planes[row, 2]])
        distance = planes[row, 3]
        along = vd.dot(normal, center)
        spread = vd.dot(vd.abs(normal), half)
        slack = SLACK * (vd.abs(along) + spread + vd.abs(distance))
        if along - spread > distance + slack:
            inside = vd.u32(0)
    return inside


@vd.kernel(workgroup_size=(WORKGROUP, 1, 1))
def reset_counts(
    records: vd.TensorView[vd.u32, (vd.dyn, RECORD_FIELDS), vd.read_write],
    item_views: vd.TensorView[vd.u32, (vd.dyn,), vd.read_write],
    batches: vd.u32,
    item_count: vd.u32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """Zeroes the counts `instance_cull` accumulates, so the records' other
    fields stay as the host wrote them when the batches were built."""
    index = gid[0]
    if index < batches:
        records[index, RECORD_INSTANCES] = vd.u32(0)
    if index < item_count:
        item_views[index] = vd.u32(0)


@vd.kernel(workgroup_size=(WORKGROUP, 1, 1))
def instance_cull(
    items: vd.TensorView[vd.u32, (vd.dyn, ITEM_FIELDS), vd.read],
    item_prefix: vd.TensorView[vd.u32, (vd.dyn,), vd.read],
    transforms: vd.TensorView[vd.f32, (vd.dyn, TRANSFORM_FIELDS), vd.read],
    planes: vd.TensorView[vd.f32, (vd.dyn, 4), vd.read],
    bounds: vd.TensorView[vd.f32, (vd.dyn, BOUNDS_FIELDS), vd.read],
    instance_rows: vd.TensorView[vd.u32, (vd.dyn,), vd.read],
    membership_begin: vd.TensorView[vd.u32, (vd.dyn,), vd.read],
    membership_batches: vd.TensorView[vd.u32, (vd.dyn,), vd.read],
    batch_offsets: vd.TensorView[vd.u32, (vd.dyn,), vd.read],
    records: vd.TensorView[vd.u32, (vd.dyn, RECORD_FIELDS), vd.read_write],
    rows: vd.TensorView[vd.u32, (vd.dyn,), vd.read_write],
    item_views: vd.TensorView[vd.u32, (vd.dyn,), vd.read_write],
    item_count: vd.u32,
    total: vd.u32,
    volumes: vd.u32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """`item_views` counts, per item tested instance by instance, those the
    view (volume 0) sees; `reset_counts` zeroes it with the records' counts."""
    instance = gid[0]
    if instance < total:
        # The item is the last whose prefix is at most the instance.
        low = vd.u32(0)
        high = item_count
        while high - low > vd.u32(1):
            middle = (low + high) // vd.u32(2)
            if item_prefix[middle] <= instance:
                low = middle
            else:
                high = middle
        item = low
        first = items[item, 0]
        flags = items[item, 2]
        slot = items[item, 3]
        mask = flags & vd.u32(VOLUME_MASK)
        visible = mask
        row = first
        if (flags & vd.u32(ACCEPT)) == vd.u32(0):
            local = first + (instance - item_prefix[item])
            row = instance_rows[local]
            source = vd.Vector(
                [bounds[local, 0], bounds[local, 1], bounds[local, 2]]
            )
            extent = vd.Vector(
                [bounds[local, 3], bounds[local, 4], bounds[local, 5]]
            )
            x = vd.Vector(
                [transforms[item, 0], transforms[item, 1], transforms[item, 2]]
            )
            y = vd.Vector(
                [transforms[item, 3], transforms[item, 4], transforms[item, 5]]
            )
            z = vd.Vector(
                [transforms[item, 6], transforms[item, 7], transforms[item, 8]]
            )
            center = vd.Vector(
                [
                    vd.dot(x, source) + transforms[item, 9],
                    vd.dot(y, source) + transforms[item, 10],
                    vd.dot(z, source) + transforms[item, 11],
                ]
            )
            # The placement rounds in proportion to its terms, not its result, which cancel for an instance near
            # the camera far from its proxy's origin, so the bounds grow by the terms' magnitudes.
            magnitude = vd.abs(source)
            half = vd.Vector(
                [
                    vd.dot(vd.abs(x), extent)
                    + SLACK
                    * (
                        vd.dot(vd.abs(x), magnitude)
                        + vd.abs(transforms[item, 9])
                    ),
                    vd.dot(vd.abs(y), extent)
                    + SLACK
                    * (
                        vd.dot(vd.abs(y), magnitude)
                        + vd.abs(transforms[item, 10])
                    ),
                    vd.dot(vd.abs(z), extent)
                    + SLACK
                    * (
                        vd.dot(vd.abs(z), magnitude)
                        + vd.abs(transforms[item, 11])
                    ),
                ]
            )
            visible = vd.u32(0)
            for volume in range(8):
                bit = vd.u32(1) << vd.u32(volume)
                if vd.u32(volume) < volumes and (mask & bit) != vd.u32(0):
                    if _inside(planes, vd.u32(volume), center, half) != vd.u32(
                        0
                    ):
                        visible = visible | bit
            if (visible & vd.u32(1)) != vd.u32(0):
                vd.atomic_add(item_views, item, vd.u32(1))
        for volume in range(8):
            if (visible & (vd.u32(1) << vd.u32(volume))) != vd.u32(0):
                key = slot * volumes + vd.u32(volume)
                member = membership_begin[key]
                end = membership_begin[key + vd.u32(1)]
                while member < end:
                    batch = membership_batches[member]
                    taken = vd.atomic_add(
                        records, (batch, RECORD_INSTANCES), vd.u32(1)
                    )
                    # The slot is this invocation's alone, but a store through it is not provably so
                    # (VernonDSL docs/kernel_limitations.md), so the row is stored by exchange.
                    vd.atomic_exchange(rows, batch_offsets[batch] + taken, row)
                    member = member + vd.u32(1)


class InstanceCull(vd.Module):
    def forward(
        self,
        items: vd.TensorView[vd.u32, (vd.dyn, ITEM_FIELDS), vd.read],
        item_prefix: vd.TensorView[vd.u32, (vd.dyn,), vd.read],
        transforms: vd.TensorView[vd.f32, (vd.dyn, TRANSFORM_FIELDS), vd.read],
        planes: vd.TensorView[vd.f32, (vd.dyn, 4), vd.read],
        bounds: vd.TensorView[vd.f32, (vd.dyn, BOUNDS_FIELDS), vd.read],
        instance_rows: vd.TensorView[vd.u32, (vd.dyn,), vd.read],
        membership_begin: vd.TensorView[vd.u32, (vd.dyn,), vd.read],
        membership_batches: vd.TensorView[vd.u32, (vd.dyn,), vd.read],
        batch_offsets: vd.TensorView[vd.u32, (vd.dyn,), vd.read],
        records: vd.TensorView[vd.u32, (vd.dyn, RECORD_FIELDS), vd.read_write],
        rows: vd.TensorView[vd.u32, (vd.dyn,), vd.read_write],
        item_views: vd.TensorView[vd.u32, (vd.dyn,), vd.read_write],
        item_count: vd.u32,
        total: vd.u32,
        volumes: vd.u32,
        batches: vd.u32,
        reset_groups: vd.u32,
        groups: vd.u32,
    ) -> None:
        # Both grids cover at least one group, so an empty frame dispatches
        # invocations that find nothing to do.
        reset_counts(
            records, item_views, batches, item_count, grid=(reset_groups, 1, 1)
        )
        instance_cull(
            items,
            item_prefix,
            transforms,
            planes,
            bounds,
            instance_rows,
            membership_begin,
            membership_batches,
            batch_offsets,
            records,
            rows,
            item_views,
            item_count,
            total,
            volumes,
            grid=(groups, 1, 1),
        )


# The CPU cook serves devices without compute shaders or device draw streams;
# the high tier dispatches the GLSL 430 cook in the frame.
instance_cull_asset = vd.program_asset(
    id="pipelines/instance_cull", program=InstanceCull()
)
high_instance_cull_asset = vd.program_asset(
    id="pipelines/high/instance_cull", program=InstanceCull()
)
