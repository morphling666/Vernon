"""Render a partition's context layers for review (`pcg inspect`)."""

from __future__ import annotations

from collections import Counter
from dataclasses import dataclass
from typing import Any

import numpy as np
from PIL import Image, ImageDraw

from engine.pcg.context.fields import GREEN
from engine.pcg.context.partition import PartitionContext

_WATER = (150, 190, 235, 255)
_GREEN = (200, 230, 190, 255)
_BUILDING = (175, 170, 165, 255)
_WALK = (70, 70, 80, 255)
_NO_WALK = (230, 120, 30, 255)
_BORDER = (20, 20, 20, 255)
_MASK = (220, 30, 60, 90)
# Fixed per-category colors so images stay comparable across runs.
_POI_COLORS = {
    "amenity": (200, 40, 40),
    "shop": (40, 110, 220),
    "healthcare": (230, 0, 120),
    "tourism": (140, 60, 200),
    "leisure": (20, 150, 70),
    "historic": (150, 100, 40),
    "office": (60, 60, 60),
    "craft": (200, 140, 0),
}


@dataclass(frozen=True)
class InspectOptions:
    max_px: int = 1400
    mask_cell_m: float = 4.0
    show_mask: bool = True


class _Canvas:
    """Chart meters -> pixels with +y (north) up."""

    def __init__(self, lo: np.ndarray, hi: np.ndarray, max_px: int):
        extent = hi - lo
        self.scale = max_px / float(extent.max())
        self.lo, self.hi = lo, hi
        self.size = (
            max(1, int(np.ceil(extent[0] * self.scale))),
            max(1, int(np.ceil(extent[1] * self.scale))),
        )

    def px(self, en: np.ndarray) -> list[tuple[float, float]]:
        x = (en[:, 0] - self.lo[0]) * self.scale
        y = (self.hi[1] - en[:, 1]) * self.scale
        return list(zip(x.tolist(), y.tolist(), strict=True))


def _layer(canvas: _Canvas) -> tuple[Image.Image, ImageDraw.ImageDraw]:
    image = Image.new("RGBA", canvas.size, (0, 0, 0, 0))
    return image, ImageDraw.Draw(image)


def _poi_color(tags) -> tuple[int, int, int]:
    for key, color in _POI_COLORS.items():
        if key in tags:
            return color
    return (0, 0, 0)


def _draw_map(ctx: PartitionContext, canvas: _Canvas, opts: InspectOptions):
    base = Image.new("RGBA", canvas.size, (250, 250, 247, 255))
    areas, draw = _layer(canvas)
    for item in ctx.projected:
        if not item.is_area:
            continue
        kind, tags = item.feature.kind, item.feature.tags
        if kind == "water":
            color = _WATER
        elif kind == "building":
            color = _BUILDING
        elif GREEN.matches(tags):
            color = _GREEN
        else:
            continue
        for ring in item.parts:
            if ring.shape[0] >= 3:
                draw.polygon(canvas.px(ring), fill=color)
    for item in ctx.projected:
        if item.feature.kind == "water" and not item.is_area:
            draw.line(canvas.px(item.parts[0]), fill=_WATER, width=3)
    base = Image.alpha_composite(base, areas)

    if opts.show_mask:
        base = Image.alpha_composite(base, _mask_layer(ctx, canvas, opts))

    roads, draw = _layer(canvas)
    graph = ctx.roads
    if graph.edges.shape[0]:
        pts = graph.node_en
        for (a, b), walk in zip(graph.edges, graph.walkable, strict=True):
            draw.line(
                canvas.px(pts[[a, b]]),
                fill=_WALK if walk else _NO_WALK,
                width=1 if walk else 2,
            )
    for ring in ctx.pois.rings:
        if ring is not None:
            draw.line(
                [*canvas.px(ring), canvas.px(ring[:1])[0]], fill=(0, 0, 0)
            )
    for en, tags in zip(ctx.pois.en, ctx.pois.tags, strict=True):
        x, y = canvas.px(en[None])[0]
        draw.ellipse(
            (x - 3, y - 3, x + 3, y + 3),
            fill=_poi_color(tags),
            outline=(0, 0, 0),
        )
    border = canvas.px(ctx.border)
    draw.line([*border, border[0]], fill=_BORDER, width=2)
    return Image.alpha_composite(base, roads)


def _mask_grid(ctx: PartitionContext, lo, hi, cell_m: float):
    xs = np.arange(lo[0] + 0.5 * cell_m, hi[0], cell_m)
    ys = np.arange(hi[1] - 0.5 * cell_m, lo[1], -cell_m)
    gx, gy = np.meshgrid(xs, ys)
    en = np.column_stack([gx.ravel(), gy.ravel()])
    return en, ctx.access.query(en).reshape(gx.shape)


def _mask_layer(ctx: PartitionContext, canvas: _Canvas, opts: InspectOptions):
    _, category = _mask_grid(ctx, canvas.lo, canvas.hi, opts.mask_cell_m)
    rgba = np.zeros((*category.shape, 4), dtype=np.uint8)
    rgba[category >= 0] = _MASK
    return Image.fromarray(rgba, "RGBA").resize(canvas.size, Image.NEAREST)


def _draw_urbanity(ctx: PartitionContext, canvas: _Canvas) -> Image.Image:
    xs = np.linspace(canvas.lo[0], canvas.hi[0], canvas.size[0])
    ys = np.linspace(canvas.hi[1], canvas.lo[1], canvas.size[1])
    gx, gy = np.meshgrid(xs, ys)
    value = ctx.fields.sample(
        "urbanity", np.column_stack([gx.ravel(), gy.ravel()])
    )
    value = np.clip(value.reshape(gx.shape), 0.0, 1.0)
    # Two-stop ramp: pale yellow (rural) -> dark red (core).
    lo_c, hi_c = np.array([255, 250, 220]), np.array([150, 20, 30])
    rgb = (lo_c + (hi_c - lo_c) * value[..., None]).astype(np.uint8)
    image = Image.fromarray(rgb, "RGB").convert("RGBA")
    draw = ImageDraw.Draw(image)
    border = canvas.px(ctx.border)
    draw.line([*border, border[0]], fill=_BORDER, width=2)
    return image


def context_stats(
    ctx: PartitionContext, mask_cell_m: float = 4.0
) -> dict[str, Any]:
    """Numbers a reviewer checks next to the image; inside the partition."""
    lo, hi = ctx.border.min(axis=0), ctx.border.max(axis=0)
    en, category = _mask_grid(ctx, lo, hi, mask_cell_m)
    inside = ctx.in_partition(en)
    flat = category.ravel()[inside]
    names = ctx.access.policy.categories
    blocked = {
        names[c]: round(float(np.mean(flat == c)), 4)
        for c in range(len(names))
        if np.any(flat == c)
    }
    labels = ctx.roads.walkable_components()
    _, sizes = np.unique(labels[labels >= 0], return_counts=True)
    urbanity = ctx.fields.sample("urbanity", en[inside])
    poi_keys = Counter(
        next((k for k in _POI_COLORS if k in tags), "other")
        for tags in ctx.pois.tags
    )
    return {
        "partition": str(ctx.partition),
        "inputs_hash": ctx.inputs_hash,
        "capabilities": sorted(str(c) for c in ctx.capabilities),
        "features": dict(sorted(Counter(f.kind for f in ctx.features).items())),
        "pois": dict(sorted(poi_keys.items())),
        "road_nodes": ctx.roads.n_nodes,
        "road_edges": int(ctx.roads.edges.shape[0]),
        "walkable_components": int(sizes.size),
        "largest_component_frac": round(
            float(sizes.max() / sizes.sum()) if sizes.size else 0.0, 4
        ),
        "blocked_frac": round(float(np.mean(flat >= 0)), 4)
        if flat.size
        else 0.0,
        "blocked_by_category": blocked,
        "urbanity_mean": round(float(urbanity.mean()), 4)
        if urbanity.size
        else 0.0,
        "urbanity_max": round(float(urbanity.max()), 4)
        if urbanity.size
        else 0.0,
    }


def render_context(
    ctx: PartitionContext, opts: InspectOptions | None = None
) -> Image.Image:
    """Map panel (layers, mask, roads, POIs) beside an urbanity panel."""
    opts = opts or InspectOptions()
    border_lo, border_hi = ctx.border.min(axis=0), ctx.border.max(axis=0)
    pad = 0.15 * float((border_hi - border_lo).max())
    lo, hi = border_lo - pad, border_hi + pad
    half = max(1, opts.max_px // 2)
    canvas = _Canvas(lo, hi, half)
    left = _draw_map(ctx, canvas, opts)
    right = _draw_urbanity(ctx, canvas)
    sheet = Image.new(
        "RGBA", (canvas.size[0] * 2 + 10, canvas.size[1]), "white"
    )
    sheet.paste(left, (0, 0))
    sheet.paste(right, (canvas.size[0] + 10, 0))
    label = ImageDraw.Draw(sheet)
    label.text((8, 6), str(ctx.partition), fill=(0, 0, 0))
    label.text((canvas.size[0] + 18, 6), "urbanity", fill=(0, 0, 0))
    return sheet.convert("RGB")
