"""Images of the leaf stages a `Cook` captured (leaves.py), for review.

Each captured leaf-grid call becomes one mosaic of its leaves, laid out by
leaf (u, v) with v up: layer weights blended in fixed per-layer colors,
relief in gray from its lowest to highest cell, and a leaf's fields as its
road (red), trail (yellow) and water (blue) bands.
"""

from __future__ import annotations

import numpy as np
from PIL import Image

from engine.location.placement.leaves import Leaf
from engine.location.placement.models import TERRAIN_LAYER_NUM
from engine.location.placement.surface_fields import LeafFields
from engine.pcg.module import Cook

# dirt, pavement, grass, sand, water (models.LAYER_KIND_*).
_LAYER_COLORS = np.array(
    [
        (130, 100, 70),
        (90, 90, 95),
        (90, 160, 70),
        (220, 200, 140),
        (60, 120, 210),
    ],
    dtype=np.float32,
)
# Fields within this many meters of a road, trail or shore are drawn.
_BAND_M = 2.0


def _weights_rgb(weights: np.ndarray) -> np.ndarray:
    total = np.maximum(weights.sum(axis=0, keepdims=True), 1).astype(np.float32)
    rgb = (weights / total).T @ _LAYER_COLORS[: weights.shape[0]]
    return np.clip(rgb, 0, 255).astype(np.uint8)


def _fields_rgb(fields: LeafFields) -> np.ndarray:
    rgb = np.full((fields.road.size, 3), 245, dtype=np.uint8)
    for distance, color in (
        (fields.water, (60, 120, 210)),
        (fields.trail, (230, 190, 40)),
        (fields.road, (200, 40, 40)),
    ):
        rgb[np.asarray(distance).ravel() < _BAND_M] = color
    return rgb


def _cells_rgb(value) -> np.ndarray | None:
    """A leaf output's cells as rgb, u fastest; None if it is not drawable."""
    if isinstance(value, LeafFields):
        return _fields_rgb(value)
    if not isinstance(value, np.ndarray):
        return None
    if value.ndim == 2 and value.shape[0] == TERRAIN_LAYER_NUM:
        return _weights_rgb(value)
    if value.ndim == 1 and value.dtype.kind == "f":
        return np.repeat(value[:, None], 3, axis=1)
    return None


def leaf_mosaic(leaves: list[Leaf], outputs: list) -> Image.Image | None:
    """`outputs` (one per leaf) laid out by leaf; None if not drawable."""
    cells = [_cells_rgb(out) for out in outputs]
    if not leaves or any(c is None for c in cells):
        return None
    scalar = cells[0].dtype.kind == "f"
    if scalar:
        lo = min(float(c.min()) for c in cells)
        hi = max(float(c.max()) for c in cells)
        span = hi - lo or 1.0
        cells = [((c - lo) * (255.0 / span)).astype(np.uint8) for c in cells]
    res = leaves[0].resolution
    us = [leaf.key[0] for leaf in leaves]
    vs = [leaf.key[1] for leaf in leaves]
    u0, v1 = min(us), max(vs)
    width = (max(us) - u0 + 1) * res
    height = (v1 - min(vs) + 1) * res
    image = np.zeros((height, width, 3), dtype=np.uint8)
    for leaf, rgb in zip(leaves, cells, strict=True):
        # Rows are v, flipped so v runs up; columns are u.
        block = rgb.reshape(res, res, 3)[::-1]
        y = (v1 - leaf.key[1]) * res
        x = (leaf.key[0] - u0) * res
        image[y : y + res, x : x + res] = block
    return Image.fromarray(image, "RGB")


def leaf_stage_images(cook: Cook) -> dict[str, list[Image.Image]]:
    """Each captured leaf stage's mosaics, one per call."""
    images: dict[str, list[Image.Image]] = {}
    for path, calls in cook.captured.items():
        for call in calls:
            cells = call.args[0] if call.args else None
            if not isinstance(cells, list) or not cells:
                continue
            if not isinstance(cells[0], Leaf):
                continue
            image = leaf_mosaic(cells, list(call.out))
            if image is not None:
                images.setdefault(path, []).append(image)
    return images
