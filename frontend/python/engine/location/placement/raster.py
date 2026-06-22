from __future__ import annotations

from typing import TYPE_CHECKING

import numpy as np

from engine.location.placement.geometry import _points_in_polygon
from engine.location.placement.models import (
    LAYER_KIND_DIRT,
    TRANSITION_NONE,
    RegionLayerRaster,
)
from engine.location.placement.registries import get_transition_rules

if TYPE_CHECKING:
    from engine.location.placement.region_map import RegionMap


def _rasterize_direct_region_layers(
    region: "RegionMap", cell_en: np.ndarray
) -> np.ndarray:
    n = cell_en.shape[0]
    kinds = np.full(n, LAYER_KIND_DIRT, dtype=np.uint8)
    if n == 0:
        return kinds
    layer_kind = region.cfg.region_layer_kind
    for _, _, outer in region.plantable:
        kinds[_points_in_polygon(cell_en, outer)] = layer_kind["plantable"]
    for ring in region.water_rings:
        kinds[_points_in_polygon(cell_en, ring)] = layer_kind["water"]
    if region.water_a.shape[0] > 0:
        kinds[
            region._linear_blocked(
                cell_en,
                region.water_a,
                region.water_b,
                region.water_buffer,
                0.0,
            )
        ] = layer_kind["water"]
    if region.road_a.shape[0] > 0:
        kinds[
            region._linear_blocked(
                cell_en,
                region.road_a,
                region.road_b,
                region.road_buffer,
                0.0,
            )
        ] = layer_kind["road"]
    return kinds


def rasterize_region_layers(
    region: "RegionMap", cell_en: np.ndarray
) -> np.ndarray:
    """Classify coarse-chunk cells into TerrainLayerKind ids from OSM regions.

    `cell_en` is an (N, 2) array of cell-center positions in the anchor's ENU
    frame (meters) — typically the centers of a coarse chunk's `res x res`
    grid. Returns a uint8 (N,) array of TerrainLayerKind ordinals.

    Priority (low -> high): Dirt default, vegetation (Grass), water, road
    (Pavement). Roads win so the safe/visual road surface is never hidden
    under a park polygon. Unlabeled cells near both park and road edges become
    grass verge transitions instead of generic dirt.
    """
    return rasterize_region_layer_details(region, cell_en).kinds


def rasterize_region_layer_details(
    region: "RegionMap", cell_en: np.ndarray
) -> RegionLayerRaster:
    kinds = _rasterize_direct_region_layers(region, cell_en)
    confidence = np.zeros(cell_en.shape[0], dtype=np.float32)
    confidence[kinds != LAYER_KIND_DIRT] = 1.0
    raster = RegionLayerRaster(
        kinds=kinds,
        confidence=confidence,
        transition_pairs=np.full(
            cell_en.shape[0], TRANSITION_NONE, dtype=object
        ),
    )
    _apply_transition_rules(region, cell_en, raster)
    return raster


def _apply_transition_rules(
    region: "RegionMap", cell_en: np.ndarray, raster: RegionLayerRaster
) -> None:
    for rule in get_transition_rules().values():
        rule.classify_layer(region, cell_en, raster)
