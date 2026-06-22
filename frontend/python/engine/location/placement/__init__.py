from engine.location.placement.config import *  # noqa: F403
from engine.location.placement.footprint import *  # noqa: F403
from engine.location.placement.geometry import *  # noqa: F403
from engine.location.placement.geometry import (
    _bbox_of as _bbox_of,
)
from engine.location.placement.geometry import (
    _cluster_anchors as _cluster_anchors,
)
from engine.location.placement.geometry import (
    _clustered_candidates as _clustered_candidates,
)
from engine.location.placement.geometry import (
    _convex_hull as _convex_hull,
)
from engine.location.placement.geometry import (
    _jittered_grid as _jittered_grid,
)
from engine.location.placement.geometry import (
    _min_area_rect as _min_area_rect,
)
from engine.location.placement.geometry import (
    _points_in_polygon as _points_in_polygon,
)
from engine.location.placement.geometry import (
    _ring_area_centroid as _ring_area_centroid,
)
from engine.location.placement.geometry import (
    _ring_boundary_segments as _ring_boundary_segments,
)
from engine.location.placement.geometry import (
    _segment_distances as _segment_distances,
)
from engine.location.placement.layer_weights import *  # noqa: F403
from engine.location.placement.layer_weights import (
    _blend_weights as _blend_weights,
)
from engine.location.placement.layer_weights import (
    _build_layer_weight_tile as _build_layer_weight_tile,
)
from engine.location.placement.layer_weights import (
    _context_base_weights as _context_base_weights,
)
from engine.location.placement.layer_weights import (
    _leaf_tile_cell_centers as _leaf_tile_cell_centers,
)
from engine.location.placement.layer_weights import (
    _normalize_layer_weights as _normalize_layer_weights,
)
from engine.location.placement.layer_weights import (
    _semantic_region_weights as _semantic_region_weights,
)
from engine.location.placement.layer_weights import (
    semantic_region_weights as semantic_region_weights,
)
from engine.location.placement.models import *  # noqa: F403
from engine.location.placement.osm_semantics import *  # noqa: F403
from engine.location.placement.policies import *  # noqa: F403
from engine.location.placement.raster import *  # noqa: F403
from engine.location.placement.raster import (
    _apply_transition_rules as _apply_transition_rules,
)
from engine.location.placement.raster import (
    _rasterize_direct_region_layers as _rasterize_direct_region_layers,
)
from engine.location.placement.region_map import *  # noqa: F403
from engine.location.placement.registries import (
    get_boundary_rules,
    get_region_rules,
    get_transition_rules,
)
from engine.location.placement.scatter import *  # noqa: F403
from engine.location.placement.scatter import (
    _area_mesh_budgets as _area_mesh_budgets,
)
from engine.location.placement.scatter import (
    _make_meshes as _make_meshes,
)
from engine.location.placement.scatter import (
    _place_clustered_vegetation as _place_clustered_vegetation,
)
from engine.location.placement.scatter import (
    _scatter_pass as _scatter_pass,
)
from engine.location.placement.scatter import (
    _seed_from_id as _seed_from_id,
)
from engine.location.placement.scatter import (
    _should_place_generic_region as _should_place_generic_region,
)
from engine.location.placement.scatter import (
    _uses_default_vegetation as _uses_default_vegetation,
)

_PRIVATE_EXPORTS = [
    "_bbox_of",
    "_cluster_anchors",
    "_clustered_candidates",
    "_convex_hull",
    "_jittered_grid",
    "_min_area_rect",
    "_points_in_polygon",
    "_ring_area_centroid",
    "_ring_boundary_segments",
    "_segment_distances",
    "_blend_weights",
    "_build_layer_weight_tile",
    "_context_base_weights",
    "_leaf_tile_cell_centers",
    "_normalize_layer_weights",
    "_semantic_region_weights",
    "semantic_region_weights",
    "_apply_transition_rules",
    "_rasterize_direct_region_layers",
    "_area_mesh_budgets",
    "_make_meshes",
    "_place_clustered_vegetation",
    "_scatter_pass",
    "_seed_from_id",
    "_should_place_generic_region",
    "_uses_default_vegetation",
]

TRANSITION_RULES = get_transition_rules()
BOUNDARY_RULES = get_boundary_rules()
REGION_RULES = get_region_rules()

__all__ = [
    name
    for name in globals()
    if not name.startswith("_") and name not in {"annotations"}
] + _PRIVATE_EXPORTS
