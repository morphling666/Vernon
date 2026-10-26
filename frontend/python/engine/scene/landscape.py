from dataclasses import dataclass, field
from typing import Dict

import numpy as np


@dataclass
class Points:
    world_pos: np.ndarray
    confidence: np.ndarray


@dataclass
class PointsCloud:
    """Per-frame terrain samples grouped by label.

    Object meshes are no longer reconstructed from the camera image (they come
    from OSM placement), so this only carries terrain points that build the
    depth-derived heightmap and ground layers.
    """

    terrain: Dict[str, "Points"] = field(default_factory=dict)

    @staticmethod
    def _merge_points(
        existing: Points, world_pos: np.ndarray, confidence: np.ndarray
    ):
        existing.world_pos = np.hstack([existing.world_pos, world_pos])
        existing.confidence = np.concatenate([existing.confidence, confidence])

    def add_terrain_points(
        self, label: str, world_pos: np.ndarray, confidence: np.ndarray
    ):
        existing = self.terrain.get(label)
        if existing is None:
            self.terrain[label] = Points(world_pos, confidence)
            return
        self._merge_points(existing, world_pos, confidence)
