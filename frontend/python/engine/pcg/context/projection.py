"""Batch projection of features into a chart."""

from __future__ import annotations

from collections.abc import Sequence
from dataclasses import dataclass

import numpy as np

from engine.pcg.domain import Chart
from engine.pcg.feature import Feature, GeomType


@dataclass(frozen=True)
class ProjectedFeature:
    """A feature with its geometry parts in chart meters.

    `parts` holds one array per ring (polygons) or a single polyline/point.
    """

    feature: Feature
    parts: tuple[np.ndarray, ...]

    @property
    def is_area(self) -> bool:
        return self.feature.geom_type in (
            GeomType.POLYGON,
            GeomType.MULTIPOLYGON,
        )


def project_features(
    features: Sequence[Feature], chart: Chart
) -> list[ProjectedFeature]:
    """Project all features with one chart call (per-feature calls dominate)."""
    if not features:
        return []
    counts = np.fromiter(
        (f.q.shape[0] for f in features), np.int64, len(features)
    )
    en = chart.to_local(np.concatenate([f.q for f in features]))
    bounds = np.concatenate([[0], np.cumsum(counts)])
    out = []
    for index, feature in enumerate(features):
        local = en[bounds[index] : bounds[index + 1]]
        if feature.ring_offsets is None:
            parts = (local,)
        else:
            cuts = [*feature.ring_offsets.tolist()[1:]]
            parts = tuple(np.split(local, cuts))
        out.append(ProjectedFeature(feature, parts))
    return out
