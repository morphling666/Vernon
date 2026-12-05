"""Bake manifest: the tile-side record that makes recompute verifiable (C7)."""

from __future__ import annotations

import json
from collections.abc import Mapping
from dataclasses import dataclass, field
from enum import StrEnum
from types import MappingProxyType
from typing import Any

from engine.pcg.grid import CellKey

MANIFEST_VERSION = 1


@dataclass(frozen=True)
class GraphRecord:
    hash: str
    outputs_hash: str


class RecomputeStatus(StrEnum):
    VALID = "valid"
    STALE_INPUTS = "stale_inputs"
    STALE_GRAPH = "stale_graph"
    OUTPUT_MISMATCH = "output_mismatch"


@dataclass(frozen=True)
class BakeManifest:
    world_id: str
    world_seed: int
    domain_id: str
    partition: CellKey
    source_id: str
    inputs_hash: str
    graphs: Mapping[str, GraphRecord] = field(default_factory=dict)
    engine_build: str = ""
    baked_at: str = ""

    def __post_init__(self) -> None:
        object.__setattr__(
            self, "graphs", MappingProxyType(dict(sorted(self.graphs.items())))
        )

    def to_json(self) -> str:
        data: dict[str, Any] = {
            "manifest_version": MANIFEST_VERSION,
            "world_id": self.world_id,
            "world_seed": self.world_seed,
            "domain_id": self.domain_id,
            "partition": str(self.partition),
            "source_id": self.source_id,
            "inputs_hash": self.inputs_hash,
            "graphs": {
                gid: {"hash": r.hash, "outputs_hash": r.outputs_hash}
                for gid, r in self.graphs.items()
            },
            "engine_build": self.engine_build,
            "baked_at": self.baked_at,
        }
        return json.dumps(data, sort_keys=True, indent=2)

    @classmethod
    def from_json(cls, text: str) -> BakeManifest:
        data = json.loads(text)
        version = data.pop("manifest_version", None)
        if version != MANIFEST_VERSION:
            raise ValueError(f"unsupported manifest version {version!r}")
        graphs = {
            gid: GraphRecord(r["hash"], r["outputs_hash"])
            for gid, r in data.pop("graphs").items()
        }
        partition = CellKey.parse(data.pop("partition"))
        return cls(partition=partition, graphs=graphs, **data)

    def check_recompute(
        self,
        inputs_hash: str,
        graph_id: str,
        graph_hash: str,
        outputs_hash: str,
    ) -> RecomputeStatus:
        """Whether a recomputed graph result may stand in for stored tiles.

        Inputs and graph are checked first: an output mismatch only signals a
        determinism bug when both match.
        """
        if inputs_hash != self.inputs_hash:
            return RecomputeStatus.STALE_INPUTS
        record = self.graphs.get(graph_id)
        if record is None or record.hash != graph_hash:
            return RecomputeStatus.STALE_GRAPH
        if record.outputs_hash != outputs_hash:
            return RecomputeStatus.OUTPUT_MISMATCH
        return RecomputeStatus.VALID
