from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from engine.pcg.debug import DebugRecorder
from engine.pcg.domain import Chart, Domain
from engine.pcg.keys import stable_hash64


@dataclass(frozen=True)
class OpContext:
    """Everything an operator may depend on besides its inputs and params."""

    domain: Domain
    chart: Chart
    world_seed: int
    graph_id: str
    recorder: DebugRecorder = field(default_factory=DebugRecorder)

    def stream_seed(self, *stream: object) -> int:
        """Independent seed per named random stream within this graph."""
        return stable_hash64(self.world_seed, self.graph_id, *stream)

    def reject(self, stage: str, reason: str, keys: np.ndarray) -> None:
        self.recorder.reject(stage, reason, keys)
