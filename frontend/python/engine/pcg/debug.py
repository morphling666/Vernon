"""Rejection recording so every missing site can be explained."""

from __future__ import annotations

from collections import Counter
from dataclasses import dataclass, field

import numpy as np


@dataclass(frozen=True)
class Rejection:
    key: int
    stage: str
    reason: str


@dataclass
class DebugRecorder:
    """Collects per-point rejections keyed by the stable point key.

    Disabled recorders keep only counts, which is cheap enough to leave on
    in production bakes.
    """

    detailed: bool = False
    counts: Counter[tuple[str, str]] = field(default_factory=Counter)
    rejections: list[Rejection] = field(default_factory=list)

    def reject(self, stage: str, reason: str, keys: np.ndarray) -> None:
        keys = np.asarray(keys, dtype=np.uint64)
        if keys.size == 0:
            return
        self.counts[(stage, reason)] += int(keys.size)
        if self.detailed:
            self.rejections.extend(
                Rejection(int(k), stage, reason) for k in keys.tolist()
            )

    def explain(self, key: int) -> list[Rejection]:
        return [r for r in self.rejections if r.key == key]

    def summary(self) -> dict[str, int]:
        return {
            f"{stage}:{reason}": n
            for (stage, reason), n in sorted(self.counts.items())
        }
