"""PointSet: the single data model flowing between PCG operators."""

from __future__ import annotations

from collections.abc import Mapping, Sequence
from dataclasses import dataclass, field
from types import MappingProxyType
from typing import TYPE_CHECKING

import numpy as np

from engine.pcg.grid import as_canonical

if TYPE_CHECKING:
    from engine.pcg.domain import Chart


@dataclass(frozen=True)
class PointSet:
    """Columnar points; every array has the same leading length N.

    `q` is the canonical truth. `en` is a cache of `q` in the current chart and
    is never used for cross-cell decisions. `key` is a seeded per-point hash
    used as the final tie-break. Instances are treated as immutable: operators
    return new sets and never write into input arrays.
    """

    q: np.ndarray
    en: np.ndarray
    key: np.ndarray
    attrs: Mapping[str, np.ndarray] = field(default_factory=dict)

    def __post_init__(self) -> None:
        object.__setattr__(self, "q", as_canonical(self.q))
        object.__setattr__(
            self, "en", np.asarray(self.en, dtype=np.float64).reshape(-1, 2)
        )
        object.__setattr__(self, "key", np.asarray(self.key, dtype=np.uint64))
        object.__setattr__(
            self,
            "attrs",
            MappingProxyType({k: np.asarray(v) for k, v in self.attrs.items()}),
        )
        self._check_shapes()

    def __len__(self) -> int:
        return self.q.shape[0]

    @classmethod
    def empty(cls, attrs: Mapping[str, np.dtype] | None = None) -> PointSet:
        return cls(
            q=np.zeros((0, 3), dtype=np.int64),
            en=np.zeros((0, 2), dtype=np.float64),
            key=np.zeros(0, dtype=np.uint64),
            attrs={k: np.zeros(0, dtype=d) for k, d in (attrs or {}).items()},
        )

    @classmethod
    def concat(cls, parts: Sequence[PointSet]) -> PointSet:
        if not parts:
            return cls.empty()
        names = set(parts[0].attrs)
        if any(set(p.attrs) != names for p in parts[1:]):
            raise ValueError("cannot concat point sets with different attrs")
        return cls(
            q=np.concatenate([p.q for p in parts]),
            en=np.concatenate([p.en for p in parts]),
            key=np.concatenate([p.key for p in parts]),
            attrs={
                n: np.concatenate([p.attrs[n] for p in parts])
                for n in sorted(names)
            },
        )

    def take(self, index: np.ndarray) -> PointSet:
        """Subset by integer indices or boolean mask."""
        index = np.asarray(index)
        return PointSet(
            q=self.q[index],
            en=self.en[index],
            key=self.key[index],
            attrs={n: a[index] for n, a in self.attrs.items()},
        )

    def with_attr(self, name: str, values: np.ndarray) -> PointSet:
        attrs = dict(self.attrs)
        attrs[name] = np.asarray(values)
        return PointSet(self.q, self.en, self.key, attrs)

    def without_attr(self, name: str) -> PointSet:
        attrs = {n: a for n, a in self.attrs.items() if n != name}
        return PointSet(self.q, self.en, self.key, attrs)

    def attr(self, name: str) -> np.ndarray:
        try:
            return self.attrs[name]
        except KeyError:
            raise KeyError(
                f"point attr {name!r} missing; have {sorted(self.attrs)}"
            ) from None

    def sorted_by_key(self) -> PointSet:
        return self.take(np.argsort(self.key, kind="stable"))

    def validate(self, chart: Chart | None = None, tol_m: float = 0.01) -> None:
        """Full invariants; O(N log N), so call it in tests, not hot paths."""
        self._check_shapes()
        if np.unique(self.key).shape[0] != self.key.shape[0]:
            raise ValueError("point keys are not unique")
        if not np.all(np.isfinite(self.en)):
            raise ValueError("non-finite chart coordinates")
        for name, values in self.attrs.items():
            if np.issubdtype(values.dtype, np.floating) and not np.all(
                np.isfinite(values)
            ):
                raise ValueError(f"attr {name!r} has non-finite values")
        if chart is not None and len(self):
            error = np.abs(chart.to_local(self.q) - self.en).max()
            if error > tol_m:
                raise ValueError(f"en drifts {error:.4f} m from to_local(q)")

    def _check_shapes(self) -> None:
        n = self.q.shape[0]
        if self.en.shape != (n, 2):
            raise ValueError(f"en shape {self.en.shape} != ({n}, 2)")
        if self.key.shape != (n,):
            raise ValueError(f"key shape {self.key.shape} != ({n},)")
        for name, values in self.attrs.items():
            if values.shape[:1] != (n,):
                raise ValueError(
                    f"attr {name!r} length {values.shape[:1]} != {n}"
                )
