"""Derived results by key: an in-memory LRU over an optional on-disk cache."""

from __future__ import annotations

import pickle
from collections import OrderedDict
from pathlib import Path
from typing import Any


class Memo:
    """Values are derived data, so both levels are safe to delete. Keys must
    be file-name safe (the hex digests of `engine.pcg.content`)."""

    def __init__(self, capacity: int = 4096, directory: Path | None = None):
        if capacity <= 0:
            raise ValueError("capacity must be positive")
        self._capacity = capacity
        self._entries: OrderedDict[str, Any] = OrderedDict()
        self._directory = directory
        self.hits = 0
        self.misses = 0

    def __len__(self) -> int:
        return len(self._entries)

    def get(self, key: str) -> Any | None:
        hit = self._entries.get(key)
        if hit is None and self._directory is not None:
            path = self._directory / f"{key}.pkl"
            if path.exists():
                with path.open("rb") as handle:
                    hit = pickle.load(handle)
                self._remember(key, hit)
        if hit is None:
            self.misses += 1
            return None
        self.hits += 1
        self._entries.move_to_end(key)
        return hit

    def put(self, key: str, value: Any) -> None:
        if value is None:
            raise ValueError("None cannot be memoized: it reads as a miss")
        self._remember(key, value)
        if self._directory is not None:
            self._directory.mkdir(parents=True, exist_ok=True)
            tmp = self._directory / f"{key}.tmp"
            with tmp.open("wb") as handle:
                pickle.dump(value, handle, protocol=pickle.HIGHEST_PROTOCOL)
            tmp.replace(self._directory / f"{key}.pkl")

    def _remember(self, key: str, value: Any) -> None:
        self._entries[key] = value
        self._entries.move_to_end(key)
        while len(self._entries) > self._capacity:
            self._entries.popitem(last=False)
