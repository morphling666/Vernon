"""Per-world moderation (overrides) and identity carry-over (aliases).

Both files are app-owned, reviewed in git, and graph inputs: their content
hashes enter the graph hash, so editing them marks results stale.
"""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass, field
from pathlib import Path
from types import MappingProxyType
from typing import Any

import numpy as np
import yaml

from engine.pcg.domain import Domain
from engine.pcg.grid import CellKey
from engine.pcg.keys import stable_hash_hex


class OverrideError(ValueError):
    pass


def parse_site_key(value: Any) -> int:
    """`0x`-prefixed hex string (as printed by the tools) or a plain int."""
    if isinstance(value, bool):
        raise OverrideError(f"bad site key {value!r}")
    if isinstance(value, int):
        key = value
    elif isinstance(value, str) and value.lower().startswith("0x"):
        key = int(value, 16)
    else:
        raise OverrideError(f"site keys are 0x-prefixed hex strings: {value!r}")
    if not 0 <= key < 1 << 64:
        raise OverrideError(f"site key out of range: {value!r}")
    return key


def format_site_key(key: int) -> str:
    return f"0x{int(key):016x}"


@dataclass(frozen=True)
class SiteOverrides:
    """`remove`/`move` address sites by key; `forbid` keeps every candidate
    of any kind out of a cell (at any LOD)."""

    remove: frozenset[int] = frozenset()
    move: Mapping[int, tuple[int, int, int]] = field(default_factory=dict)
    forbid: tuple[CellKey, ...] = ()
    aliases: Mapping[int, int] = field(default_factory=dict)

    def __post_init__(self) -> None:
        object.__setattr__(self, "move", MappingProxyType(dict(self.move)))
        object.__setattr__(
            self, "aliases", MappingProxyType(dict(self.aliases))
        )
        object.__setattr__(self, "forbid", tuple(sorted(set(self.forbid))))
        both = sorted(map(format_site_key, self.remove & set(self.move)))
        if both:
            raise OverrideError(f"sites both removed and moved: {both}")

    @property
    def forbid_rows(self) -> np.ndarray:
        return np.array(
            [(c.space, c.lod, c.u, c.v) for c in self.forbid], dtype=np.int64
        ).reshape(-1, 4)

    def forbid_within(self, partition: CellKey) -> np.ndarray:
        """Forbidden cells overlapping `partition` (ancestor or descendant)."""
        rows = []
        for c in self.forbid:
            if c.space != partition.space:
                continue
            lod = min(c.lod, partition.lod)
            if c.parent(lod) == partition.parent(lod):
                rows.append((c.space, c.lod, c.u, c.v))
        return np.array(rows, dtype=np.int64).reshape(-1, 4)

    def input_hashes(self) -> dict[str, str]:
        """Content hashes, so reasons and formatting never mark results
        stale and overrides built in code hash like loaded ones."""
        return {
            "overrides": stable_hash_hex(
                sorted(self.remove),
                sorted(self.move.items()),
                [(c.space, c.lod, c.u, c.v) for c in self.forbid],
            ),
            "aliases": stable_hash_hex(sorted(self.aliases.items())),
        }


NO_OVERRIDES = SiteOverrides()


def parse_overrides(entries: Any, domain: Domain) -> dict[str, Any]:
    if entries is None:
        entries = []
    if not isinstance(entries, list):
        raise OverrideError("overrides file must be a list of entries")
    remove: set[int] = set()
    move: dict[int, tuple[int, int, int]] = {}
    forbid: list[CellKey] = []
    for i, entry in enumerate(entries):
        where = f"overrides[{i}]"
        if not isinstance(entry, Mapping):
            raise OverrideError(f"{where}: expected a mapping")
        action = entry.get("action")
        if not entry.get("reason"):
            raise OverrideError(f"{where}: every override needs a reason")
        allowed = {
            "remove": {"site_key", "action", "reason"},
            "move": {"site_key", "action", "at", "reason"},
            "forbid": {"cell", "action", "reason"},
        }.get(action)
        if allowed is None:
            raise OverrideError(f"{where}: unknown action {action!r}")
        if set(entry) != allowed:
            raise OverrideError(
                f"{where}: {action} needs exactly {sorted(allowed)}"
            )
        if action == "forbid":
            forbid.append(CellKey.parse(str(entry["cell"])))
            continue
        key = parse_site_key(entry["site_key"])
        if key in remove or key in move:
            raise OverrideError(
                f"{where}: duplicate site {format_site_key(key)}"
            )
        if action == "remove":
            remove.add(key)
        else:
            at = entry["at"]
            if not isinstance(at, Mapping):
                raise OverrideError(f"{where}: `at` must be a mapping")
            q = domain.parse_position(at)[0]
            move[key] = (int(q[0]), int(q[1]), int(q[2]))
    return {"remove": frozenset(remove), "move": move, "forbid": tuple(forbid)}


def parse_aliases(data: Any) -> dict[int, int]:
    """`{new_key: old_key}`; an old key may be claimed once, with no chains."""
    if data is None:
        return {}
    if not isinstance(data, Mapping):
        raise OverrideError("aliases file must map new_key: old_key")
    aliases = {parse_site_key(k): parse_site_key(v) for k, v in data.items()}
    olds = list(aliases.values())
    if len(set(olds)) != len(olds):
        raise OverrideError("an old key is aliased by more than one new key")
    chained = set(olds) & set(aliases)
    if chained:
        raise OverrideError(
            "alias chains are not allowed; point new keys at the original: "
            f"{sorted(map(format_site_key, chained))}"
        )
    return aliases


def load_overrides(
    overrides: Path | None, aliases: Path | None, domain: Domain
) -> SiteOverrides:
    kwargs: dict[str, Any] = {}
    if overrides is not None:
        raw = overrides.read_text(encoding="utf-8")
        kwargs.update(parse_overrides(yaml.safe_load(raw), domain))
    if aliases is not None:
        raw = aliases.read_text(encoding="utf-8")
        kwargs["aliases"] = parse_aliases(yaml.safe_load(raw))
    return SiteOverrides(**kwargs)
