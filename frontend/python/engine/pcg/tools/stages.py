"""A cook's stages for review: each module path's timing, output digests and
a summary of its last captured output, in the order the stages first ran."""

from __future__ import annotations

import dataclasses
from collections.abc import Mapping
from typing import Any

import numpy as np

from engine.pcg.module import Cook


def summarize(value: Any, depth: int = 2) -> str:
    """A short description of `value`'s shape, e.g. `list[64] of u8[5,1024]`."""
    if isinstance(value, np.ndarray):
        return f"{value.dtype.str[1:]}[{','.join(map(str, value.shape))}]"
    if isinstance(value, (list, tuple)):
        name = type(value).__name__
        if not value or depth == 0:
            return f"{name}[{len(value)}]"
        return f"{name}[{len(value)}] of {summarize(value[0], depth - 1)}"
    if isinstance(value, Mapping):
        return f"{type(value).__name__}[{len(value)}]"
    if dataclasses.is_dataclass(value) and depth > 0:
        fields = ", ".join(
            f"{f.name}={summarize(getattr(value, f.name), depth - 1)}"
            for f in dataclasses.fields(value)
        )
        return f"{type(value).__name__}({fields})"
    if value is None or isinstance(value, (bool, int, float, str)):
        text = repr(value)
        return text if len(text) <= 24 else text[:21] + "..."
    return type(value).__name__


def stage_rows(cook: Cook) -> list[dict[str, Any]]:
    """One row per module path the cook ran."""
    rows = []
    for path, timing in cook.timings.items():
        row: dict[str, Any] = {
            "path": path,
            "calls": timing.calls,
            "memo_hits": timing.memo_hits,
            "ms": round(timing.seconds * 1000.0, 1),
        }
        if path in cook.digests:
            row["digests"] = cook.digests[path]
        if path in cook.captured:
            row["output"] = summarize(cook.captured[path][-1].out)
        rows.append(row)
    return rows


def stage_report(cook: Cook) -> str:
    """`stage_rows` as text, nested by path."""
    lines = []
    for row in stage_rows(cook):
        depth = row["path"].count(".")
        name = "  " * depth + row["path"].rpartition(".")[2]
        digests = row.get("digests", ())
        digest = digests[-1][:12] if digests else ""
        lines.append(
            f"{name:<34} {row['ms']:9.1f} ms {row['calls']:5d} calls "
            f"{digest:<12} {row.get('output', '')}".rstrip()
        )
    return "\n".join(lines)


def diverged(
    expected: Mapping[str, list[str]], digests: Mapping[str, list[str]]
) -> list[str]:
    """The paths whose digests differ from `expected`, in `digests`' order,
    then the expected paths that did not run. `digests` is in the order the
    stages first returned, a child before its parent, so the first path is
    the earliest output that changed."""
    changed = [p for p, d in digests.items() if expected.get(p) != d]
    return changed + [p for p in expected if p not in digests]
