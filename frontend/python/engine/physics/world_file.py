"""World files: every storage a cooked Program binds, by its dotted leaf name, with its initial contents.

The engine allocates and binds them without knowing what they mean (batch_physics.h).
"""

from __future__ import annotations

import json
from pathlib import Path

import numpy as np
import vernon_dsl as vd

DTYPES = {
    np.dtype(np.float64): "f64",
    np.dtype(np.float32): "f32",
    np.dtype(np.int32): "i32",
    np.dtype(np.uint32): "u32",
}


def write_storages(
    header: dict,
    storages: dict[str, vd.storage.TensorStorage],
    name: str,
    directory: Path,
) -> Path:
    """Writes the world file `name.world.json`, `header` with `storages` listed, and its data into `directory`,
    returning the JSON's path."""
    directory.mkdir(parents=True, exist_ok=True)
    entries = []
    blob = bytearray()
    for leaf, storage in storages.items():
        array = np.ascontiguousarray(storage.to_numpy())
        entry = {
            "name": leaf,
            "dtype": DTYPES[array.dtype],
            "shape": list(array.shape),
        }
        # All-zero storages, the scratch and the outputs, carry no bytes.
        if array.any():
            blob.extend(bytes(-len(blob) % 16))
            entry["offset"] = len(blob)
            entry["bytes"] = array.nbytes
            blob.extend(array.tobytes())
        entries.append(entry)
    (directory / f"{name}.world.bin").write_bytes(bytes(blob))
    path = directory / f"{name}.world.json"
    path.write_text(
        json.dumps(
            {**header, "storages": entries, "data": f"{name}.world.bin"},
            indent=1,
        )
    )
    return path
