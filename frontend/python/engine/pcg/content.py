"""Content fingerprints: stable digests of values by what they contain.

A fingerprint is equal across processes and machines for equal content, so it
can key memos on disk. Unlike `keys.stable_hash64` it covers float arrays and
structured values; it is for cache keys, not for seeds.
"""

from __future__ import annotations

import dataclasses
import enum
import hashlib
import struct
from collections.abc import Mapping
from pathlib import PurePath

import numpy as np

from engine.pcg.grid import CellKey


def fingerprint(*values: object, digest_size: int = 16) -> str:
    """Hex digest of `values`. Types not listed in `_feed` must define
    `__fingerprint__()`, returning a fingerprintable value."""
    digest = hashlib.blake2b(digest_size=digest_size)
    for value in values:
        _feed(value, digest)
    return digest.hexdigest()


def _feed(value: object, out) -> None:
    # Every value is type-tagged and length-delimited, so ("ab", "c") and
    # ("a", "bc") differ, and so do 1, 1.0 and True.
    if value is None:
        out.update(b"n")
    elif isinstance(value, bool):
        out.update(b"b\x01" if value else b"b\x00")
    elif isinstance(value, enum.Enum):
        _feed_text(b"e", type(value).__qualname__, out)
        _feed(value.value, out)
    elif isinstance(value, (int, np.integer)):
        out.update(b"i" + int(value).to_bytes(16, "little", signed=True))
    elif isinstance(value, (float, np.floating)):
        out.update(b"f" + struct.pack("<d", float(value)))
    elif isinstance(value, str):
        _feed_text(b"s", value, out)
    elif isinstance(value, bytes):
        out.update(b"y" + struct.pack("<Q", len(value)) + value)
    elif isinstance(value, PurePath):
        _feed_text(b"p", value.as_posix(), out)
    elif isinstance(value, CellKey):
        out.update(b"c")
        for part in (value.space, value.lod, value.u, value.v):
            _feed(part, out)
    elif isinstance(value, np.ndarray):
        _feed_array(value, out)
    elif hasattr(value, "__fingerprint__"):
        _feed_text(b"o", type(value).__qualname__, out)
        _feed(value.__fingerprint__(), out)
    elif dataclasses.is_dataclass(value) and not isinstance(value, type):
        fields = dataclasses.fields(value)
        _feed_text(b"d", type(value).__qualname__, out)
        out.update(struct.pack("<Q", len(fields)))
        for f in fields:
            _feed_text(b"k", f.name, out)
            _feed(getattr(value, f.name), out)
    elif isinstance(value, (tuple, list)):
        out.update(b"t" + struct.pack("<Q", len(value)))
        for item in value:
            _feed(item, out)
    elif isinstance(value, Mapping):
        # By content, not insertion order: equal mappings key equally.
        items = sorted((fingerprint(k), v) for k, v in value.items())
        out.update(b"m" + struct.pack("<Q", len(items)))
        for key, item in items:
            _feed_text(b"k", key, out)
            _feed(item, out)
    elif isinstance(value, (set, frozenset)):
        items = sorted(fingerprint(item) for item in value)
        out.update(b"u" + struct.pack("<Q", len(items)))
        for item in items:
            _feed_text(b"k", item, out)
    else:
        raise TypeError(
            f"cannot fingerprint {type(value).__qualname__}: give it "
            "__fingerprint__()"
        )


def _feed_text(tag: bytes, text: str, out) -> None:
    data = text.encode("utf-8")
    out.update(tag + struct.pack("<Q", len(data)) + data)


def _feed_array(array: np.ndarray, out) -> None:
    if array.dtype.hasobject:
        out.update(b"O" + struct.pack("<Q", array.ndim))
        out.update(struct.pack(f"<{array.ndim}Q", *array.shape))
        for item in array.reshape(-1):
            _feed(item, out)
        return
    data = np.ascontiguousarray(array)
    if data.dtype.byteorder == ">":
        data = data.astype(data.dtype.newbyteorder("<"))
    _feed_text(b"a", data.dtype.str, out)
    out.update(struct.pack("<Q", data.ndim))
    out.update(struct.pack(f"<{data.ndim}Q", *data.shape))
    out.update(data.tobytes())
