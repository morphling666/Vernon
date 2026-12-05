"""Stable hashing and counter-based randomness.

Everything here must produce identical results across processes, machines and
numpy versions. That rules out Python `hash()` (salted per process) and
`np.random.Generator` (stream stability is not guaranteed across releases).
"""

from __future__ import annotations

import hashlib
import struct
from collections.abc import Iterable

import numpy as np

from engine.pcg.grid import CellKey, as_canonical

_U64 = np.uint64
_SPLITMIX_GAMMA = _U64(0x9E3779B97F4A7C15)
_SPLITMIX_M1 = _U64(0xBF58476D1CE4E5B9)
_SPLITMIX_M2 = _U64(0x94D049BB133111EB)
_SCORE_SCALE = 1_000_000.0


def _encode(field: object, out: bytearray) -> None:
    # Every field is type-tagged and length-delimited, so ("ab", "c") and
    # ("a", "bc") hash differently.
    if isinstance(field, bool):
        out += b"b" + (b"\x01" if field else b"\x00")
    elif isinstance(field, (int, np.integer)):
        out += b"i" + int(field).to_bytes(16, "little", signed=True)
    elif isinstance(field, str):
        data = field.encode("utf-8")
        out += b"s" + struct.pack("<Q", len(data)) + data
    elif isinstance(field, bytes):
        out += b"y" + struct.pack("<Q", len(field)) + field
    elif isinstance(field, float):
        out += b"f" + struct.pack("<d", field)
    elif isinstance(field, CellKey):
        out += b"c"
        for value in (field.space, field.lod, field.u, field.v):
            _encode(value, out)
    elif isinstance(field, np.ndarray):
        if not np.issubdtype(field.dtype, np.integer):
            raise TypeError("only integer arrays are hashable")
        array = np.ascontiguousarray(field, dtype="<i8")
        out += b"a" + struct.pack("<Q", array.ndim)
        out += struct.pack(f"<{array.ndim}Q", *array.shape)
        out += array.tobytes()
    elif isinstance(field, (tuple, list)):
        out += b"t" + struct.pack("<Q", len(field))
        for item in field:
            _encode(item, out)
    else:
        raise TypeError(f"unhashable field type: {type(field).__name__}")


def stable_hash64(*fields: object) -> int:
    """64-bit blake2b digest over a canonical encoding of `fields`."""
    buffer = bytearray()
    for field in fields:
        _encode(field, buffer)
    digest = hashlib.blake2b(bytes(buffer), digest_size=8).digest()
    return int.from_bytes(digest, "little")


def stable_hash_hex(*fields: object, digest_size: int = 16) -> str:
    buffer = bytearray()
    for field in fields:
        _encode(field, buffer)
    return hashlib.blake2b(bytes(buffer), digest_size=digest_size).hexdigest()


def splitmix64(x: np.ndarray) -> np.ndarray:
    """Vectorized splitmix64 finalizer over uint64 values."""
    z = np.asarray(x, dtype=_U64)
    with np.errstate(over="ignore"):
        z = z + _SPLITMIX_GAMMA
        z = (z ^ (z >> _U64(30))) * _SPLITMIX_M1
        z = (z ^ (z >> _U64(27))) * _SPLITMIX_M2
    return z ^ (z >> _U64(31))


def rng_u64(
    seed: int, counters: np.ndarray | Iterable[int] | int
) -> np.ndarray:
    """Counter-based random words: element k depends only on (seed, k)."""
    counters = np.asarray(counters, dtype=_U64)
    seed_word = splitmix64(np.asarray(seed & 0xFFFFFFFFFFFFFFFF, dtype=_U64))
    return splitmix64(counters ^ seed_word)


def uniform(
    seed: int, counters: np.ndarray | Iterable[int] | int
) -> np.ndarray:
    """Uniform floats in [0, 1) with 53 random bits each."""
    words = rng_u64(seed, counters)
    return (words >> _U64(11)).astype(np.float64) * (1.0 / (1 << 53))


def uniform_n(seed: int, n: int) -> np.ndarray:
    return uniform(seed, np.arange(n, dtype=np.uint64))


def hash_rows(seed: int, rows: np.ndarray) -> np.ndarray:
    """One uint64 per row of an integer matrix, seeded; order-independent."""
    rows = np.asarray(rows)
    if rows.ndim != 2 or not np.issubdtype(rows.dtype, np.integer):
        raise ValueError("hash_rows expects an (N, k) integer matrix")
    h = np.full(rows.shape[0], seed & 0xFFFFFFFFFFFFFFFF, dtype=_U64)
    for column in rows.T:
        h = splitmix64(h ^ column.astype(np.int64).view(_U64))
    return h


def point_keys(seed: int, q: np.ndarray) -> np.ndarray:
    return hash_rows(seed, as_canonical(q))


def quantize_score(score: np.ndarray) -> np.ndarray:
    """Scores compared as int64 micro-units so ulp noise cannot reorder ties."""
    score = np.asarray(score, dtype=np.float64)
    if not np.all(np.isfinite(score)):
        raise ValueError("scores must be finite")
    return np.rint(score * _SCORE_SCALE).astype(np.int64)
