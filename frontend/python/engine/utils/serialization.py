from __future__ import annotations

import dataclasses
import struct
from dataclasses import fields, is_dataclass
from typing import Any, ClassVar, get_args, get_origin


class U8(int):
    pass


class U16(int):
    pass


class U32(int):
    pass


class U64(int):
    pass


class I8(int):
    pass


class I16(int):
    pass


class I32(int):
    pass


class I64(int):
    pass


class F32(float):
    pass


class F64(float):
    pass


_TYPE_FORMATS: dict[type, str] = {
    U8: "<B",
    U16: "<H",
    U32: "<I",
    U64: "<Q",
    I8: "<b",
    I16: "<h",
    I32: "<i",
    I64: "<q",
    int: "<i",
    F32: "<f",
    F64: "<d",
    float: "<f",
}


class Serialization:
    _registry: ClassVar[dict[str, type]] = {}

    @classmethod
    def register(cls, archetype: str):
        if not archetype:
            raise ValueError("archetype must be non-empty")

        def decorator(payload_cls: type) -> type:
            if not is_dataclass(payload_cls):
                payload_cls = dataclasses.dataclass(payload_cls)
            existing = cls._registry.get(archetype)
            if existing is not None and existing is not payload_cls:
                raise ValueError(f"archetype already registered: {archetype}")
            cls._registry[archetype] = payload_cls
            return payload_cls

        return decorator

    @classmethod
    def schema(cls, archetype: str) -> type:
        return cls._registry[archetype]

    @classmethod
    def serialize(cls, payload: Any) -> bytes:
        if not is_dataclass(payload):
            raise TypeError("payload must be a dataclass instance")
        out = bytearray()
        for field in fields(payload):
            _write_value(out, getattr(payload, field.name), field.type)
        return bytes(out)

    @classmethod
    def deserialize(cls, archetype: str, data: bytes) -> Any:
        payload_cls = cls.schema(archetype)
        reader = _Reader(data)
        values = {
            field.name: reader.read_value(field.type)
            for field in fields(payload_cls)
        }
        reader.require_end()
        return payload_cls(**values)


def _write_value(out: bytearray, value: Any, annotation: Any) -> None:
    if annotation is str:
        raw = value.encode("utf-8")
        out.extend(struct.pack("<i", len(raw)))
        out.extend(raw)
        return
    if annotation is bytes:
        out.extend(struct.pack("<i", len(value)))
        out.extend(value)
        return
    if annotation in _TYPE_FORMATS:
        out.extend(struct.pack(_TYPE_FORMATS[annotation], value))
        return
    if get_origin(annotation) is list:
        (elem_type,) = get_args(annotation)
        out.extend(struct.pack("<i", len(value)))
        for elem in value:
            _write_value(out, elem, elem_type)
        return
    if is_dataclass(value):
        for field in fields(value):
            _write_value(out, getattr(value, field.name), field.type)
        return
    raise TypeError(f"unsupported serialization type: {annotation!r}")


class _Reader:
    def __init__(self, data: bytes):
        self._data = data
        self._pos = 0

    def read_value(self, annotation: Any) -> Any:
        if annotation is str:
            size = self._read_struct("<i")
            if size < 0:
                raise ValueError("string size cannot be negative")
            return self._read(size).decode("utf-8")
        if annotation is bytes:
            size = self._read_struct("<i")
            if size < 0:
                raise ValueError("bytes size cannot be negative")
            return self._read(size)
        if annotation in _TYPE_FORMATS:
            return self._read_struct(_TYPE_FORMATS[annotation])
        if get_origin(annotation) is list:
            (elem_type,) = get_args(annotation)
            size = self._read_struct("<i")
            if size < 0:
                raise ValueError("list size cannot be negative")
            return [self.read_value(elem_type) for _ in range(size)]
        if is_dataclass(annotation):
            values = {
                field.name: self.read_value(field.type)
                for field in fields(annotation)
            }
            return annotation(**values)
        raise TypeError(f"unsupported serialization type: {annotation!r}")

    def require_end(self) -> None:
        if self._pos != len(self._data):
            raise ValueError("trailing bytes after payload")

    def _read(self, size: int) -> bytes:
        end = self._pos + size
        if end > len(self._data):
            raise ValueError("payload is truncated")
        out = self._data[self._pos : end]
        self._pos = end
        return out

    def _read_struct(self, fmt: str) -> Any:
        size = struct.calcsize(fmt)
        return struct.unpack(fmt, self._read(size))[0]
