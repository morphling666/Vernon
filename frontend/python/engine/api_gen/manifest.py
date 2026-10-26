"""The JSON manifest: every declaration, layout, symbol and effect.

Host extern declarations and the interpreter's symbol registry are made
from it, and its hash identifies the schema.
"""

from __future__ import annotations

import hashlib
import json

from engine.api_gen.c_header import all_structs
from engine.api_gen.model import Api, Field, Type


def _type(t: Type) -> str:
    return t.name


def _field(member: Field) -> dict:
    return {
        "name": member.name,
        "type": _type(member.type),
        "offset": member.offset if member.type.fixed else None,
        "doc": member.doc,
    }


def _container(t: Type) -> dict:
    """A span type; a map's also lays out its entry struct."""
    described = {"name": t.name, "c": t.c, "item": t.item_c}
    if t.kind == "map":
        entry = t.entry
        described["entry"] = {
            "size": entry.size,
            "align": entry.align,
            "fields": [_field(f) for f in entry.fields],
        }
    return described


def describe(api: Api) -> dict:
    return {
        "api": api.name,
        "version": api.version,
        "handles": [
            {
                "name": h.name,
                "owned": h.owned,
                "within": h.within.name if h.within else None,
                "depends_on": h.depends_on.name if h.depends_on else None,
                "doc": h.doc,
            }
            for h in api.handles
        ],
        "enums": [
            {
                "name": e.name,
                "underlying": "u32",
                "members": [{"name": n, "value": v} for n, v in e.members],
                "doc": e.doc,
            }
            for e in api.enums
        ],
        "structs": [
            {
                "name": s.name,
                "size": s.size,
                "align": s.align,
                "fields": [_field(f) for f in s.fields],
                "doc": s.doc,
            }
            for s in all_structs(api)
        ],
        "containers": [_container(t) for t in api.containers],
        "components": [
            {
                "name": c.name,
                "type_name": c.type_name or None,
                "derived": c.derived,
                "fields": [_field(f) for f in c.fields],
                "doc": c.doc,
            }
            for c in api.components
        ],
        "functions": [
            {
                "name": f.name,
                "symbol": api.symbol(f),
                "params": [
                    {"name": p.name, "type": _type(p.type)} for p in f.params
                ],
                "result": _type(f.result) if f.result else None,
                "effects": f.effects,
                "doc": f.doc,
            }
            for f in api.all_functions
        ],
    }


def _dump(value: dict) -> str:
    return json.dumps(value, indent=2, sort_keys=True) + "\n"


def schema_hash(api: Api) -> str:
    return hashlib.sha256(_dump(describe(api)).encode()).hexdigest()


def emit(api: Api) -> str:
    return _dump({**describe(api), "schema_hash": schema_hash(api)})
