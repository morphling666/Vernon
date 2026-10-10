"""Raw-tag queries in OSM vocabulary (C1: tags in, meaning at read time)."""

from __future__ import annotations

import re
from collections.abc import Iterable, Mapping
from dataclasses import dataclass
from fnmatch import translate
from types import MappingProxyType

# Keys whose presence makes an OSM object a point of interest. Shared by the
# importer (engine.location) and the context layer.
POI_PRIMARY_KEYS = (
    "amenity",
    "shop",
    "healthcare",
    "tourism",
    "historic",
    "leisure",
    "office",
    "craft",
)

ANY = "*"


def _is_glob(pattern: str) -> bool:
    return any(c in pattern for c in "*?[")


@dataclass(frozen=True)
class TagQuery:
    """OR over keys; each key matches any value (`*`) or glob patterns.

    `{"amenity": ["school", "kindergarten"], "healthcare": "*"}` matches a
    feature tagged `amenity=school` or carrying any `healthcare` value.
    Patterns use shell globs, e.g. `"*_link"`.
    """

    terms: Mapping[str, tuple[str, ...]]

    def __post_init__(self) -> None:
        # Compiled matchers are a cache, deliberately not a dataclass field:
        # specs are hashed field by field.
        object.__setattr__(
            self, "terms", MappingProxyType(dict(sorted(self.terms.items())))
        )
        matchers = []
        for key, patterns in self.terms.items():
            exact = frozenset(p for p in patterns if not _is_glob(p))
            globs = [p for p in patterns if _is_glob(p)]
            regex = (
                re.compile("|".join(f"(?:{translate(p)})" for p in globs))
                if globs and ANY not in globs
                else None
            )
            matchers.append((key, ANY in globs, exact, regex))
        object.__setattr__(self, "_matchers", tuple(matchers))

    @classmethod
    def of(cls, spec: Mapping[str, str | Iterable[str]]) -> TagQuery:
        terms = {}
        for key, values in spec.items():
            if isinstance(values, str):
                values = (values,)
            values = tuple(str(v) for v in values)
            if not values:
                raise ValueError(f"tag query key {key!r} has no values")
            terms[str(key)] = values
        return cls(terms)

    def matches(self, tags: Mapping[str, str]) -> bool:
        for key, any_value, exact, regex in self._matchers:
            value = tags.get(key)
            if value is None:
                continue
            if any_value or value in exact:
                return True
            if regex is not None and regex.match(value):
                return True
        return False

    def to_json(self) -> dict[str, list[str]]:
        return {k: list(v) for k, v in self.terms.items()}


def is_poi(tags: Mapping[str, str]) -> bool:
    return any(key in tags for key in POI_PRIMARY_KEYS)
