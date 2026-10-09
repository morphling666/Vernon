"""Raw-tag queries in OSM vocabulary (C1: tags in, meaning at read time)."""

from __future__ import annotations

from collections.abc import Iterable, Mapping
from dataclasses import dataclass
from fnmatch import fnmatchcase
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


@dataclass(frozen=True)
class TagQuery:
    """OR over keys; each key matches any value (`*`) or glob patterns.

    `{"amenity": ["school", "kindergarten"], "healthcare": "*"}` matches a
    feature tagged `amenity=school` or carrying any `healthcare` value.
    Patterns use shell globs, e.g. `"*_link"`.
    """

    terms: Mapping[str, tuple[str, ...]]

    def __post_init__(self) -> None:
        object.__setattr__(
            self, "terms", MappingProxyType(dict(sorted(self.terms.items())))
        )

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
        for key, patterns in self.terms.items():
            value = tags.get(key)
            if value is None:
                continue
            for pattern in patterns:
                if pattern == ANY or fnmatchcase(value, pattern):
                    return True
        return False

    def to_json(self) -> dict[str, list[str]]:
        return {k: list(v) for k, v in self.terms.items()}


def is_poi(tags: Mapping[str, str]) -> bool:
    return any(key in tags for key in POI_PRIMARY_KEYS)
