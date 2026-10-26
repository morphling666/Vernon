"""The vocabulary schema files import, so editors and linters resolve it.

The generator reads schema files with `ast` and never imports them, so
nothing here runs during generation; `schema.py` gives these names their
meaning, and a test keeps both lists equal.
"""


class _Type:
    def __init__(self, name: str):
        self.name = name


i32 = _Type("i32")
u32 = _Type("u32")
i64 = _Type("i64")
u64 = _Type("u64")
f32 = _Type("f32")
f64 = _Type("f64")
Str = _Type("Str")
Path = _Type("Path")
"""A `Str` naming a file, which scene files write relative to themselves."""
Vec3f = _Type("Vec3f")
Vec3d = _Type("Vec3d")
Mat3d = _Type("Mat3d")


class _Container:
    def __init__(self, name: str):
        self.name = name

    def __getitem__(self, item: object) -> _Type:
        return _Type(self.name)


List = _Container("List")
"""`List[T]`: a sequence of fixed-size values."""
Map = _Container("Map")
"""`Map[K, V]`: integer keys, each with a fixed-size value."""

# `bool` is Python's own.
TYPE_NAMES = (
    "bool",
    "i32",
    "u32",
    "i64",
    "u64",
    "f32",
    "f64",
    "Str",
    "Path",
    "Vec3f",
    "Vec3d",
    "Mat3d",
)
# Subscripted, never types themselves.
CONTAINER_NAMES = ("List", "Map")


def api(name: str, *, version: int) -> None:
    """Names the API and its version, once per schema."""


def handle(
    name: str,
    *,
    owned: bool = False,
    within: object = None,
    depends_on: object = None,
    cpp: str = "",
    header: str = "",
) -> _Type:
    """An opaque 64-bit handle."""
    return _Type(name)


def enum(cls=None, *, cpp: str = "", header: str = ""):
    """A u32 enum whose members are class attributes set to integers; that
    of C++ enum `cpp` when given, whose members are the names in PascalCase
    with the same values."""
    return cls if cls is not None else (lambda inner: inner)


def struct(cls=None, *, cpp: str = "", header: str = "", convert: str = ""):
    """A value struct of fixed-size fields."""
    return cls if cls is not None else (lambda inner: inner)


def component(
    type_name: str = "",
    *,
    cpp: str,
    header: str,
    derived: bool = False,
):
    """A component of a C++ type, its fields bound and saved by name."""
    return lambda cls: cls


def function(*, effects: str):
    """A C function implemented by `vernon::api::impl`."""
    return lambda fn: fn
