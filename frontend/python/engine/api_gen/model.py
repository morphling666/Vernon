"""The parsed schema, its built-in types, and the C functions it declares."""

from __future__ import annotations

import re
from dataclasses import dataclass, field

EFFECTS = ("pure", "read", "write", "io")
# C type names are `VernonEngine<Name>`, C constants `VERNON_ENGINE_<NAME>` and
# C functions `vernon_engine_v<version>_<name>`: VernonDSL's C API owns the
# bare `Vernon` prefix, and the engine includes it.
C_PREFIX = "VernonEngine"
MACRO_PREFIX = "VERNON_ENGINE"
# The C names of result out-parameters, which no parameter may take.
RESULT_NAMES = ("buffer", "capacity", "size", "out")


@dataclass(frozen=True)
class Builtin:
    name: str
    kind: str
    c: str
    cpp: str
    size: int
    align: int
    python: str


BUILTINS = {
    b.name: b
    for b in (
        Builtin("bool", "scalar", "bool", "bool", 1, 1, "bool"),
        Builtin("i32", "scalar", "int32_t", "vernon::i32", 4, 4, "int"),
        Builtin("u32", "scalar", "uint32_t", "vernon::u32", 4, 4, "int"),
        Builtin("i64", "scalar", "int64_t", "vernon::i64", 8, 8, "int"),
        Builtin("u64", "scalar", "uint64_t", "vernon::u64", 8, 8, "int"),
        Builtin("f32", "scalar", "float", "vernon::f32", 4, 4, "float"),
        Builtin("f64", "scalar", "double", "vernon::f64", 8, 8, "float"),
        Builtin("Str", "str", C_PREFIX + "Str", "std::string", 16, 8, "str"),
        # A Str everywhere but in scene files, which write it relative to
        # their directory and resolve it against it on reading.
        Builtin("Path", "str", C_PREFIX + "Str", "std::string", 16, 8, "str"),
        Builtin(
            "Vec3f",
            "vector",
            C_PREFIX + "Vec3f",
            "Eigen::Vector3f",
            12,
            4,
            "Vec3",
        ),
        Builtin(
            "Vec3d",
            "vector",
            C_PREFIX + "Vec3d",
            "Eigen::Vector3d",
            24,
            8,
            "Vec3",
        ),
        Builtin(
            "Mat3d",
            "vector",
            C_PREFIX + "Mat3d",
            "Eigen::Matrix3d",
            72,
            8,
            "Mat3",
        ),
    )
}

HANDLE_SIZE = 8
ENUM_SIZE = 4


@dataclass
class Handle:
    name: str
    owned: bool
    within: Handle | None
    depends_on: Handle | None
    cpp: str
    header: str
    doc: str


@dataclass
class Enum:
    name: str
    members: list[tuple[str, int]]
    doc: str
    cpp: str = ""
    header: str = ""

    def cpp_member(self, name: str) -> str:
        return f"{self.cpp}::" + "".join(
            p.capitalize() for p in name.split("_")
        )


@dataclass
class Field:
    name: str
    type: Type
    doc: str
    offset: int = 0


@dataclass
class Struct:
    name: str
    fields: list[Field]
    cpp: str
    header: str
    convert: str
    doc: str
    size: int = 0
    align: int = 1


@dataclass
class Component:
    name: str
    type_name: str
    cpp: str
    header: str
    derived: bool
    fields: list[Field]
    doc: str

    @property
    def fixed_fields(self) -> list[Field]:
        return [f for f in self.fields if f.type.fixed]

    @property
    def variable_fields(self) -> list[Field]:
        return [f for f in self.fields if not f.type.fixed]

    @property
    def value(self) -> Struct | None:
        """The C struct of the fixed-size fields; none without any."""
        if not self.fixed_fields:
            return None
        return layout(
            Struct(self.name, self.fixed_fields, "", "", "", self.doc)
        )


@dataclass(frozen=True)
class Type:
    """A builtin, a handle, enum or struct declared earlier, or a `List` of
    `element`s or `Map` from `key`s to `element`s."""

    name: str
    builtin: Builtin | None = None
    handle: Handle | None = field(default=None, compare=False)
    enum: Enum | None = field(default=None, compare=False)
    struct: Struct | None = field(default=None, compare=False)
    element: Type | None = field(default=None, compare=False)
    key: Type | None = field(default=None, compare=False)

    @property
    def kind(self) -> str:
        if self.element is not None:
            return "list" if self.key is None else "map"
        if self.builtin is not None:
            return self.builtin.kind
        if self.handle is not None:
            return "handle"
        if self.enum is not None:
            return "enum"
        return "struct"

    @property
    def c(self) -> str:
        if self.kind == "list":
            return f"{C_PREFIX}Span_{self.element.name}"
        if self.kind == "map":
            return f"{C_PREFIX}Span_{self.entry.name}"
        if self.builtin is not None:
            return self.builtin.c
        return C_PREFIX + self.name

    @property
    def entry(self) -> Struct:
        """The C struct of one of a map's entries."""
        return layout(
            Struct(
                f"Entry_{self.key.name}_{self.element.name}",
                [
                    Field("key", self.key, ""),
                    Field("value", self.element, ""),
                ],
                "",
                "",
                "",
                "A key and its value.",
            )
        )

    @property
    def item_c(self) -> str:
        """The C type of a list's elements or a map's entries."""
        if self.kind == "map":
            return C_PREFIX + self.entry.name
        return self.element.c

    @property
    def fixed(self) -> bool:
        return self.kind not in ("str", "list", "map")

    @property
    def by_pointer(self) -> bool:
        """Whether C passes an input of this type by `const` pointer."""
        return self.kind in ("vector", "struct")

    @property
    def size(self) -> int:
        if self.builtin is not None:
            return self.builtin.size
        if self.handle is not None:
            return HANDLE_SIZE
        if self.enum is not None:
            return ENUM_SIZE
        return self.struct.size

    @property
    def align(self) -> int:
        if self.builtin is not None:
            return self.builtin.align
        if self.handle is not None:
            return HANDLE_SIZE
        if self.enum is not None:
            return ENUM_SIZE
        return self.struct.align


@dataclass
class Param:
    name: str
    type: Type


@dataclass
class Function:
    """A C function. `kind` is `impl` for schema functions, which call
    `vernon::api::impl`, and names the generated body otherwise: `destroy`
    for an owned handle, `get`, `set`, `has` and `remove` for a component's
    fixed fields, and `get_field` and `set_field` for one variable field.
    """

    name: str
    params: list[Param]
    result: Type | None
    effects: str
    doc: str
    kind: str = "impl"
    handle: Handle | None = None
    component: Component | None = None
    field: Field | None = None


@dataclass
class Api:
    name: str
    version: int
    handles: list[Handle]
    enums: list[Enum]
    structs: list[Struct]
    components: list[Component]
    functions: list[Function]
    doc: str = ""

    def symbol(self, function: Function) -> str:
        return f"{MACRO_PREFIX.lower()}_v{self.version}_{function.name}"

    @property
    def owned_handles(self) -> list[Handle]:
        return [h for h in self.handles if h.owned]

    @property
    def containers(self) -> list[Type]:
        """Each distinct list and map type, in order of first use."""
        found: dict[str, Type] = {}
        for function in self.all_functions:
            for t in [p.type for p in function.params] + [function.result]:
                if t is not None and t.kind in ("list", "map"):
                    found.setdefault(t.name, t)
        return list(found.values())

    @property
    def all_functions(self) -> list[Function]:
        """`last_error`, the schema functions, each owned handle's destroy,
        then each component's accessors, in declaration order."""
        generated: list[Function] = [
            Function(
                "last_error",
                [],
                Type("Str", builtin=BUILTINS["Str"]),
                "read",
                "The message of the calling thread's last failed call.",
                kind="last_error",
            )
        ]
        for owned in self.owned_handles:
            generated.append(
                Function(
                    f"{snake(owned.name)}_destroy",
                    [Param(snake(owned.name), handle_type(owned))],
                    None,
                    "io",
                    f"Destroys the {owned.name}"
                    + "".join(
                        f" and first every {d.name} of it"
                        for d in self.dependents(owned)
                    )
                    + "; a destroyed handle is an error.",
                    kind="destroy",
                    handle=owned,
                )
            )
        for component in self.components:
            generated.extend(self._accessors(component))
        return generated[:1] + self.functions + generated[1:]

    def dependents(self, owned: Handle) -> list[Handle]:
        return [h for h in self.handles if h.depends_on is owned]

    def entity_handle(self) -> Handle:
        """The handle components are keyed by, within the world handle."""
        return next(h for h in self.handles if h.within is not None)

    def _accessors(self, component: Component) -> list[Function]:
        stem = snake(component.name)
        entity = self.entity_handle()
        keys = [
            Param(snake(entity.within.name), handle_type(entity.within)),
            Param(snake(entity.name), handle_type(entity)),
        ]
        value = component.value
        functions = []
        if value is not None:
            value_type = Type(component.name, struct=value)
            functions.append(
                Function(
                    f"{stem}_get",
                    keys,
                    value_type,
                    "read",
                    f"The entity's {component.name}.",
                    kind="get",
                    component=component,
                )
            )
            if not component.derived:
                functions.append(
                    Function(
                        f"{stem}_set",
                        [*keys, Param("value", value_type)],
                        None,
                        "write",
                        f"Sets the entity's {component.name}, adding it "
                        "with defaults for any other field.",
                        kind="set",
                        component=component,
                    )
                )
        for variable in component.variable_fields:
            functions.append(
                Function(
                    f"{stem}_get_{variable.name}",
                    keys,
                    variable.type,
                    "read",
                    f"The {variable.name} of the entity's {component.name}.",
                    kind="get_field",
                    component=component,
                    field=variable,
                )
            )
            if not component.derived:
                functions.append(
                    Function(
                        f"{stem}_set_{variable.name}",
                        [*keys, Param(variable.name, variable.type)],
                        None,
                        "write",
                        f"Sets the {variable.name} of the entity's "
                        f"{component.name}, adding it with defaults for any "
                        "other field.",
                        kind="set_field",
                        component=component,
                        field=variable,
                    )
                )
        functions.append(
            Function(
                f"{stem}_has",
                keys,
                Type("bool", builtin=BUILTINS["bool"]),
                "read",
                f"Whether the entity has a {component.name}.",
                kind="has",
                component=component,
            )
        )
        if not component.derived:
            functions.append(
                Function(
                    f"{stem}_remove",
                    keys,
                    None,
                    "write",
                    f"Removes the entity's {component.name} if it has one.",
                    kind="remove",
                    component=component,
                )
            )
        return functions


def handle_type(handle: Handle) -> Type:
    return Type(handle.name, handle=handle)


def layout(struct: Struct) -> Struct:
    """Natural alignment, as every supported C ABI lays these fields out."""
    offset = 0
    align = 1
    for member in struct.fields:
        offset = _round_up(offset, member.type.align)
        member.offset = offset
        offset += member.type.size
        align = max(align, member.type.align)
    struct.size = _round_up(offset, align)
    struct.align = align
    return struct


def _round_up(value: int, align: int) -> int:
    return (value + align - 1) // align * align


def snake(name: str) -> str:
    return re.sub(r"(?<!^)(?=[A-Z])", "_", name).lower()


def camel(name: str) -> str:
    head, *rest = name.split("_")
    return head + "".join(part.capitalize() for part in rest)


def upper(name: str) -> str:
    return snake(name).upper()
