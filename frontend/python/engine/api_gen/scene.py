"""Scene file descriptors: each saved component's fields written and read by
their schema names. Structs are saved as their C value structs, so a struct of
a C++ type is converted with its `toC` and `fromC`, and a file is checked as a
C caller is."""

from __future__ import annotations

from engine.api_gen.model import (
    C_PREFIX,
    MACRO_PREFIX,
    Api,
    Component,
    Enum,
    Field,
    Struct,
    Type,
    upper,
)

NS = "vernon::api"
JSON = "const nlohmann::json &"


def saved(api: Api) -> list[Component]:
    return [c for c in api.components if c.type_name]


def _parts(t: Type) -> list[Type]:
    if t.kind in ("list", "map"):
        return [p for p in (t.key, t.element) if p is not None]
    return [t]


def reachable(api: Api) -> tuple[list[Enum], list[Struct]]:
    """The enums and structs saved components hold, in declaration order."""
    enums: set[str] = set()
    structs: set[str] = set()

    def visit(t: Type) -> None:
        for part in _parts(t):
            if part.kind == "enum":
                enums.add(part.name)
            elif part.kind == "struct" and part.name not in structs:
                structs.add(part.name)
                for member in part.struct.fields:
                    visit(member.type)

    for component in saved(api):
        for member in component.fields:
            visit(member.type)
    return (
        [e for e in api.enums if e.name in enums],
        [s for s in api.structs if s.name in structs],
    )


def _converted(t: Type) -> str | None:
    """The C++ type a C struct's field of `t` is saved as; none when it is
    saved as itself."""
    if t.kind == "vector":
        return t.builtin.cpp
    if t.kind == "handle":
        return t.handle.cpp
    return None


def _member(enum: Enum, name: str) -> str:
    return f"{MACRO_PREFIX}_{upper(enum.name)}_{name.upper()}"


def _enum_codecs(enum: Enum) -> str:
    c = f"{C_PREFIX}{enum.name}"
    cases = "".join(
        f'case {_member(enum, name)}:\nout.string("{name}");\nreturn;\n'
        for name, _ in enum.members
    )
    reads = "".join(
        f'if (name == "{name}") {{\nout = {_member(enum, name)};\n'
        "return Ok(unit);\n}\n"
        for name, _ in enum.members
    )
    expected = ", ".join(f'\\"{name}\\"' for name, _ in enum.members)
    # The C++ enum's members equal the C enum's (vernon_api_thunks.cpp
    # asserts it), and reading the C enum accepts only its members.
    wrapper = ""
    if enum.cpp:
        wrapper = (
            f"void writeValue(SceneWriter &out, {enum.cpp} value) "
            f"{{ writeValue(out, static_cast<{c}>(value)); }}\n\n"
            "Result<Unit, std::string> readValue(SceneReader &in, "
            f"{JSON}value, {enum.cpp} &out) {{\n"
            f"{c} read_value{{}};\n"
            "auto read = readValue(in, value, read_value);\n"
            "if (!read) { return read; }\n"
            f"out = static_cast<{enum.cpp}>(read_value);\n"
            "return Ok(unit);\n}\n\n"
        )
    return wrapper + (
        f"void writeValue(SceneWriter &out, {c} value) {{\n"
        f"switch (value) {{\n{cases}}}\n"
        f'out.fail(utils::format("{{}} is no {enum.name}", '
        "static_cast<i64>(value)));\n}\n\n"
        f"Result<Unit, std::string> readValue(SceneReader &in, {JSON}value, "
        f"{c} &out) {{\n"
        "if (value.is_string()) {\n"
        "const std::string &name = value.get_ref<const std::string &>();\n"
        f"{reads}}}\n"
        f'return Err(in.error("expected one of {expected}"));\n}}\n\n'
    )


def _is_path(t: Type) -> bool:
    return t.builtin is not None and t.builtin.name == "Path"


def _write_field(member: Field) -> str:
    value = f"value.{member.name}"
    if _converted(member.type) is not None:
        value = f"fromC({value})"
    return f'out.field("{member.name}");\nwriteValue(out, {value});\n'


def _read_fields(fields: list[Field], target: str, c_struct: bool) -> str:
    """Reads object `value` into `target`'s fields; a C struct's vectors and
    handles are read as their C++ types and converted."""
    names = ", ".join(f'"{m.name}"' for m in fields)
    out = [
        f"auto fields = in.expectFields(value, {{{names}}});\n",
        "if (!fields) { return fields; }\n",
    ]
    for member in fields:
        converted = _converted(member.type) if c_struct else None
        local = f"field_{member.name}"
        if converted is not None:
            out.append(f"{converted} {local}{{}};\n")
        read = local if converted is not None else f"{target}.{member.name}"
        reader = "readPathField" if _is_path(member.type) else "readField"
        out.append(
            f'if (auto read = {reader}(in, value, "{member.name}", {read}); '
            "!read) { return read; }\n"
        )
        if converted is not None:
            out.append(f"{target}.{member.name} = toC({local});\n")
    return "".join(out)


def _struct_codecs(struct: Struct) -> str:
    c = f"{C_PREFIX}{struct.name}"
    out = [
        f"void writeValue(SceneWriter &out, const {c} &value) {{\n",
        "out.beginObject();\n",
        "".join(_write_field(m) for m in struct.fields),
        "out.end();\n}\n\n",
        f"Result<Unit, std::string> readValue(SceneReader &in, {JSON}value, "
        f"{c} &out) {{\n",
        _read_fields(struct.fields, "out", c_struct=True),
        "return Ok(unit);\n}\n\n",
    ]
    if struct.cpp:
        out.append(
            f"void writeValue(SceneWriter &out, const {struct.cpp} &value) "
            "{ writeValue(out, toC(value)); }\n\n"
            "Result<Unit, std::string> readValue(SceneReader &in, "
            f"{JSON}value, {struct.cpp} &out) {{\n"
            f"{c} fields{{}};\n"
            "auto read = readValue(in, value, fields);\n"
            "if (!read) { return read; }\n"
            "auto converted = fromC(fields);\n"
            "if (!converted) {\n"
            "return Err(in.error(converted.unwrap_err()));\n}\n"
            "out = std::move(converted).unwrap();\n"
            "return Ok(unit);\n}\n\n"
        )
    return "".join(out)


def _declarations(enums: list[Enum], structs: list[Struct]) -> str:
    out = []
    for enum in enums:
        for t in [f"{C_PREFIX}{enum.name}"] + ([enum.cpp] if enum.cpp else []):
            out.append(f"void writeValue(SceneWriter &out, {t} value);\n")
            out.append(
                f"Result<Unit, std::string> readValue(SceneReader &in, "
                f"{JSON}value, {t} &out);\n"
            )
    for struct in structs:
        names = [f"{C_PREFIX}{struct.name}"]
        if struct.cpp:
            names.append(struct.cpp)
        for t in names:
            out.append(
                f"void writeValue(SceneWriter &out, const {t} &value);\n"
            )
            out.append(
                f"Result<Unit, std::string> readValue(SceneReader &in, "
                f"{JSON}value, {t} &out);\n"
            )
    return "".join(out)


def _descriptor(component: Component) -> str:
    cpp = component.cpp
    writes = "".join(
        f'out.field("{m.name}");\n'
        f"{'writePath' if _is_path(m.type) else 'writeValue'}"
        f"(out, row.{m.name});\n"
        for m in component.fields
    )
    return (
        f'SceneComponent{{"{component.type_name}",\n'
        "[](const world::World &world, world::Entity entity) { "
        f"return world.has<{cpp}>(entity); }},\n"
        "[](SceneWriter &out, const world::World &world, "
        "world::Entity entity) {\n"
        f"const {cpp} &row = world.get<{cpp}>(entity)->get();\n"
        f"out.beginObject();\n{writes}out.end();\n}},\n"
        f"[](SceneReader &in, {JSON}value, world::World &world, "
        "world::Entity entity) -> Result<Unit, std::string> {\n"
        f"{cpp} row{{}};\n"
        + _read_fields(component.fields, "row", c_struct=False)
        + "return in.set(world, entity, std::move(row));\n},\n"
        "[](world::World &world, world::Entity entity) { "
        f"return world.remove<{cpp}>(entity); }},\n}},\n"
    )


def emit(api: Api, source: str) -> str:
    enums, structs = reachable(api)
    includes: list[str] = []
    for item in (
        [e.header for e in enums]
        + [s.convert for s in structs]
        + [s.header for s in structs]
        + [c.header for c in saved(api)]
    ):
        if item and item not in includes:
            includes.append(item)
    out = [
        f"// Generated by engine.api_gen from {source}; do not edit.\n",
        '#include "api/api_runtime.h"\n',
        '#include "api/generated/vernon_api.h"\n',
        '#include "api/scene_file.h"\n',
        "".join(f'#include "{h}"\n' for h in includes),
        '#include "utils/format.hpp"\n',
        "\n#include <string>\n#include <utility>\n#include <vector>\n\n",
        f"namespace {NS} {{\n\n",
        _declarations(enums, structs),
        "\n",
        "".join(_enum_codecs(e) for e in enums),
        "".join(_struct_codecs(s) for s in structs),
        "const std::vector<SceneComponent> &sceneComponents() {\n",
        "static const std::vector<SceneComponent> components{\n",
        "".join(_descriptor(c) for c in saved(api)),
        "};\nreturn components;\n}\n\n",
        f"}} // namespace {NS}\n",
    ]
    return "".join(out)
