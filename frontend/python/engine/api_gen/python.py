"""The Python side: the nanobind binding of the C functions, the `engine.api`
module re-exporting it, and its type stubs."""

from __future__ import annotations

import json
import textwrap

from engine.api_gen.c_header import all_structs
from engine.api_gen.model import (
    C_PREFIX,
    MACRO_PREFIX,
    Api,
    Function,
    Struct,
    Type,
    upper,
)

NS = "vernon::api::python"
# pyproject's ruff line-length.
LINE_LENGTH = 80


def _literal(text: str) -> str:
    return json.dumps(text)


def _owned_name(t: Type) -> str:
    return f"{NS}::{t.handle.name}"


def _element(t: Type) -> str:
    """The binding's type of a container's keys or elements."""
    kind = t.kind
    if kind == "scalar":
        return t.builtin.cpp
    if kind == "vector":
        return f"{NS}::{t.builtin.python}"
    return t.c


def _container(t: Type) -> str:
    if t.kind == "list":
        return f"std::vector<{_element(t.element)}>"
    return f"std::map<{_element(t.key)}, {_element(t.element)}>"


def _to_c(t: Type, value: str) -> str:
    """The C value of the binding's key or element `value`."""
    return f"{NS}::to{t.name}({value})" if t.kind == "vector" else value


def _to_python(t: Type, value: str) -> str:
    """The binding's value of the C key or element `value`."""
    return f"{NS}::toPython({value})" if t.kind == "vector" else value


def _param(t: Type) -> str:
    """How the binding takes a Python argument."""
    kind = t.kind
    if kind in ("list", "map"):
        return f"const {_container(t)} &"
    if kind == "scalar":
        return t.builtin.cpp
    if kind == "str":
        return "std::string_view"
    if kind == "vector":
        return f"const {NS}::{t.builtin.python} &"
    if kind == "handle" and t.handle.owned:
        return f"const {_owned_name(t)} &"
    if kind in ("handle", "enum"):
        return t.c
    return f"const {t.c} &"


def _argument(body: list[str], name: str, t: Type) -> str:
    """The C argument for Python argument `name`."""
    kind = t.kind
    if kind == "list":
        element = _element(t.element)
        convert = _to_c(t.element, "value")
        body.append(
            f"const auto {name}_items = {NS}::toItems<{t.item_c}>({name}, "
            f"[](const {element} &value) {{ return {convert}; }});"
        )
        return f"{t.c}{{{name}_items.get(), {name}.size()}}"
    if kind == "map":
        entry = f"std::pair<const {_element(t.key)}, {_element(t.element)}>"
        convert = _to_c(t.element, "entry.second")
        body.append(
            f"const auto {name}_items = {NS}::toItems<{t.item_c}>({name}, "
            f"[](const {entry} &entry) {{ return {t.item_c}{{entry.first, "
            f"{convert}}}; }});"
        )
        return f"{t.c}{{{name}_items.get(), {name}.size()}}"
    if kind == "str":
        return f"{NS}::toC({name})"
    if kind == "vector":
        body.append(f"const {t.c} {name}_c = {NS}::to{t.name}({name});")
        return f"&{name}_c"
    if kind == "handle" and t.handle.owned:
        return f"{name}.handle()"
    if kind == "struct":
        return f"&{name}"
    return name


def _bound_functions(api: Api) -> list[Function]:
    """The C functions Python calls. A failure raises with the last error
    itself, and an owned handle is destroyed when its object is freed: an
    explicit destroy would leave the objects keeping it alive with a dead
    handle."""
    return [
        f for f in api.all_functions if f.kind not in ("last_error", "destroy")
    ]


def _function(api: Api, function: Function) -> str:
    params = ", ".join(f"{_param(p.type)} {p.name}" for p in function.params)
    body: list[str] = []
    args = [_argument(body, p.name, p.type) for p in function.params]
    symbol = api.symbol(function)
    t = function.result
    policies = []
    if t is None:
        body.append(f"{NS}::check({symbol}({', '.join(args)}));")
    elif t.kind == "str":
        lambda_args = "char *buffer, uint64_t capacity, uint64_t *size"
        call_args = ", ".join([*args, "buffer", "capacity", "size"])
        body.append(
            f"return {NS}::readStr([&]({lambda_args}) {{ "
            f"return {symbol}({call_args}); }});"
        )
    elif t.kind in ("list", "map"):
        lambda_args = f"{t.item_c} *buffer, uint64_t capacity, uint64_t *size"
        call_args = ", ".join([*args, "buffer", "capacity", "size"])
        body.append(
            f"auto items = {NS}::readList<{t.item_c}>([&]({lambda_args}) {{ "
            f"return {symbol}({call_args}); }});"
        )
        if t.kind == "map":
            body.append(f"{_container(t)} values;")
            body.append(
                "for (const auto &item : items) { values.emplace(item.key, "
                f"{_to_python(t.element, 'item.value')}); }}"
            )
            body.append("return values;")
        elif t.element.kind == "vector":
            body.append(f"{_container(t)} values;")
            body.append("values.reserve(items.size());")
            body.append(
                "for (const auto &item : items) { values.push_back("
                f"{_to_python(t.element, 'item')}); }}"
            )
            body.append("return values;")
        else:
            body.append("return items;")
    else:
        body.append(f"{t.c} out{{}};")
        body.append(f"{NS}::check({symbol}({', '.join([*args, '&out'])}));")
        if t.kind == "vector":
            body.append(f"return {NS}::toPython(out);")
        elif t.kind == "handle" and t.handle.owned:
            body.append(f"return {_owned_name(t)}(out);")
            # The made handle keeps every owned handle it was made from alive.
            for index, p in enumerate(function.params):
                if p.type.kind == "handle" and p.type.handle.owned:
                    policies.append(f"nb::keep_alive<0, {index + 1}>()")
        else:
            body.append("return out;")
    names = "".join(f', nb::arg("{p.name}")' for p in function.params)
    extra = "".join(f", {p}" for p in policies)
    return (
        f'module.def("{function.name}", []({params}) {{\n'
        + "".join(f"    {line}\n" for line in body)
        + f"}}{names}{extra}, {_literal(function.doc)});\n"
    )


def _struct(struct: Struct) -> str:
    c = f"{C_PREFIX}{struct.name}"
    params = ", ".join(f"{_param(m.type)} {m.name}" for m in struct.fields)
    inits = []
    for member in struct.fields:
        if member.type.kind == "vector":
            inits.append(f"{NS}::to{member.type.name}({member.name})")
        else:
            inits.append(member.name)
    names = ", nb::kw_only()" + "".join(
        f', nb::arg("{m.name}")' for m in struct.fields
    )
    out = [
        f'nb::class_<{c}>(module, "{struct.name}", {_literal(struct.doc)})\n',
        f'    .def("__init__", []({c} *self, {params}) {{ '
        f"new (self) {c}{{{', '.join(inits)}}}; }}{names})\n",
    ]
    for member in struct.fields:
        doc = f", {_literal(member.doc)}" if member.doc else ""
        if member.type.kind == "vector":
            name = member.name
            python = f"{NS}::{member.type.builtin.python}"
            out.append(
                f'    .def_prop_rw("{name}", [](const {c} &self) {{ '
                f"return {NS}::toPython(self.{name}); }}, "
                f"[]({c} &self, const {python} &value) {{ "
                f"self.{name} = {NS}::to{member.type.name}(value); }}"
                f"{doc})\n"
            )
        else:
            out.append(
                f'    .def_rw("{member.name}", &{c}::{member.name}{doc})\n'
            )
    out.append(";\n")
    return "".join(out)


def emit_header(api: Api, source: str) -> str:
    out = [
        f"// Generated by engine.api_gen from {source}; do not edit.\n",
        "#ifndef VERNON_API_GENERATED_VERNON_API_PYTHON_H\n",
        "#define VERNON_API_GENERATED_VERNON_API_PYTHON_H\n\n",
        '#include "api/generated/vernon_api.h"\n',
        '#include "api/python_support.h"\n\n',
        f"namespace {NS} {{\n\n",
    ]
    for owned in api.owned_handles:
        destroy = next(
            f
            for f in api.all_functions
            if f.kind == "destroy" and f.handle is owned
        )
        out.append(
            f"using {owned.name} = "
            f"Owned<{C_PREFIX}{owned.name}, &{api.symbol(destroy)}>;\n"
        )
    out.append(
        "\n/// Adds the generated classes and functions to `module`.\n"
        "void bindGenerated(nanobind::module_ &module);\n\n"
        f"}} // namespace {NS}\n\n#endif\n"
    )
    return "".join(out)


def emit_binding(api: Api, schema_hash: str, source: str) -> str:
    out = [
        f"// Generated by engine.api_gen from {source}; do not edit.\n",
        '#include "api/generated/vernon_api_python.h"\n\n',
        "#include <nanobind/nanobind.h>\n#include <nanobind/stl/array.h>\n",
        "#include <nanobind/stl/map.h>\n#include <nanobind/stl/string.h>\n",
        "#include <nanobind/stl/string_view.h>\n",
        "#include <nanobind/stl/vector.h>\n\n",
        "#include <map>\n#include <utility>\n#include <vector>\n\n",
        "namespace nb = nanobind;\n\n",
        f"void {NS}::bindGenerated(nb::module_ &module) {{\n",
        f"{NS}::bindSupport(module);\n",
        f'module.attr("SCHEMA_HASH") = {MACRO_PREFIX}_API_SCHEMA_HASH;\n',
        f'module.attr("VERSION") = {MACRO_PREFIX}_API_VERSION;\n\n',
    ]
    for handle in api.handles:
        doc = _literal(handle.doc)
        if handle.owned:
            out.append(
                f'nb::class_<{NS}::{handle.name}>(module, "{handle.name}", '
                f"{doc});\n"
            )
            continue
        c = f"{C_PREFIX}{handle.name}"
        receiver = f"const {c} &self"
        repr_ = f'"{handle.name}(" + std::to_string(self.bits) + ")"'
        out.append(
            f'nb::class_<{c}>(module, "{handle.name}", {doc})\n'
            "    .def(nb::init<>())\n"
            f'    .def_ro("bits", &{c}::bits)\n'
            f'    .def("__bool__", []({receiver}) {{ '
            "return self.bits != 0; })\n"
            f'    .def("__eq__", []({receiver}, const {c} &other) {{ '
            "return self.bits == other.bits; }, nb::is_operator())\n"
            f'    .def("__hash__", []({receiver}) {{ '
            "return std::hash<uint64_t>()(self.bits); })\n"
            f'    .def("__repr__", []({receiver}) {{ return {repr_}; }});\n'
        )
    for enum in api.enums:
        c = f"{C_PREFIX}{enum.name}"
        out.append(
            f'nb::enum_<{c}>(module, "{enum.name}", {_literal(enum.doc)})'
        )
        for name, _ in enum.members:
            value = f"{MACRO_PREFIX}_{upper(enum.name)}_{name.upper()}"
            out.append(f'\n    .value("{name}", {value})')
        out.append(";\n")
    for struct in all_structs(api):
        out.append(_struct(struct))
    out.append("\n")
    for function in _bound_functions(api):
        out.append(_function(api, function))
    out.append("}\n")
    return "".join(out)


def _stub_type(t: Type | None, result: bool) -> str:
    if t is None:
        return "None"
    kind = t.kind
    if kind == "scalar":
        return t.builtin.python
    if kind == "str":
        return "str"
    if kind == "vector":
        if t.builtin.python == "Vec3":
            return "list[float]" if result else "Sequence[float]"
        return "list[list[float]]" if result else "Sequence[Sequence[float]]"
    if kind == "list":
        element = _stub_type(t.element, result)
        return f"list[{element}]" if result else f"Sequence[{element}]"
    if kind == "map":
        key, value = _stub_type(t.key, result), _stub_type(t.element, result)
        return f"dict[{key}, {value}]"
    return t.name


def _docstring(doc: str, indent: str) -> str:
    if not doc:
        return f"{indent}...\n"
    # Ruff does not wrap docstrings; the width leaves room for the quotes.
    lines = textwrap.wrap(
        doc,
        width=LINE_LENGTH - len('"""'),
        initial_indent=f'{indent}"""',
        subsequent_indent=indent,
        break_long_words=False,
        break_on_hyphens=False,
    )
    return "\n".join(lines) + '"""\n'


def _module_doc(api: Api, source: str) -> str:
    return (
        f'"""Generated by engine.api_gen from {source}; do not edit.\n\n'
        f'{api.doc}\n"""\n\n'
    )


def emit_module(api: Api, schema_hash: str, source: str) -> str:
    names = (
        ["VernonError"]
        + [h.name for h in api.handles]
        + [e.name for e in api.enums]
        + [s.name for s in all_structs(api)]
        + [f.name for f in _bound_functions(api)]
    )
    out = [
        _module_doc(api, source),
        "from engine.lib_loader import libvcore\n\n",
        "_native = libvcore.api\n\n",
        f'SCHEMA_HASH = "{schema_hash}"\n',
        "if _native.SCHEMA_HASH != SCHEMA_HASH:\n",
        "    raise ImportError(\n",
        '        "libvcore implements Engine C API schema "\n',
        '        f"{_native.SCHEMA_HASH}, not {SCHEMA_HASH}; "\n',
        '        "rebuild libvcore"\n',
        "    )\n\n",
    ]
    out.extend(f"{name} = _native.{name}\n" for name in names)
    return "".join(out)


def emit_stubs(api: Api, source: str) -> str:
    out = [
        _module_doc(api, source),
        "import enum\nfrom collections.abc import Sequence\n\n",
        "SCHEMA_HASH: str\n\n",
        "class VernonError(Exception):\n",
        '    """A failed call: the message says why."""\n\n',
    ]
    for handle in api.handles:
        out.append(f"class {handle.name}:\n")
        out.append(_docstring(handle.doc, "    "))
        if not handle.owned:
            out.append(
                "    def __init__(self) -> None: ...\n"
                "    @property\n    def bits(self) -> int: ...\n"
                "    def __bool__(self) -> bool: ...\n"
                "    def __eq__(self, other: object) -> bool: ...\n"
                "    def __hash__(self) -> int: ...\n"
            )
        out.append("\n")
    for enum in api.enums:
        out.append(f"class {enum.name}(enum.Enum):\n")
        out.append(_docstring(enum.doc, "    "))
        out.extend(f"    {name} = {value}\n" for name, value in enum.members)
        out.append("\n")
    for struct in all_structs(api):
        out.append(f"class {struct.name}:\n")
        out.append(_docstring(struct.doc, "    "))
        params = ", ".join(
            f"{m.name}: {_stub_type(m.type, False)}" for m in struct.fields
        )
        out.append(f"    def __init__(self, *, {params}) -> None: ...\n")
        out.extend(
            f"    {m.name}: {_stub_type(m.type, True)}\n" for m in struct.fields
        )
        out.append("\n")
    for function in _bound_functions(api):
        params = ", ".join(
            f"{p.name}: {_stub_type(p.type, False)}" for p in function.params
        )
        result = _stub_type(function.result, True)
        out.append(f"def {function.name}({params}) -> {result}:\n")
        out.append(_docstring(function.doc, "    "))
        out.append("\n")
    return "".join(out)
