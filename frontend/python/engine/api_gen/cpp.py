"""The C++ side: handle tables, implementation signatures and thunks."""

from __future__ import annotations

from engine.api_gen.c_header import all_structs, declaration, spaced
from engine.api_gen.model import (
    C_PREFIX,
    MACRO_PREFIX,
    Api,
    Component,
    Enum,
    Field,
    Function,
    Handle,
    Param,
    Type,
    camel,
    snake,
    upper,
)

NS = "vernon::api"


def table(handle: Handle) -> str:
    return f"{NS}::{camel(snake(handle.name))}Table()"


def element_type(t: Type) -> str:
    """The C++ type of a container's keys or elements."""
    kind = t.kind
    if kind in ("scalar", "vector"):
        return t.builtin.cpp
    if kind == "handle":
        return t.handle.cpp
    if kind == "enum":
        return t.enum.cpp or t.c
    return t.struct.cpp or t.c


def container_type(t: Type) -> str:
    if t.kind == "list":
        return f"std::vector<{element_type(t.element)}>"
    return f"std::map<{element_type(t.key)}, {element_type(t.element)}>"


def param_type(t: Type) -> str:
    """How `vernon::api::impl` takes a parameter."""
    kind = t.kind
    if kind in ("list", "map"):
        return f"const {container_type(t)} &"
    if kind == "scalar":
        return t.builtin.cpp
    if kind == "str":
        return "std::string_view"
    if kind == "vector":
        return f"const {t.builtin.cpp} &"
    if kind == "handle":
        return f"{t.handle.cpp} &" if t.handle.owned else t.handle.cpp
    if kind == "enum":
        return t.enum.cpp or t.c
    return f"const {t.struct.cpp or t.c} &"


def result_type(t: Type | None) -> str:
    """What `vernon::api::impl` returns, in a `Result`."""
    if t is None:
        return "vernon::Unit"
    kind = t.kind
    if kind in ("list", "map"):
        return container_type(t)
    if kind in ("scalar", "vector"):
        return t.builtin.cpp
    if kind == "str":
        return "std::string"
    if kind == "handle":
        return (
            f"std::unique_ptr<{t.handle.cpp}>"
            if t.handle.owned
            else t.handle.cpp
        )
    if kind == "enum":
        return t.enum.cpp or t.c
    return t.struct.cpp or t.c


def member_type(t: Type) -> str:
    """The C++ type a component field's member must have."""
    kind = t.kind
    if kind in ("list", "map"):
        return container_type(t)
    if kind in ("scalar", "vector"):
        return t.builtin.cpp
    if kind == "str":
        return "std::string"
    if kind == "handle":
        return t.handle.cpp
    if kind == "enum":
        return t.enum.cpp
    return t.struct.cpp


def _of_cpp_type(t: Type) -> bool:
    return (t.kind == "struct" and bool(t.struct.cpp)) or (
        t.kind == "enum" and bool(t.enum.cpp)
    )


def fallible(t: Type) -> bool:
    """Whether converting a C value of `t` to C++ can fail."""
    return t.kind == "str" or _of_cpp_type(t)


def converts(t: Type) -> bool:
    """Whether a C value of `t` goes through `fromC`/`toC`."""
    return (
        t.kind in ("str", "vector")
        or (t.kind == "handle" and not t.handle.owned)
        or _of_cpp_type(t)
    )


def _from_c_element(t: Type) -> str:
    """The conversion of a C key or element to C++."""
    if converts(t):
        return f"[](const {t.c} &value) {{ return {NS}::fromC(value); }}"
    return f"{NS}::Same{{}}"


def _to_c_element(t: Type) -> str:
    """The conversion of a C++ key or element to C."""
    if converts(t):
        return (
            f"[](const {element_type(t)} &value) {{ return {NS}::toC(value); }}"
        )
    return f"{NS}::Same{{}}"


def _read_container(t: Type, span: str) -> str:
    """The `Result` of reading C++ container `t` from C span `span`."""
    reader = "fromCList" if t.kind == "list" else "fromCMap"
    return (
        f"{NS}::{reader}<{container_type(t)}>({span}, "
        f"{_from_c_element(t.element)})"
    )


def _write(t: Type, value: str) -> str:
    """The outcome of writing variable-size C++ `value` of `t` to the
    caller buffer."""
    if t.kind == "str":
        return f"{NS}::writeStr({value}, buffer, capacity, size)"
    writer = "writeList" if t.kind == "list" else "writeMap"
    return (
        f"{NS}::{writer}({value}, buffer, capacity, size, "
        f"{_to_c_element(t.element)})"
    )


def impl_name(function: Function) -> str:
    return camel(function.name)


def headers(api: Api) -> list[str]:
    found = []
    for item in (
        [h.header for h in api.handles]
        + [e.header for e in api.enums]
        + [s.header for s in api.structs]
        + [c.header for c in api.components]
    ):
        if item and item not in found:
            found.append(item)
    return found


def _enum_conversions(enum: Enum) -> str:
    c = f"{C_PREFIX}{enum.name}"
    cases = "".join(
        f"case {MACRO_PREFIX}_{upper(enum.name)}_{name.upper()}:\n"
        for name, _ in enum.members
    )
    return (
        f"\ninline Result<{enum.cpp}, std::string> fromC({c} value) {{\n"
        f"switch (value) {{\n{cases}return Ok(static_cast<{enum.cpp}>(value));"
        "\n}\n"
        f'return Err(std::to_string(static_cast<i64>(value)) + " is no '
        f'{snake(enum.name).replace("_", " ")}");\n}}\n'
        f"inline {c} toC({enum.cpp} value) {{ return static_cast<{c}>(value); "
        "}\n"
    )


def emit_header(api: Api, source: str) -> str:
    out = [
        f"// Generated by engine.api_gen from {source}; do not edit.\n",
        "#ifndef VERNON_API_GENERATED_VERNON_API_CPP_H\n",
        "#define VERNON_API_GENERATED_VERNON_API_CPP_H\n\n",
        '#include "api/api_runtime.h"\n',
        '#include "api/generated/vernon_api.h"\n',
        "".join(f'#include "{h}"\n' for h in headers(api)),
        "\n#include <map>\n#include <memory>\n#include <string>\n"
        "#include <string_view>\n#include <vector>\n\n",
        f"namespace {NS} {{\n\n",
    ]
    for owned in api.owned_handles:
        out.append(f"/// The live {owned.name}s.\n")
        out.append(
            f"HandleTable<{owned.cpp}> &{camel(snake(owned.name))}Table();\n"
        )
    out.append(
        "\n/// The component the schema names `name`, as a system declares "
        "it; none for a name no component has.\n"
        "Option<BoundComponent> boundComponent(std::string_view name);\n"
    )
    for enum in api.enums:
        if enum.cpp:
            out.append(_enum_conversions(enum))
    out.append(f"\n}} // namespace {NS}\n\nnamespace {NS}::impl {{\n\n")
    for function in api.functions:
        params = ", ".join(
            spaced(param_type(p.type), p.name) for p in function.params
        )
        if function.doc:
            out.append(f"/// {function.doc}\n")
        out.append(
            f"Result<{result_type(function.result)}, std::string> "
            f"{impl_name(function)}({params});\n"
        )
    out.append(f"\n}} // namespace {NS}::impl\n\n#endif\n")
    return "".join(out)


class _Body:
    def __init__(self):
        self.lines: list[str] = []

    def add(self, line: str) -> None:
        self.lines.append(line)

    def require(self, pointer: str) -> None:
        self.add(
            f"if ({pointer} == nullptr) {{ "
            f'return {NS}::nullArgument("{pointer}"); }}'
        )

    def propagate(self, name: str) -> None:
        """Returns `name`'s `Failure` when it holds one."""
        self.add(
            f"if (!{name}) {{ "
            f"return vernon::Err(std::move({name}).unwrap_err()); }}"
        )

    def fail(self, name: str) -> None:
        """Returns `name`'s error message as a failure when it holds one."""
        self.add(
            f"if (!{name}) {{ "
            f"return {NS}::failed(std::move({name}).unwrap_err()); }}"
        )

    def convert(self, name: str, expression: str, label: str) -> str:
        """Converts fallibly; the converted value's expression."""
        return self.checked(name, f"{NS}::fromC({expression})", label)

    def checked(self, name: str, result: str, label: str) -> str:
        """Keeps the `Result` expression `result` as `name`, refusing the
        call as an invalid `label` when it holds an error; its value's
        expression."""
        self.add(f"auto {name} = {result};")
        self.add(
            f'if (!{name}) {{ return {NS}::invalidArgument("{label}", '
            f"{name}.unwrap_err()); }}"
        )
        return f"{name}.unwrap()"


def _input(body: _Body, param: Param) -> str:
    """Checks and converts one input; the C++ argument expression."""
    t = param.type
    if t.by_pointer:
        body.require(param.name)
    c_value = f"*{param.name}" if t.by_pointer else param.name
    if t.kind == "handle" and t.handle.owned:
        found = f"{param.name}_object"
        body.add(
            f"auto {found} = {table(t.handle)}.find("
            f'{param.name}.bits, "{param.name}");'
        )
        body.propagate(found)
        return f"{found}.unwrap().get()"
    if t.kind in ("list", "map"):
        return body.checked(
            f"{param.name}_value", _read_container(t, param.name), param.name
        )
    if fallible(t):
        return body.convert(f"{param.name}_value", c_value, param.name)
    if converts(t):
        return f"{NS}::fromC({c_value})"
    return c_value


def _store(body: _Body, function: Function, value: str) -> None:
    """Writes the C++ result `value` to the out-parameters and returns."""
    t = function.result
    if t is None:
        body.add(f"return {NS}::ok();")
        return
    if not t.fixed:
        body.add(f"return {_write(t, value)};")
        return
    if t.kind == "handle" and t.handle.owned:
        parent = "0"
        if t.handle.depends_on is not None:
            parent = next(
                f"{p.name}.bits"
                for p in function.params
                if p.type.handle is t.handle.depends_on
            )
        body.add(
            f"*out = {t.c}{{{table(t.handle)}.insert({value}, {parent})}};"
        )
    elif converts(t):
        body.add(f"*out = {NS}::toC({value});")
    else:
        body.add(f"*out = {value};")
    body.add(f"return {NS}::ok();")


def _require_results(body: _Body, function: Function) -> None:
    t = function.result
    if t is None:
        return
    if not t.fixed:
        body.require("size")
    else:
        body.require("out")


def _allow(body: _Body, check: str) -> None:
    """Refuses the call when the running system's declaration does not
    allow it."""
    body.add(f"auto allowed = vernon::world::{check};")
    body.fail("allowed")


def _allow_effects(
    body: _Body, api: Api, function: Function, args: list[str]
) -> None:
    if function.effects == "io":
        _allow(body, "checkEffect()")
    elif function.effects == "write":
        # Without the world, the world of a handle depending on it, which
        # the handle's C++ type gives by world().
        world = api.entity_handle().within
        handles = [p.type.handle for p in function.params]
        if world in handles:
            target = args[handles.index(world)]
        else:
            index = next(
                i
                for i, h in enumerate(handles)
                if h is not None and h.depends_on is world
            )
            target = f"{args[index]}.world()"
        _allow(body, f"checkStructural({target})")


def _impl_body(api: Api, function: Function) -> _Body:
    body = _Body()
    _require_results(body, function)
    args = [_input(body, p) for p in function.params]
    _allow_effects(body, api, function, args)
    body.add(
        f"auto result = {NS}::impl::{impl_name(function)}({', '.join(args)});"
    )
    body.fail("result")
    _store(body, function, "std::move(result).unwrap()")
    return body


def _destroy_body(api: Api, function: Function) -> _Body:
    owned = function.handle
    name = function.params[0].name
    body = _Body()
    body.add(f'auto found = {table(owned)}.find({name}.bits, "{name}");')
    body.propagate("found")
    _allow(body, "checkEffect()")
    for dependent in api.dependents(owned):
        body.add(f"{table(dependent)}.eraseChildren({name}.bits);")
    body.add(f"{table(owned)}.erase({name}.bits);")
    body.add(f"return {NS}::ok();")
    return body


def _component_label(component: Component) -> str:
    return component.type_name or component.name


def _row(body: _Body, api: Api, function: Function) -> tuple[str, str]:
    """Resolves the world and entity keying a component accessor; their
    C++ expressions."""
    world, entity = function.params[0].name, function.params[1].name
    handle = api.entity_handle()
    body.add(
        f"auto world_object = {table(handle.within)}.find({world}.bits, "
        f'"{world}");'
    )
    body.propagate("world_object")
    body.add(f"{handle.within.cpp} &rows = world_object.unwrap().get();")
    body.add(f"const {handle.cpp} key = {NS}::fromC({entity});")
    return "rows", "key"


def _to_c(member: Field, value: str) -> str:
    return f"{NS}::toC({value})" if converts(member.type) else value


def _assign_from_c(body: _Body, member: Field, source: str, label: str) -> None:
    """Assigns C field `source` to the C++ row's member."""
    t = member.type
    if t.kind in ("list", "map"):
        converted = body.checked(
            f"{member.name}_value", _read_container(t, source), label
        )
        body.add(f"row.{member.name} = std::move({converted});")
    elif fallible(t):
        converted = body.convert(f"{member.name}_value", source, label)
        if t.kind == "str":
            converted = f"std::string({converted})"
        body.add(f"row.{member.name} = {converted};")
    elif converts(t):
        body.add(f"row.{member.name} = {NS}::fromC({source});")
    else:
        body.add(f"row.{member.name} = {source};")


def _component_body(api: Api, function: Function) -> _Body:
    component = function.component
    cpp = component.cpp
    label = _component_label(component)
    body = _Body()
    if function.kind in ("set", "get", "has"):
        body.require("value" if function.kind == "set" else "out")
    elif function.kind == "get_field":
        body.require("size")
    rows, key = _row(body, api, function)
    kind = function.kind
    check = "checkRead" if kind in ("get", "get_field", "has") else "checkWrite"
    _allow(body, f"{check}({rows}, vernon::world::typeName<{cpp}>())")
    if kind == "has":
        body.add(f"*out = {rows}.has<{cpp}>({key});")
        body.add(f"return {NS}::ok();")
    elif kind == "remove":
        body.add(f"auto removed = {rows}.remove<{cpp}>({key});")
        body.fail("removed")
        body.add(f"return {NS}::ok();")
    elif kind in ("get", "get_field"):
        body.add(f"auto found = {rows}.get<{cpp}>({key});")
        body.add(
            f'if (!found) {{ return {NS}::missing({rows}, {key}, "{label}"); }}'
        )
        body.add(f"const {cpp} &row = found->get();")
        if kind == "get":
            body.add(f"{C_PREFIX}{component.name} result{{}};")
            for member in component.fixed_fields:
                value = _to_c(member, f"row.{member.name}")
                body.add(f"result.{member.name} = {value};")
            body.add("*out = result;")
            body.add(f"return {NS}::ok();")
        else:
            member = function.field
            body.add(f"return {_write(member.type, f'row.{member.name}')};")
    else:
        body.add(f"auto existing = {rows}.get<{cpp}>({key});")
        body.add(f"{cpp} row = existing ? existing->get() : {cpp}{{}};")
        if kind == "set":
            for member in component.fixed_fields:
                _assign_from_c(
                    body,
                    member,
                    f"value->{member.name}",
                    f"value.{member.name}",
                )
        else:
            member = function.field
            _assign_from_c(body, member, member.name, member.name)
        body.add(f"auto written = {rows}.set({key}, std::move(row));")
        body.fail("written")
        body.add(f"return {NS}::ok();")
    return body


def _checks(api: Api) -> list[str]:
    lines = []
    lines.append(f"static_assert(sizeof({C_PREFIX}Status) == 4);")
    for enum in api.enums:
        lines.append(f"static_assert(sizeof({C_PREFIX}{enum.name}) == 4);")
        for name, value in enum.members:
            if enum.cpp:
                member = enum.cpp_member(name)
                lines.append(
                    f"static_assert(static_cast<vernon::i64>({member}) "
                    f"== {value});"
                )
    for handle in api.handles:
        lines.append(f"static_assert(sizeof({C_PREFIX}{handle.name}) == 8);")
    for struct in all_structs(api):
        c = f"{C_PREFIX}{struct.name}"
        lines.append(
            f"static_assert(sizeof({c}) == {struct.size} && "
            f"alignof({c}) == {struct.align});"
        )
        for member in struct.fields:
            lines.append(
                f"static_assert(offsetof({c}, {member.name}) == "
                f"{member.offset});"
            )
    for container in api.containers:
        c = container.c
        lines.append(f"static_assert(sizeof({c}) == 16 && alignof({c}) == 8);")
        if container.kind == "map":
            entry = container.entry
            e = f"{C_PREFIX}{entry.name}"
            lines.append(
                f"static_assert(sizeof({e}) == {entry.size} && "
                f"alignof({e}) == {entry.align});"
            )
            lines.append(
                f"static_assert(offsetof({e}, value) == "
                f"{entry.fields[1].offset});"
            )
    for component in api.components:
        cpp = component.cpp
        if component.type_name:
            lines.append(
                f"static_assert({cpp}::type_name == "
                f'std::string_view("{component.type_name}"));'
            )
        derived = "" if component.derived else "!"
        lines.append(
            f"static_assert({derived}vernon::world::is_derived_v<{cpp}>);"
        )
        lines.append(f"static_assert(std::is_default_constructible_v<{cpp}>);")
        for member in component.fields:
            lines.append(
                f"static_assert(std::is_same_v<decltype({cpp}::{member.name}), "
                f"{member_type(member.type)}>);"
            )
    return lines


def emit_thunks(api: Api, source: str) -> str:
    convert_headers = []
    for struct in api.structs:
        if struct.convert and struct.convert not in convert_headers:
            convert_headers.append(struct.convert)
    out = [
        f"// Generated by engine.api_gen from {source}; do not edit.\n",
        '#include "api/generated/vernon_api.h"\n',
        '#include "api/generated/vernon_api_cpp.h"\n',
        "".join(f'#include "{h}"\n' for h in convert_headers),
        '#include "world/schedule.h"\n',
        "\n#include <cstddef>\n#include <map>\n#include <string>\n"
        "#include <string_view>\n#include <vector>\n",
        "#include <type_traits>\n#include <utility>\n\n",
        "namespace {\n\n",
        "\n".join(_checks(api)),
        "\n\n} // namespace\n\n",
        f"namespace {NS} {{\n\n",
    ]
    for owned in api.owned_handles:
        name = camel(snake(owned.name))
        out.append(
            f"HandleTable<{owned.cpp}> &{name}Table() {{\n"
            "    // Never destroyed: objects left at exit are leaked rather "
            "than destroyed after what they need.\n"
            f"    static auto *table = new HandleTable<{owned.cpp}>"
            f'("{owned.name}");\n'
            "    return *table;\n}\n\n"
        )
    out.append(
        "Option<BoundComponent> boundComponent(std::string_view name) {\n"
    )
    for component in api.components:
        derived = "true" if component.derived else "false"
        out.append(
            f'    if (name == "{component.name}") {{\n'
            f"        return BoundComponent{{vernon::world::typeName<"
            f"{component.cpp}>(), {derived}}};\n    }}\n"
        )
    out.append("    return none;\n}\n\n")
    out.append(f"}} // namespace {NS}\n\n")
    for function in api.all_functions:
        if function.kind == "last_error":
            body = _Body()
            body.require("size")
            body.add(
                f"return {NS}::writeStr({NS}::lastError(), "
                "buffer, capacity, size);"
            )
        elif function.kind == "impl":
            body = _impl_body(api, function)
        elif function.kind == "destroy":
            body = _destroy_body(api, function)
        else:
            body = _component_body(api, function)
        out.append(
            f'extern "C" {declaration(api, function)} {{\n'
            f"    return {NS}::call([&]() -> {NS}::Outcome {{\n"
            + "".join(f"        {line}\n" for line in body.lines)
            + "    });\n}\n\n"
        )
    return "".join(out)
