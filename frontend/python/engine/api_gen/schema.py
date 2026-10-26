"""Reads a schema file with `ast`, never importing or running it."""

from __future__ import annotations

import ast
from pathlib import Path

from engine.api_gen.model import (
    BUILTINS,
    EFFECTS,
    RESULT_NAMES,
    Api,
    Component,
    Enum,
    Field,
    Function,
    Handle,
    Param,
    Struct,
    Type,
    layout,
)

DECLARATIONS_MODULE = "engine.api_gen.declarations"
INTEGER_KEYS = ("i32", "u32", "i64", "u64")
CONTAINERS = ("List", "Map")


class SchemaError(Exception):
    pass


def load(path: Path) -> Api:
    source = path.read_text(encoding="utf-8")
    return parse(source, str(path))


def parse(source: str, filename: str = "<schema>") -> Api:
    return _Parser(filename).run(ast.parse(source, filename))


class _Parser:
    def __init__(self, filename: str):
        self.filename = filename
        self.api_name: str | None = None
        self.version = 0
        self.names: set[str] = set()
        self.types: dict[str, Type] = {}
        self.handles: list[Handle] = []
        self.enums: list[Enum] = []
        self.structs: list[Struct] = []
        self.components: list[Component] = []
        self.functions: list[Function] = []

    def error(self, node: ast.AST, message: str) -> SchemaError:
        line = getattr(node, "lineno", 0)
        return SchemaError(f"{self.filename}:{line}: {message}")

    def run(self, module: ast.Module) -> Api:
        body = module.body
        doc = ""
        if body and _docstring(body[0]) is not None:
            doc = _docstring(body[0])
            body = body[1:]
        index = 0
        while index < len(body):
            node = body[index]
            following = body[index + 1] if index + 1 < len(body) else None
            after = _docstring(following) if following is not None else None
            took = self.statement(node, after or "")
            index += 2 if took and after is not None else 1
        if self.api_name is None:
            raise SchemaError(f"{self.filename}: the schema calls no api()")
        api = Api(
            self.api_name,
            self.version,
            self.handles,
            self.enums,
            self.structs,
            self.components,
            self.functions,
            doc,
        )
        self.check(api)
        return api

    def statement(self, node: ast.stmt, doc: str) -> bool:
        """Reads one top-level statement; whether it took `doc`."""
        if isinstance(node, ast.ImportFrom):
            if node.module != DECLARATIONS_MODULE:
                raise self.error(
                    node, f"a schema imports only from {DECLARATIONS_MODULE}"
                )
            return False
        if isinstance(node, ast.Expr) and isinstance(node.value, ast.Call):
            self.api_call(node.value)
            return False
        if isinstance(node, ast.Assign):
            self.handle(node, doc)
            return True
        if isinstance(node, ast.ClassDef):
            self.class_def(node)
            return False
        if isinstance(node, ast.FunctionDef):
            self.function(node)
            return False
        raise self.error(node, "not a schema declaration")

    def api_call(self, call: ast.Call) -> None:
        if _callee(call) != "api" or self.api_name is not None:
            raise self.error(call, "expected one api(name, version=...)")
        self.api_name = _literal_str(self, call.args[0])
        self.version = _keyword(self, call, "version", int, required=True)

    def declare(self, node: ast.AST, name: str, declared: Type | None) -> None:
        """Takes `name`; components take theirs without being a type."""
        if name in self.names or name in BUILTINS:
            raise self.error(node, f"{name} is declared twice")
        self.names.add(name)
        if declared is not None:
            self.types[name] = declared

    def resolve(self, node: ast.expr) -> Type:
        if (
            isinstance(node, ast.Subscript)
            and isinstance(node.value, ast.Name)
            and node.value.id in CONTAINERS
        ):
            return self.container(node, node.value.id)
        if isinstance(node, ast.Name):
            if node.id in BUILTINS:
                return Type(node.id, builtin=BUILTINS[node.id])
            if node.id in self.types:
                return self.types[node.id]
        raise self.error(node, f"{ast.unparse(node)} is no declared type")

    def container(self, node: ast.Subscript, name: str) -> Type:
        """`List[T]` or `Map[K, V]`: of fixed-size values other than owned
        handles, keyed by integers, so a map's order is the same in every
        process."""
        args = node.slice.elts if isinstance(node.slice, ast.Tuple) else []
        if name == "List" and not isinstance(node.slice, ast.Tuple):
            element = self.element(node, self.resolve(node.slice))
            return Type(f"List[{element.name}]", element=element)
        if name == "Map" and len(args) == 2:
            key = self.element(node, self.resolve(args[0]))
            if key.kind != "scalar" or key.name not in INTEGER_KEYS:
                raise self.error(
                    node, f"{ast.unparse(node)}: a map key is an integer"
                )
            element = self.element(node, self.resolve(args[1]))
            return Type(
                f"Map[{key.name}, {element.name}]", element=element, key=key
            )
        raise self.error(
            node, f"expected List[T] or Map[K, V], not {ast.unparse(node)}"
        )

    def element(self, node: ast.Subscript, element: Type) -> Type:
        if not element.fixed or (
            element.kind == "handle" and element.handle.owned
        ):
            raise self.error(
                node,
                f"{ast.unparse(node)}: elements are fixed-size values, not "
                "owned handles",
            )
        return element

    def handle(self, node: ast.Assign, doc: str) -> None:
        call = node.value
        if (
            len(node.targets) != 1
            or not isinstance(node.targets[0], ast.Name)
            or not isinstance(call, ast.Call)
            or _callee(call) != "handle"
        ):
            raise self.error(node, "expected Name = handle('Name', ...)")
        name = _literal_str(self, call.args[0])
        if node.targets[0].id != name:
            raise self.error(node, f"handle {name} is bound to another name")
        declared = Handle(
            name,
            owned=_keyword(self, call, "owned", bool, default=False),
            within=self.handle_ref(call, "within"),
            depends_on=self.handle_ref(call, "depends_on"),
            cpp=_keyword(self, call, "cpp", str, required=True),
            header=_keyword(self, call, "header", str, required=True),
            doc=doc,
        )
        if declared.owned and declared.within is not None:
            raise self.error(node, f"owned handle {name} cannot be within")
        if not declared.owned and declared.depends_on is not None:
            raise self.error(node, f"only owned handles depend on one: {name}")
        for ref in (declared.within, declared.depends_on):
            if ref is not None and not ref.owned:
                raise self.error(node, f"{ref.name} is not an owned handle")
        self.handles.append(declared)
        self.declare(node, name, Type(name, handle=declared))

    def handle_ref(self, call: ast.Call, keyword: str) -> Handle | None:
        for item in call.keywords:
            if item.arg == keyword:
                ref = self.resolve(item.value)
                if ref.handle is None:
                    raise self.error(item, f"{keyword} names no handle")
                return ref.handle
        return None

    def class_def(self, node: ast.ClassDef) -> None:
        if len(node.decorator_list) != 1:
            raise self.error(node, f"{node.name} needs one decorator")
        decorator = node.decorator_list[0]
        kind = (
            decorator.id
            if isinstance(decorator, ast.Name)
            else _callee(decorator)
        )
        doc = _class_doc(node)
        if kind == "enum":
            call = decorator if isinstance(decorator, ast.Call) else None
            self.enum(node, call, doc)
        elif kind == "struct":
            call = decorator if isinstance(decorator, ast.Call) else None
            self.struct(node, call, doc)
        elif kind == "component" and isinstance(decorator, ast.Call):
            self.component(node, decorator, doc)
        else:
            raise self.error(node, f"{node.name}: unknown decorator")

    def enum(self, node: ast.ClassDef, call: ast.Call | None, doc: str) -> None:
        members = []
        for item in _body(node):
            if _docstring(item) is not None:
                continue
            if not (
                isinstance(item, ast.Assign)
                and len(item.targets) == 1
                and isinstance(item.targets[0], ast.Name)
                and isinstance(item.value, ast.Constant)
                and type(item.value.value) is int
            ):
                raise self.error(item, "an enum member is name = integer")
            members.append((item.targets[0].id, item.value.value))
        if not members:
            raise self.error(node, f"enum {node.name} has no members")
        cpp = header = ""
        if call is not None:
            cpp = _keyword(self, call, "cpp", str, default="")
            header = _keyword(self, call, "header", str, default="")
        if bool(cpp) != bool(header):
            raise self.error(node, f"{node.name}: cpp and header come together")
        declared = Enum(node.name, members, doc, cpp, header)
        self.enums.append(declared)
        self.declare(node, node.name, Type(node.name, enum=declared))

    def fields(self, node: ast.ClassDef) -> list[Field]:
        result: list[Field] = []
        body = _body(node)
        for index, item in enumerate(body):
            if _docstring(item) is not None:
                continue
            if not (
                isinstance(item, ast.AnnAssign)
                and isinstance(item.target, ast.Name)
                and item.value is None
            ):
                raise self.error(item, "a field is `name: Type`")
            following = body[index + 1] if index + 1 < len(body) else None
            doc = _docstring(following) if following is not None else None
            member = Field(
                item.target.id, self.resolve(item.annotation), doc or ""
            )
            if member.type.handle is not None and member.type.handle.owned:
                raise self.error(
                    item, f"{member.name}: owned handles are not fields"
                )
            result.append(member)
        if not result:
            raise self.error(node, f"{node.name} has no fields")
        return result

    def struct(
        self, node: ast.ClassDef, call: ast.Call | None, doc: str
    ) -> None:
        fields = self.fields(node)
        for member in fields:
            if not member.type.fixed:
                raise self.error(
                    node,
                    f"{node.name}.{member.name}: struct fields are fixed-size",
                )
        cpp = header = convert = ""
        if call is not None:
            cpp = _keyword(self, call, "cpp", str, default="")
            header = _keyword(self, call, "header", str, default="")
            convert = _keyword(self, call, "convert", str, default="")
        if bool(cpp) != bool(convert) or bool(cpp) != bool(header):
            raise self.error(
                node, f"{node.name}: cpp, header and convert come together"
            )
        declared = layout(Struct(node.name, fields, cpp, header, convert, doc))
        self.structs.append(declared)
        self.declare(node, node.name, Type(node.name, struct=declared))

    def component(self, node: ast.ClassDef, call: ast.Call, doc: str) -> None:
        type_name = _literal_str(self, call.args[0]) if call.args else ""
        derived = _keyword(self, call, "derived", bool, default=False)
        if derived == bool(type_name):
            raise self.error(
                node,
                f"{node.name}: a saved component has a type name and a "
                "derived one has none",
            )
        fields = self.fields(node)
        for member in fields:
            if not all(_has_cpp_type(t) for t in _parts(member.type)):
                raise self.error(
                    node,
                    f"{node.name}.{member.name}: a component field holds "
                    "builtins, handles, and enums and structs of a C++ type",
                )
        self.components.append(
            Component(
                node.name,
                type_name,
                _keyword(self, call, "cpp", str, required=True),
                _keyword(self, call, "header", str, required=True),
                derived,
                fields,
                doc,
            )
        )
        self.declare(node, node.name, None)

    def function(self, node: ast.FunctionDef) -> None:
        if (
            len(node.decorator_list) != 1
            or _callee(node.decorator_list[0]) != "function"
        ):
            raise self.error(node, f"{node.name} needs @function(effects=...)")
        effects = _keyword(
            self, node.decorator_list[0], "effects", str, required=True
        )
        if effects not in EFFECTS:
            raise self.error(node, f"{node.name}: effects is one of {EFFECTS}")
        args = node.args
        if (
            args.vararg
            or args.kwarg
            or args.kwonlyargs
            or args.defaults
            or args.posonlyargs
        ):
            raise self.error(
                node, f"{node.name}: only plain positional parameters"
            )
        params = []
        for arg in args.args:
            if arg.annotation is None:
                raise self.error(arg, f"{node.name}.{arg.arg} has no type")
            if arg.arg in RESULT_NAMES:
                raise self.error(arg, f"{node.name}: {arg.arg} names a result")
            params.append(Param(arg.arg, self.resolve(arg.annotation)))
        result = None
        if not (
            isinstance(node.returns, ast.Constant)
            and node.returns.value is None
        ):
            if node.returns is None:
                raise self.error(
                    node, f"{node.name} declares no result; use -> None"
                )
            result = self.resolve(node.returns)
        if effects == "pure" and any(p.type.handle is not None for p in params):
            raise self.error(node, f"pure function {node.name} takes a handle")
        self.functions.append(
            Function(node.name, params, result, effects, _class_doc(node))
        )

    def check(self, api: Api) -> None:
        within = [h for h in api.handles if h.within is not None]
        if api.components and len(within) != 1:
            raise SchemaError(
                f"{self.filename}: components need one handle within the world"
            )
        within_worlds = [h.within for h in within]
        for owned in api.owned_handles:
            if owned.depends_on is None:
                continue
            for function in api.functions:
                if (
                    function.result is not None
                    and function.result.handle is owned
                ):
                    if not any(
                        p.type.handle is owned.depends_on
                        for p in function.params
                    ):
                        raise SchemaError(
                            f"{self.filename}: {function.name} makes a "
                            f"{owned.name} without the "
                            f"{owned.depends_on.name} it depends on"
                        )
        for function in api.functions:
            if function.effects == "write" and not any(
                p.type.handle is not None
                and world in (p.type.handle, p.type.handle.depends_on)
                for p in function.params
                for world in within_worlds
            ):
                raise SchemaError(
                    f"{self.filename}: write function {function.name} "
                    "takes no world"
                )
        symbols: set[str] = set()
        for function in api.all_functions:
            if function.name in symbols:
                raise SchemaError(
                    f"{self.filename}: {function.name} is declared twice"
                )
            symbols.add(function.name)


def _parts(t: Type) -> list[Type]:
    """`t`, or a container's key and element types."""
    if t.kind in ("list", "map"):
        return [p for p in (t.key, t.element) if p is not None]
    return [t]


def _has_cpp_type(t: Type) -> bool:
    if t.kind == "enum":
        return bool(t.enum.cpp)
    return not (t.kind == "struct" and not t.struct.cpp)


def _class_doc(node: ast.ClassDef | ast.FunctionDef) -> str:
    return (_docstring(node.body[0]) if node.body else None) or ""


def _body(node: ast.ClassDef) -> list[ast.stmt]:
    body = node.body
    if body and _docstring(body[0]) is not None:
        body = body[1:]
    if (
        len(body) == 1
        and isinstance(body[0], ast.Expr)
        and isinstance(body[0].value, ast.Constant)
        and body[0].value.value is Ellipsis
    ):
        return []
    return body


def _docstring(node: ast.stmt) -> str | None:
    if (
        isinstance(node, ast.Expr)
        and isinstance(node.value, ast.Constant)
        and isinstance(node.value.value, str)
    ):
        return " ".join(node.value.value.split())
    return None


def _callee(node: ast.expr) -> str | None:
    if isinstance(node, ast.Call) and isinstance(node.func, ast.Name):
        return node.func.id
    return None


def _literal_str(parser: _Parser, node: ast.expr) -> str:
    if isinstance(node, ast.Constant) and isinstance(node.value, str):
        return node.value
    raise parser.error(node, "expected a string literal")


def _keyword(
    parser,
    call: ast.Call,
    name: str,
    kind: type,
    *,
    default=None,
    required=False,
):
    for item in call.keywords:
        if item.arg == name:
            if (
                isinstance(item.value, ast.Constant)
                and type(item.value.value) is kind
            ):
                return item.value.value
            raise parser.error(
                item, f"{name} must be a {kind.__name__} literal"
            )
    if required:
        raise parser.error(call, f"{_callee(call)}() needs {name}=")
    return default
