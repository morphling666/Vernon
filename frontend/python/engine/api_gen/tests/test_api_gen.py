import textwrap

import pytest
from engine.api_gen import (
    c_header,
    cpp,
    declarations,
    manifest,
    python,
    scene,
    schema,
)
from engine.api_gen.generate import REPO_ROOT, SCHEMA
from engine.api_gen.model import BUILTINS

HEADER = """\
from engine.api_gen.declarations import *

api("test", version=0)
World = handle("World", owned=True, cpp="W", header="w.h")
Entity = handle("Entity", within=World, cpp="E", header="e.h")
"""


def parse(body: str):
    return schema.parse(HEADER + textwrap.dedent(body))


def test_the_declarations_name_every_builtin():
    assert set(declarations.TYPE_NAMES) == set(BUILTINS)
    assert declarations.CONTAINER_NAMES == schema.CONTAINERS


def test_the_engine_schema_parses():
    api = schema.load(REPO_ROOT / SCHEMA)
    assert api.entity_handle().name == "Entity"


@pytest.mark.parametrize(
    ("source", "message"),
    [
        ("from os import path\n", "imports only from"),
        (
            'Other = handle("Other", owned=True, within=World, cpp="O",'
            ' header="o.h")\n',
            "cannot be within",
        ),
        (
            'Other = handle("Other", depends_on=World, cpp="O",'
            ' header="o.h")\n',
            "only owned handles depend",
        ),
        ("@struct\nclass S:\n    name: Str\n", "fixed-size"),
        (
            '@struct(cpp="S")\nclass S:\n    x: f64\n',
            "come together",
        ),
        (
            '@component(cpp="C", header="c.h")\nclass C:\n    x: f64\n',
            "a saved component has a type name",
        ),
        (
            '@component("t:C", cpp="C", header="c.h", derived=True)\n'
            "class C:\n    x: f64\n",
            "a saved component has a type name",
        ),
        (
            "@enum\nclass K:\n    a = 0\n"
            '@component("t:C", cpp="C", header="c.h")\n'
            "class C:\n    kind: K\n",
            "a component field holds",
        ),
        (
            '@function(effects="pure")\ndef count(world: World) -> u32: ...\n',
            "takes a handle",
        ),
        (
            '@function(effects="read")\ndef count(world: World): ...\n',
            "declares no result",
        ),
        (
            '@function(effects="read")\n'
            "def count(world: World, out: u32) -> None: ...\n",
            "names a result",
        ),
        (
            '@function(effects="write")\ndef reset() -> None: ...\n',
            "takes no world",
        ),
        (
            '@function(effects="slow")\ndef count() -> u32: ...\n',
            "effects is one of",
        ),
        (
            '@function(effects="read")\ndef count() -> Missing: ...\n',
            "is no declared type",
        ),
        ("@enum\nclass World:\n    a = 0\n", "declared twice"),
        ('@enum(cpp="K")\nclass K:\n    a = 0\n', "come together"),
        (
            'View = handle("View", owned=True, depends_on=World, cpp="V",'
            ' header="v.h")\n'
            '@function(effects="io")\ndef view_create() -> View: ...\n',
            "without the World it depends on",
        ),
        ("print(1)\n", "expected one api"),
        (
            '@function(effects="read")\ndef names(world: World) -> List[Str]:'
            " ...\n",
            "elements are fixed-size",
        ),
        (
            '@function(effects="read")\ndef worlds() -> List[World]: ...\n',
            "not owned handles",
        ),
        (
            '@function(effects="read")\n'
            "def masses(world: World) -> Map[f64, u32]: ...\n",
            "a map key is an integer",
        ),
        (
            '@function(effects="read")\n'
            "def parents(world: World) -> Map[Entity, Entity]: ...\n",
            "a map key is an integer",
        ),
        (
            '@function(effects="read")\n'
            "def ids(world: World) -> Map[u32]: ...\n",
            r"expected List\[T\] or Map\[K, V\]",
        ),
        (
            '@function(effects="read")\n'
            "def ids(world: World) -> List[List[u32]]: ...\n",
            "elements are fixed-size",
        ),
        ("@struct\nclass S:\n    ids: List[u32]\n", "fixed-size"),
        (
            "@enum\nclass K:\n    a = 0\n"
            '@component("t:C", cpp="C", header="c.h")\n'
            "class C:\n    kinds: Map[u32, K]\n",
            "a component field holds",
        ),
    ],
)
def test_the_parser_rejects(source, message):
    with pytest.raises(schema.SchemaError, match=message):
        parse(source)


def test_components_need_an_entity_handle():
    source = (
        "from engine.api_gen.declarations import *\n"
        'api("test", version=0)\n'
        '@component("t:C", cpp="C", header="c.h")\nclass C:\n    x: f64\n'
    )
    with pytest.raises(schema.SchemaError, match="one handle within"):
        schema.parse(source)


def test_structs_take_natural_alignment():
    api = parse(
        """
        @struct
        class S:
            a: u32
            b: f64
            c: u32
            d: Vec3f
        """
    )
    (struct,) = api.structs
    assert [f.offset for f in struct.fields] == [0, 8, 16, 20]
    assert (struct.size, struct.align) == (32, 8)


def test_docstrings_follow_their_declarations():
    api = schema.parse(
        HEADER.replace(
            'header="e.h")\n',
            'header="e.h")\n"""A thing in the world."""\n',
        )
        + textwrap.dedent(
            """
            @struct
            class S:
                \"\"\"A pair.\"\"\"

                a: u32
                \"\"\"The first.\"\"\"
                b: u32
            """
        )
    )
    assert api.handles[1].doc == "A thing in the world."
    (struct,) = api.structs
    assert struct.doc == "A pair."
    assert [f.doc for f in struct.fields] == ["The first.", ""]


def test_components_get_accessors_by_kind():
    api = parse(
        """
        @component("t:Label", cpp="L", header="l.h")
        class Label:
            text: Str
            size: f64

        @component(cpp="P", header="p.h", derived=True)
        class Placed:
            x: f64
        """
    )
    names = [f.name for f in api.all_functions]
    assert names == [
        "last_error",
        "world_destroy",
        "label_get",
        "label_set",
        "label_get_text",
        "label_set_text",
        "label_has",
        "label_remove",
        "placed_get",
        "placed_has",
    ]


CONTAINERS = """
@component("t:Instances", cpp="I", header="i.h")
class Instances:
    offsets: List[Vec3d]
    materials: Map[u32, Entity]

@function(effects="read")
def near(world: World, points: List[Vec3d]) -> Map[u32, Entity]: ...
"""


def test_container_fields_are_reached_by_field_accessors():
    api = parse(CONTAINERS)
    (component,) = api.components
    assert component.value is None
    names = [f.name for f in api.all_functions if f.component is component]
    assert names == [
        "instances_get_offsets",
        "instances_set_offsets",
        "instances_get_materials",
        "instances_set_materials",
        "instances_has",
        "instances_remove",
    ]
    assert [t.name for t in api.containers] == [
        "List[Vec3d]",
        "Map[u32, Entity]",
    ]


def test_spans_pass_by_value_and_results_fill_a_caller_buffer():
    api = parse(CONTAINERS)
    near = next(f for f in api.functions if f.name == "near")
    assert c_header.c_params(near) == [
        ("VernonEngineWorld", "world"),
        ("VernonEngineSpan_Vec3d", "points"),
        ("VernonEngineEntry_u32_Entity *", "buffer"),
        ("uint64_t", "capacity"),
        ("uint64_t *", "size"),
    ]
    header = c_header.emit(api, "hash", "test")
    assert (
        "typedef struct VernonEngineEntry_u32_Entity {\n"
        "    uint32_t key;\n    VernonEngineEntity value;\n"
    ) in header
    assert (
        "    const VernonEngineEntry_u32_Entity *data;\n    uint64_t size;\n"
        "} VernonEngineSpan_Entry_u32_Entity;"
    ) in header
    (entry,) = manifest.describe(api)["containers"][1:]
    assert (entry["entry"]["size"], entry["entry"]["align"]) == (16, 8)
    assert [f["offset"] for f in entry["entry"]["fields"]] == [0, 8]


def test_containers_map_to_standard_containers():
    api = parse(CONTAINERS)
    near = next(f for f in api.functions if f.name == "near")
    assert cpp.param_type(near.params[1].type) == (
        "const std::vector<Eigen::Vector3d> &"
    )
    assert cpp.result_type(near.result) == "std::map<vernon::u32, E>"
    thunks = cpp.emit_thunks(api, "test")
    assert "row.materials = std::move(materials_value.unwrap());" in thunks
    assert (
        "static_assert(std::is_same_v<decltype(I::offsets), "
        "std::vector<Eigen::Vector3d>>);"
    ) in thunks
    stubs = python.emit_stubs(api, "test")
    assert (
        "def near(world: World, points: Sequence[Sequence[float]]) -> "
        "dict[int, Entity]:"
    ) in stubs


def test_enums_of_a_cpp_type_convert_by_value_in_components():
    api = parse(
        """
        @enum(cpp="ns::Shape", header="shape.h")
        class Shape:
            plane = 0
            double_arrow = 3

        @component("t:Shaped", cpp="S", header="s.h")
        class Shaped:
            shape: Shape
        """
    )
    thunks = cpp.emit_thunks(api, "test")
    assert (
        "static_assert(static_cast<vernon::i64>(ns::Shape::DoubleArrow) == 3);"
    ) in thunks
    assert "decltype(S::shape), ns::Shape>" in thunks
    header = cpp.emit_header(api, "test")
    assert '#include "shape.h"' in header
    assert (
        "case VERNON_ENGINE_SHAPE_PLANE:\n"
        "case VERNON_ENGINE_SHAPE_DOUBLE_ARROW:\n"
        "return Ok(static_cast<ns::Shape>(value));"
    ) in header
    codecs = scene.emit(api, "test")
    assert "void writeValue(SceneWriter &out, ns::Shape value);" in codecs


def test_path_fields_are_strings_that_scene_files_relocate():
    api = parse(
        """
        @component("t:Placed", cpp="P", header="p.h")
        class Placed:
            file: Path
            label: Str
        """
    )
    (component,) = api.components
    assert [m.type.kind for m in component.fields] == ["str", "str"]
    codecs = scene.emit(api, "test")
    assert "writePath(out, row.file);" in codecs
    assert "writeValue(out, row.label);" in codecs
    assert 'readPathField(in, value, "file", row.file)' in codecs
    assert 'readField(in, value, "label", row.label)' in codecs


def test_a_write_through_a_world_dependent_handle_checks_its_world():
    api = parse(
        """
        View = handle(
            "View", owned=True, depends_on=World, cpp="V", header="v.h"
        )

        @function(effects="io")
        def view_create(world: World) -> View: ...

        @function(effects="write")
        def view_step(view: View) -> None: ...
        """
    )
    thunks = cpp.emit_thunks(api, "test")
    assert "checkStructural(view_object.unwrap().get().world())" in thunks


def test_c_parameters_pass_large_values_by_pointer():
    api = parse(
        """
        @function(effects="read")
        def describe(world: World, at: Vec3d, scale: f64) -> Str: ...
        """
    )
    (function,) = api.functions
    assert c_header.c_params(function) == [
        ("VernonEngineWorld", "world"),
        ("const VernonEngineVec3d *", "at"),
        ("double", "scale"),
        ("char *", "buffer"),
        ("uint64_t", "capacity"),
        ("uint64_t *", "size"),
    ]
    assert api.symbol(function) == "vernon_engine_v0_describe"
