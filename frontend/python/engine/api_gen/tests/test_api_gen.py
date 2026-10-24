import textwrap

import pytest
from engine.api_gen import c_header, declarations, schema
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
            "a component field is",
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
        (
            'View = handle("View", owned=True, depends_on=World, cpp="V",'
            ' header="v.h")\n'
            '@function(effects="io")\ndef view_create() -> View: ...\n',
            "without the World it depends on",
        ),
        ("print(1)\n", "expected one api"),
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
