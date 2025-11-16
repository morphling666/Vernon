import ast
from dataclasses import dataclass
import inspect
import importlib
from shlex import join
import textwrap
from typing import Callable
from engine.serializer import ParamField
import engine.types as vn
import networkx as nx


# ---------- Types & fields ----------
class Function:

    def __init__(self, name, input_types, ret_type=None, cls=None, module=None):
        self.name = name
        self.input_types = input_types
        self.ret_type = ret_type
        self.cls = cls
        self.module = module

    def unique_name(self):
        """
        def func(a: vec3, b :float) will be 'func_vec3_float'
        def func() still 'func'
        """
        if len(self.input_types) > 0:
            return f"{self.name}_" + '_'.join(
                vn.get_unique_type(input) for input in self.input_types)
        return self.name

    def get_input_type(self, index):
        if index < len(self.input_types):
            return self.input_types[index]
        return None

    def get_return_type(self):
        return self.ret_type


class Scope:

    def __init__(self, kind, input_types=[], cls=None, module=None):
        self.module = module
        self.cls = cls
        # maybe function/if/while/for
        self.kind = kind
        self.input_types = input_types
        self.symbol_table = {}


# ---------- Codegen (very simplified GLSL) ----------
class BaseGenerator(ast.NodeVisitor):

    def __init__(self, module=None):
        # module/ module members
        self.imported_modules = {}
        self.imported_symbols = {}
        self.module = module
        if module is not None:
            self.imported_modules.setdefault(module.__name__, {})
            self.imported_symbols.setdefault(module.__name__, {})

    def visit_Import(self, node):
        for alias in node.names:
            module = importlib.import_module(alias.name)
            asname = alias.asname or alias.name
            print(f"Import: alias ={asname}, name={alias.name}")
            # {alias name: {full_name, module, obj}}
            self.imported_modules[self.module.__name__][asname] = (alias.name,
                                                                   module)
        return None, ""

    def visit_ImportFrom(self, node):
        module = importlib.import_module(node.module)
        for alias in node.names:
            obj = getattr(module, alias.name)
            asname = alias.asname or alias.name
            print(
                f"ImporFromt: alias ={asname}, full_name={node.module}.{alias.name}"
            )
            self.imported_symbols[self.module.__name__][asname] = (
                f"{node.module}.{alias.name}", module, obj)
        return None, ""
