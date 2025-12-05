import ast
from dataclasses import dataclass
import enum
import inspect
import importlib
from shlex import join
import textwrap
from typing import Callable

from numpy import isin
from engine.serializer import ParamField
import engine.dsl.types as vn
from engine.dsl.generator import BaseGenerator, Scope
import networkx as nx

from engine.render.shader.library import ShaderLibrary


class GLSLGenerator(BaseGenerator):

    def __init__(self):
        super().__init__()
        self.scopes = []  # stack of dicts
        self.stage = None
        # global symboal table {module: {class: {name: dtype}}}
        self.global_sym = {}
        self.call_graph = nx.DiGraph()
        self.register_builtin()

    def add_module(self, module):
        if module.__name__ in self.imported_modules:
            print(f"module name already add={module.__name__}")
            return
        base_gen = BaseGenerator(module)
        source = textwrap.dedent(inspect.getsource(module))
        base_gen.visit(ast.parse(source))
        self.imported_modules.update(base_gen.imported_modules)
        self.imported_symbols.update(base_gen.imported_symbols)
        self.global_sym.setdefault(f"{module.__name__}", {})
        self.global_sym[module.__name__].setdefault("None", {})
        print(f"imported_modules={ self.imported_modules}")
        print(f"imported_symbols={ self.imported_symbols}")

    def get_stage_symbol_table(self, mod, cls, stage):
        return self.global_sym[mod][cls][stage]

    def register_builtin(self):
        self.global_sym.setdefault("builtin", {})
        self.global_sym["builtin"].setdefault("None", {})
        sym_table = self.global_sym["builtin"]["None"]
        sym_table["sin_float"] = Callable[[float], float]
        sym_table["cos_float"] = Callable[[float], float]
        sym_table["fract_float"] = Callable[[float], float]
        sym_table["sign_float"] = Callable[[float], float]
        sym_table["mod_float_float"] = Callable[[float, float], float]
        sym_table["texture_sampler2D_vec2"] = Callable[[vn.Texture2D, vn.vec2],
                                                       vn.vec4]
        sym_table["dot_vec2_vec2"] = Callable[[vn.vec2, vn.vec2], float]
        sym_table["dot_vec3_vec3"] = Callable[[vn.vec3, vn.vec3], float]
        sym_table["dot_vec4_vec4"] = Callable[[vn.vec4, vn.vec4], float]

        sym_table["length_vec2"] = Callable[[vn.vec2], float]
        sym_table["length_vec3"] = Callable[[vn.vec3], float]
        sym_table["length_vec4"] = Callable[[vn.vec4], float]

        sym_table["normalize_vec2"] = Callable[[vn.vec2], vn.vec2]
        sym_table["normalize_vec3"] = Callable[[vn.vec3], vn.vec3]
        sym_table["normalize_vec4"] = Callable[[vn.vec4], vn.vec4]

        sym_table["transpose_mat2"] = Callable[[vn.mat2], vn.mat2]
        sym_table["transpose_mat3"] = Callable[[vn.mat3], vn.mat3]
        sym_table["transpose_mat4"] = Callable[[vn.mat4], vn.mat4]

        sym_table["inverse_mat2"] = Callable[[vn.mat2], vn.mat2]
        sym_table["inverse_mat3"] = Callable[[vn.mat3], vn.mat3]
        sym_table["inverse_mat4"] = Callable[[vn.mat4], vn.mat4]
        # generate vector constructors
        for unique_name, callable_type in vn.constructor_vector_signatures(2):
            print(f"registering {unique_name} = {callable_type}")
            sym_table[unique_name] = callable_type
        for unique_name, callable_type in vn.constructor_vector_signatures(3):
            print(f"registering {unique_name} = {callable_type}")
            sym_table[unique_name] = callable_type
        for unique_name, callable_type in vn.constructor_vector_signatures(4):
            print(f"registering {unique_name} = {callable_type}")
            sym_table[unique_name] = callable_type
        for unique_name, callable_type in vn.swizzle_signatures(2):
            print(f"registering {unique_name} = {callable_type}")
            sym_table[unique_name] = callable_type
        for unique_name, callable_type in vn.swizzle_signatures(3):
            print(f"registering {unique_name} = {callable_type}")
            sym_table[unique_name] = callable_type
        for unique_name, callable_type in vn.swizzle_signatures(4):
            print(f"registering {unique_name} = {callable_type}")
            sym_table[unique_name] = callable_type
        # generate matrix constructors
        for unique_name, callable_type in vn.matrix_constructor_signatures(
                2, 2):
            print(f"registering {unique_name} = {callable_type}")
            sym_table[unique_name] = callable_type
        for unique_name, callable_type in vn.matrix_constructor_signatures(
                2, 3):
            print(f"registering {unique_name} = {callable_type}")
            sym_table[unique_name] = callable_type
        for unique_name, callable_type in vn.matrix_constructor_signatures(
                2, 4):
            print(f"registering {unique_name} = {callable_type}")
            sym_table[unique_name] = callable_type

        for unique_name, callable_type in vn.matrix_constructor_signatures(
                3, 2):
            print(f"registering {unique_name} = {callable_type}")
            sym_table[unique_name] = callable_type
        for unique_name, callable_type in vn.matrix_constructor_signatures(
                3, 3):
            print(f"registering {unique_name} = {callable_type}")
            sym_table[unique_name] = callable_type
        for unique_name, callable_type in vn.matrix_constructor_signatures(
                3, 4):
            print(f"registering {unique_name} = {callable_type}")
            sym_table[unique_name] = callable_type

        for unique_name, callable_type in vn.matrix_constructor_signatures(
                4, 2):
            print(f"registering {unique_name} = {callable_type}")
            sym_table[unique_name] = callable_type
        for unique_name, callable_type in vn.matrix_constructor_signatures(
                4, 3):
            print(f"registering {unique_name} = {callable_type}")
            sym_table[unique_name] = callable_type
        for unique_name, callable_type in vn.matrix_constructor_signatures(
                4, 4):
            print(f"registering {unique_name} = {callable_type}")
            sym_table[unique_name] = callable_type

    def emit_header(self, module, cls, stage, api):
        header = ""
        if api == "gl":
            header = "#version 330 core\n"

        elif api == "gles":
            header = "#version 300 es\n"
            header += "precision highp float;\n"
            header += "precision highp int;\n"

        i = 0
        stage_sym_table = self.global_sym[module][cls][stage]
        for name, dtype in stage_sym_table["input"].items():
            if stage == "vertex":
                header += f"layout (location = {i}) in {GLSLGenerator.type_name(dtype, name)};\n"
                i += 1
            elif stage == "fragment":
                header += f"in {GLSLGenerator.type_str(dtype)} {name};\n"
        for name, dtype in stage_sym_table["uniform"].items():
            header += f"uniform {GLSLGenerator.type_name(dtype, name)};\n"

        if stage == "vertex":
            for name, dtype in stage_sym_table["varying"].items():
                header += f"out {GLSLGenerator.type_name(dtype, name)};\n"
        elif stage == "fragment":
            for name, dtype in stage_sym_table["output"].items():
                header += f"out {GLSLGenerator.type_name(dtype, name)};\n"
        return header

    def register_global(self, mod, cls, name, member):
        dtype = getattr(member, "dtype")
        tag = getattr(member, "tag")
        stage = getattr(member, "stage")
        # {mod:{cls:{stage:{tag:{name:type}}}}}
        self.global_sym.setdefault(mod, {})
        self.global_sym[mod].setdefault(cls, {})
        self.global_sym[mod][cls].setdefault(stage, {})
        self.global_sym[mod][cls][stage].setdefault(tag, {})
        self.global_sym[mod][cls][stage][tag][name] = dtype

    def has_visited(self, func_node, module=""):
        # TODO get the true module name, this module name maybe alias
        if module == "vn":
            return True
        return self.call_graph.has_node(f"{module}_{func_node.id}")

    def set_stage(self, mod, cls, stage, prev_stage=None):
        self.stage = stage
        # copy varying fields to input fields
        if prev_stage is not None:
            self.global_sym[mod][cls][stage]["input"] = self.global_sym[mod][
                cls][prev_stage]["varying"]

    def push_scope(self, scope: Scope):
        self.scopes.append(scope)

    def pop_scope(self):
        self.scopes.pop()

    def current_scope(self):
        return self.scopes[-1]

    def lookup(self, name):
        # search from innermost outward
        scope = self.current_scope()
        for scope in reversed(self.scopes):
            symbol_table = scope.symbol_table
            if name in symbol_table:
                return symbol_table[name]
            elif scope.kind == "function":
                # stop at function boundry
                break
        if name in self.global_sym["builtin"]["None"]:
            return self.global_sym["builtin"]["None"][name]

        if scope.cls is None:
            cls_name = "None"
        else:
            cls_name = scope.cls.__name__
        if self.stage in self.global_sym[scope.module.__name__][cls_name]:
            for tag, sym_table in self.global_sym[
                    scope.module.__name__][cls_name][self.stage].items():
                if name in sym_table:
                    return sym_table[name]
        return None

    def declare(self, name, typ):
        scope = self.current_scope()
        scope.symbol_table[name] = typ

    def get_input_type(self, index):
        scope = self.current_scope()
        if index < len(scope.input_types):
            return scope.input_types[index]
        return None

    def current_module(self):
        if len(self.scopes) > 0:
            return self.current_scope().module
        return None

    @staticmethod
    def type_str(typ):
        if hasattr(typ, "type_str"):
            return typ.type_str()
        if hasattr(typ, "__name__"):
            return typ.__name__
        return str(typ)

    @staticmethod
    def type_name(typ, name):
        if hasattr(typ, "type_name"):
            return typ.type_name(name)
        if hasattr(typ, "__name__"):
            return f"{typ.__name__} {name}"
        return f"{str(typ)} {name}"

    @staticmethod
    def _deduce_type(left_type, right_type, op):
        # Addition/subtraction: only same types or scalar+vector/matrix
        if op in ("add", "sub"):
            # Same type
            if GLSLGenerator.type_str(left_type) == GLSLGenerator.type_str(
                    right_type):
                return left_type
            # float + vector/matrix
            if left_type == float:
                return right_type
            if right_type == float:
                return left_type
            # Not supported
            raise TypeError(
                f"Cannot {op} {GLSLGenerator.type_str(left_type)} and {GLSLGenerator.type_str(right_type)}"
            )

        # Multiplication
        if op == "mul":
            # Scalar * anything
            if GLSLGenerator.type_str(left_type) == "float":
                return right_type
            if GLSLGenerator.type_str(right_type) == "float":
                return left_type
            # Vector * Vector (component-wise)
            if GLSLGenerator.type_str(left_type) == GLSLGenerator.type_str(
                    right_type) and (
                        GLSLGenerator.type_str(left_type).startswith("vec") or
                        GLSLGenerator.type_str(left_type).startswith("mat")):
                return left_type
            # Matrix * Vector
            if GLSLGenerator.type_str(left_type).startswith(
                    "mat") and GLSLGenerator.type_str(right_type).startswith(
                        "vec"):
                # matN * vecN = vecN
                if GLSLGenerator.type_str(left_type)[
                        3:] == GLSLGenerator.type_str(right_type)[3:]:
                    return right_type
                # matMxN * vecN = vecM (GLSL: mat3x2 * vec2 = vec3)
                if "x" in GLSLGenerator.type_str(left_type):
                    m, n = GLSLGenerator.type_str(left_type)[3:].split("x")
                    if n == GLSLGenerator.type_str(right_type)[3:]:
                        # e.g. mat3x2 * vec2 = vec3
                        return getattr(vn, f"vec{m}")
            # Matrix * Matrix
            if GLSLGenerator.type_str(left_type).startswith(
                    "mat") and GLSLGenerator.type_str(right_type).startswith(
                        "mat"):
                # matN * matN = matN
                if GLSLGenerator.type_str(left_type) == GLSLGenerator.type_str(
                        right_type):
                    return left_type
                # matMxN * matNxP = matMxP
                if "x" in GLSLGenerator.type_str(
                        left_type) and "x" in GLSLGenerator.type_str(
                            right_type):
                    m, n = GLSLGenerator.type_str(left_type)[3:].split("x")
                    n2, p = GLSLGenerator.type_str(right_type)[3:].split("x")
                    if n == n2:
                        return getattr(vn, f"mat{m}x{p}")
            raise TypeError(
                f"Cannot multiply {GLSLGenerator.type_str(left_type)} and {GLSLGenerator.type_str(right_type)}"
            )

        # Division: only scalar/vector/matrix by scalar
        if op == "div":
            if right_type == float:
                return left_type
            raise TypeError(
                f"Cannot divide {GLSLGenerator.type_str(left_type)} by {GLSLGenerator.type_str(right_type)}"
            )

        raise NotImplementedError(f"Unknown op {op}")

    @staticmethod
    def add_type(left_type, right_type):
        return GLSLGenerator._deduce_type(left_type, right_type, "add")

    @staticmethod
    def mul_type(left_type, right_type):
        return GLSLGenerator._deduce_type(left_type, right_type, "mul")

    @staticmethod
    def div_type(left_type, right_type):
        return GLSLGenerator._deduce_type(left_type, right_type, "div")

    def lookup_function(self, name, mod_name=None):
        scope = self.current_scope()
        cur_mod = scope.module
        if mod_name is None:
            # local module or import from other module
            if name in self.imported_symbols[cur_mod.__name__]:
                full_name, module, func_obj = self.imported_symbols[
                    cur_mod.__name__][name]
                print(f"full_name={full_name}, module={module}")
            elif hasattr(cur_mod, name):
                func_obj = getattr(cur_mod, name)
                module = cur_mod
            else:
                raise ValueError(f"Function {name} not found")
        elif mod_name in self.imported_modules[
                cur_mod.__name__]:  # search in specific module
            full_name, module = self.imported_modules[
                cur_mod.__name__][mod_name]
            if hasattr(module, name):
                func_obj = getattr(module, name)
            else:
                raise ValueError(
                    f"Function {name} not found in module {full_name}")
        else:
            raise ValueError(f"Function {name} not found in module {mod_name}")

        # recursively import modules
        print(f"external cls typ={scope.cls}, module={module}")
        return func_obj, None, module

    def parse_function(self, member, input_types=[], cls=None, module=None):
        source = textwrap.dedent(inspect.getsource(member))
        tree = ast.parse(source)
        self.push_scope(Scope("function", input_types, cls, module))
        typ, code = self.visit(tree)
        self.pop_scope()

        return typ, code

    def visit_Module(self, node):
        for stmt in node.body:
            type, code = self.visit(stmt)
        return type, code

    def visit_FunctionDef(self, node):
        input_typs = []
        inputs = []
        for i, a in enumerate(node.args.args):
            if a.arg == "self":
                continue
            typ = self.get_input_type(i)
            self.declare(a.arg, typ)
            type_str = GLSLGenerator.type_str(typ)
            input_typs.append(type_str)
            inputs.append(f"{type_str} {a.arg}")
        # print(f"code={self.code}")
        unique_func_name = f"{node.name}_" + '_'.join(typ for typ in input_typs)
        # print(f"code={self.code}")
        body = "{\n"
        ret_typ = None
        for stmt in node.body:
            typ, cd = self.visit(stmt)
            body += cd
            print(f"function stmst={stmt}")
            if isinstance(stmt, ast.Return):
                ret_typ = typ
                print(f"ret_typ={ret_typ}")

        # if ret_typ is tuple or array, make function as 'void func(inout float a, inout Light lights[5])'
        real_ret_typ = ret_typ
        if isinstance(ret_typ, list):
            # [(name, type)]
            for idx, (name, typ) in enumerate(ret_typ):
                # create extra input names and add assign stmt
                body += f"extra_{idx} = {name};\n"
                inputs.append(
                    f"inout {GLSLGenerator.type_str(typ)} extra_{idx}")
            ret_typ = None
        elif hasattr(ret_typ, "size") and hasattr(ret_typ, "data_type"):
            print(f"array type={ret_typ.data_type()}, length={ret_typ.size()}")
            ret_typ = None

        body += "}\n"
        signature = f"{unique_func_name}({', '.join(input for input in inputs)})"
        ret_str = "void" if ret_typ is None else GLSLGenerator.type_str(ret_typ)

        signature = f"{ret_str} {signature}"
        code = f"{signature} {body}"
        print(f"code={code}")
        return real_ret_typ, code

    def visit_Call(self, node):
        func_node = node.func
        input_types = []
        inputs = []
        for arg in node.args:
            typ, cd = self.visit(arg)
            inputs.append(cd)
            input_types.append(typ)
        input_str = ', '.join(input for input in inputs)
        if isinstance(func_node, ast.Name):
            # simple function: foo()
            if self.has_visited(func_node):
                # function type
                cur_scope = self.current_scope()
                typ = self.global_sym[cur_scope.module][cur_scope.cls][
                    func_node.id]
            else:
                print(f"call func node={input_types}, func={func_node.id}")
                function, cls, module = self.lookup_function(func_node.id)
                self.add_module(module)
                typ, cd = self.parse_function(function, input_types, cls,
                                              module)
                # self.push_scope(Scope(None, "function", input_types, {}))
                # self.parse_function(func_node.id)
                # typ, cd = self.visit(func_node)
                # self.pop_scope()
            return typ, f"{func_node.id}({input_str})"
        elif isinstance(func_node, ast.Attribute):
            # attribute call: module.func() or obj.method()
            func_name = func_node.attr
            if isinstance(func_node.value, ast.Name):
                module_name = func_node.value.id
            else:
                # could be more complex (obj.field.method)
                module_name = self.expr(func_node.value)
            print(f"module_name={module_name},func_name={func_name}")
            if self.has_visited(func_name, module_name):
                # TODO: add module name to the function name
                unique_func_name = f"{func_name}_" + '_'.join(
                    GLSLGenerator.type_str(typ) for typ in input_types)
                print(f"unique_func_name={unique_func_name}")
                func_typ = self.lookup(unique_func_name)
                ret_typ = func_typ.__args__[-1]
                return ret_typ, f"{func_name}({input_str})"
            else:
                return self.visit(func_node)

    def visit_List(self, node):
        length = len(node.elts)
        code = []
        for elem in node.elts:
            typ, co = self.visit(elem)
            code.append(co)

        return vn.array(length, typ), f"[{length}]"

    def visit_Return(self, node):
        typ, code = self.visit(node.value)
        ret_str = "\n"
        if code and not isinstance(code, list):
            ret_str = f"return {code};\n"
        print(f"return typ={typ}, code={code}")
        return typ, ret_str

    def visit_Tuple(self, node):
        print(f"Visited a Tuple: {node}")
        elem_types = []
        elem_cd = []
        # Access the elements of the tuple (i.e., its "elts")
        for idx, element in enumerate(node.elts):
            typ, cd = self.visit(element)
            elem_types.append((cd, typ))
            elem_cd.append(cd)
            print(f"idx={idx}, Element typ={typ}, code={cd}")
            # print(f"  Element {idx}: {ast.dump(element)}")

        # Always call the parent class's visit method for the default behavior
        self.generic_visit(node)
        return elem_types, elem_cd

    def visit_If(self, node):
        test_typ, test_code = self.visit(node.test)
        body_code = ""
        for stmt in node.body:
            typ, code = self.visit(stmt)
            body_code += code
        code = f"if ({test_code}) {{\n{body_code}\n}}\n"
        return None, code

    def visit_Compare(self, node):
        left_typ, left_code = self.visit(node.left)
        comp_types = [left_typ]
        comp_codes = [left_code]
        for comp in node.comparators:
            comp_typ, comp_code = self.visit(comp)
            comp_types.append(comp_typ)
            comp_codes.append(comp_code)

        code = ""
        for i in range(len(node.ops)):
            if isinstance(node.ops[i], ast.Eq):
                code += f"({comp_codes[i]} == {comp_codes[i+1]})"
            elif isinstance(node.ops[i], ast.NotEq):
                code += f"({comp_codes[i]} != {comp_codes[i+1]})"
            elif isinstance(node.ops[i], ast.Lt):
                code += f"({comp_codes[i]} < {comp_codes[i+1]})"
            elif isinstance(node.ops[i], ast.LtE):
                code += f"({comp_codes[i]} <= {comp_codes[i+1]})"
            elif isinstance(node.ops[i], ast.Gt):
                code += f"({comp_codes[i]} > {comp_codes[i+1]})"
            elif isinstance(node.ops[i], ast.GtE):
                code += f"({comp_codes[i]} >= {comp_codes[i+1]})"
            if i < len(node.ops) - 1:
                code += "&&"
        return bool, code

    def visit_Assign(self, node):
        # TODO:unpack tuple
        # tar_types = []
        # targets = []
        # for target in node.targets:
        #     tar_typ, tar = self.visit(target)
        #     tar_types.append(tar_typ)
        #     targets.append(tar)
        print(f"target num={len(node.targets)}, target={node.targets[0]}")
        tar_typ, target = self.visit(node.targets[0])
        val_typ, value = self.visit(node.value)
        # tuple type, we should split in glsl
        if isinstance(val_typ, list):
            # target must be tuple too
            if isinstance(tar_typ, list):
                if len(tar_typ) == len(val_typ):
                    code = ""
                    print(f"target={target}")
                    for idx in range(len(tar_typ)):
                        v_na, v_typ = val_typ[idx]
                        t_na, t_typ = tar_typ[idx]
                        print(f"tar_typ={tar_typ[idx]}, val_typ={v_typ}")
                        if t_typ is None:
                            # declare variable
                            self.declare(target[idx], v_typ)
                            code += f"{GLSLGenerator.type_str(v_typ)} {target[idx]};\n"
                    if isinstance(node.value, ast.Call):
                        value = value.replace(")", ", ")
                        value += ', '.join(tar for tar in target) + ')'
                    code += f"{value};\n"
                    print(f"code={code}")
                    return None, code
                else:
                    raise TypeError(
                        f"Tuple length does not match, value len={len(val_typ)}, but target len={len(tar_typ)}"
                    )
            else:
                raise TypeError(f"Cannot assign Tuple to Non-Tuple")
        if tar_typ is None:
            # declare variable
            self.declare(target, val_typ)
        elif GLSLGenerator.type_str(tar_typ) != GLSLGenerator.type_str(val_typ):
            raise TypeError(
                f"Cannot assign {GLSLGenerator.type_str(val_typ)} to {GLSLGenerator.type_str(tar_typ)}"
            )
        print(f"assign: {GLSLGenerator.type_str(val_typ)} {target} = {value};")
        if tar_typ is None:
            return val_typ, f"{GLSLGenerator.type_str(val_typ)} {target} = {value};\n"
        else:
            return val_typ, f"{target} = {value};\n"

    def visit_Attribute(self, node):
        typ, code = self.visit(node.value)
        if code == "self":
            typ = self.lookup(node.attr)
            glsl_code = node.attr
        else:
            if code == "vn":
                if node.attr == "pi":
                    return float, "3.141592653589793"
                # can add more builtin value
            print(f"node value={node.value}")
            print(f"type={typ}, code={code}")
            unique_func_name = f"{GLSLGenerator.type_str(typ)}_{node.attr}"
            print(f"unique_func_name={unique_func_name}")
            callable_typ = self.lookup(unique_func_name)
            typ = callable_typ.__args__[-1]
            glsl_code = f"{code}.{node.attr}"
        print(
            f"attribute: type={GLSLGenerator.type_str(typ)}, code={code}, attr={node.attr}"
        )
        return typ, glsl_code

    def visit_Name(self, node):
        # Lookup type info from symbol table or annotations
        typ = self.lookup(node.id)
        print(f"name: {node.id}")
        return typ, node.id

    def visit_Constant(self, node):
        print(f"constant node={node.value}")
        typ = type(node.value)
        return typ, str(node.value)

    def visit_Expression(self, node):
        typ, code = self.visit(node.body)
        print(f"expression: {code}")
        return typ, code

    def visit_Expr(self, node):
        typ, code = self.visit(node.value)
        print(f"expr: {code}")
        return typ, code

    def visit_UnaryOp(self, node):
        op_str = ""
        if isinstance(node.op, ast.USub):
            op_str = "-"
        elif isinstance(node.op, ast.UAdd):
            op_str = ""
        else:
            raise Exception(f"Unsupported UnaryOp {node.op}")
        typ, cd = self.visit(node.operand)
        return typ, f"{op_str}{cd}"

    def visit_BinOp(self, node):
        left_typ, left_cd = self.visit(node.left)
        right_typ, right_cd = self.visit(node.right)
        op_str = "unknown"
        if isinstance(node.op, ast.Add):
            typ = GLSLGenerator.add_type(left_typ, right_typ)
            op_str = "+"
        elif isinstance(node.op, ast.Sub):
            typ = GLSLGenerator.add_type(left_typ, right_typ)
            op_str = "-"
        elif isinstance(node.op, ast.Mult):
            typ = GLSLGenerator.mul_type(left_typ, right_typ)
            op_str = "*"
        elif isinstance(node.op, ast.MatMult):
            typ = GLSLGenerator.mul_type(left_typ, right_typ)
            op_str = "*"
        elif isinstance(node.op, ast.Div):
            typ = GLSLGenerator.div_type(left_typ, right_typ)
            op_str = "/"
        print(f"binop: ({left_cd} {op_str} {right_cd})")
        return typ, f"({left_cd} {op_str} {right_cd})"


def emit_code(shader_lib, api="gl"):
    glsl_gen = GLSLGenerator()

    for name, shader_cls in shader_lib._shaders.items():
        # add module
        module = inspect.getmodule(shader_cls)
        glsl_gen.add_module(module)
        for cls in reversed(shader_cls.__mro__):
            for name, member in cls.__dict__.items():
                # register global members
                if isinstance(member, ParamField):
                    # It's one of your uniform/input/output parameters
                    valid = hasattr(member, "dtype") or hasattr(
                        member, "tag") or hasattr(member, "stage")
                    if valid:
                        glsl_gen.register_global(module.__name__,
                                                 shader_cls.__name__, name,
                                                 member)
                    else:
                        raise Exception("Missing dtype/tag/stage")

        stage = None
        for cls in reversed(shader_cls.__mro__):
            # vertex stage
            if "vertex_shader" in cls.__dict__:
                # It's a method (instance, static, or classmethod)
                member = cls.__dict__["vertex_shader"]
                glsl_gen.set_stage(module.__name__, shader_cls.__name__,
                                   "vertex")
                typ, code = glsl_gen.parse_function(member, [], shader_cls,
                                                    module)

                header = glsl_gen.emit_header(module.__name__,
                                              shader_cls.__name__, "vertex",
                                              api)
                with open(f"{shader_cls.__name__}.vert", "w") as f:
                    f.write(header + '\n' + code)

                stage = "vertex"

            # fragment stage
            if "fragment_shader" in cls.__dict__:
                # It's a method (instance, static, or classmethod)
                member = cls.__dict__["fragment_shader"]
                glsl_gen.set_stage(module.__name__, shader_cls.__name__,
                                   "fragment", stage)
                typ, code = glsl_gen.parse_function(member, [], shader_cls,
                                                    module)
                # source = textwrap.dedent(inspect.getsource(member))
                # tree = ast.parse(source)
                # glsl_gen.set_stage("fragment", stage)
                # glsl_gen.push_scope(Scope("function", [], shader_cls, module))
                # typ, code = glsl_gen.visit(tree)
                # glsl_gen.pop_scope()
                header = glsl_gen.emit_header(module.__name__,
                                              shader_cls.__name__, "fragment",
                                              api)
                with open(f"{shader_cls.__name__}.frag", "w") as f:
                    f.write(header + '\n' + code)

                stage = "fragment"
            # TODO: support more stages in modern API


if __name__ == "__main__":
    emit_code(ShaderLibrary, "gles")
    # for stage, code in glsl.items():
    #     print(f"// --- {stage} ---")
    #     print(code)
