import ast
import inspect
import importlib
import textwrap
from typing import Callable
from engine.serializer import ParamField
import engine.types as vn
import networkx as nx

# ---------- Types & fields ----------

# ---------- Shader base class ----------

# class ShaderMeta(type):
#     """Metaclass to collect ParamFields"""

#     def __new__(mcls, name, bases, dct):
#         params = {}
#         for k, v in dct.items():
#             if isinstance(v, ParamField):
#                 params[k] = v
#         dct["_params"] = params
#         return super().__new__(mcls, name, bases, dct)

# class Shader(metaclass=ShaderMeta):
#     pass


# ---------- Codegen (very simplified GLSL) ----------
class BaseGenerator(ast.NodeVisitor):

    def __init__(self):
        # module/ module members
        self.imports = {}

    def visit_Import(self, node):
        for alias in node.names:
            module = importlib.import_module(alias.name)
            asname = alias.asname or alias.name
            print(f"Import: alias ={asname}, name={alias.name}")
            self.imports[asname] = (alias.name, module)
        return None, ""

    def visit_ImportFrom(self, node):
        module = importlib.import_module(node.module)
        for alias in node.names:
            obj = getattr(module, alias.name)
            asname = alias.asname or alias.name
            print(f"ImporFromt: alias ={asname}, name={alias.name}")
            self.imports[asname] = (f"{node.module}.{alias.name}", obj)
        return None, ""


class GLSLGenerator(ast.NodeVisitor):

    def __init__(self):
        # super().__init__()
        self.scopes = []  # stack of dicts
        self.stage = None
        # {stage: {tag: {name: dtype}}}
        self.global_scope = {}
        self.call_graph = nx.DiGraph()
        self.register_builtin()

    def register_builtin(self):
        self.global_scope.setdefault("builtin", {})
        self.global_scope["builtin"].setdefault("function", {})
        self.global_scope["builtin"]["function"]["sin_float"] = Callable[
            [float], float]
        self.global_scope["builtin"]["function"]["cos_float"] = Callable[
            [float], float]
        self.global_scope["builtin"]["function"]["fract_float"] = Callable[
            [float], float]
        self.global_scope["builtin"]["function"]["dot_vec2"] = Callable[
            [vn.vec2, vn.vec2], float]
        self.global_scope["builtin"]["function"]["dot_vec3"] = Callable[
            [vn.vec3, vn.vec3], float]
        self.global_scope["builtin"]["function"]["dot_vec4"] = Callable[
            [vn.vec4, vn.vec4], float]

        self.global_scope["builtin"]["function"]["length_vec2"] = Callable[
            [vn.vec2], float]
        self.global_scope["builtin"]["function"]["length_vec3"] = Callable[
            [vn.vec3], float]
        self.global_scope["builtin"]["function"]["length_vec4"] = Callable[
            [vn.vec4], float]

        self.global_scope["builtin"]["function"]["normalize_vec2"] = Callable[
            [vn.vec2], vn.vec2]
        self.global_scope["builtin"]["function"]["normalize_vec3"] = Callable[
            [vn.vec3], vn.vec3]
        self.global_scope["builtin"]["function"]["normalize_vec4"] = Callable[
            [vn.vec4], vn.vec4]

        self.global_scope["builtin"]["function"]["transpose_mat2"] = Callable[
            [vn.mat2], vn.mat2]
        self.global_scope["builtin"]["function"]["transpose_mat3"] = Callable[
            [vn.mat3], vn.mat3]
        self.global_scope["builtin"]["function"]["transpose_mat4"] = Callable[
            [vn.mat4], vn.mat4]

        self.global_scope["builtin"]["function"]["inverse_mat2"] = Callable[
            [vn.mat2], vn.mat2]
        self.global_scope["builtin"]["function"]["inverse_mat3"] = Callable[
            [vn.mat3], vn.mat3]
        self.global_scope["builtin"]["function"]["inverse_mat4"] = Callable[
            [vn.mat4], vn.mat4]
        # generate vector constructors
        for unique_name, callable_type in vn.constructor_vector_signatures(2):
            print(f"registering {unique_name} = {callable_type}")
            self.global_scope["builtin"]["function"][
                unique_name] = callable_type
        for unique_name, callable_type in vn.constructor_vector_signatures(3):
            print(f"registering {unique_name} = {callable_type}")
            self.global_scope["builtin"]["function"][
                unique_name] = callable_type
        for unique_name, callable_type in vn.constructor_vector_signatures(4):
            print(f"registering {unique_name} = {callable_type}")
            self.global_scope["builtin"]["function"][
                unique_name] = callable_type
        for unique_name, callable_type in vn.swizzle_signatures(2):
            print(f"registering {unique_name} = {callable_type}")
            self.global_scope["builtin"]["function"][
                unique_name] = callable_type
        for unique_name, callable_type in vn.swizzle_signatures(3):
            print(f"registering {unique_name} = {callable_type}")
            self.global_scope["builtin"]["function"][
                unique_name] = callable_type
        for unique_name, callable_type in vn.swizzle_signatures(4):
            print(f"registering {unique_name} = {callable_type}")
            self.global_scope["builtin"]["function"][
                unique_name] = callable_type
        # generate matrix constructors
        for unique_name, callable_type in vn.matrix_constructor_signatures(
                2, 2):
            print(f"registering {unique_name} = {callable_type}")
            self.global_scope["builtin"]["function"][
                unique_name] = callable_type
        for unique_name, callable_type in vn.matrix_constructor_signatures(
                2, 3):
            print(f"registering {unique_name} = {callable_type}")
            self.global_scope["builtin"]["function"][
                unique_name] = callable_type
        for unique_name, callable_type in vn.matrix_constructor_signatures(
                2, 4):
            print(f"registering {unique_name} = {callable_type}")
            self.global_scope["builtin"]["function"][
                unique_name] = callable_type

        for unique_name, callable_type in vn.matrix_constructor_signatures(
                3, 2):
            print(f"registering {unique_name} = {callable_type}")
            self.global_scope["builtin"]["function"][
                unique_name] = callable_type
        for unique_name, callable_type in vn.matrix_constructor_signatures(
                3, 3):
            print(f"registering {unique_name} = {callable_type}")
            self.global_scope["builtin"]["function"][
                unique_name] = callable_type
        for unique_name, callable_type in vn.matrix_constructor_signatures(
                3, 4):
            print(f"registering {unique_name} = {callable_type}")
            self.global_scope["builtin"]["function"][
                unique_name] = callable_type

        for unique_name, callable_type in vn.matrix_constructor_signatures(
                4, 2):
            print(f"registering {unique_name} = {callable_type}")
            self.global_scope["builtin"]["function"][
                unique_name] = callable_type
        for unique_name, callable_type in vn.matrix_constructor_signatures(
                4, 3):
            print(f"registering {unique_name} = {callable_type}")
            self.global_scope["builtin"]["function"][
                unique_name] = callable_type
        for unique_name, callable_type in vn.matrix_constructor_signatures(
                4, 4):
            print(f"registering {unique_name} = {callable_type}")
            self.global_scope["builtin"]["function"][
                unique_name] = callable_type

    def emit_header(self, stage, api):
        header = ""
        if api == "gl":
            header = "#version 330 core\n"

        elif api == "gles":
            header = "#version 300 es\n"
            header += "precision highp float;\n"
            header += "precision highp int;\n"

        i = 0
        for name, dtype in self.global_scope[stage]["input"].items():
            if stage == "vertex":
                header += f"layout (location = {i}) in {GLSLGenerator.type_name(dtype, name)};\n"
                i += 1
            elif stage == "fragment":
                header += f"in {GLSLGenerator.type_str(dtype)} {name};\n"
        for name, dtype in self.global_scope[stage]["uniform"].items():
            header += f"uniform {GLSLGenerator.type_name(dtype, name)};\n"

        if stage == "vertex":
            for name, dtype in self.global_scope[stage]["varying"].items():
                header += f"out {GLSLGenerator.type_name(dtype, name)};\n"
        elif stage == "fragment":
            for name, dtype in self.global_scope[stage]["output"].items():
                header += f"out {GLSLGenerator.type_name(dtype, name)};\n"
        return header

    def register_global(self, name, member):
        dtype = getattr(member, "dtype")
        tag = getattr(member, "tag")
        stage = getattr(member, "stage")
        self.global_scope.setdefault(stage, {})
        self.global_scope[stage].setdefault(tag, {})
        self.global_scope[stage][tag][name] = dtype

    def has_visited(self, func_node, module=""):
        # TODO get the true module name, this module name maybe alias
        if module == "vn":
            return True
        return self.call_graph.has_node(f"{module}_{func_node.id}")

    def set_stage(self, stage, prev_stage=None):
        self.stage = stage
        # copy varying fields to input fields
        if prev_stage is not None:
            self.global_scope[stage]["input"] = self.global_scope[prev_stage][
                "varying"]

    def push_scope(self, type_str, inputs=[]):
        self.scopes.append((type_str, inputs, {}))

    def pop_scope(self):
        self.scopes.pop()

    def current_scope(self):
        return self.scopes[-1]

    def lookup(self, name):
        # search from innermost outward
        for scope in reversed(self.scopes):
            type_str, inputs, symbol_table = scope
            if name in symbol_table:
                return symbol_table[name]
            elif type_str == "function":
                # stop at function boundry
                break
        for tag, sym_table in self.global_scope["builtin"].items():
            if name in sym_table:
                return sym_table[name]

        for tag, sym_table in self.global_scope[self.stage].items():
            if name in sym_table:
                return sym_table[name]
        return None

    def declare(self, name, typ):
        type_str, inputs, symbol_table = self.current_scope()
        symbol_table[name] = typ

    def get_input_type(self, index):
        type_str, inputs, symbol_table = self.current_scope()
        if index < len(inputs):
            return inputs[index]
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
            if left_type == right_type:
                return left_type
            # float + vector/matrix
            if left_type == float and hasattr(right_type, "type_str"):
                return right_type
            if right_type == float and hasattr(left_type, "type_str"):
                return left_type
            # Not supported
            raise TypeError(
                f"Cannot {op} {GLSLGenerator.type_str(left_type)} and {GLSLGenerator.type_str(right_type)}"
            )

        # Multiplication
        if op == "mul":
            # Scalar * anything
            if left_type == float and hasattr(right_type, "type_str"):
                return right_type
            if right_type == float and hasattr(left_type, "type_str"):
                return left_type
            # Vector * Vector (component-wise)
            if left_type == right_type and (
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

    def parse_function(self, name):
        real_name, func_obj = self.imports[name]
        source = textwrap.dedent(inspect.getsource(func_obj))
        tree = ast.parse(source)
        typ, code = self.visit(tree)
        print("external func typ={typ}, code={code}")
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
        unique_func_name = f"{node.name}_" + '_'.join(
            type for typ in input_typs)
        signature = f"{unique_func_name}({', '.join(input for input in inputs)})"
        # print(f"code={self.code}")
        body = "{\n"
        ret_typ = None
        for stmt in node.body:
            typ, cd = self.visit(stmt)
            body += cd
            if isinstance(stmt, ast.Return):
                ret_typ = typ
        body += "}\n"
        ret_str = "void" if ret_typ is None else GLSLGenerator.type_str(ret_typ)
        signature = f"{ret_str} {signature}"
        code = f"{signature} {body}"
        print(f"code={code}")
        return ret_typ, code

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
                typ = self.global_scope[self.stage]["function"][func_node.id]
            else:
                print("call func node")
                self.push_scope("function", inputs)
                # self.parse_function(func_node.id)
                typ, cd = self.visit(func_node)
                self.pop_scope()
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
                func_typ = self.lookup(unique_func_name)
                ret_typ = func_typ.__args__[-1]
                return ret_typ, f"{func_name}({input_str})"
            else:
                return self.visit(func_node)

    def visit_Return(self, node):
        print(f"return node={node.value}")
        typ, code = self.visit(node.value)
        ret_str = "\n"
        if code:
            ret_str = f"return {code};\n"
        return typ, ret_str

    def visit_Assign(self, node):
        # TODO:unpack tuple
        tar_typ, target = self.visit(node.targets[0])
        val_typ, value = self.visit(node.value)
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


class GeneratorFactory:
    _generators = {}

    @classmethod
    def register(cls, api, target_cls):
        cls.generators_[api] = target_cls

    def get_generator(cls, api):
        return cls._generators[api]

    @staticmethod
    def emit_code(shader_cls, api="gl"):
        gen = GLSLGenerator()
        # base_gen = BaseGenerator()
        # filename = inspect.getfile(shader_cls)
        # with open(filename, "r") as f:
        #     tree = ast.parse(f.read(), filename)
        #     base_gen.visit(tree)
        # gen.imports = base_gen.imports
        for cls in reversed(shader_cls.__mro__):
            for name, member in cls.__dict__.items():
                # register global members
                if isinstance(member, ParamField):
                    # It's one of your uniform/input/output parameters
                    valid = hasattr(member, "dtype") or hasattr(
                        member, "tag") or hasattr(member, "stage")
                    if valid:
                        gen.register_global(name, member)
                    else:
                        raise Exception("Missing dtype/tag/stage")

        stage = None
        for cls in reversed(shader_cls.__mro__):
            # vertex stage
            if "vertex_shader" in cls.__dict__:
                # It's a method (instance, static, or classmethod)
                member = cls.__dict__["vertex_shader"]
                source = textwrap.dedent(inspect.getsource(member))
                tree = ast.parse(source)
                gen.set_stage("vertex")
                gen.push_scope("function")
                typ, code = gen.visit(tree)
                gen.pop_scope()

                header = gen.emit_header("vertex", api)
                with open(f"{shader_cls.__name__}.vert", "w") as f:
                    f.write(header + '\n' + code)

                stage = "vertex"

            # fragment stage
            if "fragment_shader" in cls.__dict__:
                # It's a method (instance, static, or classmethod)
                member = cls.__dict__["fragment_shader"]
                source = textwrap.dedent(inspect.getsource(member))
                tree = ast.parse(source)
                gen.set_stage("fragment", stage)
                gen.push_scope("function")
                typ, code = gen.visit(tree)
                gen.pop_scope()
                header = gen.emit_header("fragment", api)
                with open(f"{shader_cls.__name__}.frag", "w") as f:
                    f.write(header + '\n' + code)

                stage = "fragment"
            # TODO: support more stages in modern API


class Shader:
    jit_cls_ = {}

    @classmethod
    def jit(cls, shader_cls):
        cls.jit_cls_[shader_cls.__name__] = shader_cls
        # srcs = {}
        # for name, fn in inspect.getmembers(shader_cls, inspect.isfunction):
        #     source = textwrap.dedent(inspect.getsource(fn))
        #     tree = ast.parse(source)
        #     gen = GLSLGenerator()
        #     gen.visit(tree)
        #     srcs[name] = "\n".join(gen.code)
        # return srcs
