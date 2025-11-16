from multiprocessing import parent_process
import numpy as np
import typing
from typing import Callable


def get_unique_type(cls):
    # If it's a builtin, use its name directly
    if cls.__module__ == "builtins":
        return cls.__name__  # int, float, etc.

    # Otherwise, prepend module
    module = cls.__module__.replace('.', '_')
    return f"{module}_{cls.__name__}"


# ---------- Types & fields ----------
def is_numeric(dtype):
    return np.issubdtype(np.dtype(dtype), np.number)


def vector(n, dtype=float):

    class Vector(np.ndarray):

        def __new__(cls, *args):
            """
            GLSL-like Vector (vec2, vec3, vec4)
            n: number of components
            args: scalars, lists, or other Vector instances
            """

            assert is_numeric(dtype), "Vector dtype must be numeric"
            components = []
            for arg in args:
                if isinstance(arg, Vector) or isinstance(arg, np.ndarray):
                    components.extend(arg.tolist())
                else:
                    components.extend(np.array(arg).tolist())
            # broadcast
            if len(components) == 1:
                components = [components[0]] * n
            if len(components) != n:
                raise ValueError(
                    f"Expected {n} components, got {len(components)}")

            data = np.array(components, dtype=dtype)
            return np.asarray(data).view(cls)

        @classmethod
        def type_str(cls):
            return f"vec{n}"

        @staticmethod
        def type_name(name):
            return f"vec{n} {name}"

    return Vector


def constructor_vector_signatures(n):
    # Each tuple: (type_name, num_components, type_obj)
    type_defs = [
        ("float", 1, float),
    ]
    for i in range(2, n + 1):
        type_defs.append((f"vec{i}", i, vector(i)))
    results = []

    def backtrack(current_types, current_objs, total):
        if total == n:
            # Build unique function name
            unique_name = f"vec{n}_" + "_".join(current_types)
            # Build Callable type
            callable_args = tuple(obj for obj in current_objs)
            # Return type is this Vector class
            callable_type = Callable[[*callable_args], vector(n)]
            results.append((unique_name, callable_type))
            return
        if total > n:
            return
        for tname, tsize, tobj in type_defs:
            current_types.append(tname)
            current_objs.append(tobj)
            backtrack(current_types, current_objs, total + tsize)
            current_types.pop()
            current_objs.pop()

    backtrack([], [], 0)
    # Also add the single-float broadcast constructor
    unique_name = f"vec{n}_float"
    callable_type = Callable[[float], vector(n)]
    results.append((unique_name, callable_type))

    return results


def _swizzle_signatures_with_style(n, style):
    # style: 'xyzw' or 'rgba'
    if style == 'xyzw':
        chars = 'xyzw'[:n]
    elif style == 'rgba':
        chars = 'rgba'[:n]
    else:
        raise ValueError("Unknown style")
    results = []
    # Generate all swizzle patterns of length 1 to n
    for length in range(1, n + 1):

        def backtrack(current):
            if len(current) == length:
                swizzle = ''.join(current)
                # Return type: float if length 1, else vector(length)
                if length == 1:
                    ret_type = float
                else:
                    ret_type = vector(length)
                unique_name = f"vec{n}_{swizzle}"
                # Callable: takes self (vecN), returns ret_type
                callable_type = Callable[[vector(n)], ret_type]
                results.append((unique_name, callable_type))
                return
            for c in chars:
                current.append(c)
                backtrack(current)
                current.pop()

        backtrack([])
    return results


def swizzle_signatures(n):
    return _swizzle_signatures_with_style(
        n, 'xyzw') + _swizzle_signatures_with_style(n, 'rgba')


def matrix(m, n, dtype=float):

    class Matrix(np.ndarray):

        def __new__(cls, data=None, dtype=np.float32):
            if data is None:
                obj = np.zeros((m, n), dtype=dtype)
            else:
                obj = np.array(data, dtype=dtype).view(cls)
            return obj

        @classmethod
        def type_str(cls):
            return f"mat{m}{n}" if m != n else f"mat{n}"

    return Matrix


def matrix_constructor_signatures(m, n):
    signatures = []

    # 1. No-argument
    mat_type_str = f"mat{m}x{n}" if m != n else f"mat{n}"
    signatures.append((f"{mat_type_str}_", Callable[[], matrix(m, n)]))

    # 2. Single scalar
    signatures.append((f"{mat_type_str}_float", Callable[[float],
                                                         matrix(m, n)]))

    # 3. Matrix (all possible matPxQ)
    for p in range(2, 5):
        for q in range(2, 5):
            pq_mat_type_str = f"mat{p}x{q}" if p != q else f"mat{q}"
            signatures.append(
                (f"{mat_type_str}_{pq_mat_type_str}", Callable[[matrix(p, q)],
                                                               matrix(m, n)]))

    # 4. Column vectors
    if n > 1:
        vec_type = vector(m)
        vec_type_str = vec_type.type_str()
        col_args = ', '.join([vec_type_str] * n)
        signatures.append((f"{mat_type_str}_" + '_'.join([vec_type_str] * n),
                           Callable[[*[vec_type for _ in range(n)]],
                                    matrix(m, n)]))

    # 5. Scalars (M*N arguments)
    scalar_args = ', '.join(['float'] * (m * n))
    signatures.append((f"{mat_type_str}_" + '_'.join(['float'] * (m * n)),
                       Callable[[*[float for _ in range(m * n)]],
                                matrix(m, n)]))

    return signatures


def array(n, dtype=float):

    class Array(np.ndarray):

        def __new__(cls, *args):
            if is_numeric(dtype):
                obj = np.array(args, dtype=dtype).view(cls)
            else:
                obj = np.array(args, dtype=object).view(cls)
            return obj

        @staticmethod
        def size():
            return n

        @staticmethod
        def data_type():
            return dtype

        @staticmethod
        def type_name(name):
            return f"{dtype.__name__} {name}[{n}]"

    return Array


pi = np.pi

vec2 = vector(2)
vec3 = vector(3)
vec4 = vector(4)

mat2 = matrix(2, 2)
mat2x3 = matrix(2, 3)
mat2x4 = matrix(2, 4)
mat3x2 = matrix(3, 2)
mat3 = matrix(3, 3)
mat3x4 = matrix(3, 4)
mat4x2 = matrix(4, 2)
mat4x3 = matrix(4, 3)
mat4 = matrix(4, 4)


class Texture2D:

    @classmethod
    def type_str(cls):
        return f"sampler2D"


def dot(a, b):
    return np.dot(a, b)


def normalize(v):
    return v / np.linalg.norm(v)


def fract(x):
    return np.modf(x)[0]  # returns fractional part


def floor(x):
    return np.floor(x)  # returns fractional part


def sin(v):
    return np.sin(v)


def cos(v):
    return np.cos(v)


def tan(v):
    return np.tan(v)


def acos(v):
    return np.acos(v)


def asin(v):
    return np.asin(v)


def sinh(v):
    return np.sinh(v)


def cosh(v):
    return np.cosh(v)


def asinh(v):
    return np.asinh(v)


def acosh(v):
    return np.acosh(v)


def exp(v):
    return np.exp(v)


def pow(v):
    return np.pow(v)


def cross(a, b):
    return np.cross(a, b)


def mod(x1, x2):
    return np.mod(x1, x2)


def sign(x):
    return np.sign(x)


def clamp(x, lower_bound, upper_bound):
    return np.max(lower_bound, np.min(upper_bound, x))


def texture(sampler, coord):
    pass
