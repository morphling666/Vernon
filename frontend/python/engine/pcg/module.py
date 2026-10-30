"""Eager PCG modules.

A `Module` is a procedural operator with fixed parameters. Calling it runs its
`forward` at once, like a torch module: there is no graph, tracing or compile
step, so data-dependent Python control flow is fine. Composition is plain
attribute assignment; a module's attribute path from its root is its identity,
which names its timings, keys its memo entries, derives its seeds and
addresses its parameters in overrides.

What `__call__` adds around `forward` comes from the active `Cook`: timings
per path, opt-in memoization by content, and seeds from the cook seed, its
scope (e.g. the partition being baked) and the module path.

Modules are pure: a call's result depends only on the module's parameters,
its inputs and the cook's seed and scope. Parameters are set before cooking;
setting one during the module's own call raises.

A module with `grid` set runs over cells and gets its windowed inputs cut per
cell (window.py).
"""

from __future__ import annotations

import time
from collections.abc import Collection, Iterator, Mapping
from contextlib import contextmanager
from contextvars import ContextVar
from dataclasses import dataclass
from typing import Any, ClassVar

from engine.pcg.content import fingerprint
from engine.pcg.keys import stable_hash64
from engine.pcg.memo import Memo
from engine.pcg.window import windowed

_COOK: ContextVar[Cook | None] = ContextVar("pcg_cook", default=None)


class Module:
    """Subclasses define `forward` and keep parameters and submodules as
    attributes. Attributes starting with `_` are neither."""

    # Bump when `forward` changes its output for the same inputs, so memo
    # entries of the old behaviour are not reused.
    version: ClassVar[int] = 1
    # Memoize results by content; inputs and parameters must then be
    # fingerprintable (engine.pcg.content).
    memoize: ClassVar[bool] = False
    # The grid this module runs over, e.g. "leaf"; None for a module called
    # on whole values.
    grid: ClassVar[str | None] = None
    # Meters beyond a cell's bounds its windowed inputs keep; a parameter, so
    # an instance sets its own.
    halo: float = 0.0

    def forward(self, *args: Any, **kwargs: Any) -> Any:
        raise NotImplementedError(f"{type(self).__name__}.forward")

    def halo_of(self, *args: Any, **kwargs: Any) -> float:
        """The halo of a call, from its inputs before windowing: `halo`,
        unless the module's reach depends on them."""
        return self.halo

    def __call__(self, *args: Any, **kwargs: Any) -> Any:
        cook = _COOK.get()
        if cook is None:
            cook = Cook()
        return cook.run(self, args, kwargs)

    def __setattr__(self, name: str, value: Any) -> None:
        if self.__dict__.get("_cooking", 0):
            raise RuntimeError(
                f"{self.display_path}.{name} set while cooking; modules are "
                "pure, so set parameters before the call"
            )
        modules = self.__dict__.setdefault("_modules", {})
        if isinstance(value, Module):
            if value.__dict__.get("_parent") is not None:
                raise ValueError(
                    f"{type(value).__name__} at {value.display_path!r} already "
                    f"has a parent; a module has one path, so give "
                    f"{name!r} its own instance"
                )
        old = modules.pop(name, None)
        if old is not None:
            old.__dict__["_parent"] = None
        if isinstance(value, Module):
            value.__dict__["_parent"] = (self, name)
            modules[name] = value
        object.__setattr__(self, name, value)

    def __delattr__(self, name: str) -> None:
        old = self.__dict__.get("_modules", {}).pop(name, None)
        if old is not None:
            old.__dict__["_parent"] = None
        object.__delattr__(self, name)

    @property
    def path(self) -> str:
        """Dotted attribute path from the root; the root's is ""."""
        parts = []
        module = self
        while (parent := module.__dict__.get("_parent")) is not None:
            module, name = parent
            parts.append(name)
        return ".".join(reversed(parts))

    @property
    def display_path(self) -> str:
        return self.path or type(self).__name__

    def children(self) -> Mapping[str, Module]:
        return dict(self.__dict__.get("_modules", {}))

    def modules(self) -> Iterator[tuple[str, Module]]:
        """This module and its descendants, by path relative to this one."""
        yield "", self
        for name, child in self.__dict__.get("_modules", {}).items():
            for path, module in child.modules():
                yield (f"{name}.{path}" if path else name), module

    def module(self, path: str) -> Module:
        module = self
        for name in filter(None, path.split(".")):
            child = module.__dict__.get("_modules", {}).get(name)
            if child is None:
                raise KeyError(f"no module {name!r} in {module.display_path}")
            module = child
        return module

    def params(self) -> dict[str, Any]:
        modules = self.__dict__.get("_modules", {})
        return {
            name: value
            for name, value in vars(self).items()
            if not name.startswith("_") and name not in modules
        }

    def configure(self, overrides: Mapping[str, Any]) -> Module:
        """Sets parameters by dotted path, e.g. {"houses.max_floors": 3}.
        Only existing parameters can be set, so typos fail."""
        for dotted, value in overrides.items():
            owner, _, name = dotted.rpartition(".")
            module = self.module(owner)
            if name not in module.params():
                raise KeyError(
                    f"{module.display_path} has no parameter {name!r}; it has "
                    f"{sorted(module.params())}"
                )
            setattr(module, name, value)
        return self

    def __repr__(self) -> str:
        lines = [f"{type(self).__name__}()"]
        for path, module in self.modules():
            if path:
                depth = path.count(".") + 1
                name = path.rpartition(".")[2]
                lines.append(f"{'  ' * depth}{name}: {type(module).__name__}")
        return "\n".join(lines)


@dataclass
class Timing:
    calls: int = 0
    memo_hits: int = 0
    seconds: float = 0.0


@dataclass(frozen=True)
class Call:
    """A captured call: the arguments the module was called with (a grid
    module's before windowing, so `args[0]` are its cells) and its output."""

    args: tuple
    kwargs: dict
    out: Any


class Cook:
    """What modules called inside `active()` (or called directly) share.

    `scope` names what is being cooked, e.g. the partition's `CellKey`; it
    keys memo entries and seeds, so equal inputs in different scopes never
    share results. It holds `keys.stable_hash64` fields.

    `digest` fingerprints the outputs of the modules at these paths (all when
    True) into `digests`, one per call, so a test can pin each stage's output
    instead of only the tile bytes. `capture` keeps the calls of the modules
    at these paths in `captured`, for inspecting a stage."""

    def __init__(
        self,
        *,
        seed: int = 0,
        scope: tuple = (),
        memo: Memo | None = None,
        digest: bool | Collection[str] = False,
        capture: Collection[str] = (),
    ):
        self.seed = seed
        self.scope = tuple(scope)
        self.memo = memo
        self.timings: dict[str, Timing] = {}
        self.digests: dict[str, list[str]] = {}
        self.captured: dict[str, list[Call]] = {}
        self._digest = digest if isinstance(digest, bool) else set(digest)
        self._capture = set(capture)
        self._stack: list[Module] = []

    @staticmethod
    def current() -> Cook | None:
        return _COOK.get()

    @contextmanager
    def active(self) -> Iterator[Cook]:
        token = _COOK.set(self)
        try:
            yield self
        finally:
            _COOK.reset(token)

    def run(self, module: Module, args: tuple, kwargs: dict) -> Any:
        if _COOK.get() is not self:
            with self.active():
                return self.run(module, args, kwargs)
        path = module.display_path
        timing = self.timings.setdefault(path, Timing())
        timing.calls += 1
        key = None
        if module.memoize and self.memo is not None:
            key = self.key(module, args, kwargs)
            hit = self.memo.get(key)
            if hit is not None:
                timing.memo_hits += 1
                return self._record(path, args, kwargs, hit)
        self._stack.append(module)
        module.__dict__["_cooking"] = module.__dict__.get("_cooking", 0) + 1
        start = time.perf_counter()
        try:
            call_args, call_kwargs = args, kwargs
            if module.grid is not None:
                if not args:
                    raise TypeError(f"{path} runs over cells; pass them first")
                halo = float(module.halo_of(*args, **kwargs))
                rest, call_kwargs = windowed(args[0], halo, args[1:], kwargs)
                call_args = (args[0], *rest)
            out = module.forward(*call_args, **call_kwargs)
        finally:
            timing.seconds += time.perf_counter() - start
            module.__dict__["_cooking"] -= 1
            self._stack.pop()
        if key is not None:
            self.memo.put(key, out)
        return self._record(path, args, kwargs, out)

    def _record(self, path: str, args: tuple, kwargs: dict, out: Any) -> Any:
        if self._digest is True or (self._digest and path in self._digest):
            try:
                digest = fingerprint(out)
            except TypeError as error:
                raise TypeError(f"digest of {path}: {error}") from error
            self.digests.setdefault(path, []).append(digest)
        if path in self._capture:
            self.captured.setdefault(path, []).append(Call(args, kwargs, out))
        return out

    def key(self, module: Module, args: tuple, kwargs: dict) -> str:
        kind = type(module)
        return fingerprint(
            f"{kind.__module__}.{kind.__qualname__}",
            kind.version,
            module.path,
            module.params(),
            args,
            kwargs,
            self.scope,
        )

    def seed_of(self, module: Module, *salt: object) -> int:
        return stable_hash64(self.seed, *self.scope, module.path, *salt)

    def report(self) -> str:
        """Timings by path, slowest first; a parent's include its children."""
        rows = sorted(self.timings.items(), key=lambda kv: -kv[1].seconds)
        return "\n".join(
            f"{t.seconds * 1000.0:9.1f} ms  {t.calls:4d} calls  "
            f"{t.memo_hits:4d} hits  {path}"
            for path, t in rows
        )


def seed(*salt: object) -> int:
    """A 64-bit seed for the module being cooked: stable across runs and
    distinct per cook seed, scope, module path and `salt`."""
    cook = _COOK.get()
    if cook is None or not cook._stack:
        raise RuntimeError("pcg.seed() is only valid inside Module.forward")
    return cook.seed_of(cook._stack[-1], *salt)
