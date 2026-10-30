from dataclasses import dataclass

import numpy as np
import pytest
from engine.pcg.content import fingerprint
from engine.pcg.grid import CellKey
from engine.pcg.memo import Memo
from engine.pcg.module import Cook, Module, seed
from engine.pcg.window import Cell


class Scale(Module):
    memoize = True

    def __init__(self, factor: float):
        self.factor = factor

    def forward(self, points: np.ndarray) -> np.ndarray:
        return points * self.factor


class Jitter(Module):
    def __init__(self, amount: float):
        self.amount = amount

    def forward(self, points: np.ndarray) -> np.ndarray:
        rng = np.random.default_rng(seed())
        return points + rng.uniform(-self.amount, self.amount, points.shape)


class Scatter(Module):
    def __init__(self):
        self.scale = Scale(2.0)
        self.jitter = Jitter(0.5)

    def forward(self, points: np.ndarray) -> np.ndarray:
        out = self.scale(points)
        if out.shape[0] > 2:
            out = self.jitter(out)
        return out


class Impure(Module):
    def __init__(self):
        self.calls = 0

    def forward(self) -> int:
        self.calls += 1
        return self.calls


@dataclass(frozen=True)
class Params:
    radius: float
    tags: dict


POINTS = np.arange(8, dtype=np.float64).reshape(4, 2)


class TestFingerprint:
    def test_equal_content_equal_digest(self):
        a = [np.array([1.0, 2.0]), {"b": 1, "a": (2, "x")}, CellKey(0, 3, 1, 2)]
        b = [np.array([1.0, 2.0]), {"a": (2, "x"), "b": 1}, CellKey(0, 3, 1, 2)]
        assert fingerprint(a) == fingerprint(b)

    def test_types_and_boundaries_are_distinct(self):
        assert fingerprint(1) != fingerprint(1.0) != fingerprint(True)
        assert fingerprint(("ab", "c")) != fingerprint(("a", "bc"))
        assert fingerprint(np.zeros(4)) != fingerprint(np.zeros((2, 2)))
        assert fingerprint(np.zeros(2, np.float32)) != fingerprint(np.zeros(2))

    def test_dataclasses_and_custom_values(self):
        assert fingerprint(Params(1.0, {"k": 1})) == fingerprint(
            Params(1.0, {"k": 1})
        )
        assert fingerprint(Params(1.0, {"k": 1})) != fingerprint(
            Params(1.0, {"k": 2})
        )

        class Opaque:
            pass

        class Keyed:
            def __fingerprint__(self):
                return "keyed", 3

        with pytest.raises(TypeError, match="Opaque"):
            fingerprint(Opaque())
        assert fingerprint(Keyed()) == fingerprint(Keyed())


class TestModule:
    def test_paths_children_and_params(self):
        root = Scatter()
        assert [p for p, _ in root.modules()] == ["", "scale", "jitter"]
        assert root.jitter.path == "jitter"
        assert root.path == "" and root.display_path == "Scatter"
        assert root.scale.params() == {"factor": 2.0}
        assert root.params() == {}

    def test_replace_submodule(self):
        root = Scatter()
        old = root.jitter
        root.jitter = Jitter(0.0)
        assert old.path == "" and root.jitter.path == "jitter"
        assert np.array_equal(root(POINTS), POINTS * 2.0)

    def test_one_parent(self):
        root = Scatter()
        other = Scatter()
        with pytest.raises(ValueError, match="already has a parent"):
            other.scale = root.scale

    def test_configure_by_path(self):
        root = Scatter().configure({"scale.factor": 3.0, "jitter.amount": 0})
        assert np.array_equal(root(POINTS), POINTS * 3.0)
        with pytest.raises(KeyError, match="factr"):
            root.configure({"scale.factr": 1.0})
        with pytest.raises(KeyError, match="nope"):
            root.configure({"nope.factor": 1.0})

    def test_pure_during_cook(self):
        with pytest.raises(RuntimeError, match="pure"):
            Impure()()


class TestCook:
    def test_eager_without_cook(self):
        assert np.array_equal(Scale(2.0)(POINTS), POINTS * 2.0)

    def test_data_dependent_branch(self):
        two = np.ones((2, 2))
        assert np.array_equal(Scatter()(two), two * 2.0)
        assert not np.array_equal(Scatter()(POINTS), POINTS * 2.0)

    def test_seeds_by_path_scope_and_cook_seed(self):
        def run(cook, root=None):
            with cook.active():
                return (root or Scatter())(POINTS)

        a = run(Cook(seed=1, scope=(CellKey(0, 3, 1, 2),)))
        assert np.array_equal(
            a, run(Cook(seed=1, scope=(CellKey(0, 3, 1, 2),)))
        )
        assert not np.array_equal(
            a, run(Cook(seed=1, scope=(CellKey(0, 3, 1, 3),)))
        )
        assert not np.array_equal(a, run(Cook(seed=2, scope=a.shape)))

        class Renamed(Module):
            def __init__(self):
                self.scale = Scale(2.0)
                self.noise = Jitter(0.5)

            def forward(self, points):
                return self.noise(self.scale(points))

        assert not np.array_equal(
            a, run(Cook(seed=1, scope=(CellKey(0, 3, 1, 2),)), Renamed())
        )

    def test_seed_outside_forward(self):
        with pytest.raises(RuntimeError, match="forward"):
            seed()

    def test_memo_by_content(self, tmp_path):
        memo = Memo(directory=tmp_path)
        cook = Cook(memo=memo)
        root = Scatter()
        with cook.active():
            first = root(POINTS)
            again = root(POINTS.copy())
            root(POINTS + 1.0)
        assert np.array_equal(first, again)
        assert cook.timings["scale"].calls == 3
        assert cook.timings["scale"].memo_hits == 1
        # A parameter change misses; Jitter does not memoize.
        root.configure({"scale.factor": 4.0})
        with cook.active():
            root(POINTS)
        assert cook.timings["scale"].memo_hits == 1
        assert cook.timings["jitter"].memo_hits == 0
        reloaded = Cook(memo=Memo(directory=tmp_path))
        with reloaded.active():
            Scatter()(POINTS)
        assert reloaded.timings["scale"].memo_hits == 1

    def test_memo_keyed_by_scope(self):
        memo = Memo()
        for v in (1, 2):
            with Cook(memo=memo, scope=(CellKey(0, 3, 1, v),)).active():
                Scale(2.0)(POINTS)
        assert memo.hits == 0 and len(memo) == 2

    def test_timings_and_report(self):
        cook = Cook()
        with cook.active():
            Scatter()(POINTS)
        assert set(cook.timings) == {"Scatter", "scale", "jitter"}
        assert cook.timings["Scatter"].seconds >= cook.timings["jitter"].seconds
        assert "jitter" in cook.report()


class Points:
    """Points windowed to the box a cell asks for."""

    def __init__(self, points: np.ndarray):
        self.points = points

    def window(self, lo: np.ndarray, hi: np.ndarray) -> np.ndarray:
        inside = np.all((self.points >= lo) & (self.points <= hi), axis=1)
        return self.points[inside]


class Count(Module):
    grid = "unit"

    def __init__(self, halo: float = 0.0):
        self.halo = halo

    def forward(self, cells, points, label: str = "") -> list[int]:
        return [len(p) for p in points]


def _units(*corners) -> list[Cell]:
    return [
        Cell(key=(i,), lo=np.array(c, float), hi=np.array(c, float) + 1.0)
        for i, c in enumerate(corners)
    ]


class TestGrid:
    def test_a_grid_module_gets_each_windowed_input_cut_per_cell(self):
        points = Points(np.array([[0.5, 0.5], [1.5, 0.5], [3.0, 3.0]]))
        cells = _units((0.0, 0.0), (1.0, 0.0), (5.0, 5.0))
        assert Count()(cells, points, label="x") == [1, 1, 0]

    def test_the_halo_grows_each_window(self):
        points = Points(np.array([[0.5, 0.5], [1.5, 0.5], [3.0, 3.0]]))
        cells = _units((0.0, 0.0), (5.0, 5.0))
        assert Count(halo=1.0)(cells, points) == [2, 0]
        assert Count(halo=2.0)(cells, points) == [3, 1]

    def test_a_module_can_take_its_halo_from_its_inputs(self):
        class Reach(Count):
            def halo_of(self, cells, points, label=""):
                return float(label)

        points = Points(np.array([[0.5, 0.5], [3.0, 3.0]]))
        cells = _units((0.0, 0.0))
        assert Reach()(cells, points, label="0") == [1]
        assert Reach()(cells, points, label="2") == [2]

    def test_a_grid_module_takes_its_cells_first(self):
        with pytest.raises(TypeError, match="cells"):
            Count()([1, 2], Points(POINTS))


class TestDigests:
    def test_digests_pin_each_stage_output_per_call(self):
        cook = Cook(seed=1, digest=True)
        with cook.active():
            Scatter()(POINTS)
        assert set(cook.digests) == {"Scatter", "scale", "jitter"}
        assert cook.digests["scale"] == [fingerprint(POINTS * 2.0)]
        again = Cook(seed=1, digest=True)
        with again.active():
            Scatter()(POINTS)
        assert again.digests == cook.digests

    def test_digests_and_capture_cover_only_the_paths_asked_for(self):
        cook = Cook(digest=["scale"], capture=["scale"])
        with cook.active():
            Scatter()(POINTS)
        assert list(cook.digests) == ["scale"]
        (call,) = cook.captured["scale"]
        assert call.args[0] is POINTS
        assert np.array_equal(call.out, POINTS * 2.0)

    def test_a_captured_grid_call_keeps_its_cells(self):
        cells = _units((0.0, 0.0))
        cook = Cook(capture=["Count"])
        cook.run(Count(), (cells, Points(POINTS)), {})
        assert cook.captured["Count"][0].args[0] is cells

    def test_an_output_that_cannot_be_digested_names_its_module(self):
        class Opaque(Module):
            def forward(self):
                return object()

        with pytest.raises(TypeError, match="digest of Opaque"):
            Cook(digest=True).run(Opaque(), (), {})
