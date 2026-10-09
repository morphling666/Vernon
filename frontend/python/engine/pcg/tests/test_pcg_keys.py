import numpy as np
import pytest
from engine.pcg.grid import (
    GRID_BITS,
    GRID_SIZE,
    CellKey,
    cell_group,
    cells_of,
    group_to_cell,
)
from engine.pcg.keys import (
    hash_rows,
    quantize_score,
    rng_u64,
    splitmix64,
    stable_hash64,
    stable_hash_hex,
    uniform,
    uniform_n,
)


class TestStableHash:
    def test_golden_values_are_frozen(self):
        # Changing these breaks every persisted site key and manifest.
        assert stable_hash64("earth", "sites", 1) == 0x7EA1B1265E39DBBE
        assert stable_hash64(CellKey(2, 13, 1203, 877)) == 0x30DFBECA18A04644
        assert stable_hash_hex("x") == "1baac3cf94a559791e9a634dd7312dbd"
        assert rng_u64(42, [0, 1, 2]).tolist() == [
            0x57E1FABA65107204,
            0xF34FE9248C9342E5,
            0x725395388690AE46,
        ]

    def test_field_boundaries_matter(self):
        assert stable_hash64("ab", "c") != stable_hash64("a", "bc")
        assert stable_hash64(1, 2) != stable_hash64((1, 2))
        assert stable_hash64(1) != stable_hash64("1")
        assert stable_hash64(True) != stable_hash64(1)

    def test_numpy_and_python_ints_agree(self):
        assert stable_hash64(np.int64(7)) == stable_hash64(7)
        assert stable_hash64(np.uint32(7)) == stable_hash64(7)

    def test_cell_key_and_array_fields(self):
        key = CellKey(2, 13, 5, 9)
        assert stable_hash64(key) == stable_hash64(CellKey(2, 13, 5, 9))
        assert stable_hash64(key) != stable_hash64(CellKey(2, 13, 9, 5))
        a = np.array([[1, 2, 3]], dtype=np.int32)
        assert stable_hash64(a) == stable_hash64(a.astype(np.int64))
        assert stable_hash64(a) != stable_hash64(a.reshape(3, 1))

    def test_rejects_unstable_types(self):
        with pytest.raises(TypeError):
            stable_hash64({"a": 1})
        with pytest.raises(TypeError):
            stable_hash64(np.zeros(2))

    def test_hex_digest_size(self):
        assert len(stable_hash_hex("x")) == 32
        assert len(stable_hash_hex("x", digest_size=8)) == 16


class TestRng:
    def test_splitmix_reference_values(self):
        # Reference splitmix64 outputs for state 0 (Vigna's implementation).
        expected = [
            0xE220A8397B1DCDAF,
            0x6E789E6AA1B965F4,
            0x06C45D188009454F,
        ]
        state = np.uint64(0)
        gamma = np.uint64(0x9E3779B97F4A7C15)
        with np.errstate(over="ignore"):
            states = state + gamma * np.arange(3, dtype=np.uint64)
        assert splitmix64(states).tolist() == expected

    def test_counter_based_is_order_independent(self):
        counters = np.arange(100, dtype=np.uint64)
        full = rng_u64(42, counters)
        shuffled = np.random.default_rng(0).permutation(counters)
        assert np.array_equal(rng_u64(42, shuffled), full[shuffled])

    def test_seeds_differ_and_negative_seeds_work(self):
        assert not np.array_equal(uniform_n(1, 16), uniform_n(2, 16))
        assert uniform_n(-5, 4).shape == (4,)

    def test_uniform_range_and_moments(self):
        u = uniform_n(7, 200_000)
        assert u.min() >= 0.0 and u.max() < 1.0
        assert abs(u.mean() - 0.5) < 0.005
        assert abs(u.var() - 1.0 / 12.0) < 0.002

    def test_uniform_shape_follows_counters(self):
        assert uniform(3, np.zeros((4, 2), dtype=np.uint64)).shape == (4, 2)

    def test_hash_rows_depends_on_every_column_and_row_only(self):
        rows = np.array([[0, 1, 2], [0, 2, 1], [0, 1, 2]], dtype=np.int64)
        h = hash_rows(9, rows)
        assert h[0] == h[2] and h[0] != h[1]
        assert np.array_equal(hash_rows(9, rows[::-1]), h[::-1])


def test_quantize_score_ties_and_validation():
    score = np.array([0.1 + 0.2, 0.3, 1.0])
    q = quantize_score(score)
    assert q[0] == q[1]
    assert q.dtype == np.int64
    with pytest.raises(ValueError):
        quantize_score(np.array([np.nan]))


class TestGrid:
    def test_cell_key_validation_and_parse(self):
        key = CellKey(2, 13, 1203, 877)
        assert str(key) == "s2_l13_u1203_v877"
        assert CellKey.parse(str(key)) == key
        with pytest.raises(ValueError):
            CellKey(0, 2, 4, 0)
        with pytest.raises(ValueError):
            CellKey.parse("s2_l13_u1203")

    def test_hierarchy(self):
        key = CellKey(1, 5, 17, 9)
        for child in key.children():
            assert child.parent(5) == key
        assert key.parent(0) == CellKey(1, 0, 0, 0)

    def test_bounds_contains_and_corners(self):
        key = CellKey(0, 3, 7, 0)
        i0, j0, i1, j1 = key.grid_bounds()
        assert (i1 - i0, j1 - j0) == (key.span, key.span)
        assert i1 == GRID_SIZE
        assert key.contains(key.center_q()).all()
        assert key.contains(key.corners_q()).all()
        outside = np.array([[0, i0 - 1, j0], [1, i0, j0]])
        assert not key.contains(outside).any()

    def test_group_round_trip(self):
        rng = np.random.default_rng(1)
        q = np.column_stack(
            [
                rng.integers(0, 6, 1000),
                rng.integers(0, GRID_SIZE, 1000),
                rng.integers(0, GRID_SIZE, 1000),
            ]
        )
        for lod in (0, 7, 13, GRID_BITS):
            groups = cell_group(q, lod)
            for row, group in zip(q[:20], groups[:20], strict=True):
                cell = group_to_cell(int(group), lod)
                assert cell.contains(row).all()
        cells = cells_of(q, 2)
        assert cells == sorted(set(cells))
