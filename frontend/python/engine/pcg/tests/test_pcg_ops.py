import numpy as np
import pytest
from engine.pcg.debug import DebugRecorder
from engine.pcg.domains.flat import FlatDomain
from engine.pcg.domains.planet import PlanetDomain
from engine.pcg.grid import CellKey
from engine.pcg.ops import (
    OpContext,
    assign_cells,
    cell_keys_of,
    from_positions,
    inside_cells,
    jittered_grid,
    keep_where,
    rank_order,
    top_k_per_cell,
)

FLAT = FlatDomain(2048.0, 12)
PLANET = PlanetDomain(6_371_000.0, 17)


def _ctx(domain, partition, seed=1, detailed=True) -> OpContext:
    return OpContext(
        domain=domain,
        chart=domain.chart(partition),
        world_seed=seed,
        graph_id="sites",
        recorder=DebugRecorder(detailed=detailed),
    )


@pytest.mark.parametrize(
    ("domain", "partition"),
    [(FLAT, CellKey(0, 3, 2, 2)), (PLANET, CellKey(2, 13, 1203, 877))],
)
class TestJitteredGrid:
    def test_points_stay_in_cells(self, domain, partition):
        ctx = _ctx(domain, partition)
        cells = [c for k in partition.children() for c in k.children()]
        points = jittered_grid(ctx, cells)
        points.validate(ctx.chart)
        assert len(points) == len(cells)
        for cell, q in zip(cells, points.q, strict=True):
            assert cell.contains(q).all()
        assert points.attr("synthetic").all()

    def test_independent_of_evaluating_partition(self, domain, partition):
        cells = list(partition.children())
        neighbor = domain.neighbors(partition)[0]
        here = jittered_grid(_ctx(domain, partition), cells)
        there = jittered_grid(_ctx(domain, neighbor), cells[::-1])
        assert np.array_equal(here.q, there.q[::-1])
        assert np.array_equal(here.key, there.key[::-1])

    def test_seed_and_stream_change_output(self, domain, partition):
        cells = list(partition.children())
        base = jittered_grid(_ctx(domain, partition), cells)
        other_seed = jittered_grid(_ctx(domain, partition, seed=2), cells)
        other_stream = jittered_grid(
            _ctx(domain, partition), cells, stream="marts"
        )
        assert not np.array_equal(base.q, other_seed.q)
        assert not np.array_equal(base.key, other_stream.key)


def test_jitter_zero_is_cell_center_and_validation():
    partition = CellKey(0, 3, 2, 2)
    ctx = _ctx(FLAT, partition)
    points = jittered_grid(ctx, [partition], jitter=0.0)
    assert np.array_equal(points.q[0], partition.center_q())
    assert len(jittered_grid(ctx, [])) == 0
    with pytest.raises(ValueError):
        jittered_grid(ctx, [partition, partition])
    with pytest.raises(ValueError):
        jittered_grid(ctx, [partition], jitter=1.5)


def _scored(ctx, n=64, seed=0):
    rng = np.random.default_rng(seed)
    i0, j0, i1, j1 = ctx.chart.owner.grid_bounds()
    q = np.column_stack(
        [np.zeros(n), rng.integers(i0, i1, n), rng.integers(j0, j1, n)]
    ).astype(np.int64)
    points = from_positions(ctx, q, "test")
    return points.with_attr("score", rng.integers(0, 4, n) / 4.0)


def test_keep_where_records_reasons():
    ctx = _ctx(FLAT, CellKey(0, 3, 2, 2))
    points = _scored(ctx)
    mask = points.attr("score") > 0.3
    kept = keep_where(points, ctx, mask, "low_score", "score_gate")
    assert len(kept) == mask.sum()
    rejected = points.key[~mask]
    assert ctx.recorder.counts[("score_gate", "low_score")] == len(rejected)
    assert ctx.recorder.explain(int(rejected[0]))[0].reason == "low_score"
    with pytest.raises(ValueError):
        keep_where(points, ctx, mask[:-1], "x")


def test_inside_cells_core_fraction_is_exact():
    partition = CellKey(0, 3, 2, 2)
    ctx = _ctx(FLAT, partition)
    i0, j0, _, _ = partition.grid_bounds()
    quarter = partition.span // 4
    q = np.array(
        [
            [0, i0 + quarter, j0 + quarter],  # on the core boundary: inside
            [0, i0 + quarter - 1, j0 + quarter],  # just outside the core
            [0, i0 - 1, j0],  # neighbor cell
        ]
    )
    points = from_positions(ctx, q, "test")
    assert len(inside_cells(points, ctx, [partition])) == 2
    core = inside_cells(points, ctx, [partition], core_fraction=0.5)
    assert np.array_equal(core.q, q[:1])
    with pytest.raises(ValueError):
        inside_cells(points, ctx, [partition], core_fraction=0.0)


def test_top_k_per_cell_matches_bruteforce_and_ignores_order():
    partition = CellKey(0, 3, 2, 2)
    ctx = _ctx(FLAT, partition)
    points = assign_cells(_scored(ctx, n=400), lod=5)
    winners = top_k_per_cell(points, ctx, k=2)
    shuffled = points.take(np.random.default_rng(3).permutation(len(points)))
    again = top_k_per_cell(shuffled, _ctx(FLAT, partition), k=2)
    assert np.array_equal(winners.key, again.key)
    # Brute force: per cell, sort by (-score, key).
    expected = set()
    cells = {}
    for idx in range(len(points)):
        cell = (
            int(points.attr("cell_u")[idx]),
            int(points.attr("cell_v")[idx]),
        )
        cells.setdefault(cell, []).append(idx)
    for members in cells.values():
        members.sort(
            key=lambda i: (-points.attr("score")[i], int(points.key[i]))
        )
        expected.update(int(points.key[i]) for i in members[:2])
    assert set(winners.key.tolist()) == expected
    assert len(cell_keys_of(winners)) == len(cells)
    rejected = ctx.recorder.counts[("top_k_per_cell", "outranked_in_cell")]
    assert rejected == len(points) - len(winners)


def test_top_k_separates_cells_of_different_lods():
    partition = CellKey(0, 3, 2, 2)
    ctx = _ctx(FLAT, partition)
    points = _scored(ctx, n=50)
    lods = np.where(np.arange(50) % 2 == 0, 4, 6)
    winners = top_k_per_cell(assign_cells(points, lods), ctx, k=1)
    keys = cell_keys_of(winners)
    assert {k.lod for k in keys} == {4, 6}
    assert len(keys) == len(winners)


def test_rank_order_breaks_ties_by_key():
    ctx = _ctx(FLAT, CellKey(0, 3, 2, 2))
    points = _scored(ctx, n=30)
    order = rank_order(points)
    score = points.attr("score")[order]
    keys = points.key[order]
    for a in range(len(order) - 1):
        assert score[a] > score[a + 1] or (
            score[a] == score[a + 1] and keys[a] < keys[a + 1]
        )


def test_assign_cells_validation():
    ctx = _ctx(FLAT, CellKey(0, 3, 2, 2))
    with pytest.raises(ValueError):
        assign_cells(_scored(ctx, n=3), lod=31)
