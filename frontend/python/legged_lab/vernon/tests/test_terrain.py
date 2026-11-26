import numpy as np
import pytest
from legged_lab.vernon.terrain import TerrainCfg, generate


def _tile(terrain, level, column):
    cfg = terrain.cfg
    n = round(cfg.tile / cfg.cell)
    border = round(cfg.border / cfg.cell)
    x0, y0 = border + level * n, border + column * n
    return terrain.heights[y0 : y0 + n + 1, x0 : x0 + n + 1]


def test_the_grid_holds_a_tile_per_level_and_column_inside_its_border():
    cfg = TerrainCfg(
        levels=3, columns=4, tile=4.0, cell=0.1, border=1.0, start_levels=2
    )
    terrain = generate(cfg)
    assert terrain.heights.dtype == np.float32
    assert terrain.heights.shape == (20 + 4 * 40 + 1, 20 + 3 * 40 + 1)
    assert terrain.size == pytest.approx((14.0, 18.0))
    assert terrain.center == pytest.approx((7.0, 9.0, 0.0))
    assert np.all(terrain.heights[:10] == 0.0) and np.all(
        terrain.heights[:, :10] == 0.0
    )
    assert terrain.origins.shape == (3, 4, 3)
    assert terrain.origins[2, 1, :2] == pytest.approx(
        (1.0 + 2 * 4.0 + 2.0, 1.0 + 4.0 + 2.0)
    )
    assert np.array_equal(generate(cfg).heights, terrain.heights)


def test_columns_take_the_kinds_in_proportion():
    cfg = TerrainCfg(
        columns=10,
        proportions=(("flat", 0.2), ("stairs_up", 0.5), ("pit", 0.3)),
    )
    assert (
        generate(cfg).kinds == ("flat",) * 2 + ("stairs_up",) * 5 + ("pit",) * 3
    )
    with pytest.raises(ValueError, match="unknown"):
        generate(TerrainCfg(proportions=(("lava", 1.0),)))


def test_stairs_climb_to_a_flat_platform_by_steps_that_grow_with_the_level():
    cfg = TerrainCfg(
        levels=3,
        columns=2,
        start_levels=1,
        proportions=(("stairs_up", 0.5), ("stairs_down", 0.5)),
        stair_boxes=False,
    )
    terrain = generate(cfg)
    for level, step in enumerate((0.05, 0.115, 0.18)):
        up = _tile(terrain, level, 0)
        steps = np.unique(np.round(up / step, 4))
        assert np.array_equal(steps, np.arange(steps.size))
        # Square rings of 0.31 m from the tile's edge to its 3 m platform.
        assert steps.size - 1 == int((4.0 - 1.5) // 0.31)
        center = up[40 - 15 : 40 + 16, 40 - 15 : 40 + 16]
        assert np.all(center == up[40, 40])
        assert terrain.origins[level, 0, 2] == pytest.approx(up[40, 40])
        assert np.array_equal(_tile(terrain, level, 1), -up)
        assert np.all(up[0] == 0.0) and np.all(up[:, 0] == 0.0)


def test_box_stairs_meet_the_heightmap_stairs_at_its_vertices_and_rise_sharply_between():
    kw = dict(
        levels=3,
        columns=2,
        start_levels=1,
        proportions=(("stairs_up", 0.5), ("stairs_down", 0.5)),
    )
    ramps, boxes = (
        generate(TerrainCfg(stair_boxes=False, **kw)),
        generate(TerrainCfg(**kw)),
    )
    assert len(ramps.boxes) == 0
    # A pyramid's 8 slabs, a pit's 8 rings of 4 boxes, per level.
    assert len(boxes.boxes) == 3 * (8 + 4 * 8)
    rows, cols = ramps.heights.shape
    y, x = np.meshgrid(
        np.arange(rows) * 0.1, np.arange(cols) * 0.1, indexing="ij"
    )
    assert boxes.height_at(x, y) == pytest.approx(ramps.heights, abs=1e-5)
    assert boxes.origins == pytest.approx(ramps.origins, abs=1e-6)
    # Across the pyramid's first riser at the top level, 0.31 m in from the tile's edge: a 0.18 m step within 2 mm.
    edge = 3.0 + 2 * 8.0
    for column, sign in ((0, 1.0), (1, -1.0)):
        yc = 3.0 + column * 8.0 + 4.0
        low, high = boxes.height_at(
            np.array([edge + 0.309, edge + 0.311]), np.array([yc, yc])
        )
        assert (low, high) == pytest.approx((0.0, sign * 0.18), abs=1e-6)
    # The pit's heightmap is its floor, its edge left at its neighbors' 0 under the outer ring.
    pit = _tile(boxes, 2, 1)
    assert np.all(pit[0] == 0.0) and pit[40, 40] == pytest.approx(-8 * 0.18)


def test_height_lookup_on_box_stairs_matches_height_at():
    import torch
    from legged_lab.vernon.terrain import HeightLookup

    terrain = generate(
        TerrainCfg(
            levels=2,
            columns=2,
            start_levels=1,
            proportions=(("stairs_up", 0.5), ("stairs_down", 0.5)),
        )
    )
    rng = np.random.default_rng(0)
    x, y = rng.uniform(-1.0, 23.0, 2000), rng.uniform(-1.0, 23.0, 2000)
    lookup = HeightLookup(terrain, torch.device("cpu"))
    got = lookup(torch.tensor(x), torch.tensor(y)).numpy()
    assert got == pytest.approx(terrain.height_at(x, y), abs=1e-4)


def test_slopes_rise_and_pits_sink_to_their_platform_at_the_level_slope():
    cfg = TerrainCfg(
        levels=2,
        columns=2,
        start_levels=1,
        proportions=(("slope", 0.5), ("pit", 0.5)),
    )
    terrain = generate(cfg)
    assert np.all(_tile(terrain, 0, 0) == 0.0)
    slope = _tile(terrain, 1, 0)
    # 0.4 m per m over the 2.5 m from the tile's edge to its platform.
    assert slope.max() == pytest.approx(1.0, abs=1e-6)
    assert np.diff(slope[40, :26]) == pytest.approx(np.full(25, 0.04), abs=1e-6)
    assert np.all(slope[40, 25:56] == slope[40, 40])
    assert np.array_equal(_tile(terrain, 1, 1), -slope)


def test_obstacles_leave_the_platform_clear_and_rough_ground_stays_within_its_bumps():
    cfg = TerrainCfg(
        levels=2,
        columns=2,
        start_levels=1,
        proportions=(("obstacles", 0.5), ("rough", 0.5)),
        slope=(0.0, 0.0),
    )
    terrain = generate(cfg)
    # The tile's last row is the first of the rough tile beside it.
    blocks = _tile(terrain, 1, 0)[:-1]
    assert np.all(blocks[25:56, 25:56] == 0.0)
    assert set(np.round(np.unique(blocks).astype(np.float64), 6)) <= {
        -0.2,
        -0.1,
        0.0,
        0.1,
        0.2,
    }
    assert (blocks != 0.0).any()
    rough = _tile(terrain, 1, 1)
    assert np.abs(rough).max() <= 0.05 + 1e-6
    assert np.abs(rough).max() > 0.02
