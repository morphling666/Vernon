"""The tier file both the Python cook and the C++ physics System read (assets/builtin/physics/world_tiers.json)."""

import dataclasses
import json

import vernon_dsl as vd
from engine.physics import world_step
from engine.physics.bodies import SolverOptions
from engine.physics.tree_rows import CLASS_LANES


def test_solver_settings_are_the_solver_options_of_each_real():
    solver = json.loads(world_step.TIER_FILE.read_text())["solver"]
    for name, real in (("f64", vd.f64), ("f32", vd.f32)):
        assert solver[name] == dataclasses.asdict(SolverOptions.for_real(real))


def test_tiers_grow_and_hold_their_rows():
    tiers = world_step.TIERS
    assert [tier.bodies for tier in tiers] == sorted(
        {tier.bodies for tier in tiers}
    )
    for tier in tiers:
        assert tier.worlds >= 1
        assert all(lanes in CLASS_LANES for lanes, _ in tier.articulations)
        assert tier.rows(vd.f64).cap <= tier.bodies
