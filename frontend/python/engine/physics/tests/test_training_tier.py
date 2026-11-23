from pathlib import Path

import numpy as np
import pytest
import torch
from engine import libvcore
from engine.physics import training_tier
from engine.physics.training_tier import Measured

SCENE = (
    Path(__file__).resolve().parents[5]
    / "assets"
    / "builtin"
    / "robotics"
    / "scenes"
    / "littledog_flat.scene.json"
)


def _measured(**overrides) -> Measured:
    fields = {
        "bodies": 26,
        "shapes": 19,
        "static_shapes": 1,
        "sdf_shapes": 0,
        "world_shapes": 9,
        "worlds": 2,
        "cone": 3,
        "articulation_lanes": (18, 18),
    }
    return Measured(**(fields | overrides))


def test_a_tier_holds_the_measured_batch_in_the_narrowest_classes_and_the_cone_its_materials_make():
    tier = training_tier.tier_for(_measured(), substeps=4)
    # A tier's bodies are at least its widest class's lanes.
    assert (tier.bodies, tier.shapes, tier.worlds) == (32, 19, 2)
    assert training_tier.tier_for(_measured(bodies=40), substeps=4).bodies == 40
    assert tier.articulations == ((32, 2),)
    assert tier.pairs == training_tier.PAIRS_PER_SHAPE * 18
    assert (tier.cone, tier.substeps, tier.world_shapes) == (3, 4, 9)
    assert training_tier.tier_for(_measured(cone=6), substeps=4).cone == 6
    mixed = training_tier.tier_for(
        _measured(articulation_lanes=(12, 40, 18)), substeps=1
    )
    assert mixed.articulations == ((16, 1), (32, 1), (64, 1))


def test_a_tier_refuses_sdf_shapes_without_their_pairs_and_rows_wider_than_every_class():
    with pytest.raises(ValueError, match="SDF"):
        training_tier.tier_for(_measured(sdf_shapes=1), substeps=1)
    with pytest.raises(ValueError, match="lanes"):
        training_tier.tier_for(_measured(articulation_lanes=(65,)), substeps=1)


@pytest.mark.skipif(
    not torch.cuda.is_available(), reason="training tiers cook for CUDA"
)
def test_a_cooked_tier_steps_the_batch_as_the_engines_cpu_tiers_do(tmp_path):
    dt, steps = 0.005, 40

    def robot_rows(worlds):
        return [
            (robot["row"], robot["configs"]) for robot in worlds.articulations()
        ]

    cpu = libvcore.physics.Worlds(str(SCENE), 2, "cpu")
    cpu.hold(dt)
    cpu.step(steps)
    configs = cpu.read("tree_state.q")
    expected = np.stack(
        [configs[row, :width] for row, width in robot_rows(cpu)]
    )
    cpu.release()

    cuda = libvcore.physics.Worlds(str(SCENE), 2, "cuda")
    measured = cuda.measure()
    measured["articulation_lanes"] = tuple(measured["articulation_lanes"])
    assert measured["cone"] == 3
    tier = training_tier.tier_for(Measured(**measured), substeps=1)
    mount, tier_file = training_tier.cook(tier, "cuda", root=tmp_path)
    cuda.mount(str(mount))
    cuda.use_tiers(str(tier_file))
    cuda.hold(dt)
    cuda.step(steps)
    configs = torch.from_dlpack(cuda.storage("tree_state.q")).cpu().numpy()
    q = np.stack([configs[row, :width] for row, width in robot_rows(cuda)])
    cuda.release()
    # Both worlds stand on the ground after their drop; f32 rounding stays well inside a millimeter.
    assert expected.shape == (2, 19)
    assert np.all(expected[:, 6] > 0.1)
    np.testing.assert_allclose(q, expected, atol=1e-3)
