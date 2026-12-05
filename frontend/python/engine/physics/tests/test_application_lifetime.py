"""`application()` destroys its application on exit even when the code it ran
failed while holding physics worlds, so the process can open the next one."""

from pathlib import Path

import pytest
from engine import libvcore
from engine.application import application

SCENE = (
    Path(__file__).resolve().parents[5]
    / "assets"
    / "builtin"
    / "robotics"
    / "scenes"
    / "littledog_flat.scene.json"
)


def _fail_while_held(app):
    worlds = libvcore.physics.Worlds(app, str(SCENE), 1)
    worlds.hold(0.005)
    raise ValueError("the step failed")


def test_a_failure_holding_worlds_still_destroys_the_application():
    with pytest.raises(ValueError, match="the step failed"):
        with application("cpu") as app:
            _fail_while_held(app)
    with application("cpu") as app:
        assert app is not None
