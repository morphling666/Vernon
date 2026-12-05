import sys

import pytest
from engine.application import application

# The vendored motion_imitation examples are scripts named `test_*.py`, not tests: they need the real robot's
# `robot_interface` and packages the project does not install.
collect_ignore = ["engine/motion"]


def pytest_configure(config):
    # CI runners have no visible desktop or graphics device, so they run `pytest -m "not gui and not gpu"`.
    config.addinivalue_line(
        "markers", "gui: opens a window, so it needs a visible desktop"
    )
    config.addinivalue_line(
        "markers", "gpu: runs on a graphics device, so it needs one"
    )


@pytest.fixture(scope="module")
def app():
    """A CPU application for a module's physics worlds; the process runs one
    at a time, so a test needing another device opens its own with
    `application(device)` outside modules that use this."""
    with application("cpu") as app:
        yield app
        # pytest keeps the last failure for post-mortem debugging; the frames
        # of its traceback hold the failed test's physics worlds.
        for name in ("last_exc", "last_type", "last_value", "last_traceback"):
            if hasattr(sys, name):
                delattr(sys, name)
