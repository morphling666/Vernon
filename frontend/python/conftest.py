import sys

import pytest
from engine.application import application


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
