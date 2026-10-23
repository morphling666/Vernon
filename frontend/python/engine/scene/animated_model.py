from pathlib import Path

import numpy as np
from engine import api
from engine.lib_loader import libvcore


class AnimatedModel:
    """A model file spawned under a parent entity, posed by the clip it
    plays. Its clock runs only by `update`; the parent's world must outlive
    it, and destroying the parent destroys its entities."""

    def __init__(self, world: api.World, path: Path, parent: api.Entity):
        self._impl = libvcore.PyAnimatedModel(world, str(path), parent)

    def add_animations(self, path: Path) -> list[str]:
        """Binds the animations of the model file at path to this model's
        skeletons by joint name; returns their names."""
        return self._impl.addAnimations(str(path))

    @property
    def clip_names(self) -> list[str]:
        return self._impl.clipNames()

    def clip_duration(self, name: str) -> float:
        """The seconds the first clip named name lasts."""
        return self._impl.clipDuration(name)

    def play(self, name: str, loop: bool = True) -> None:
        """Plays the first clip named name from its start."""
        self._impl.play(name, loop)

    def remove_root_motion(self, clip: str, joint: str) -> np.ndarray:
        """Makes clip loop in place on joint; returns the motion removed, in
        meters per second in the joint's parent space."""
        return np.asarray(self._impl.removeRootMotion(clip, joint))

    def update(self, seconds: float) -> None:
        """Advances the playing clip by seconds and poses the model."""
        self._impl.update(seconds)
