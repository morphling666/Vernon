from dataclasses import dataclass, field

import numpy as np


def TransformFactory(dim: int):

    @dataclass
    class TransformDim:
        translate: np.ndarray = field(default_factory=lambda: np.zeros(dim))
        rotation: np.ndarray = field(default_factory=lambda: np.identity(dim))
        scale: np.ndarray = field(default_factory=lambda: np.ones(dim))

    return TransformDim


Transform2D = TransformFactory(2)
Transform3D = TransformFactory(3)
