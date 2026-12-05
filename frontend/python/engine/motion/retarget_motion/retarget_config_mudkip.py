import os

import numpy as np
from engine.env import ENGINE_ROOT_DIR

URDF_FILENAME = os.path.join(
    ENGINE_ROOT_DIR, "../examples/robot/mudkip/assets/urdf2/mudkip.urdf"
)

REF_POS_SCALE = 0.48
INIT_POS = np.array([0, 0, 0.32])
INIT_ROT = np.array([0, 0, 0, 1.0])

SIM_TOE_JOINT_IDS = [
    11,  # left hand
    15,  # left foot
    3,  # right hand
    7,  # right foot
]
# hip pitch joints
SIM_HIP_JOINT_IDS = [9, 13, 1, 5]
SIM_ROOT_OFFSET = np.array([0, 0, -0.06])
SIM_TOE_OFFSET_LOCAL = [
    np.array([0, 0.01, 0.0]),
    np.array([0, 0.01, 0.0]),
    np.array([0, -0.01, 0.0]),
    np.array([0, -0.01, 0.0]),
]

DEFAULT_JOINT_POSE = np.array(
    [
        0,
        np.pi / 6,
        -np.pi / 6,
        0,
        np.pi / 6,
        -np.pi / 6,
        0,
        np.pi / 6,
        -np.pi / 6,
        0,
        np.pi / 6,
        -np.pi / 6,
    ]
)
JOINT_DAMPING = [
    0.1,
    0.05,
    0.01,
    0.1,
    0.05,
    0.01,
    0.1,
    0.05,
    0.01,
    0.1,
    0.05,
    0.01,
]

FORWARD_DIR_OFFSET = np.array([0, 0, 0])
