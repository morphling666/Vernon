import numpy as np

URDF_FILENAME = "C:/Users/12825/Vernon/frontend/python/legged_lab/assets/pokemon/mudkip/urdf2/mudkip.urdf"

REF_POS_SCALE = 0.825
INIT_POS = np.array([0, 0, 0.32])
INIT_ROT = np.array([0, 0, 0, 1.0])

SIM_TOE_JOINT_IDS = [
    5,  # right hand
    15,  # right foot
    10,  # left hand
    20,  # left foot
]
SIM_HIP_JOINT_IDS = [0, 1, 2, 3]
SIM_ROOT_OFFSET = np.array([0, 0, -0.06])
SIM_TOE_OFFSET_LOCAL = [
    np.array([0, -0.05, 0.0]),
    np.array([0, -0.05, 0.01]),
    np.array([0, 0.05, 0.0]),
    np.array([0, 0.05, 0.01])
]

DEFAULT_JOINT_POSE = np.array([
    0, np.pi / 6, -np.pi / 6, 0, np.pi / 6, -np.pi / 6, 0, np.pi / 6,
    -np.pi / 6, 0, np.pi / 6, -np.pi / 6
])
JOINT_DAMPING = [
    0.1, 0.05, 0.01, 0.1, 0.05, 0.01, 0.1, 0.05, 0.01, 0.1, 0.05, 0.01
]

FORWARD_DIR_OFFSET = np.array([0, 0, 0])
