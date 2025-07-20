import torch

from controller import Controller


class WholeBodyController(Controller):

    def __init__(self, name, robot, motion_path) -> None:
        super().__init__(name)
        self._motion_data = torch.load(motion_path, map_location='cpu')
        self._step = 0
        self._traj_id = 0
        self._robot = robot
        print(f"shape={self._motion_data.shape}")
        for j in range(0, self._motion_data.shape[1]):
            print(f"motion seq={self._motion_data[0, j, 16:24]}")

    def step(self):
        states = self._motion_data[self._traj_id, self._step, 16:24]
        robot_state = {}
        #left foot
        robot_state[1] = states[0]
        robot_state[2] = states[1]
        robot_state[3] = 0
        robot_state[4] = states[2]
        robot_state[5] = states[3]
        #right foot
        robot_state[6] = -states[4]
        robot_state[7] = -states[5]
        robot_state[8] = 0
        robot_state[9] = -states[6]
        robot_state[10] = -states[7]

        self._step = self._step + 1
        if self._step >= self._motion_data.shape[1]:
            self._step = self._motion_data.shape[1] - 1
        return robot_state
