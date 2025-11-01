import numpy as np
import time
from engine.system import System


class TrajectoryGenerator(System):

    def __init__(self, robot, dump_file, traj_num=200, dt=0.02) -> None:
        super().__init__(dt)
        self.robot = robot
        self.dump_file = dump_file
        self.traj_num = traj_num
        self.dt = dt
        param_num = 14
        self.traj_q = np.zeros([param_num, traj_num])
        self.traj_v = np.zeros([param_num, traj_num])
        self.traj_vdot = np.zeros([param_num, traj_num])
        self.traj_tau = np.zeros([param_num, traj_num])
        self.idx = 0
        self._last_ts = None

    def fixed_update(self):
        current_ts = time.time()
        if self._last_ts is not None:
            gap_ms = (current_ts - self._last_ts) * 1000
            print(f"Time gap since last fixed_update: {gap_ms:.3f} ms")
        self._last_ts = current_ts
        if self.idx < self.traj_num:
            joint_states = self.robot.get_joint_states()
            joint_forces = self.robot.get_joint_forces()
            cmd = {}
            for id in joint_states.keys():
                upper_limit = self.robot.articulation._joints[id].upper_limit
                lower_limit = self.robot.articulation._joints[id].lower_limit
                cmd[id] = np.random.uniform(lower_limit, upper_limit)
                pos, vel = joint_states[id]
                prev_vel = 0 if self.idx == 0 else self.traj_v[id - 1,
                                                               self.idx - 1]
                prev_pos = 0 if self.idx == 0 else self.traj_q[id - 1,
                                                               self.idx - 1]
                self.traj_q[id - 1, self.idx] = pos
                self.traj_v[id - 1, self.idx] = vel
                print(
                    f"pos: {pos:.3f}, vel: {vel:.3f}, est vel:{(pos - prev_pos) / self.dt:.3f}, acc: {(vel - prev_vel) / self.dt:.3f}"
                )
                self.traj_vdot[id - 1, self.idx] = (vel - prev_vel) / self.dt
                self.traj_tau[id - 1, self.idx] = joint_forces[id]
            self.robot.set_joint_cmd(cmd)
            self.idx = self.idx + 1

    def update(self):
        if self.idx == self.traj_num:
            # write out all trajectories into a single file
            np.savez(self.dump_file,
                     q=self.traj_q,
                     v=self.traj_v,
                     vdot=self.traj_vdot,
                     tau=self.traj_tau)
            self.robot.reset(self.robot.config.reset_states)
            # print(f"traj gen done")
