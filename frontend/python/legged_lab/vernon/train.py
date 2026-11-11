"""Trains LittleDog to walk on Vernon physics with rsl_rl's PPO.

python -m legged_lab.vernon.train --num_envs 4096 --iterations 1500 --log_dir logs/vernon
"""

from __future__ import annotations

import argparse
import os
import time
from datetime import datetime

import torch
from rsl_rl.runners import OnPolicyRunner

from legged_lab.vernon.littledog import littledog_cfg, littledog_train_cfg
from legged_lab.vernon.vec_env import VernonVecEnv


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("--num_envs", type=int, default=4096)
    parser.add_argument("--iterations", type=int, default=1500)
    parser.add_argument("--device", default="cuda")
    parser.add_argument(
        "--log_dir", default=os.path.join("logs", "vernon_littledog")
    )
    parser.add_argument("--seed", type=int, default=0)
    arguments = parser.parse_args()

    torch.manual_seed(arguments.seed)
    env = VernonVecEnv(
        littledog_cfg(arguments.num_envs, seed=arguments.seed),
        device=arguments.device,
    )
    log_dir = os.path.join(
        arguments.log_dir, datetime.now().strftime("%Y-%m-%d_%H-%M-%S")
    )
    runner = OnPolicyRunner(
        env, littledog_train_cfg(), log_dir=log_dir, device=arguments.device
    )
    start = time.perf_counter()
    runner.learn(arguments.iterations, init_at_random_ep_len=True)
    print(
        f"trained {arguments.iterations} iterations in {time.perf_counter() - start:.0f} s; logs in {log_dir}"
    )


if __name__ == "__main__":
    main()
