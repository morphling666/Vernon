"""Trains a legged robot to walk on Vernon physics with rsl_rl's PPO.

python -m legged_lab.vernon.train --robot go2 --num_envs 4096 --iterations 1500 --log_dir logs/vernon
"""

from __future__ import annotations

import argparse
import os
import time
from datetime import datetime

import torch
from engine.application import Application, application
from rsl_rl.runners import OnPolicyRunner

from legged_lab.vernon.go2 import go2_cfg, go2_train_cfg
from legged_lab.vernon.littledog import littledog_cfg, littledog_train_cfg
from legged_lab.vernon.vec_env import VernonVecEnv

ROBOTS = {
    "littledog": (littledog_cfg, littledog_train_cfg),
    "go2": (go2_cfg, go2_train_cfg),
}


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("--robot", choices=sorted(ROBOTS), default="go2")
    parser.add_argument("--num_envs", type=int, default=4096)
    parser.add_argument("--iterations", type=int, default=1500)
    parser.add_argument(
        "--device",
        default="cuda",
        help='where physics steps: "cpu", "cuda", or a graphics device whose memory the host shares, such as "metal" '
        "on Apple silicon; PPO runs on the device the environment tensors live on",
    )
    parser.add_argument("--log_dir", default=os.path.join("logs", "vernon"))
    parser.add_argument(
        "--resume", default=None, help="a checkpoint to continue from"
    )
    parser.add_argument("--seed", type=int, default=0)
    arguments = parser.parse_args()
    with application(arguments.device) as app:
        _train(app, arguments)


def _train(app: Application, arguments: argparse.Namespace) -> None:
    torch.manual_seed(arguments.seed)
    env_cfg, train_cfg = ROBOTS[arguments.robot]
    env = VernonVecEnv(
        env_cfg(arguments.num_envs, seed=arguments.seed),
        app,
        arguments.device,
    )
    log_dir = os.path.join(
        arguments.log_dir,
        arguments.robot,
        datetime.now().strftime("%Y-%m-%d_%H-%M-%S"),
    )
    runner = OnPolicyRunner(
        env, train_cfg(), log_dir=log_dir, device=str(env.device)
    )
    if arguments.resume:
        runner.load(arguments.resume)
    start = time.perf_counter()
    runner.learn(arguments.iterations, init_at_random_ep_len=True)
    print(
        f"trained {arguments.iterations} iterations in {time.perf_counter() - start:.0f} s; logs in {log_dir}"
    )


if __name__ == "__main__":
    main()
