import ray
from ray.rllib.algorithms.ppo import PPOConfig
import gymnasium as gym
import torch
import numpy as np

ray.init()

config = (
    PPOConfig().environment(
        env="Ant-v5",  # Gymnasium 提供的四足机器人环境
        env_config={
            "render_mode": "rgb_array"
        }  # 设置渲染模式
    ).framework("torch")  # 使用 PyTorch 框架
    .resources(num_gpus=0)  # 设置硬件资源
    .env_runners(
        num_env_runners=2,  # 并行 Worker 数量
    ).training(
        model={
            "fcnet_hiddens": [256, 256]
        },  # 自定义神经网络架构
        train_batch_size=4000,  # 训练批量大小
        gamma=0.99,  # 折扣因子
    ).evaluation(
        evaluation_interval=5,  # 每 5 次训练评估一次
        evaluation_duration=10,  # 每次评估运行 10 个 Episodes
    ))

# 加载训练好的 PPO 算法
restored_algorithm = config.build_algo()
restored_algorithm.restore(
    "/Users/yuanxinyu/Vernon/frontend/python/checkpoints/"
)  # 替换为你的 checkpoint 目录

# 创建环境
env = gym.make("Ant-v5", render_mode="human")

# 初始化环境
obs, _ = env.reset()

module = restored_algorithm.get_module()

# 交互循环
done = False
while not done:
    # 使用新API生成动作
    obs_tensor = torch.tensor(obs, dtype=torch.float32).unsqueeze(0)
    action_dist_inputs = module.forward_inference({'obs': obs_tensor
                                                   })['action_dist_inputs']
    # 从 action_dist_inputs 中提取均值（前8个元素）
    mean_action = action_dist_inputs[0][:8]  # 假设第一个维度是批次，取前8个作为均值

    # 转换为 numpy 数组并移除批次维度
    action = mean_action.detach().cpu().numpy().squeeze()

    obs, reward, done, truncated, _ = env.step(action)
    env.render()

env.close()
ray.shutdown()
