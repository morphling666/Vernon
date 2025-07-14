import ray
from ray.rllib.algorithms.ppo import PPOConfig

# 初始化 Ray
ray.init()

# 定义 PPO 配置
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

# 构建 PPO 算法
algo = config.build_algo()

# 训练模型
for i in range(10):  # 运行 10 个训练迭代
    result = algo.train()
    # print(f"TRAIN ITER: {i + 1} | reward_mean: {result['episode_reward_mean']}")

# 保存训练好的模型
checkpoint_path = algo.save(
    "/Users/yuanxinyu/Vernon/frontend/python/checkpoints/")
print(f"Checkpoint saved at {checkpoint_path}")

ray.shutdown()
