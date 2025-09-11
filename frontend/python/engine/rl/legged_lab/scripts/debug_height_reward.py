#!/usr/bin/env python3
"""Debug script to check body height reward values."""

import torch
import numpy as np
import matplotlib.pyplot as plt


def debug_body_height_reward():
    """Debug the body height reward function to understand why it's returning 0."""

    # Configuration values from your config
    target_height = 0.85  # meters
    std = 0.15  # meters

    # Test various current heights
    test_heights = np.linspace(0.0, 1.5, 100)
    rewards = []

    for height in test_heights:
        height_error = abs(height - target_height)
        reward = np.exp(-height_error**2 / std**2)
        rewards.append(reward)

        # Print specific cases
        if height in [0.1, 0.3, 0.5, 0.7, 0.85, 1.0, 1.2]:
            print(
                f"Height: {height:.2f}m, Error: {height_error:.3f}m, Reward: {reward:.6f}"
            )

    # Plot the reward function
    plt.figure(figsize=(10, 6))
    plt.plot(test_heights, rewards, 'b-', linewidth=2)
    plt.axvline(x=target_height,
                color='r',
                linestyle='--',
                label=f'Target height ({target_height}m)')
    plt.axhline(y=0.01,
                color='g',
                linestyle=':',
                alpha=0.5,
                label='Reward = 0.01')
    plt.xlabel('Robot Height (m)')
    plt.ylabel('Body Height Reward')
    plt.title('Body Height Reward Function')
    plt.grid(True, alpha=0.3)
    plt.legend()
    plt.savefig('body_height_reward_debug.png')
    plt.show()

    # Calculate tolerance zones
    reward_01 = np.exp(-1)  # reward = 0.368 when height_error = std
    reward_001 = 0.01  # practical threshold

    # Find height ranges for different reward levels
    tolerance_1std = std  # 68% of reward
    tolerance_001 = std * np.sqrt(-np.log(0.01))  # 1% reward threshold

    print(f"\nTolerance Analysis:")
    print(f"Target height: {target_height:.2f}m")
    print(f"Standard deviation: {std:.2f}m")
    print(
        f"Height range for reward > 0.368: {target_height - tolerance_1std:.2f}m to {target_height + tolerance_1std:.2f}m"
    )
    print(
        f"Height range for reward > 0.01: {target_height - tolerance_001:.2f}m to {target_height + tolerance_001:.2f}m"
    )

    # Suggest better parameters
    print(f"\nSuggested fixes:")
    print(
        f"1. If robot is collapsed (height ~0.2-0.4m): Increase std to 0.3-0.5")
    print(f"2. If robot is too high (height >1.2m): Check simulation stability")
    print(
        f"3. If target height is wrong: Check robot's natural standing height")


if __name__ == "__main__":
    debug_body_height_reward()
