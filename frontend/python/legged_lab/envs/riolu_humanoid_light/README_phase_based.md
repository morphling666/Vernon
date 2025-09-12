# Riolu Humanoid Phase-Based Walking Configuration

This configuration implements a **phase-based periodic motion methodology** for bipedal walking that does not require reference motions. Instead, it uses carefully designed reward functions that promote natural walking gaits through phase-based foot force and velocity patterns.

## Key Features

### 🚶 Phase-Based Rewards
- **Foot Force Rewards**: Encourages proper ground reaction forces based on gait cycle phase
- **Foot Velocity Rewards**: Promotes foot movement during swing phase, stability during stance
- **Automatic Gait Emergence**: No reference trajectories needed - gait emerges from reward structure

### 🎯 Methodology
The reward system operates on a **periodic gait cycle** with alternating phases:

1. **Single Support (SS)** - One foot in stance, other in swing
2. **Double Support (DS)** - Brief transition with both feet in contact

During each phase, rewards are given based on:
- **Left foot swing**: Reward left foot velocity, penalize left foot forces
- **Right foot stance**: Reward right foot forces, penalize right foot velocities
- **Phase transitions**: Smooth interpolation between phases

### 🔧 Robot Configuration Updates
The robot configuration has been updated to reduce bouncing behavior:
- **Legs**: Stiffness reduced from 200→100, damping increased to 15
- **Feet**: Stiffness reduced from 80→40, damping increased to 12  
- **Arms**: Stiffness reduced from 40→20, damping increased to 8

### ⚖️ Adaptive Scaling
The reward functions automatically adapt to robot characteristics:
- **Force Scaling**: `max_force = robot_mass × 9.8 × 0.5` (half body weight per foot)
- **Velocity Scaling**: `max_velocity = base_velocity × √(robot_mass/50kg)` (scales with robot size)
- **Benefits**: Works across different robot sizes without manual tuning

## Usage

### Training on Flat Terrain
```python
from legged_lab.envs.riolu_humanoid_light.riolu_humanoid_light_phase_config import (
    RioluHumanoidLightPhaseFlatEnvCfg,
    RioluHumanoidLightPhaseFlatAgentCfg
)

# Use these configs for training
env_cfg = RioluHumanoidLightPhaseFlatEnvCfg()
agent_cfg = RioluHumanoidLightPhaseFlatAgentCfg()
```

### Training on Rough Terrain
```python
from legged_lab.envs.riolu_humanoid_light.riolu_humanoid_light_phase_config import (
    RioluHumanoidLightPhaseRoughEnvCfg,
    RioluHumanoidLightPhaseRoughAgentCfg
)

# Use these configs for rough terrain
env_cfg = RioluHumanoidLightPhaseRoughEnvCfg()
agent_cfg = RioluHumanoidLightPhaseRoughAgentCfg()
```

## Configuration Details

### Primary Rewards (High Weight)
- `foot_force_phase` (2.0): Phase-based foot force patterns
- `foot_velocity_phase` (1.5): Phase-based foot velocity patterns  
- `track_lin_vel_xy_exp` (3.0): Maintain constant 0.5 m/s forward speed
- `body_height` (2.0): Maintain target height (0.85m)

### Stability & Orientation
- `body_orientation_l2` (-3.0): Keep torso upright
- `flat_orientation_l2` (-2.0): Minimize roll/pitch
- `root_accel_penalty` (-1.0): Smooth motion

### Gait Quality
- `feet_slide` (-0.1): Minimize foot sliding
- Note: `alternating_gait` and `optimal_stance_width` removed - handled by phase-based rewards

### Training Parameters
- **Episodes**: 30s for gait development
- **Control Frequency**: 50 Hz (20ms timestep)
- **Learning Rate**: 3e-4 (flat) / 2e-4 (rough)
- **Network**: [512, 512, 256] hidden layers

## Gait Cycle Parameters

The default gait cycle uses:
- **Swing Duration**: 0.3 seconds
- **Stance Duration**: 0.15 seconds  
- **Total Cycle**: 0.9 seconds (≈1.1 Hz step frequency)

These can be adjusted in the reward configuration:
```python
foot_force_phase = RewTerm(
    func=mdp.foot_force_phase_reward,
    params={
        "swing_duration": 0.3,    # Adjust swing time
        "stance_duration": 0.15,  # Adjust stance time
    }
)
```

## Expected Behavior

With this **Phase 1** configuration, the robot should learn to:
1. **Develop natural forward walking gait** without reference motions
2. **Alternate between left/right support** phases (emerges from phase rewards)
3. **Lift feet during swing** and apply forces during stance (phase-controlled)
4. **Maintain upright posture** and target height (0.85m)
5. **Walk at constant 0.5 m/s** with 0.45m step length (optimal gait)
6. **Natural stance width** emerges from robot morphology (not forced)
7. **Proper foot timing** from precise phase-based control
8. **Smooth, efficient locomotion** with minimal energy waste

**Phase 1 Focus**: Master fundamental bipedal gait mechanics with perfect speed-phase matching before adding complexity of variable speeds and multi-directional movement.

The phase-based reward methodology encourages the emergence of human-like bipedal walking patterns that are suitable for sim-to-real transfer.

## 📊 Adaptive Scaling Implementation

### Original vs. Improved Scaling

| Aspect | Original (`walking_task.py`) | My Implementation |
|--------|----------------------------|-------------------|
| **Force Scaling** | ✅ `robot_mass * 9.8 * 0.5` | ✅ `robot_mass * 9.8 * 0.5` |
| **Velocity Scaling** | ❌ Hardcoded `0.2 m/s` | ✅ `base_vel * √(mass/50kg)` |
| **Framework** | Single-environment | Vectorized (batched) |
| **Units** | Numpy scalars | PyTorch tensors |

### Scaling Mathematics

```python
# Force scaling (physics-based)
max_foot_force = robot_total_mass * gravity * 0.5
# Reasoning: Each foot supports half the robot's weight

# Velocity scaling (size-based) 
max_foot_velocity = base_velocity * sqrt(robot_mass / reference_mass)
# Reasoning: Larger robots typically have longer legs → higher velocities

# Normalization to [-1, +1] range
normalized_value = clamp((actual_value / max_value) * 2 - 1, -1, 1)
```

### Benefits of Adaptive Scaling

1. **Robot Agnostic**: Same config works for 20kg and 80kg robots
2. **Physically Meaningful**: Scaling based on physics principles
3. **Transfer Learning**: Policies learned on one robot transfer better to others
4. **Reduced Tuning**: Less manual parameter adjustment needed

## 🧹 Simplified Reward Structure

### Removed Redundant Rewards

The phase-based approach eliminates the need for several traditional rewards:

#### `alternating_gait_reward` - **REMOVED** ✂️
- **Why removed**: Phase-based force/velocity rewards already encode precise alternating patterns
- **Original purpose**: Encourage one foot in contact, other in swing
- **Better solution**: Phase rewards explicitly define when each foot should be in stance vs. swing

#### `optimal_stance_width` - **REMOVED** ✂️  
- **Why removed**: Constrains natural gait emergence
- **Original purpose**: Maintain specific distance between feet (e.g., 0.15m)
- **Better solution**: Let natural stance width emerge from robot morphology and dynamics

### The Phase-Based Advantage

```python
# Traditional approach (multiple conflicting rewards):
alternating_gait: 1.0      # "Use alternating pattern"
optimal_stance_width: 0.5  # "Keep feet 15cm apart" 
feet_air_time: 0.5        # "Lift feet sometimes"

# Phase-based approach (precise temporal control):
foot_force_phase: 2.0      # "Apply force at phase X, not phase Y"
foot_velocity_phase: 1.5   # "Move foot at phase Y, not phase X"
# Result: Natural alternating emerges with optimal timing
```

### Benefits of Removal

1. **Less Conflict**: Fewer competing objectives
2. **Emergent Behavior**: Natural stance width emerges from robot dynamics  
3. **Cleaner Learning**: Phase rewards provide unambiguous temporal guidance
4. **Better Generalization**: Less overfitted to specific stance parameters

## ⚡ Speed-Phase Matching Strategy

### 🚨 The Challenge: Fixed Gait vs Variable Speed

**Problem Identified**: Fixed phase timing (0.9s cycle = 1.11 Hz) conflicts with variable speed commands:

```python
# Current fixed timing:
step_frequency = 1.11 Hz
swing_duration = 0.3s, stance_duration = 0.15s

# Constant speed: 0.5 m/s
# Step length = speed / frequency

# At 0.5 m/s: step_length = 0.5/1.11 = 0.45m ✅ (PERFECT for humanoid!)

# Previous variable speed problems (now SOLVED):
# At 0.8 m/s: step_length = 0.72m (reasonable but large)  
# At 0.2 m/s: step_length = 0.18m (inefficient small steps)
# At 1.5 m/s: step_length = 1.35m (impossible giant steps)
```

### 🎯 Current Solution: Constant Speed Approach

**Phase 1 Approach** (Current Configuration):
- **Constant Speed**: `0.5 m/s` forward only (perfect gait-speed matching)
- **No Speed Variation**: Eliminates velocity tracking complexity entirely
- **No Lateral/Angular Commands**: Pure forward walking focus
- **Fixed Gait Timing**: 0.9s cycle → exactly 0.45m step length
- **Benefits**: 
  - Perfect phase-speed harmony (no conflicts)
  - Ultra-clean learning signal
  - Focus purely on alternating gait mechanics

### 🎯 Mathematical Elegance of Constant Speed

The constant 0.5 m/s choice creates **perfect harmony** between phase timing and velocity requirements:

```python
# Phase-based gait cycle
swing_duration = 0.3s
stance_duration = 0.15s  
cycle_time = 0.9s
step_frequency = 1.11 Hz

# Perfect speed matching
target_speed = 0.5 m/s
step_length = 0.5 / 1.11 = 0.45m

# Result: Optimal humanoid gait
# - Natural step length (0.45m)
# - Efficient frequency (1.11 Hz)
# - Zero reward conflicts
# - Clean learning signal
```

**Why 0.5 m/s is optimal:**
- **Human-like**: Typical human walking speed (0.4-0.6 m/s)
- **Efficient**: Matches natural humanoid stride mechanics
- **Stable**: Not too fast (no dynamic instability) or slow (no inefficiency)
- **Phase-matched**: Perfect 0.45m steps with fixed 1.11 Hz gait

### 🚀 Future Enhancement: Adaptive Gait Timing

**Phase 2 Approach** (Available in `foot_force_phase_reward_adaptive`):
```python
def adaptive_gait_timing(commanded_velocity, target_step_length=0.5):
    """Automatically adjusts gait timing to maintain reasonable step lengths"""
    required_frequency = commanded_velocity / target_step_length
    step_frequency = clamp(required_frequency, 0.8, 2.0)  # Human-like range
    
    cycle_time = 1.0 / step_frequency
    swing_duration = cycle_time * 0.32  # 65% of half-cycle
    stance_duration = cycle_time * 0.18  # 35% of half-cycle
```

**Benefits of Adaptive Approach**:
- Maintains optimal step lengths across speeds
- Supports full speed ranges: (-1.0, 2.0) m/s
- Enables lateral movement and turning
- More human-like gait adaptation

### 📈 Training Progression

1. **Phase 1**: Forward-only with fixed timing (current config)
   - Learn basic alternating gait pattern
   - Master phase-based force/velocity coordination
   - Achieve stable forward walking

2. **Phase 2**: Adaptive timing + multi-directional
   - Switch to `foot_force_phase_reward_adaptive`
   - Expand command ranges: `lin_vel_x=(-1.0, 1.5)`, `lin_vel_y=(-0.5, 0.5)`
   - Add angular velocity commands

3. **Phase 3**: Complex environments
   - Rough terrain with adaptive gait
   - Dynamic obstacle avoidance
   - Real-world deployment

### 🎮 Quick Config Switch for Phase 2

```python
# To enable adaptive gait timing, replace:
foot_force_phase = RewTerm(func=mdp.foot_force_phase_reward, ...)

# With:
foot_force_phase = RewTerm(func=mdp.foot_force_phase_reward_adaptive, 
    params={"target_step_length": 0.5})  # Preferred step length

# And change from constant to variable speed commands:
ranges=CommandRangesCfg(
    lin_vel_x=(-1.0, 1.5),    # Variable speed range (was constant 0.5)
    lin_vel_y=(-0.4, 0.4),    # Lateral movement (was 0.0)
    ang_vel_z=(-1.0, 1.0),    # Turning (was 0.0)
)
``` 