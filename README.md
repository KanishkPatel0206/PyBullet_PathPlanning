# 🦾 PyBullet Arm Simulation with Reinforcement Learning

A physics-based **KUKA iiwa 7-DOF robotic arm** simulation trained with **PPO (Proximal Policy Optimization)** to reach randomly generated 3D targets. Built with PyBullet and Stable-Baselines3.

---

## 📋 Table of Contents

- [Overview](#overview)
- [Project Structure](#project-structure)
- [Installation](#installation)
- [Usage](#usage)
- [Environments](#environments)
- [Training Scripts](#training-scripts)
- [Evaluation](#evaluation)
- [Reward Function](#reward-function)
- [TensorBoard](#tensorboard)
- [Dependencies](#dependencies)

---

## Overview

The agent controls a simulated **KUKA iiwa arm** and learns to move its end-effector to a randomly spawned red sphere target in 3D space. Two environment variants are provided — a lightweight 10-dim observation version (`arm_env.py`) and a richer 23-dim version (`env.py`) that includes joint velocities, end-effector position, and the relative displacement to the target.

Training is done entirely with PPO from Stable-Baselines3 and supports:
- **Headless (fast) training** with vectorized parallel environments
- **GUI training** to watch the arm learn in real time
- **Checkpointing** to save progress every N steps
- **TensorBoard logging** for reward curves

---

## Project Structure

```
Pybullet_Arm_Simulation_With_RL/
│
├── arm_env.py       # Env v1 — 10-dim obs (joint angles + target pos)
├── env.py           # Env v2 — 23-dim obs (angles + vels + EE pos + target + relative)
│
├── train.py         # Fast headless training — 8x SubprocVecEnv, 500k steps
├── train2.py        # GUI training — DummyVecEnv, 3M steps, checkpoints every 100k
├── train3.py        # GUI training (env.py) — Monitor wrapper, checkpoints every 50k
│
├── evaluate.py      # Load saved model and run 10 visual evaluation episodes
│
└── requirements.txt
```

---

## Installation

### Prerequisites

- Python 3.8+

### Steps

```bash
# 1. Clone the repository
git clone https://github.com/KanishkPatel0206/Pybullet_Arm_Simulation_With_RL.git
cd Pybullet_Arm_Simulation_With_RL

# 2. Create and activate a virtual environment
python -m venv venv
source venv/bin/activate        # Linux / macOS
venv\Scripts\activate           # Windows

# 3. Install dependencies
pip install -r requirements.txt
```

> **Windows GPU note:** `train3.py` automatically sets `KMP_DUPLICATE_LIB_OK=True` to prevent the common OpenMP crash when using PyTorch with a GPU.

---

## Usage

### Quick headless training (fastest)

```bash
python train.py
```

Runs **8 parallel environments** using `SubprocVecEnv` for 500,000 timesteps. No GUI — optimized for speed. Saves model as `ppo_kuka_reach.zip`.

### GUI training — watch the arm learn

```bash
python train2.py   # Uses arm_env.py (10-dim obs), 3M steps
# or
python train3.py   # Uses env.py (23-dim obs), 3M steps, checkpoints every 50k
```

A PyBullet window opens and you can watch the arm progressively improve. Expect visible reaching behavior around **1–2M steps**.

You can stop training at any time with `Ctrl+C` — `train3.py` will save the model automatically on interrupt.

---

## Environments

### `arm_env.py` — `KukaReachEnv` (v1)

| Property           | Value                                      |
|--------------------|--------------------------------------------|
| Robot              | KUKA iiwa (`kuka_iiwa/model.urdf`)         |
| DOF                | 7 revolute joints                          |
| Action space       | `Box(-1.0, 1.0, shape=(7,))` — normalized joint velocities |
| Observation space  | `Box(-∞, ∞, shape=(10,))` — 7 joint angles + 3D target pos |
| Max steps / episode| 500                                        |
| Success threshold  | 0.05 m from target                         |

### `env.py` — `KukaReachEnv` (v2, richer)

| Property           | Value                                      |
|--------------------|--------------------------------------------|
| Observation space  | `Box(-∞, ∞, shape=(23,))` — 7 joint angles + 7 joint velocities + 3D EE pos + 3D target pos + 3D relative vector |
| Reset speed        | Uses `pb.saveState` / `pb.restoreState` for fast resets (no URDF reload) |
| Info dict          | Returns `{"is_success": True/False}`       |

**Target workspace** (both envs):
```
x ∈ [0.3, 0.7]   y ∈ [-0.4, 0.4]   z ∈ [0.2, 0.6]
```

---

## Training Scripts

| Script     | Env       | Vec Env        | Steps | GUI | Checkpoints        |
|------------|-----------|----------------|-------|-----|--------------------|
| `train.py` | `arm_env` | SubprocVecEnv×8| 500k  | ❌  | —                  |
| `train2.py`| `arm_env` | DummyVecEnv×1  | 3M    | ✅  | Every 100k → `./checkpoints/` |
| `train3.py`| `env`     | DummyVecEnv×1  | 3M    | ✅  | Every 50k → `./checkpoints/`  |

All scripts use **PPO** with `MlpPolicy`, `batch_size=256`, `ent_coef=0.005`, and log to `./ppo_kuka_tensorboard/`.

---

## Evaluation

```bash
python evaluate.py
```

Loads `ppo_kuka_reach.zip` and runs **10 episodes** in GUI mode. Each episode reports whether the arm succeeded (reached the target) or timed out.

```
Episode 1/10 - SUCCESS! Total Reward: 47.83
Episode 2/10 - FAILED (Timeout). Total Reward: -38.21
...
```

> Make sure you have a trained model saved as `ppo_kuka_reach.zip` in the same directory before running evaluate.

---

## Reward Function

Both environments use a **dense + sparse** reward:

```
reward = -α × distance(EE, target) - β × penalty
```

| Term       | v1 (`arm_env.py`)              | v2 (`env.py`)                   |
|------------|--------------------------------|---------------------------------|
| α          | 1.0                            | 1.0                             |
| penalty    | joint velocity norm (β = 0.1)  | action norm (β = 0.05)          |
| success    | +50.0 bonus when distance < 0.05 m | +50.0 bonus when distance < 0.05 m |

---

## TensorBoard

```bash
tensorboard --logdir ./ppo_kuka_tensorboard
```

Then open [http://localhost:6006](http://localhost:6006) to view episode reward curves, episode length, and policy/value loss.

---

## Dependencies

```
gymnasium>=0.28.1
stable-baselines3>=2.0.0
pybullet>=3.2.5
numpy>=1.20.0
```

Install with:

```bash
pip install -r requirements.txt
```

---

> Built with [PyBullet](https://pybullet.org) · [Stable-Baselines3](https://stable-baselines3.readthedocs.io) · [Gymnasium](https://gymnasium.farama.org)