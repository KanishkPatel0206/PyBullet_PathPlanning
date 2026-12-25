# Warehouse AGV A* Path Planning (PyBullet 3D Simulation)

An autonomous guided vehicle (**AGV**) navigating a procedurally generated **20 × 20 m (40 × 40 cell) 3D warehouse** in **PyBullet**. It models storage shelves as an occupancy grid, computes collision-free shortest routes with **A\* search**, animates wheeled execution with **LiDAR obstacle ray-casting**, and displays live mission status in a **Tkinter HUD**.

![Warehouse AGV 3D Simulation](assets/agv-warehouse-iso.png)

## Why This Matters for Supply Chain & Intralogistics
Warehouse travel accounts for a major share of fulfillment cycle time and operating cost. This simulation demonstrates end-to-end **intralogistics route planning**: translating physical shelf layouts into a discrete occupancy grid, finding guaranteed shortest paths between dock and target bays in ~1 ms, and executing trajectories safely with simulated LiDAR sensing.

## Key Results (50-Layout Benchmark)
Evaluated across 50 seeded 40 × 40 warehouse layouts at 25% shelf density (`start=(2, 2)`, `goal=(37, 37)`, `0.5 m/cell`):

| Metric | Value |
|---|---|
| Grid size | 40 × 40 cells (20 × 20 m, 0.5 m/cell) |
| Solve rate (reachable layouts) | **98.0%** (49 / 50 layouts) |
| Median A\* planning time | **1.00 ms** (mean: 1.04 ms) |
| Mean route length | **35.08 m** (71 steps) |
| Mean detour vs. Manhattan lower bound | **1.002×** |

![A* Occupancy Grid and Benchmark](assets/agv-astar-map.png)

## Project Structure

```text
PyBullet_PathPlanning/
├── src/
│   ├── main.py          # Simulation loop, camera controls, LiDAR rays, mission HUD
│   ├── environment.py   # 40×40 warehouse floor, boundary walls, shelf mesh spawning, path markers
│   ├── planner.py       # 4-connected A* search with Manhattan heuristic & heapq priority queue
│   ├── robot.py         # AGV URDF loading, steering & wheel animation along planned waypoints
│   └── hud.py           # Tkinter status dashboard (mapping → planning → navigating → arrived)
├── urdf/
│   └── agv_robot.urdf   # Custom 4-wheel differential-drive AGV model
└── assets/
    ├── eb_metal_shelf_01.obj
    ├── agv-warehouse-iso.png
    ├── agv-warehouse-top.png
    └── agv-astar-map.png
```

## Quick Start

```bash
git clone https://github.com/KanishkPatel0206/PyBullet_PathPlanning.git
cd PyBullet_PathPlanning
pip install pybullet numpy
python src/main.py
```

**Controls:** Left-drag to orbit, `W/A/S/D` to fly, `Q/E` to move down/up, scroll to zoom, or click **CAMERA** on the HUD for auto-follow tracking.

## Tech Stack
- **Python 3**, **PyBullet** (rigid-body physics & ray-casting)
- **A\* Search** (Manhattan heuristic, `heapq` priority queue, O(1) open-set tracking)
- **Tkinter** (live mission telemetry dashboard)
