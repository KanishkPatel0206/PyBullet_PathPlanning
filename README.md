# Warehouse AGV A* Path Planning (PyBullet 3D Simulation)

An autonomous guided vehicle (**AGV**) navigating a procedurally generated **20 × 20 m (40 × 40 cell) 3D warehouse** in **PyBullet**. It models storage shelves as an occupancy grid, computes collision-free shortest routes with **A\* search**, animates the vehicle along the route, draws **simulated LiDAR rays**, and displays live mission status in a **Tkinter HUD**.

![Warehouse AGV 3D Simulation](assets/agv-warehouse-iso.png)

## Why This Matters for Supply Chain & Intralogistics
Warehouse travel accounts for a major share of fulfillment cycle time and operating cost. This simulation demonstrates end-to-end **intralogistics route planning**: translating physical shelf layouts into a discrete occupancy grid, finding guaranteed shortest paths between dock and target bays in about 1 ms, and showing the trip in 3D.

> The LiDAR rays only show what a sensor would see. They do not steer the vehicle, which follows the planned route exactly.

## Key Results (1,000 random layouts)

40 × 40 warehouse grids with 25% shelf density, from `start=(2, 2)` to `goal=(37, 37)`:

| Metric | Value |
|---|---|
| Layouts where a route was found | **96.5%** (965 of 1,000; in the rest, shelves block every route) |
| Median planning time | **about 1 ms** |
| Mean route length | **35.14 m** |
| Mean detour vs. the straight grid distance | **1.004×** |

Repeat it with `python src/benchmark.py --layouts 1000`. It needs only Python. Planning time depends on your computer.

![A* Occupancy Grid and Benchmark](assets/agv-astar-map.png)

## Project Structure

```text
PyBullet_PathPlanning/
├── src/
│   ├── main.py          # Simulation loop, camera controls, LiDAR rays, mission HUD
│   ├── environment.py   # 40×40 warehouse floor, boundary walls, shelf mesh spawning, path markers
│   ├── planner.py       # 4-connected A* search with Manhattan heuristic & heapq priority queue
│   ├── robot.py         # AGV URDF loading, steering & wheel animation along planned waypoints
│   ├── benchmark.py     # Repeats the results above without the 3D simulation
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
