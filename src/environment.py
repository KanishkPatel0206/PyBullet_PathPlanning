"""
environment.py
Builds the PyBullet 3D warehouse:
  - Textured concrete floor
  - Outer boundary walls
  - Realistic 3D mesh shelf units (Procedurally Generated)
  - Start / goal visual markers
Returns the occupancy grid used by the planner.
"""

import math
import random
import pybullet as p
from pathlib import Path
from typing import List, Tuple, Set

# ─── Tuneable Constants ────────────────────────────────────────────────────────
ROWS: int = 40
COLS: int = 40
CELL: float = 0.5          # metres per grid cell
WALL_H: float = 0.6
SHELF_H: float = 0.8       
FLOOR_Z: float = 0.0
WALL_T: float = 0.05

OBSTACLE_DENSITY: float = 0.25 

COL_WALL: Tuple[float, float, float, float]    = (0.25, 0.25, 0.30, 1.0)
COL_START: Tuple[float, float, float, float]   = (0.0,  1.0,  1.0,  1.0)
COL_GOAL: Tuple[float, float, float, float]    = (1.0,  0.18, 0.18, 1.0)
COL_PATH: Tuple[float, float, float, float]    = (0.0,  0.85, 0.25, 1.0)


def grid_to_world(row: int, col: int) -> Tuple[float, float]:
    x = col * CELL - (COLS * CELL) / 2.0 + CELL / 2.0
    y = row * CELL - (ROWS * CELL) / 2.0 + CELL / 2.0
    return x, y


def _create_box(half_extents: List[float], pos: List[float], color: Tuple[float, float, float, float], mass: float = 0.0) -> int:
    col_id = p.createCollisionShape(p.GEOM_BOX, halfExtents=half_extents)
    vis_id = p.createVisualShape(
        p.GEOM_BOX, halfExtents=half_extents,
        rgbaColor=color
    )
    return p.createMultiBody(mass, col_id, vis_id, pos)


def build_warehouse(
    start_cell: Tuple[int, int] = (2, 2), 
    goal_cell: Tuple[int, int] = (37, 37)
) -> Tuple[List[List[bool]], Tuple[int, int], Tuple[int, int]]:
    occupancy = [[False] * COLS for _ in range(ROWS)]

    _make_floor()
    _make_walls(occupancy)
    _make_random_maze(occupancy, start_cell, goal_cell)

    _place_marker(start_cell, COL_START, height=0.06)
    _place_marker(goal_cell,  COL_GOAL,  height=0.06)

    return occupancy, start_cell, goal_cell


def _make_floor() -> None:
    floor_width = COLS * CELL
    floor_length = ROWS * CELL
    
    vis_id = p.createVisualShape(
        p.GEOM_BOX,
        halfExtents=[floor_width / 2, floor_length / 2, 0.01],
        rgbaColor=[0.8, 0.8, 0.8, 1.0] 
    )
    col_id = p.createCollisionShape(
        p.GEOM_BOX,
        halfExtents=[floor_width / 2, floor_length / 2, 0.01]
    )
    
    floor_body = p.createMultiBody(0, col_id, vis_id, [0, 0, FLOOR_Z - 0.01])
    texture_path = str(Path(__file__).parent.parent / "assets" / "pngwing.com.jpg")
    
    try:
        tex_id = p.loadTexture(texture_path)
        p.changeVisualShape(floor_body, -1, textureUniqueId=tex_id)
    except Exception as e:
        print(f"Warning: Could not load texture at {texture_path}. Error: {e}")


def _make_walls(occ: List[List[bool]]) -> None:
    hw = (COLS * CELL) / 2.0
    hh = (ROWS * CELL) / 2.0
    t  = WALL_T
    wh = WALL_H / 2

    walls = [
        ([hw, t, wh], [0,  -hh - t, wh]),   
        ([hw, t, wh], [0,   hh + t, wh]),   
        ([t, hh, wh], [-hw - t, 0, wh]),    
        ([t, hh, wh], [ hw + t, 0, wh]),    
    ]
    
    for half_extents, pos in walls:
        _create_box(half_extents, pos, COL_WALL)

    for c in range(COLS):
        occ[0][c] = True
        occ[ROWS - 1][c] = True
    for r in range(ROWS):
        occ[r][0] = True
        occ[r][COLS - 1] = True


def _spawn_custom_obstacle(row: int, col: int) -> int:
    x, y = grid_to_world(row, col)
    mesh_path = str(Path(__file__).parent.parent / "assets" / "eb_metal_shelf_01.obj")
    
    upright_orientation = p.getQuaternionFromEuler([math.pi/2, 0, 0])
    
    vis_id = p.createVisualShape(
        shapeType=p.GEOM_MESH,
        fileName=mesh_path,
        meshScale=[0.0045, 0.0045, 0.0045], 
        rgbaColor=[0.25, 0.25, 0.28, 1.0],
        visualFrameOrientation=upright_orientation,
        visualFramePosition=[0, 0, 0] # explicitly set visual origin to bottom
    )
    
    col_id = p.createCollisionShape(
        p.GEOM_BOX, 
        halfExtents=[CELL * 0.45, CELL * 0.45, SHELF_H / 2],
        collisionFramePosition=[0, 0, SHELF_H / 2] # Shift collision up from the floor
    )
    
    return p.createMultiBody(
        baseMass=0, 
        baseCollisionShapeIndex=col_id, 
        baseVisualShapeIndex=vis_id, 
        basePosition=[x, y, 0.0] # Spawn exactly on the floor Z=0
    )


def _make_random_maze(occ: List[List[bool]], start: Tuple[int, int], goal: Tuple[int, int]) -> None:
    safe_radius = 2

    for r in range(1, ROWS - 1):
        for c in range(1, COLS - 1):
            
            dist_to_start = abs(r - start[0]) + abs(c - start[1])
            dist_to_goal = abs(r - goal[0]) + abs(c - goal[1])
            
            if dist_to_start <= safe_radius or dist_to_goal <= safe_radius:
                continue
                
            if random.random() < OBSTACLE_DENSITY:
                _spawn_custom_obstacle(r, c)
                occ[r][c] = True


def _place_marker(cell: Tuple[int, int], color: Tuple[float, float, float, float], height: float = 0.04) -> None:
    r, c = cell
    x, y = grid_to_world(r, c)
    vis = p.createVisualShape(
        p.GEOM_BOX,
        halfExtents=[CELL / 2 - 0.02, CELL / 2 - 0.02, height / 2],
        rgbaColor=color
    )
    p.createMultiBody(0, -1, vis, [x, y, height / 2 + 0.01])


def highlight_path(path: List[Tuple[int, int]], start: Tuple[int, int], goal: Tuple[int, int]) -> None:
    for cell in path:
        if cell == start or cell == goal:
            continue
        
        r, c = cell
        x, y = grid_to_world(r, c)
        vis = p.createVisualShape(
            p.GEOM_BOX,
            halfExtents=[CELL / 2 - 0.03, CELL / 2 - 0.03, 0.012],
            rgbaColor=COL_PATH
        )
        p.createMultiBody(0, -1, vis, [x, y, 0.015])