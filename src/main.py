"""
main.py  –  AGV Autonomous Navigation in PyBullet
=================================================
Run:
    python src/main.py

Controls (Free Camera Mode):
    Left-drag   → Mouse Orbit / Look Around
    W / S       → Fly Forward / Backward
    A / D       → Fly Left / Right
    Q / E       → Move Up / Down
    Scroll      → Mouse Zoom
"""

import time
import math
import sys
from pathlib import Path
from typing import List, Tuple

import pybullet as p
import pybullet_data

sys.path.insert(0, str(Path(__file__).parent))

from environment import build_warehouse, highlight_path, CELL, ROWS, COLS
from planner     import astar
from robot       import AGVRobot
from hud         import HUD

# ─── Simulation Settings ──────────────────────────────────────────────────────
GRAVITY: float         = -9.81
SIM_TIMESTEP: float    = 1.0 / 240.0
RENDER_FPS: int        = 60
STEPS_PER_FRAME: int   = max(1, int((1.0 / RENDER_FPS) / SIM_TIMESTEP))

CAM_DISTANCE: float    = 14.0
CAM_YAW: float         = 45.0
CAM_PITCH: float       = -50.0
CAM_FOLLOW_DIST: float = 12.0


def setup_pybullet() -> int:
    client = p.connect(p.GUI)
    p.setAdditionalSearchPath(pybullet_data.getDataPath())
    p.setGravity(0, 0, GRAVITY)
    p.setTimeStep(SIM_TIMESTEP)

    p.configureDebugVisualizer(p.COV_ENABLE_SHADOWS, 1)
    p.configureDebugVisualizer(p.COV_ENABLE_RGB_BUFFER_PREVIEW, 0)
    p.configureDebugVisualizer(p.COV_ENABLE_DEPTH_BUFFER_PREVIEW, 0)
    p.configureDebugVisualizer(p.COV_ENABLE_SEGMENTATION_MARK_PREVIEW, 0)
    p.configureDebugVisualizer(p.COV_ENABLE_GUI, 0)

    p.resetDebugVisualizerCamera(
        cameraDistance=CAM_DISTANCE,
        cameraYaw=CAM_YAW,
        cameraPitch=CAM_PITCH,
        cameraTargetPosition=[0, 0, 0.5]
    )
    return client


def smooth_camera_follow(robot_pos: Tuple[float, float, float], yaw: float) -> None:
    rx, ry, rz = robot_pos
    p.resetDebugVisualizerCamera(
        cameraDistance=CAM_FOLLOW_DIST,
        cameraYaw=yaw,
        cameraPitch=CAM_PITCH,
        cameraTargetPosition=[rx, ry, rz + 0.5]
    )


def draw_lidar_rays(robot_pos: Tuple[float, float, float], num_rays: int = 16, ray_len: float = 2.0) -> List[int]:
    rx, ry, rz = robot_pos
    rz += 0.15
    ray_ids: List[int] = []
    
    for i in range(num_rays):
        angle = (2 * math.pi / num_rays) * i
        ex = rx + ray_len * math.cos(angle)
        ey = ry + ray_len * math.sin(angle)
        
        result = p.rayTest([rx, ry, rz], [ex, ey, rz])[0]
        hit_frac = result[2]
        
        hx = rx + ray_len * hit_frac * math.cos(angle)
        hy = ry + ray_len * hit_frac * math.sin(angle)

        color = [0.0, 1.0, 1.0] if hit_frac >= 1.0 else [1.0, 0.3, 0.0]
        rid = p.addUserDebugLine(
            [rx, ry, rz], [hx, hy, rz],
            lineColorRGB=color, lineWidth=1.0, lifeTime=0.08
        )
        ray_ids.append(rid)
    return ray_ids


# ─── Main Execution ───────────────────────────────────────────────────────────

def main() -> None:
    print("\n" + "=" * 55)
    print("   AGV AUTONOMOUS NAVIGATION — PyBullet 3D Simulation")
    print("=" * 55)

    client = setup_pybullet()
    hud = HUD()

    try:
        hud.set_status("MAPPING")
        hud.log("Generating warehouse layout...")
        print("[1/4] Building warehouse...")
        occupancy, start, goal = build_warehouse()
        hud.log(f"Grid: {ROWS}x{COLS}  |  Cell: {CELL}m")
        time.sleep(1.0)

        hud.set_status("PLANNING")
        hud.log("Running A* search...")
        print("[2/4] Planning path with A*...")
        path = astar(occupancy, start, goal)

        if path is None:
            hud.set_status("NO PATH FOUND")
            hud.log("ERROR: No valid path exists!")
            time.sleep(5)
            p.disconnect()
            return

        hud.set_path_length(len(path))
        hud.log(f"Path found: {len(path)} steps")
        highlight_path(path, start, goal)
        time.sleep(1.2)

        print("[3/4] Spawning robot...")
        hud.log("Loading AGV robot URDF...")
        robot = AGVRobot(start)
        time.sleep(0.8)

        hud.set_status("NAVIGATING")
        hud.log("Click the CAMERA button on the HUD to track!")
        print("[4/4] Navigating...")

        path_index = 1
        cam_yaw = CAM_YAW

        real_time_start = time.time()
        last_frame_time = real_time_start

        while p.isConnected():
            hud.update()

            for _ in range(STEPS_PER_FRAME):
                p.stepSimulation()

            now = time.time()
            dt  = now - last_frame_time
            last_frame_time = now

            if path_index < len(path):
                arrived = robot.move_to_cell(path[path_index], dt)
                if arrived:
                    path_index += 1
                    hud.set_step(path_index, len(path))

            draw_lidar_rays(robot.get_world_pos(), num_rays=12, ray_len=1.8)

            # ── CAMERA CONTROLS ──────────────────────────────────────────────
            keys = p.getKeyboardEvents()

            if hud.auto_follow:
                cam_yaw += 0.04   
                smooth_camera_follow(robot.get_world_pos(), yaw=cam_yaw)
            else:
                # UNREAL ENGINE-STYLE FREE CAMERA
                # Left-Click in PyBullet handles looking around naturally.
                # WASD + Trigonometry handles true directional flying.
                
                cam_params = p.getDebugVisualizerCamera()
                cam_yaw = cam_params[8] 
                cam_pitch = cam_params[9]
                cam_dist = cam_params[10]
                c_target = list(cam_params[11])
                
                moved = False
                move_speed = 12.0 * dt  # Speed normalized to framerate
                
                # Calculate movement vectors based on where the mouse is pointing
                yaw_rad = math.radians(cam_yaw)
                fwd_x = math.cos(yaw_rad)
                fwd_y = math.sin(yaw_rad)
                
                right_x = math.cos(yaw_rad - math.pi/2)
                right_y = math.sin(yaw_rad - math.pi/2)

                if ord('w') in keys and keys[ord('w')] & p.KEY_IS_DOWN:
                    c_target[0] += fwd_x * move_speed
                    c_target[1] += fwd_y * move_speed
                    moved = True
                if ord('s') in keys and keys[ord('s')] & p.KEY_IS_DOWN:
                    c_target[0] -= fwd_x * move_speed
                    c_target[1] -= fwd_y * move_speed
                    moved = True
                if ord('a') in keys and keys[ord('a')] & p.KEY_IS_DOWN:
                    c_target[0] -= right_x * move_speed
                    c_target[1] -= right_y * move_speed
                    moved = True
                if ord('d') in keys and keys[ord('d')] & p.KEY_IS_DOWN:
                    c_target[0] += right_x * move_speed
                    c_target[1] += right_y * move_speed
                    moved = True
                if ord('q') in keys and keys[ord('q')] & p.KEY_IS_DOWN:
                    c_target[2] -= move_speed  # Fly Down
                    moved = True
                if ord('e') in keys and keys[ord('e')] & p.KEY_IS_DOWN:
                    c_target[2] += move_speed  # Fly Up
                    moved = True
                    
                if moved:
                    p.resetDebugVisualizerCamera(cam_dist, cam_yaw, cam_pitch, c_target)
            # ─────────────────────────────────────────────────────────────────

            # End of mission logic
            if path_index >= len(path):
                elapsed = time.time() - real_time_start
                hud.set_status("DESTINATION REACHED")
                hud.log(f"Mission complete in {elapsed:.1f}s")
                print(f"\n✓ Mission complete! Elapsed: {elapsed:.1f}s")

                while p.isConnected():
                    hud.update()
                    p.stepSimulation()
                    
                    if hud.auto_follow:
                        cam_yaw += 0.015
                        smooth_camera_follow(robot.get_world_pos(), yaw=cam_yaw)
                    
                    keys = p.getKeyboardEvents()
                    if ord('q') in keys and keys[ord('q')] & p.KEY_WAS_TRIGGERED:
                        break
                        
                    time.sleep(SIM_TIMESTEP)
                break

            if ord('q') in keys and keys[ord('q')] & p.KEY_WAS_TRIGGERED:
                print("\nQuit key pressed. Aborting mission.")
                break

            time.sleep(SIM_TIMESTEP)

    except KeyboardInterrupt:
        print("\nSimulation interrupted by user (Ctrl+C). Shutting down...")
        
    finally:
        if p.isConnected():
            p.disconnect()
        print("Simulation ended.")


if __name__ == "__main__":
    main()