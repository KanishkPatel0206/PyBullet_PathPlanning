"""
robot.py
Loads the AGV URDF and provides a simple controller:
  - smooth positional teleport (kinematic body)
  - wheel spin animation
  - heading rotation toward next waypoint
  - glow effect via a dynamic point-light (debug visualiser sphere)
"""

import math
import pybullet as p
from pathlib import Path
from typing import Tuple, List

from environment import grid_to_world, CELL

# ─── Tuneable Constants ────────────────────────────────────────────────────────
ROBOT_START_Z: float = 0.07                    # Chassis height off floor
MOVE_SPEED: float    = 2.5                     # Cells per second
WHEEL_JOINTS: Tuple[int, int, int, int] = (0, 1, 2, 3)
WHEEL_RADIUS: float  = 0.07                    # Must match URDF cylinder radius
GLOW_COLOR: Tuple[float, float, float, float] = (0.0, 1.0, 1.0, 0.18)


class AGVRobot:
    """
    Represents the simulated Autonomous Guided Vehicle (AGV) in PyBullet.
    Handles URDF loading, kinematic movement, and visual states (wheel rotation, glow).
    """
    
    def __init__(self, start_cell: Tuple[int, int]) -> None:
        # Resolve path cleanly using pathlib (looks for ../urdf/agv_robot.urdf)
        urdf_path = str(Path(__file__).parent.parent / "urdf" / "agv_robot.urdf")
        
        r, c = start_cell
        x, y = grid_to_world(r, c)

        # Load the physical model
        self.robot_id: int = p.loadURDF(
            urdf_path,
            basePosition=[x, y, ROBOT_START_Z],
            baseOrientation=p.getQuaternionFromEuler([0, 0, 0]),
            useFixedBase=False,
            flags=p.URDF_USE_INERTIA_FROM_FILE
        )

        # Disable motor friction so we can set positions freely (kinematic control)
        for j in WHEEL_JOINTS:
            p.setJointMotorControl2(
                self.robot_id, j,
                controlMode=p.VELOCITY_CONTROL,
                force=0
            )

        # Visual indicator (glow sphere)
        self._glow_id: int = self._create_glow()

        # State tracking (current_pos is a List because we mutate it continuously)
        self.current_pos: List[float] = [x, y, ROBOT_START_Z]
        self.heading: float = 0.0          # Radians, world Z-up
        self.wheel_angle: float = 0.0

    # ─── Public API ──────────────────────────────────────────────────────────

    def move_to_cell(self, cell: Tuple[int, int], dt: float) -> bool:
        """
        Smoothly move toward the target cell each simulation step.
        Returns True when the robot has arrived at the center of the cell.
        """
        r, c  = cell
        tx, ty = grid_to_world(r, c)
        tz    = ROBOT_START_Z

        dx = tx - self.current_pos[0]
        dy = ty - self.current_pos[1]
        dist = math.hypot(dx, dy)

        step = MOVE_SPEED * CELL * dt
        arrived = dist <= step

        # Apply positional step
        if arrived:
            self.current_pos = [tx, ty, tz]
        else:
            ratio = step / dist
            self.current_pos[0] += dx * ratio
            self.current_pos[1] += dy * ratio

        # Face the direction of travel (avoiding atan2 jitter on arrival)
        if dist > 0.001:
            self.heading = math.atan2(dy, dx)

        # Update visuals and pose
        self._apply_pose()
        self._spin_wheels(step)
        self._update_glow()

        return arrived

    def get_world_pos(self) -> Tuple[float, float, float]:
        """Returns the current absolute (X, Y, Z) coordinates of the robot."""
        return tuple(self.current_pos)

    # ─── Internals ───────────────────────────────────────────────────────────

    def _apply_pose(self) -> None:
        """Sets the PyBullet base pose using current position and heading."""
        orn = p.getQuaternionFromEuler([0, 0, self.heading])
        p.resetBasePositionAndOrientation(
            self.robot_id, self.current_pos, orn
        )

    def _spin_wheels(self, dist_moved: float) -> None:
        """Animates wheel joints purely based on distance traveled."""
        angle_delta = dist_moved / WHEEL_RADIUS
        self.wheel_angle += angle_delta
        
        for j in WHEEL_JOINTS:
            p.resetJointState(self.robot_id, j, self.wheel_angle)

    def _create_glow(self) -> int:
        """Spawns an intangible sphere to act as an aesthetic glow/light source."""
        vis = p.createVisualShape(
            p.GEOM_SPHERE, radius=0.12,
            rgbaColor=list(GLOW_COLOR)
        )
        # Spawn far below the world initially
        return p.createMultiBody(0, -1, vis, [0, 0, -999])

    def _update_glow(self) -> None:
        """Snaps the glow sphere slightly above the robot's chassis."""
        gx, gy, gz = self.current_pos
        p.resetBasePositionAndOrientation(
            self._glow_id,
            [gx, gy, gz + 0.12],
            [0, 0, 0, 1]
        )
        