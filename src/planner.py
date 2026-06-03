"""
planner.py
A* pathfinding on a 2D occupancy grid.
Returns a list of (row, col) tuples from start to goal.
"""

import heapq
from typing import List, Tuple, Optional, Dict, Set

# Type alias for cleaner function signatures
Cell = Tuple[int, int]


def heuristic(a: Cell, b: Cell) -> int:
    """Calculates the Manhattan distance between two grid cells."""
    return abs(a[0] - b[0]) + abs(a[1] - b[1])


def astar(grid: List[List[bool]], start: Cell, goal: Cell) -> Optional[List[Cell]]:
    """
    Executes the A* search algorithm on a 2D boolean grid.
    
    Args:
        grid: 2D list of booleans where True represents an obstacle.
        start: (row, col) starting coordinate.
        goal: (row, col) destination coordinate.
        
    Returns:
        A list of (row, col) tuples representing the path from start to goal (inclusive).
        Returns None if no valid path exists.
    """
    rows = len(grid)
    cols = len(grid[0])

    # Using heapq instead of PriorityQueue for faster, non-thread-safe performance
    open_set: List[Tuple[float, int, Cell]] = []
    counter = 0
    heapq.heappush(open_set, (0, counter, start))

    came_from: Dict[Cell, Cell] = {}
    g_score: Dict[Cell, int] = {start: 0}
    f_score: Dict[Cell, int] = {start: heuristic(start, goal)}
    
    # O(1) lookup to check if an item is currently in the open_set
    open_set_tracker: Set[Cell] = {start}

    while open_set:
        # Pop the node with the lowest f_score
        _, _, current = heapq.heappop(open_set)
        open_set_tracker.discard(current)

        if current == goal:
            return _reconstruct(came_from, current)

        r, c = current
        
        # Check 4-way connected neighbors (Up, Down, Left, Right)
        for dr, dc in [(-1, 0), (1, 0), (0, -1), (0, 1)]:
            nr, nc = r + dr, c + dc
            
            # Ensure neighbor is within grid bounds and not an obstacle
            if 0 <= nr < rows and 0 <= nc < cols and not grid[nr][nc]:
                neighbor = (nr, nc)
                
                # Distance from start to neighbor through current node
                tentative_g = g_score[current] + 1
                
                if tentative_g < g_score.get(neighbor, float("inf")):
                    # This path is better than any previous one, so record it
                    came_from[neighbor] = current
                    g_score[neighbor] = tentative_g
                    f_score[neighbor] = tentative_g + heuristic(neighbor, goal)
                    
                    if neighbor not in open_set_tracker:
                        counter += 1
                        heapq.heappush(open_set, (f_score[neighbor], counter, neighbor))
                        open_set_tracker.add(neighbor)

    return None  # No path found


def _reconstruct(came_from: Dict[Cell, Cell], current: Cell) -> List[Cell]:
    """Backtracks through the came_from map to build the final path."""
    path = [current]
    while current in came_from:
        current = came_from[current]
        path.append(current)
        
    path.reverse()
    return path