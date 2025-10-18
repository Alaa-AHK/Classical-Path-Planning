from __future__ import annotations
import math
from typing import List, Tuple
from src.models import CarPose, Cone, Path2D
from scipy.interpolate import splprep, splev
import numpy as np

STEP_SIZE = 0.5
SAFE_OFFSET = 1

class PathPlanning:
    def __init__(self, car_pose: CarPose, cones: List[Cone]):
        self.car_pose = car_pose
        self.cones = cones

    def _sort_by_distance(self, cones: List[Cone]) -> List[Cone]:
        cx, cy = self.car_pose.x, self.car_pose.y
        return sorted(cones, key=lambda c: (c.x - cx)**2 + (c.y - cy)**2)

    def yellow_only_path(self, start: Tuple[float, float], yellow: Cone) -> List[Tuple[float, float]]:
        cx, cy = start
        direction = (yellow.x - cx, yellow.y - cy)
        norm = math.hypot(*direction)
        if norm < 1e-6:
            direction = (math.cos(self.car_pose.yaw), math.sin(self.car_pose.yaw))
            norm = 1.0
        direction = (direction[0]/norm, direction[1]/norm)
        perp = (-direction[1], direction[0])
        target = (yellow.x + perp[0] * SAFE_OFFSET, yellow.y + perp[1] * SAFE_OFFSET)
        return self._linear_points(start, target)

    def blue_only_path(self, start: Tuple[float, float], blue: Cone) -> List[Tuple[float, float]]:
        cx, cy = start
        direction = (blue.x - cx, blue.y - cy)
        norm = math.hypot(*direction)
        if norm < 1e-6:
            direction = (math.cos(self.car_pose.yaw), math.sin(self.car_pose.yaw))
            norm = 1.0
        direction = (direction[0]/norm, direction[1]/norm)
        perp = (direction[1], -direction[0])
        target = (blue.x + perp[0] * SAFE_OFFSET, blue.y + perp[1] * SAFE_OFFSET)
        return self._linear_points(start, target)

    def yellow_blue_path(self, start: Tuple[float, float], yellow: Cone, blue: Cone) -> List[Tuple[float, float]]:
        cx, cy = start
        mid = ((yellow.x + blue.x)/2, (yellow.y + blue.y)/2)
        return self._linear_points(start, mid)

    def _linear_points(self, start: Tuple[float, float], end: Tuple[float, float]) -> List[Tuple[float, float]]:
        x0, y0 = start
        x1, y1 = end
        dx = x1 - x0
        dy = y1 - y0
        dist = math.hypot(dx, dy)
        if dist < 1e-6:
            return []
        steps = max(1, int(dist / STEP_SIZE))
        return [(x0 + dx * i / steps, y0 + dy * i / steps) for i in range(steps+1)]
    
        
    def generatePath(self) -> Path2D:
        yellow_cones = self._sort_by_distance([c for c in self.cones if c.color == 0])
        blue_cones = self._sort_by_distance([c for c in self.cones if c.color == 1])

        if not yellow_cones and not blue_cones:
                cx, cy, yaw = self.car_pose.x, self.car_pose.y, self.car_pose.yaw
                return [(cx + math.cos(yaw)*STEP_SIZE*i, cy + math.sin(yaw)*STEP_SIZE*i) for i in range(1, 21)]

        path: Path2D = []
        current_pos = (self.car_pose.x, self.car_pose.y)
        path.append(current_pos)

        start_dx = math.cos(self.car_pose.yaw) * STEP_SIZE*3
        start_dy = math.sin(self.car_pose.yaw) * STEP_SIZE*3
        first_step = (current_pos[0] + start_dx, current_pos[1] + start_dy)
        path.append(first_step)
        current_pos = first_step


        while yellow_cones or blue_cones:
            
            if yellow_cones and blue_cones:
                y = yellow_cones.pop(0)
                b = blue_cones.pop(0)
                segment = self.yellow_blue_path(current_pos, y, b)
            elif yellow_cones:
                y = yellow_cones.pop(0)
                segment = self.yellow_only_path(current_pos, y)
            elif blue_cones:
                b = blue_cones.pop(0)
                segment = self.blue_only_path(current_pos, b)

            path.extend(segment)
            if segment:
                current_pos = segment[-1]

        if len(path) > 3:
            path = list(dict.fromkeys(path))

            x = [p[0] for p in path]
            y = [p[1] for p in path]

            tck, u = splprep([x, y], s=1.0, k=min(3, len(x)-1))
            u_new = np.linspace(0, 1, len(x)*5)
            x_new, y_new = splev(u_new, tck)
            path = list(zip(x_new, y_new))

        return path
    



