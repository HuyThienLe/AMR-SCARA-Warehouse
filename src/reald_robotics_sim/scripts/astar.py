#!/usr/bin/env python3
"""astar.py – Mô-đun triển khai thuật toán tìm đường tối ưu A* (A-Star Search Algorithm).

Hàm đánh giá:
    f(n) = g(n) + h(n)
Trong đó:
    - g(n): Tổng chi phí thực tế từ điểm xuất phát (Start) đến ô n hiện tại.
    - h(n): Hàm ước lượng khoảng cách (Heuristic) từ ô n đến điểm đích (Goal),
            sử dụng khoảng cách Euclidean hoặc Manhattan.
    - f(n): Tổng chi phí ước lượng của đường đi qua ô n.

Hỗ trợ di chuyển 8 hướng (kèm chi phí đường chéo sqrt(2)) và kiểm tra an toàn va chạm
dựa trên bản đồ chiếm dụng OccupancyGrid của ROS 2.
"""

import math
import heapq
from typing import List, Tuple, Optional


class AStarPlanner:
    """Bộ giải thuật toán A* trên lưới bản đồ 2D OccupancyGrid (mặc định 8 hướng ngắn nhất)."""

    def __init__(
        self,
        map_data: List[int],
        width: int,
        height: int,
        resolution: float,
        origin_x: float,
        origin_y: float,
        obstacle_threshold: int = 50,
        inflation_radius_cells: int = 3,
        allow_diagonal: bool = True,
        turn_penalty: float = 0.05,
        cost_weight: float = 0.0,
    ):
        """Khởi tạo thuật toán A* với dữ liệu bản đồ ROS 2."""
        self.width = width
        self.height = height
        self.resolution = resolution
        self.origin_x = origin_x
        self.origin_y = origin_y
        self.obstacle_threshold = obstacle_threshold
        self.allow_diagonal = allow_diagonal
        self.turn_penalty = turn_penalty
        self.cost_weight = max(0.0, float(cost_weight))
        self.inflation_radius = max(0, int(inflation_radius_cells))
        self.grid = self._build_inflated_grid(map_data)

        # 8 hướng tìm đường ngắn nhất tự do (hoặc 4 hướng nếu allow_diagonal=False)
        if self.allow_diagonal:
            SQRT2 = math.sqrt(2.0)
            self.motions = [
                (1, 0, 1.0),
                (-1, 0, 1.0),
                (0, 1, 1.0),
                (0, -1, 1.0),
                (1, 1, SQRT2),
                (1, -1, SQRT2),
                (-1, 1, SQRT2),
                (-1, -1, SQRT2),
            ]
        else:
            self.motions = [
                (1, 0, 1.0),
                (-1, 0, 1.0),
                (0, 1, 1.0),
                (0, -1, 1.0),
            ]

    def _build_inflated_grid(self, map_data: List[int]) -> List[int]:
        """Mở rộng bán kính an toàn quanh các ô vật cản để robot không chạm tường/kệ."""
        raw = list(map_data)
        if self.inflation_radius <= 0:
            return raw

        inflated = list(raw)
        r = self.inflation_radius
        w = self.width
        h = self.height
        thresh = self.obstacle_threshold
        offsets = [
            (dx, dy)
            for dx in range(-r, r + 1)
            for dy in range(-r, r + 1)
            if (dx != 0 or dy != 0) and (dx * dx + dy * dy <= r * r)
        ]

        for idx, val in enumerate(raw):
            if val >= thresh:
                mx = idx % w
                my = idx // w
                for dx, dy in offsets:
                    nx, ny = mx + dx, my + dy
                    if 0 <= nx < w and 0 <= ny < h:
                        nidx = ny * w + nx
                        if inflated[nidx] != -1 and inflated[nidx] < thresh:
                            inflated[nidx] = thresh
        return inflated

    def world_to_map(self, wx: float, wy: float) -> Optional[Tuple[int, int]]:
        """Chuyển tọa độ thực World (m) sang tọa độ ô lưới Map (cell)."""
        mx = int(math.floor((wx - self.origin_x) / self.resolution))
        my = int(math.floor((wy - self.origin_y) / self.resolution))
        if 0 <= mx < self.width and 0 <= my < self.height:
            return (mx, my)
        return None

    def map_to_world(self, mx: int, my: int) -> Tuple[float, float]:
        """Chuyển tọa độ ô lưới Map (cell) sang tâm tọa độ thực World (m)."""
        wx = self.origin_x + (mx + 0.5) * self.resolution
        wy = self.origin_y + (my + 0.5) * self.resolution
        return (wx, wy)

    def is_free(self, mx: int, my: int) -> bool:
        """Kiểm tra ô (mx, my) có an toàn để robot đi qua hay không."""
        if 0 <= mx < self.width and 0 <= my < self.height:
            val = self.grid[my * self.width + mx]
            return val != -1 and val < self.obstacle_threshold
        return False

    def heuristic(self, a: Tuple[int, int], b: Tuple[int, int]) -> float:
        """Heuristic Manhattan cho đi 4 hướng, Euclidean nếu đi 8 hướng."""
        dx = abs(a[0] - b[0])
        dy = abs(a[1] - b[1])
        if self.allow_diagonal:
            return math.hypot(dx, dy)
        return float(dx + dy)

    @staticmethod
    def _simplify_orthogonal_cells(cells: List[Tuple[int, int]]) -> List[Tuple[int, int]]:
        """Giữ lại điểm đầu, các góc rẽ vuông góc và điểm đích."""
        if len(cells) <= 2:
            return cells
        out = [cells[0]]
        prev_dir = (cells[1][0] - cells[0][0], cells[1][1] - cells[0][1])
        for i in range(1, len(cells) - 1):
            cur_dir = (cells[i + 1][0] - cells[i][0], cells[i + 1][1] - cells[i][1])
            if cur_dir != prev_dir:
                out.append(cells[i])
                prev_dir = cur_dir
        out.append(cells[-1])
        return out

    def _has_line_of_sight(self, a: Tuple[int, int], b: Tuple[int, int]) -> bool:
        """Kiểm tra đoạn thẳng giữa 2 ô trên lưới có thông thoáng (không cắt góc vật cản/vùng chi phí cao) không."""
        x0, y0 = a
        x1, y1 = b
        dist_cells = math.hypot(x1 - x0, y1 - y0)
        steps = max(2, int(math.ceil(dist_cells * 2.0)))
        if self.cost_weight > 0.0:
            va = self.grid[y0 * self.width + x0]
            vb = self.grid[y1 * self.width + x1]
            los_max_cost = min(self.obstacle_threshold - 1, max(30, max(va, vb) + 5))
        else:
            los_max_cost = self.obstacle_threshold - 1

        for s in range(steps + 1):
            t = s / float(steps)
            fx = x0 + (x1 - x0) * t
            fy = y0 + (y1 - y0) * t
            for cx in (int(math.floor(fx)), int(math.ceil(fx))):
                for cy in (int(math.floor(fy)), int(math.ceil(fy))):
                    if not self.is_free(cx, cy):
                        return False
                    if self.cost_weight > 0.0 and self.grid[cy * self.width + cx] > los_max_cost:
                        return False
        return True

    def _smooth_path_cells(self, cells: List[Tuple[int, int]]) -> List[Tuple[int, int]]:
        """Rút gọn đường đi A* theo đường nhìn thẳng ngắn nhất (string pulling)."""
        if len(cells) <= 2:
            return cells
        smoothed = [cells[0]]
        i = 0
        while i < len(cells) - 1:
            j = len(cells) - 1
            while j > i + 1:
                if self._has_line_of_sight(cells[i], cells[j]):
                    break
                j -= 1
            smoothed.append(cells[j])
            i = j
        return smoothed

    def _find_nearest_free(self, node: Tuple[int, int], max_radius: int = 10) -> Optional[Tuple[int, int]]:
        """Tìm ô trống gần nhất nếu điểm Start/Goal vô tình nằm trong vùng đệm vật cản."""
        if self.is_free(node[0], node[1]):
            return node
        for r in range(1, max_radius + 1):
            for dx in range(-r, r + 1):
                for dy in range(-r, r + 1):
                    cand = (node[0] + dx, node[1] + dy)
                    if self.is_free(cand[0], cand[1]):
                        return cand
        return None

    def plan(
        self,
        start_world: Tuple[float, float],
        goal_world: Tuple[float, float],
    ) -> Optional[List[Tuple[float, float]]]:
        """Thực thi A* tìm đường đi 4 hướng từ Start đến Goal."""
        start = self.world_to_map(*start_world)
        goal = self.world_to_map(*goal_world)

        if not start or not goal:
            return None

        start = self._find_nearest_free(start)
        goal = self._find_nearest_free(goal)
        if not start or not goal:
            return None

        if start == goal:
            return [start_world, goal_world]

        open_set = []
        counter = 0
        h_start = self.heuristic(start, goal)
        heapq.heappush(open_set, (h_start, counter, start, None))

        came_from = {}
        g_score = {start: 0.0}
        closed_set = set()

        while open_set:
            _, _, current, prev_dir = heapq.heappop(open_set)

            if current == goal:
                path_map = [current]
                while current in came_from:
                    current = came_from[current]
                    path_map.append(current)
                path_map.reverse()

                if not self.allow_diagonal:
                    path_map = self._simplify_orthogonal_cells(path_map)
                else:
                    path_map = self._smooth_path_cells(path_map)

                world_path = [self.map_to_world(mx, my) for (mx, my) in path_map]
                world_path[0] = start_world
                world_path[-1] = goal_world
                return world_path

            if current in closed_set:
                continue
            closed_set.add(current)

            for dx, dy, motion_cost in self.motions:
                neighbor = (current[0] + dx, current[1] + dy)
                if neighbor in closed_set or not self.is_free(neighbor[0], neighbor[1]):
                    continue
                # Chống cắt góc vật cản khi đi chéo
                if dx != 0 and dy != 0:
                    if not self.is_free(current[0] + dx, current[1]) or not self.is_free(current[0], current[1] + dy):
                        continue

                cur_dir = (dx, dy)
                turn_cost = self.turn_penalty if (prev_dir is not None and cur_dir != prev_dir) else 0.0
                cell_penalty = 0.0
                if self.cost_weight > 0.0:
                    cval = self.grid[neighbor[1] * self.width + neighbor[0]]
                    if cval > 0:
                        cell_penalty = self.cost_weight * (cval / 100.0)
                tentative_g = g_score[current] + motion_cost + turn_cost + cell_penalty

                if neighbor not in g_score or tentative_g < g_score[neighbor]:
                    came_from[neighbor] = current
                    g_score[neighbor] = tentative_g
                    f_score = tentative_g + self.heuristic(neighbor, goal)
                    counter += 1
                    heapq.heappush(open_set, (f_score, counter, neighbor, cur_dir))

        return None
