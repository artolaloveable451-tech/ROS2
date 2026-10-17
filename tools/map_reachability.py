"""Check which goal poses are actually reachable in the static map (with robot inflation)."""

# 为什么需要它：M8 端到端实测"送达点导航失败"，Nav2 全局规划器只会说
#   "GridBased failed to create plan ... to (1.60, 1.60)"
# 看不出是目标被障碍围住、还是通道太窄装不下机器人。对一个手绘静态地图来说，
# 唯一可靠的判据是：按机器人半径做膨胀后，从起点做一次 BFS，看目标是否在同一连通块里。
# 用法：python3 tools/map_reachability.py [地图yaml] [起点x,y] [目标x,y ...]

import os
import sys
from collections import deque

FREE_THRESHOLD = 250      # PGM 里 >= 这个灰度视作空闲
DEFAULT_RADIUS_M = 0.4    # 与 nav2_params.yaml 的 robot_radius 一致


def load_map(yaml_path):
    """Parse a ROS map yaml plus its PGM into (width, height, resolution, origin, pixels)."""
    with open(yaml_path, encoding='utf-8') as handle:
        lines = handle.read().splitlines()
    fields = {}
    for line in lines:
        if ':' in line:
            key, value = line.split(':', 1)
            fields[key.strip()] = value.strip()
    resolution = float(fields['resolution'])
    origin = [float(v) for v in fields['origin'].strip('[]').split(',')]
    pgm_path = os.path.join(os.path.dirname(yaml_path), fields['image'])
    data = open(pgm_path, 'rb').read()
    parts = data.split(b'\n')
    index = 1
    while parts[index].startswith(b'#'):
        index += 1
    width, height = [int(v) for v in parts[index].split()]
    pixels = b'\n'.join(parts[index + 1:])
    return width, height, resolution, origin, pixels


def to_cell(gx, gy, width, height, resolution, origin):
    """Convert world coordinates into a map cell (column, row)."""
    return int((gx - origin[0]) / resolution), height - 1 - int((gy - origin[1]) / resolution)


def reachable_from(width, height, resolution, pixels, start_cell, radius_m):
    """BFS over free cells after inflating obstacles by the robot radius."""
    free = bytearray(width * height)
    for row in range(height):
        for column in range(width):
            free[row * width + column] = 1 if pixels[row * width + column] >= FREE_THRESHOLD else 0
    pad = int(round(radius_m / resolution))
    blocked = bytearray(width * height)
    for row in range(height):
        for column in range(width):
            if free[row * width + column]:
                continue
            for dr in range(-pad, pad + 1):
                for dc in range(-pad, pad + 1):
                    rr, cc = row + dr, column + dc
                    if 0 <= rr < height and 0 <= cc < width:
                        blocked[rr * width + cc] = 1
    seen = bytearray(width * height)
    start = (start_cell[1], start_cell[0])
    if blocked[start[0] * width + start[1]]:
        return None
    queue = deque([start])
    seen[start[0] * width + start[1]] = 1
    while queue:
        row, column = queue.popleft()
        for dr, dc in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            rr, cc = row + dr, column + dc
            if 0 <= rr < height and 0 <= cc < width and not seen[rr * width + cc] \
                    and not blocked[rr * width + cc]:
                seen[rr * width + cc] = 1
                queue.append((rr, cc))
    return seen


def clearance_map(width, height, pixels, resolution):
    """Return per-cell distance (m) to the nearest occupied/unknown cell."""
    blocked = bytearray(width * height)
    for row in range(height):
        for column in range(width):
            occupied = pixels[row * width + column] >= FREE_THRESHOLD
            blocked[row * width + column] = 0 if occupied else 1
    dist = [None] * (width * height)
    queue = deque()
    for index in range(width * height):
        if blocked[index]:
            dist[index] = 0.0
            queue.append(index)
    while queue:
        index = queue.popleft()
        row, column = divmod(index, width)
        for dr, dc in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            rr, cc = row + dr, column + dc
            if 0 <= rr < height and 0 <= cc < width:
                nxt = rr * width + cc
                if dist[nxt] is None:
                    dist[nxt] = dist[index] + resolution
                    queue.append(nxt)
    return dist


def main() -> int:
    """Report reachability of the requested goals from the start pose."""
    yaml_path = sys.argv[1] if len(sys.argv) > 1 else \
        'src/warehouse_bringup/maps/warehouse.yaml'
    start = tuple(float(v) for v in (sys.argv[2] if len(sys.argv) > 2 else '4.8,-0.58').split(','))
    goals = [tuple(float(v) for v in item.split(',')) for item in sys.argv[3:]] or \
        [(1.6, 1.6), (1.6, 1.35)]
    width, height, resolution, origin, pixels = load_map(yaml_path)
    print(f'{yaml_path}: {width}x{height} res={resolution} origin={origin} start={start}')
    # 净距分析：定位误差实测 ±0.26 m，若路线穿过净距 < 0.3 m 的通道，
    # 机器人很容易被判进致命格 —— 之后全局规划对它"无解"（M8 实测中段失败的样子）。
    dist = clearance_map(width, height, pixels, resolution)
    print('  净距（到最近障碍/未知格的距离）:')
    for gx, gy in [start] + goals:
        column, row = to_cell(gx, gy, width, height, resolution, origin)
        if 0 <= column < width and 0 <= row < height:
            print(f'    ({gx}, {gy}) 净距 = {dist[row * width + column]:.2f} m')
    tight = [(index, value) for index, value in enumerate(dist)
             if value is not None and 0.0 < value < 0.30]
    print(f'  全图净距 < 0.30 m 的格子数 = {len(tight)}（这些地方定位稍偏就会踩进致命格）')
    for radius in (DEFAULT_RADIUS_M, 0.3, 0.2):
        start_cell = to_cell(*start, width, height, resolution, origin)
        seen = reachable_from(width, height, resolution, pixels, start_cell, radius)
        if seen is None:
            print(f'  半径 {radius} m：起点本身被占据，无法判定')
            continue
        for gx, gy in goals:
            column, row = to_cell(gx, gy, width, height, resolution, origin)
            ok = 0 <= column < width and 0 <= row < height and bool(seen[row * width + column])
            print(f'  半径 {radius} m  ({gx}, {gy}) 可达={ok}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
