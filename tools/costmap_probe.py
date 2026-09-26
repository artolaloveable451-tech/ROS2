"""Dump the live global costmap and compare specific cells with the static map."""

# 为什么需要它：M8 送达段 Nav2 报 "failed to generate a valid path to (1.60, 1.00)"，
# 而 tools/map_reachability.py 对**静态地图**的分析显示路线与工位都可达、净距 0.65~1.85 m。
# 两边结论矛盾，说明问题在**运行时代价地图**（static_layer 没收到地图、未知区被判致命、
# 或膨胀把通道封死），只有把活栈里的 /global_costmap/costmap 抓下来逐点对账才能定论。
# 用法（栈起来后）：python3 tools/costmap_probe.py 4.8,-0.58 1.6,1.0 3.0,0.5

import sys
import time

import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from tf2_ros import Buffer, TransformListener

FREE_MAX = 30        # 0~30 视作可通行
LETHAL_MIN = 99      # 99/100 = 致命
UNKNOWN = -1


class CostmapProbe(Node):
    """Collect one global costmap message and a TF lookup for the robot pose."""

    def __init__(self) -> None:
        super().__init__('costmap_probe')
        self.latest = None
        # Nav2 的代价地图话题是 **transient_local**（latched）：默认的 volatile 订阅者
        # 只能等到下一次发布（1 Hz）才收得到，若订阅时机不巧就会一直"没收到"。
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, '/global_costmap/costmap', self._on_map, qos)
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)

    def _on_map(self, message) -> None:
        self.latest = message

    def robot_pose(self):
        """Return (x, y) of base_footprint in map, or None when TF is unavailable."""
        try:
            transform = self.buffer.lookup_transform('map', 'base_footprint',
                                                     rclpy.time.Time())
        except Exception:
            return None
        return (transform.transform.translation.x, transform.transform.translation.y)


def describe(grid, x, y):
    """Return the costmap value at world (x, y) plus a readable verdict."""
    info = grid.info
    origin = info.origin.position
    column = int((x - origin.x) / info.resolution)
    row = int((y - origin.y) / info.resolution)
    if not (0 <= column < info.width and 0 <= row < info.height):
        return f'({x}, {y}) 超出代价地图范围'
    value = grid.data[row * info.width + column]
    if value == UNKNOWN:
        verdict = '未知（track_unknown_space=true 时按致命处理）'
    elif value >= LETHAL_MIN:
        verdict = '致命/内切'
    elif value > FREE_MAX:
        verdict = f'膨胀代价 {value}'
    else:
        verdict = '空闲'
    return f'({x}, {y}) 像素({column},{row}) 值={value} -> {verdict}'


def main() -> int:
    """Print the global costmap summary and the requested cells."""
    points = [tuple(float(v) for v in item.split(',')) for item in sys.argv[1:]] or \
        [(4.8, -0.58), (1.6, 1.0)]
    rclpy.init()
    node = CostmapProbe()
    deadline = time.monotonic() + 30.0
    while node.latest is None and time.monotonic() < deadline and rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.1)
    if node.latest is None:
        print('FAIL  30 s 内没收到 /global_costmap/costmap（导航阶段没起来？）')
        rclpy.shutdown()
        return 1

    grid = node.latest
    info = grid.info
    print(f'全局代价地图: {info.width}x{info.height} res={info.resolution:.3f} '
          f'origin=({info.origin.position.x:.2f}, {info.origin.position.y:.2f})')

    for _ in range(10):
        rclpy.spin_once(node, timeout_sec=0.05)
    pose = node.robot_pose()
    if pose is not None:
        print('  ' + describe(grid, pose[0], pose[1]) + '   <- 机器人当前位置')
        points = [pose] + [p for p in points]
    else:
        print('  （拿不到 map->base_footprint，跳过机器人位置）')

    for x, y in points:
        print('  ' + describe(grid, x, y))

    lethal = sum(1 for v in grid.data if v >= LETHAL_MIN)
    unknown = sum(1 for v in grid.data if v == UNKNOWN)
    total = len(grid.data)
    print(f'  统计：致命 {lethal}/{total}（{lethal / total:.1%}）'
          f'  未知 {unknown}/{total}（{unknown / total:.1%}）')
    if unknown == total:
        print('  结论：整张全局代价地图都是未知 —— static_layer 根本没收到 /map')
    node.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
