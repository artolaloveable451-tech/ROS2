#!/usr/bin/env python3
"""Mirror visual geometry into collision geometry for links that lack one."""

# 为什么需要它：MoveIt 只用**碰撞体**做碰撞检查。URDF 里只写 visual 不写 collision 时，
# 该连杆在规划场景里等于不存在——MoveIt 会规划出让机械臂穿过货架的轨迹，而且一句错都不报
# （只有 move_group 启动时一行 WARN）。这次就是这么发现的：move_group 报 9 条
# "has visual geometry but no collision geometry"。
#
# 本脚本把每个"只有 visual"的连杆的 origin + geometry 原样复制成 collision，
# 属于机械性的结构修复；几何精修（比如避障包络）留待需要时手工调整。

import re
import sys

LINK_PATTERN = re.compile(
    r'(<link name="([^"]+)">\s*)(<visual>.*?</visual>)(?!\s*<collision>)', re.S)
ORIGIN_PATTERN = re.compile(r'<origin[^>]*/>')
GEOMETRY_PATTERN = re.compile(r'<geometry>.*?</geometry>', re.S)


def add_collision(match: re.Match) -> str:
    """Append a collision block mirroring the visual geometry."""
    prefix, name, visual = match.group(1), match.group(2), match.group(3)
    geometry = GEOMETRY_PATTERN.search(visual)
    if geometry is None:
        print(f'  跳过 {name}：visual 里没有 geometry')
        return match.group(0)
    origin = ORIGIN_PATTERN.search(visual)
    lines = ['    <collision>']
    if origin is not None:
        lines.append('      ' + origin.group(0).strip())
    lines.append('      ' + geometry.group(0).strip())
    lines.append('    </collision>')
    print(f'  补碰撞体: {name}')
    return prefix + visual + '\n' + '\n'.join(lines)


def main() -> int:
    """Patch the xacro in place and report how many links were fixed."""
    if len(sys.argv) != 2:
        print('用法: add_collisions.py <urdf.xacro>')
        return 2
    path = sys.argv[1]
    with open(path, encoding='utf-8') as handle:
        text = handle.read()

    patched, count = LINK_PATTERN.subn(add_collision, text)
    if count == 0:
        print('没有需要补碰撞体的连杆（或已被处理过）')
        return 0

    with open(path, 'w', encoding='utf-8') as handle:
        handle.write(patched)
    print(f'共为 {count} 个连杆补上碰撞体: {path}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
