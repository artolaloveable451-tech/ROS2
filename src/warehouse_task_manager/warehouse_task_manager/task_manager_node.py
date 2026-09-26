"""Task Manager: WMS 指令 -> Nav2 导航 + 视觉伺服对准 + 机械臂抓放（PDF §9）."""

# 状态机严格照 warehouse_msgs/msg/TaskState.msg 里的权威定义：
#   IDLE -> ACCEPTED -> NAV_TO_SHELF -> SEARCHING -> ALIGNING -> GRASPING
#        -> NAV_TO_STATION -> PLACING -> DONE；任一步失败 -> FAILED，取消 -> CANCELLED
#
# 为什么必须有 ALIGNING 这一段（M4 实测结论，不是想当然）：
#   导航的到位误差**横向散布 0.16~0.21 m**（收紧 xy_goal_tolerance 后 x 方向已到 0.074~0.089 m，
#   横向仍是散布项），而抓取站距是按厘米标定的（0.47 m ± 3 cm）。直接用导航结果去抓，
#   机械臂必然够不到 —— 表现为"导航报成功但抓取总是失败"，极难查。
#   所以这里用感知给出的目标距离做**闭环微调**：一步一步前进，直到 x 落到 stand_off 容差内。
#
# 架构约定：夹爪只由 manipulation 层驱动。放置阶段调 GraspBox 的 release_only 模式，
# 而不是让调度层直接往 /gripper_controller/commands 发消息。

import math
import threading
import time

import rclpy
from geometry_msgs.msg import Twist
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from tf2_ros import Buffer, TransformListener

from warehouse_msgs.action import GraspBox
from warehouse_msgs.msg import TaskState
from warehouse_msgs.srv import DetectObject, SubmitTask

STATE_IDLE = 'IDLE'
STATE_ACCEPTED = 'ACCEPTED'
STATE_NAV_TO_SHELF = 'NAV_TO_SHELF'
STATE_SEARCHING = 'SEARCHING'
STATE_ALIGNING = 'ALIGNING'
STATE_GRASPING = 'GRASPING'
STATE_NAV_TO_STATION = 'NAV_TO_STATION'
STATE_PLACING = 'PLACING'
STATE_DONE = 'DONE'
STATE_FAILED = 'FAILED'
STATE_CANCELLED = 'CANCELLED'


class TaskManager(Node):
    """Accept WMS commands, run them one at a time, and publish the task state."""

    def __init__(self) -> None:
        super().__init__('task_manager')
        self.declare_parameter('stand_off_m', 0.47)
        self.declare_parameter('align_tolerance_m', 0.03)
        self.declare_parameter('align_lateral_tolerance_m', 0.04)
        self.declare_parameter('align_speed_mps', 0.05)
        self.declare_parameter('align_timeout_s', 45.0)
        self.declare_parameter('align_lost_tolerance', 3)
        self.declare_parameter('align_turn_limit_rps', 0.3)
        self.declare_parameter('align_max_jump_m', 1.0)
        self.declare_parameter('reacquire_turn_rps', 0.25)
        self.declare_parameter('reacquire_burst_s', 0.6)
        self.declare_parameter('sweep_turn_rps', 0.3)
        self.declare_parameter('sweep_burst_s', 0.8)
        self.declare_parameter('nav_timeout_s', 180.0)
        self.declare_parameter('grasp_timeout_s', 240.0)
        self.declare_parameter('detect_attempts', 10)
        self.declare_parameter('target_max_height_m', 0.45)
        self.declare_parameter('queue_capacity', 3)
        self.declare_parameter('nav_goal_tolerance_m', 0.15)
        self.declare_parameter('shelf_poses', [
            'A3,4.8,-0.58,-1.5708',
            'packing_station,1.6,1.6,1.5708',
        ])

        self.stand_off_m = float(self.get_parameter('stand_off_m').value)
        self.align_tolerance_m = float(self.get_parameter('align_tolerance_m').value)
        self.align_lateral_tolerance_m = float(
            self.get_parameter('align_lateral_tolerance_m').value)
        self.align_speed_mps = float(self.get_parameter('align_speed_mps').value)
        self.align_timeout_s = float(self.get_parameter('align_timeout_s').value)
        self.align_lost_tolerance = int(self.get_parameter('align_lost_tolerance').value)
        self.align_turn_limit_rps = float(self.get_parameter('align_turn_limit_rps').value)
        self.align_max_jump_m = float(self.get_parameter('align_max_jump_m').value)
        self.reacquire_turn_rps = float(self.get_parameter('reacquire_turn_rps').value)
        self.reacquire_burst_s = float(self.get_parameter('reacquire_burst_s').value)
        self.sweep_turn_rps = float(self.get_parameter('sweep_turn_rps').value)
        self.sweep_burst_s = float(self.get_parameter('sweep_burst_s').value)
        self.nav_timeout_s = float(self.get_parameter('nav_timeout_s').value)
        self.grasp_timeout_s = float(self.get_parameter('grasp_timeout_s').value)
        self.detect_attempts = int(self.get_parameter('detect_attempts').value)
        self.target_max_height_m = float(self.get_parameter('target_max_height_m').value)
        self.queue_capacity = int(self.get_parameter('queue_capacity').value)
        self.nav_goal_tolerance_m = float(self.get_parameter('nav_goal_tolerance_m').value)
        self.poses = self._parse_poses(self.get_parameter('shelf_poses').value)

        self.lock = threading.Lock()
        self.queue = []
        self.active = None
        self.counter = 0
        self.state = STATE_IDLE
        self.state_detail = '空闲'

        group = ReentrantCallbackGroup()
        # 注意：rclpy 的 create_service/create_client/ActionClient 的 callback_group 都是
        # **关键字参数**，按位置传会直接 TypeError（本轮实测：节点起来就崩）。
        self.create_service(SubmitTask, '/wms/submit_task', self._on_submit,
                            callback_group=group)
        self.state_publisher = self.create_publisher(TaskState, '/task_manager/state', 10)
        self.velocity_publisher = self.create_publisher(Twist, '/cmd_vel', 10)
        self.nav_client = ActionClient(self, NavigateToPose, '/navigate_to_pose',
                                       callback_group=group)
        self.grasp_client = ActionClient(self, GraspBox, '/grasp_box', callback_group=group)
        self.detect_client = self.create_client(DetectObject, '/perception/detect_object',
                                                callback_group=group)
        # 用 TF 判断"是否已经在目标附近"：Nav2 对零位移目标会直接失败（实测：机器人已在
        # 取货点上时 NAV_TO_SHELF 报失败），这类情况下应该跳过导航而不是判任务失败。
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.create_timer(1.0, self._publish_state)
        self.worker = threading.Thread(target=self._run_loop, daemon=True)
        self.worker.start()
        self.get_logger().info(
            f'task_manager 已启动：站距 {self.stand_off_m} m（容差 {self.align_tolerance_m} m）、'
            f'队列容量 {self.queue_capacity}、已知站点 {sorted(self.poses.keys())}')

    # ------------------------------------------------------------------ 工具
    def _parse_poses(self, entries) -> dict:
        """把 '名称,x,y,yaw' 解析成 {名称: (x, y, yaw)}."""
        poses = {}
        for entry in entries:
            parts = [item.strip() for item in entry.split(',')]
            if len(parts) != 4:
                self.get_logger().warn(f'忽略无法解析的站点项: {entry}')
                continue
            poses[parts[0]] = (float(parts[1]), float(parts[2]), float(parts[3]))
        return poses

    def _set_state(self, state, detail, progress, error_code=TaskState.ERROR_NONE) -> None:
        with self.lock:
            self.state = state
            self.state_detail = detail
            if self.active is not None:
                self.active['state'] = state
                self.active['detail'] = detail
                self.active['progress'] = progress
                self.active['error_code'] = error_code

    def _publish_state(self) -> None:
        with self.lock:
            active = dict(self.active) if self.active else None
            state = self.state
            detail = self.state_detail
        message = TaskState()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = 'base_link'
        message.state = state
        message.detail = detail
        if active is None:
            message.task_id = ''
            message.command = ''
            message.progress = 0.0
            message.error_code = TaskState.ERROR_NONE
        else:
            message.task_id = active['task_id']
            message.command = 'FETCH'
            message.source_shelf = active['source_shelf']
            message.dest_station = active['dest_station']
            message.box_label = active['box_label']
            message.progress = float(active.get('progress', 0.0))
            message.error_code = int(active.get('error_code', TaskState.ERROR_NONE))
        self.state_publisher.publish(message)

    # ------------------------------------------------------------------ 服务
    def _on_submit(self, request, response):
        command = request.command.strip().upper()
        if command == 'FETCH':
            return self._accept_fetch(request, response)
        if command in ('CANCEL', 'STATUS'):
            return self._handle_task_query(command, request, response)
        response.accepted = False
        response.error_code = SubmitTask.Response.ERROR_INVALID_COMMAND
        response.message = f'未知指令 {request.command}（支持 FETCH/CANCEL/STATUS）'
        return response

    def _accept_fetch(self, request, response):
        if request.source_shelf not in self.poses:
            response.accepted = False
            response.error_code = SubmitTask.Response.ERROR_NO_SHELF
            response.message = (f'未知取货点 {request.source_shelf}；'
                                f'已知 {sorted(self.poses.keys())}')
            return response
        with self.lock:
            if len(self.queue) >= self.queue_capacity:
                response.accepted = False
                response.error_code = SubmitTask.Response.ERROR_BUSY
                response.message = f'队列已满（{self.queue_capacity}）'
                return response
            self.counter += 1
            task = {
                'task_id': f'task-{self.counter:04d}',
                'source_shelf': request.source_shelf,
                'dest_station': request.dest_station,
                'box_label': request.box_label or 'blue_tote',
                'state': STATE_ACCEPTED,
                'detail': '已入队',
                'progress': 0.0,
                'error_code': TaskState.ERROR_NONE,
                'cancel': False,
            }
            self.queue.append(task)
        response.accepted = True
        response.task_id = task['task_id']
        response.message = f'{task["task_id"]} 已受理（队列 {len(self.queue)}）'
        self.get_logger().info(f'受理任务 {task["task_id"]}: {task["source_shelf"]} -> '
                               f'{task["dest_station"] or "就地"} / {task["box_label"]}')
        return response

    def _handle_task_query(self, command, request, response):
        with self.lock:
            target = None
            if self.active and self.active['task_id'] == request.task_id:
                target = self.active
            else:
                for task in self.queue:
                    if task['task_id'] == request.task_id:
                        target = task
                        break
            if target is None:
                response.accepted = False
                response.error_code = SubmitTask.Response.ERROR_UNKNOWN_TASK
                response.message = f'未知任务 {request.task_id}'
                return response
            if command == 'CANCEL':
                target['cancel'] = True
                if target is self.active:
                    response.message = f'{request.task_id} 取消请求已受理（将在当前步骤后停止）'
                else:
                    self.queue = [item for item in self.queue
                                  if item['task_id'] != request.task_id]
                    target['state'] = STATE_CANCELLED
                    response.message = f'{request.task_id} 已从队列移除'
                response.accepted = True
                self.get_logger().warn(response.message)
                return response
            response.accepted = True
            response.task_id = target['task_id']
            response.message = f'{target["task_id"]} 状态={target["state"]} {target["detail"]}'
            return response

    # ------------------------------------------------------------------ 动作封装
    def _distance_to(self, pose) -> float:
        """机器人当前位置到目标点的平面距离（拿不到 TF 时返回 inf）."""
        try:
            transform = self.tf_buffer.lookup_transform(
                'map', 'base_footprint', rclpy.time.Time())
        except Exception:                              # noqa: BLE001 - TF 未就绪是常态
            return float('inf')
        dx = pose[0] - transform.transform.translation.x
        dy = pose[1] - transform.transform.translation.y
        return math.hypot(dx, dy)

    def _send_navigation(self, task, pose) -> bool:
        x, y, yaw = pose
        # 已经在目标附近就别调 Nav2：它对零位移目标会失败（实测踩过），
        # 而"已经在取货点"在 M8 编排里是完全正常的场景（例如上一条任务刚走完）。
        remaining = self._distance_to(pose)
        if remaining < self.nav_goal_tolerance_m:
            self.get_logger().info(
                f'当前位置距目标仅 {remaining:.3f} m（< {self.nav_goal_tolerance_m} m），跳过导航')
            return True
        if not self.nav_client.wait_for_server(timeout_sec=20.0):
            task['detail'] = 'Nav2 不可用'
            return False
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = x
        goal.pose.pose.position.y = y
        goal.pose.pose.orientation.z = math.sin(yaw / 2.0)
        goal.pose.pose.orientation.w = math.cos(yaw / 2.0)
        future = self.nav_client.send_goal_async(goal)
        if not self._wait(future, 20.0) or future.result() is None:
            task['detail'] = '导航目标未被接受'
            return False
        handle = future.result()
        if not handle.accepted:
            task['detail'] = '导航目标被拒绝'
            return False
        result_future = handle.get_result_async()
        if not self._wait(result_future, self.nav_timeout_s, task):
            self.get_logger().warn('导航超时，取消目标')
            handle.cancel_goal_async()
            task['detail'] = '导航超时'
            return False
        status = result_future.result().status
        if status != 4:      # 4 = STATUS_SUCCEEDED
            task['detail'] = f'导航结束状态 {status}'
            return False
        return True

    def _call_grasp(self, task, pose=None, release_only=False) -> bool:
        if not self.grasp_client.wait_for_server(timeout_sec=20.0):
            task['detail'] = '/grasp_box 不可用'
            return False
        goal = GraspBox.Goal()
        goal.release_only = release_only
        goal.dry_run = False
        goal.place_target = task['dest_station']
        if pose is not None:
            goal.grasp_pose = pose
        future = self.grasp_client.send_goal_async(goal)
        if not self._wait(future, 20.0) or future.result() is None:
            task['detail'] = '抓取目标未被接受'
            return False
        handle = future.result()
        if not handle.accepted:
            # 目标被拒绝时 get_result_async() 会**立刻返回默认结果**（success=false、
            # error_code=0、message 为空），直接当成"抓取失败"会把真实原因完全掩盖。
            # M8 实测：放置阶段的 release goal 被拒，任务只打印 "抓取失败 error_code=0 "
            # 且不做任何重试，链路就断在最后一步。拒绝多半是瞬时的（上一目标尚未收尾），
            # 所以这里显式重试一次并把原因说清楚。
            self.get_logger().warn('/grasp_box 目标未被接受（服务器忙或 goal 非法），1 s 后重试')
            time.sleep(1.0)
            retry = self.grasp_client.send_goal_async(goal)
            if not self._wait(retry, 20.0) or retry.result() is None:
                task['detail'] = '/grasp_box 目标未被接受（重试无响应）'
                return False
            handle = retry.result()
            if not handle.accepted:
                task['detail'] = '/grasp_box 目标未被接受（重试后仍被拒）'
                return False
        result_future = handle.get_result_async()
        if not self._wait(result_future, self.grasp_timeout_s, task):
            handle.cancel_goal_async()
            task['detail'] = '抓取超时'
            return False
        result = result_future.result().result
        if not result.success:
            task['detail'] = f'抓取失败 error_code={result.error_code} {result.message}'
            task['error_code'] = TaskState.ERROR_GRASP_FAILED
            return False
        return True

    def _wait(self, future, timeout_s, task=None) -> bool:
        """等到 future 完成；期间可被取消."""
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline and rclpy.ok():
            if future.done():
                return True
            if task is not None and task['cancel']:
                return False
            time.sleep(0.1)
        return future.done()

    def _detect(self, task):
        """调用感知服务取一次目标位姿；返回 (ok, detection)."""
        if not self.detect_client.wait_for_service(timeout_sec=10.0):
            task['detail'] = '/perception/detect_object 不可用'
            return False, None
        request = DetectObject.Request()
        request.target_class = task['box_label']
        request.return_all = True
        request.min_confidence = 0.5
        future = self.detect_client.call_async(request)
        if not self._wait(future, 10.0, task) or future.result() is None:
            task['detail'] = '感知服务无响应'
            return False, None
        response = future.result()
        if not response.found or not response.detections:
            task['detail'] = f'未找到 {task["box_label"]}（{response.message}）'
            return False, None
        # 与抓取节点的重定位口径一致：取离机器人最近的那个（同类箱可能有多个）
        best = min(response.detections,
                   key=lambda item: item.pose.pose.position.x ** 2 +
                   item.pose.pose.position.y ** 2)
        # 但"最近"还不够：世界里有 5 个蓝箱，货架上层那两个在 base_link 里更高也更远，
        # 一旦最大色块落在它们身上，对准就会朝 2.8 m 外的箱子一路空转（实测对准 45 s 超时），
        # 抓取点高度也会跳到 z≈0.51（不是取货箱竖直侧面的 0.23~0.38）。
        # 取货箱贴着托盘，其侧面中心高度上限约 0.40 m —— 用高度把上层箱挡掉，分离很干净。
        height = float(best.pose.pose.position.z)
        if height > self.target_max_height_m:
            task['detail'] = (f'{task["box_label"]} 候选高度 {height:.3f} m 超过上限 '
                              f'{self.target_max_height_m:.2f} m（多半是货架上层的同类箱）')
            return False, None
        return True, best

    # ------------------------------------------------------------------ 视觉伺服
    def _stable_detect(self, task, samples=9, spacing_s=0.25):
        """
        Median of several detections, which filters bimodal sampling jumps.

        为什么必须做：M8 实测感知给出的目标高度是**双模态**的（多数帧落在箱竖直侧面
        z≈0.27，少数帧落到箱顶面 z≈0.51，实测约占 18%）。单帧抓取一旦拿到顶面帧，
        工具位姿就高出 0.2 m，预抓取/接近规划被 MoveIt 判不可达/碰撞（-27）。
        窗口必须够长：3 帧 0.45 s 会被持续约 1 s 的坏模态带偏（实测 median 落到 0.476），
        9 帧 2.25 s 才要求坏模态占多数才能翻盘。
        """
        poses = []
        for _ in range(max(1, int(samples))):
            ok, detection = self._detect(task)
            if ok:
                poses.append(detection.pose)
            time.sleep(spacing_s)
        if not poses:
            return None
        middle = len(poses) // 2
        stable = poses[0]
        stable.pose.position.x = sorted(item.pose.position.x for item in poses)[middle]
        stable.pose.position.y = sorted(item.pose.position.y for item in poses)[middle]
        stable.pose.position.z = sorted(item.pose.position.z for item in poses)[middle]
        return stable

    def _align(self, task) -> bool:
        """用感知给出的目标距离做闭环微调，把站距收敛到 stand_off_m ± 容差."""
        deadline = time.monotonic() + self.align_timeout_s
        lost = 0
        last_x = None
        last_turn_sign = 1.0
        while time.monotonic() < deadline and not task['cancel']:
            stable = self._stable_detect(task, samples=9)
            if stable is None:
                # 目标中途滑出视野是视觉伺服的常态，不能一次丢失就判死：
                # 按"最后一次看到它的方向"原地回扫几下再试（车体真转向在 M8 修复后才可用）。
                lost += 1
                if lost > self.align_lost_tolerance:
                    task['detail'] = (f'对准期间连续 {lost} 次丢失 '
                                      f'{task["box_label"]}（{task["detail"]}）')
                    return False
                self.get_logger().warn(
                    f'对准第 {lost} 次丢失目标，按 {last_turn_sign:+.2f} 方向回扫 '
                    f'{self.reacquire_burst_s:.1f}s')
                self._drive(0.0, last_turn_sign * self.reacquire_turn_rps,
                            self.reacquire_burst_s)
                continue
            lost = 0
            position = stable.pose.position
            if last_x is not None and abs(position.x - last_x) > self.align_max_jump_m:
                # 同类箱可能有多个（感知按 return_all 返回）：偶尔会跳到远处那个箱子上。
                # 拿跳变值闭环会越修越偏 —— 实测距离在 0.5 与 2.3 m 之间跳，任务随即 FAILED。
                self.get_logger().warn(
                    f'对准：检测距离跳变 {last_x:.3f} -> {position.x:.3f} m，忽略本次')
                time.sleep(0.3)
                continue
            error = position.x - self.stand_off_m
            # 判定必须**同时**看距离与横向居中：只看距离时，箱子偏在心轴外 0.10 m 也会判"对准完成"，
            # 夹爪合拢时一侧手指落在箱外、另一侧把箱子推走 —— 实测症状就是"净开口到了空夹位置"。
            if (abs(error) <= self.align_tolerance_m
                    and abs(position.y) <= self.align_lateral_tolerance_m):
                self.get_logger().info(
                    f'对准完成：目标距离 {position.x:.3f} m（目标 {self.stand_off_m} m）、'
                    f'横向 {position.y:+.3f} m（容差 {self.align_lateral_tolerance_m} m）')
                return True
            speed = math.copysign(min(abs(error) * 0.5, self.align_speed_mps), error)
            yaw_error = math.atan2(position.y, max(position.x, 1e-3))
            # 符号必须把目标拉回画面中心：目标在左（base_link 的 y>0）时车体要**逆时针**转，
            # 而 +angular.z 就是 CCW（已由 tools/wsl_motion_probe.sh 实测确认）。
            # 原来写成 -yaw_error 是**反的**：实测越修越偏，目标滑出视野后只剩 2.3 m 外
            # 另一个蓝箱可见，任务最终以 FAILED 结束。
            turn = max(-self.align_turn_limit_rps, min(self.align_turn_limit_rps, yaw_error))
            if abs(turn) > 1e-3:
                last_turn_sign = math.copysign(1.0, turn)
            burst_s = min(abs(error) / self.align_speed_mps, 1.5)
            self.get_logger().info(
                f'对准：距离 {position.x:.3f} m（差 {error:+.3f} m）前进 {speed:+.3f} m/s '
                f'持续 {burst_s:.2f}s，偏航修正 {turn:+.3f} rad/s')
            self._drive(speed, turn, burst_s)
            last_x = position.x
            time.sleep(0.5)
        task['detail'] = f'对准超时（{self.align_timeout_s:.0f}s 内未收敛到 {self.stand_off_m} m）'
        return False

    def _drive(self, linear, angular, seconds) -> None:
        command = Twist()
        command.linear.x = linear
        command.angular.z = angular
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline and rclpy.ok():
            self.velocity_publisher.publish(command)
            time.sleep(0.05)
        self.velocity_publisher.publish(Twist())      # 必须显式停：否则底盘会一直走

    def _sweep(self, task, attempt) -> None:
        """原地扫视：前半程朝一个方向、后半程朝反方向，每步一个小角度."""
        direction = 1.0 if attempt <= max(1, self.detect_attempts // 2) else -1.0
        self.get_logger().info(
            f'原地扫视（第 {attempt}/{self.detect_attempts} 次）：{direction:+.2f} 方向 '
            f'{self.sweep_turn_rps:.2f} rad/s 持续 {self.sweep_burst_s:.1f}s')
        self._drive(0.0, direction * self.sweep_turn_rps, self.sweep_burst_s)
        time.sleep(0.3)

    # ------------------------------------------------------------------ 主循环
    def _run_loop(self) -> None:
        while rclpy.ok():
            with self.lock:
                if self.active is None and self.queue:
                    self.active = self.queue.pop(0)
                    self.active['state'] = STATE_ACCEPTED
            if self.active is None:
                time.sleep(0.2)
                continue
            task = self.active
            try:
                self._execute(task)
            except Exception as error:                # noqa: BLE001 - 不让调度线程死掉
                self.get_logger().error(f'任务 {task["task_id"]} 异常：{error}')
                self._set_state(STATE_FAILED, f'内部异常：{error}', task.get('progress', 0.0))
            with self.lock:
                self.active = None
            self._publish_state()

    def _execute(self, task) -> None:
        self.get_logger().info(f'开始执行 {task["task_id"]}')
        self._set_state(STATE_NAV_TO_SHELF, f'前往取货点 {task["source_shelf"]}', 0.1)
        if not self._send_navigation(task, self.poses[task['source_shelf']]):
            return self._fail(task, TaskState.ERROR_NAV_FAILED, '取货点导航失败')
        if self._cancelled(task):
            return

        self._set_state(STATE_SEARCHING, f'搜索 {task["box_label"]}', 0.25)
        detection = None
        for attempt in range(1, self.detect_attempts + 1):
            ok, candidate = self._detect(task)
            if ok:
                detection = candidate
                break
            self.get_logger().warn(f'第 {attempt}/{self.detect_attempts} 次搜索未果：'
                                   f'{task["detail"]}')
            # 真的"搜"：原地扫视。原来这里只是 sleep(1.0) —— 等于原地不动地重试 10 次，
            # 目标只要不在初始视野里就必然失败（实测导航停在 A3 偏 0.34 m/17.6°，
            # 周转箱直接落在相机视野外）。
            self._sweep(task, attempt)
        if detection is None:
            return self._fail(task, TaskState.ERROR_DETECT_FAILED, '未找到目标箱')
        self.get_logger().info(
            f'找到目标：({detection.pose.pose.position.x:.3f}, '
            f'{detection.pose.pose.position.y:.3f}, {detection.pose.pose.position.z:.3f})')
        if self._cancelled(task):
            return

        self._set_state(STATE_ALIGNING, '视觉伺服对准站距', 0.4)
        if not self._align(task):
            return self._fail(task, TaskState.ERROR_NAV_FAILED, task.get('detail', '对准失败'))
        if self._cancelled(task):
            return

        self._set_state(STATE_GRASPING, '抓取', 0.55)
        stable = self._stable_detect(task, samples=9, spacing_s=0.25)
        pose = stable if stable is not None else detection.pose
        if not self._call_grasp(task, pose=pose):
            return self._fail(task, TaskState.ERROR_GRASP_FAILED, task.get('detail', '抓取失败'))
        if self._cancelled(task):
            return

        # 抓完先退开一点再上路。为什么必须退：视觉伺服是一路**前顶**的，车体常常停到离货架
        # 0.4 m 以内，而 nav2 的 robot_radius 也是 0.4 m —— 机器人自身落进致命格后，全局规划
        # 对它就是"无解"。实测症状：Nav2 报 `failed to generate a valid path to ...`，
        # 恢复行为 spin 又报 `Collision Ahead`，任务卡死在"送达点导航失败"。
        # 地图净距实测（tools/map_reachability.py）：y=-0.75 时 0.60 m、y=-0.95 时 0.35 m、
        # y=-1.05 在 0.4 m 半径下已不可达；退开 0.35 m 就能回到 0.6 m 以上。
        self.get_logger().info('抓取完成：先倒车 0.35 m 脱离货架膨胀区，再前往工位')
        self._drive(-0.07, 0.0, 5.0)

        if task['dest_station']:
            if task['dest_station'] not in self.poses:
                return self._fail(task, TaskState.ERROR_NAV_FAILED,
                                  f'未知送达点 {task["dest_station"]}')
            self._set_state(STATE_NAV_TO_STATION, f'送往 {task["dest_station"]}', 0.75)
            if not self._send_navigation(task, self.poses[task['dest_station']]):
                return self._fail(task, TaskState.ERROR_NAV_FAILED, '送达点导航失败')
            self._set_state(STATE_PLACING, '放置', 0.9)
            if not self._call_grasp(task, release_only=True):
                return self._fail(task, TaskState.ERROR_PLACE_FAILED, task.get('detail', '放置失败'))

        self._set_state(STATE_DONE, '完成', 1.0, TaskState.ERROR_NONE)
        self.get_logger().info(f'{task["task_id"]} 完成')

    def _cancelled(self, task) -> bool:
        if not task['cancel']:
            return False
        self._set_state(STATE_CANCELLED, '已取消', task.get('progress', 0.0),
                        TaskState.ERROR_CANCELLED)
        self.get_logger().warn(f'{task["task_id"]} 已取消')
        return True

    def _fail(self, task, error_code, detail) -> None:
        self._set_state(STATE_FAILED, detail, task.get('progress', 0.0), error_code)
        self.get_logger().error(f'{task["task_id"]} 失败：{detail}（error_code={error_code}）')


def main(args=None) -> None:
    """Entry point: spin the task manager on a multi-threaded executor."""
    rclpy.init(args=args)
    node = TaskManager()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    finally:
        node.destroy_node()
        rclpy.shutdown()
