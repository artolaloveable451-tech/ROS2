// C++ 抓取动作服务器：MoveIt2 + MoveGroupInterface（PDF §7，容错骨架为 §8 预留）
//
// 为什么是 C++ 而不是 Python：Humble 的 apt 源里没有 ros-humble-moveit-py（已实测），
// MoveGroupInterface 是本机唯一"零额外依赖且成熟"的路径。这一决策记录在 docs/milestones.md。
//
// 状态机（显式枚举，便于 M7 在其上加重试与恢复）：
//   OPEN_GRIPPER -> PRE_GRASP -> APPROACH -> CLOSE -> VERIFY_GRIP -> LIFT -> [RELEASE] -> DONE
//
// 几何约定（M6 修正）：感知输出的位姿是**箱子可见表面中心**，姿态的 Z 轴是水平接近方向。
//   工具目标位姿 = 表面中心沿 -Z 退 tool_stand_off_（掌板贴住近端面、指探入约 3 cm）
//   预抓取位姿   = 工具目标位姿再沿 -Z 退 approach_retreat_
//   抬起         = 工具目标位姿沿世界 +Z 抬 lift_height_（水平接近时沿工具轴退是横向平移，不是抬起）
//
// 夹爪为什么不走 MoveIt：ros2_control 里的 gripper_controller 是 JointGroupPositionController
// （话题式 Float64MultiArray），没有 GripperCommand action。这里直接发话题，链路更短、更易调试，
// 且 M7 的"力矩/宽度反馈判打滑"本来也要从 joint_states 读。

#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit_msgs/msg/robot_trajectory.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>

#include "warehouse_msgs/action/grasp_box.hpp"
#include "warehouse_msgs/srv/detect_object.hpp"

namespace warehouse_manipulation
{

using GraspBox = warehouse_msgs::action::GraspBox;
using GoalHandleGraspBox = rclcpp_action::ServerGoalHandle<GraspBox>;

// 两指起码要走出这么多行程，才算"控制器真的在驱动夹爪"（否则按未动作处理）
constexpr double kMinimumFingerTravel = 0.005;

class GraspActionServer : public rclcpp::Node
{
public:
  explicit GraspActionServer(const rclcpp::NodeOptions & options)
  : Node("grasp_action_server", options)
  {
    // 参数默认值刻意保守：宁可慢一点，也不要撞货架（PDF §7 的安全要求）
    open_position_ = declare_parameter("open_position", 0.0);
    // 命令要按实测补偿（tools/gripper_check.py：行程与命令线性但只有一半）。
    // 取 0.056 是**实测定标值**：接触确认开口 0.2999（≈箱宽 0.30，真接触），抬起时把箱子
    // 带离托盘 0.0415 m。更大反而更糟 —— 实测 0.075 会让指压穿箱面（开口 0.1913，
    // 比箱宽小 5.4 cm/侧）且抬不起来，说明该仿真接触模型下"压得越紧越好"并不成立。
    // 命令也必须明显小于 URDF 行程上限（0.07），否则被限位钳制后两指只会刚好贴住箱面
    // （实测开口 0.3050，差 2.5 mm 没接触），抬起必打滑。
    closed_position_ = declare_parameter("closed_position", 0.056);
    // 全开开口对应 URDF 的指间距（gripper_finger_offset 0.18 -> 内侧面 ±0.17，开口 0.34）。
    // **不要**为了"目标偏在心轴外"放宽它：20261014-234353 实测放到 0.38 后，两指在 ±0.162 m
    // 就被箱子两侧的托盘块/货架结构挡住（开口停在 0.3240、出力 2.35 N，判"只贴住未夹紧"），
    // M6 台架与 M8 现场双双失败。偏置问题改由姿态解决 —— grasp_orientation 已与车体对齐
    // （工具 Z 取车体正前方），斜角只剩摆正残差 ≤2.9°，对角投影 0.310 m，0.34 够用。
    finger_open_gap_ = declare_parameter("finger_open_gap", 0.34);
    tool_stand_off_ = declare_parameter("tool_stand_off", 0.058);
    // 抓取点的竖直补偿。相机装在 0.29 m 高处、俯视箱子侧面，采到的"可见表面中心"实测落在
    // 箱子**下沿**（台架 20261017-22:19 实测 z≈0.286，而箱子占 0.30~0.45）。抬高确实能让
    // 夹持出力从 0~3 N 提到 60~120 N（开口停在 0.2999~0.3000），但**抬起规划随即稳定失败**
    // MoveIt 码 -27：+0.035 与 +0.02、lift_retreat 0.10 与 0.18 全试过，四次台架全部
    // 三次尝试都报 -27，与相机位置无关（退到 x≈0.16 仍失败）。故默认回 0：这是 20261017-223051
    // 三条物证全 PASS 时的配置。抬高端口与现象都记在这里，后续从"抬起轨迹/规划场景"方向查。
    grasp_z_offset_ = declare_parameter("grasp_z_offset", 0.0);
    approach_retreat_ = declare_parameter("approach_retreat", 0.10);
    // 抬起高度 0.12（原 0.08）：到站后底盘还要"贴台"前顶约 0.3 m 才够得着台面，载箱时
    // 箱底只比台面顶高 2 cm，指尖容易刮到台沿；抬到 0.12 后箱底约高 6 cm。
    lift_height_ = declare_parameter("lift_height", 0.12);
    // 抬起前的后退量 0.10。曾试 0.18 想绕开相机，但抬高抓取点时四次台架仍稳定 -27，与
    // 相机无关，故回退；真因待从抬起轨迹/规划场景方向查。
    lift_retreat_ = declare_parameter("lift_retreat", 0.10);
    // 放置动作（release_only）的落点，base_link 下。数值由 tools/place_reach_probe.py 定：
    // 机器人被 nav2 的 robot_radius 0.40 m 挡在台面近边 (y=1.80) 之前，箱子沿进给方向
    // 还有 0.10 m 半深 -> 落点所需前伸恒为 0.50 m。
    // 而这条臂在"工具 Z 轴水平前伸"的载箱姿态下，x=0.48 在任何高度误差都是 0.0 mm，
    // x=0.50 只在 z<=0.33 可用（z=0.35 时 5.1 mm），x=0.52 起就 20 mm 以上（见探针表）。
    // 故取 0.48：任务端到站后会把车心"贴台"补到 y=1.52，箱心落世界 y=2.00（台面近边
    // 1.80 之内 20 cm，整只箱子都在台面上，见 task_manager 的 _creep_to_table）。
    // 台面 0.35 m、箱高 0.15 m、base_link 离地 0.075 m -> 箱心 base_link z = 0.35。
    // 转场只抬 4 cm（z=0.39 时 x=0.48 误差仍 0.0 mm），先原地抬升再前伸。
    place_forward_ = declare_parameter("place_forward", 0.48);
    place_lateral_ = declare_parameter("place_lateral", 0.0);
    // place_tool_z 是**工具**高度，不是箱底高度：无偏置抓取时箱底≈工具高度，所以 0.35
    // 正好让箱底落在 0.35 的台面上（20261015-000513 已验证可达）。若将来启用
    // grasp_z_bias（把夹持点上移），这里要同步加同样的量，否则箱底会扎进台面。
    place_tool_z_ = declare_parameter("place_tool_z", 0.35);
    place_transit_lift_ = declare_parameter("place_transit_lift", 0.04);
    place_retreat_ = declare_parameter("place_retreat", 0.10);
    // M7：接单前先走到非奇点的准备姿态（SRDF group_state），消除零位奇异导致的首次规划失败
    home_state_ = declare_parameter("home_state", std::string("ready"));
    home_on_first_goal_ = declare_parameter("home_on_first_goal", true);
    // M7：失败后重试前先重新问感知（视觉重定位）
    relocalize_on_retry_ = declare_parameter("relocalize_on_retry", true);
    relocalize_timeout_s_ = declare_parameter("relocalize_timeout_s", 3.0);
    relocalize_max_shift_ = declare_parameter("relocalize_max_shift", 0.15);
    target_class_ = declare_parameter("target_class", std::string("blue_tote"));
    min_confidence_ = declare_parameter("min_confidence", 0.5);
    grip_contact_threshold_ = declare_parameter("grip_contact_threshold", 0.005);
    max_attempts_ = declare_parameter("max_attempts", 3);
    velocity_scaling_ = declare_parameter("velocity_scaling", 0.2);
    acceleration_scaling_ = declare_parameter("acceleration_scaling", 0.2);
    plan_timeout_s_ = declare_parameter("plan_timeout_s", 10.0);
    // 夹爪闭环窗口按**实测的更新循环停顿**给足余量：tools/joint_state_watch.py 实测
    // /joint_states 在机械臂轨迹执行期间每 0.33 s 停一次、最长停 2.55 s（150 s 里 415 次
    // 超过 100 ms 的空档）。夹爪命令由同一个 ros2_control 更新循环施加，窗口给 6 s 时
    // 会"看起来完全不响应"。15 s 足以跨过实测最长停顿。
    gripper_timeout_s_ = declare_parameter("gripper_timeout_s", 15.0);
    gripper_poll_s_ = declare_parameter("gripper_poll_s", 0.15);
    gripper_state_timeout_s_ = declare_parameter("gripper_state_timeout_s", 0.5);
    gripper_warmup_ = declare_parameter("gripper_warmup", true);
    // M7 场景 A 实测（fault-smoke-20261217-101435）：空夹自由闭合偶发"两指零行程"，
    // 原实现每次预热都用 gripper_timeout_s_(15 s) 等满三拍：两个量级 x（组合命令 +
    // 左点动 + 右点动）一次预热就 90 s，动作里两次预热就把 M7 的 180 s 判定窗口耗光
    // （fault_probe 判"挂死"）。预热只是"捅一下静摩擦"，不需要等满 15 s：单独给短窗口。
    warmup_timeout_s_ = declare_parameter("warmup_timeout_s", 2.5);
    // M7 要求"故障时有界返回"：给整个抓取动作一个总时间预算，超预算不再开始新尝试，
    // 直接按当前失败码返回。默认 120 s（< 180 s 的 M7 判定窗口）。
    grasp_budget_s_ = declare_parameter("grasp_budget_s", 120.0);
    gripper_tolerance_ = declare_parameter("gripper_tolerance", 0.005);
    // M7 力矩反馈判打滑（PDF §8）：effort_limit 与 URDF 里指关节的 effort 上限一致，
    // 用于把 /joint_states 的出力归一化到 0~1（feedback.grip_effort 的约定）
    effort_limit_ = declare_parameter("effort_limit", 60.0);
    min_grip_effort_ratio_ = declare_parameter("min_grip_effort_ratio", 0.05);
    asymmetric_min_effort_ratio_ = declare_parameter("asymmetric_min_effort_ratio", 0.30);
    slip_effort_drop_ratio_ = declare_parameter("slip_effort_drop_ratio", 0.5);
    settle_time_s_ = declare_parameter("settle_time_s", 1.5);

    gripper_publisher_ = create_publisher<std_msgs::msg::Float64MultiArray>(
      "/gripper_controller/commands", 10);
    joint_state_subscription_ = create_subscription<sensor_msgs::msg::JointState>(
      "/joint_states", 10,
      std::bind(&GraspActionServer::OnJointState, this, std::placeholders::_1));
    // M7 视觉重定位用的服务客户端（抓取前/重试前"要一次准结果"）
    detection_client_ = create_client<warehouse_msgs::srv::DetectObject>(
      "/perception/detect_object");

    action_server_ = rclcpp_action::create_server<GraspBox>(
      this, "grasp_box",
      std::bind(&GraspActionServer::HandleGoal, this, std::placeholders::_1,
                std::placeholders::_2),
      std::bind(&GraspActionServer::HandleCancel, this, std::placeholders::_1),
      std::bind(&GraspActionServer::HandleAccepted, this, std::placeholders::_1));

    RCLCPP_INFO(get_logger(),
      "grasp_action_server 已启动：动作名 /grasp_box，全开开口 %.3f m，接触判定欠程 %.4f m，"
      "最大尝试 %d 次", finger_open_gap_, grip_contact_threshold_, max_attempts_);
  }

  // MoveGroupInterface 必须在节点已被 executor 接管之后再构造，否则会卡住等待 TF
  void initialize(const std::shared_ptr<rclcpp::Node> & node)
  {
    move_group_ = std::make_shared<moveit::planning_interface::MoveGroupInterface>(node, "arm");
    move_group_->setPlanningTime(plan_timeout_s_);
    move_group_->setMaxVelocityScalingFactor(velocity_scaling_);
    move_group_->setMaxAccelerationScalingFactor(acceleration_scaling_);
    move_group_->setEndEffectorLink("tool0");
    RCLCPP_INFO(get_logger(), "规划组 arm 已就绪，末端帧 %s",
      move_group_->getEndEffectorLink().c_str());
  }

private:
  rclcpp_action::GoalResponse HandleGoal(
    const rclcpp_action::GoalUUID &, std::shared_ptr<const GraspBox::Goal> goal)
  {
    // 放置（release_only）不需要目标位姿，只有抓取才需要。这条检查原先无差别执行，
    // 于是任务管理器发来的释放目标因 frame_id 为空被直接 REJECT；客户端拿到的"默认结果"
    // （success=false、error_code=0、message 为空）又被上层报成"抓取失败 error_code=0"，
    // 把真实原因完全掩盖 —— M8 端到端实测就卡在这一步（送达段已通、箱子已到工位）。
    if (!goal->release_only && goal->grasp_pose.header.frame_id.empty()) {
      RCLCPP_WARN(get_logger(), "拒绝目标：grasp_pose 缺少 frame_id");
      return rclcpp_action::GoalResponse::REJECT;
    }
    if (move_group_ == nullptr) {
      // 这里**不再**拒绝：MoveGroupInterface 的构造要等 TF 与规划场景就绪，而调用方
      // （冒烟脚本 / 任务管理器）可能在服务刚出现在图里就发目标 —— M6 全量验收实测
      // 因此报"抓取目标被拒绝"导致整级 FAIL。改为接受目标，在 Execute 里等初始化完成。
      RCLCPP_WARN(get_logger(), "目标到达时规划组尚未就绪，先接受，执行前会等待初始化");
    }
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
  }

  rclcpp_action::CancelResponse HandleCancel(const std::shared_ptr<GoalHandleGraspBox>)
  {
    RCLCPP_INFO(get_logger(), "收到取消请求");
    return rclcpp_action::CancelResponse::ACCEPT;
  }

  void HandleAccepted(const std::shared_ptr<GoalHandleGraspBox> goal_handle)
  {
    // 长流程必须放到独立线程：execute 里会做阻塞式的规划与执行
    std::thread{std::bind(&GraspActionServer::Execute, this, goal_handle)}.detach();
  }

  // ------------------------------------------------------------------ 工具函数
  void OnJointState(const sensor_msgs::msg::JointState::SharedPtr message)
  {
    double left = 0.0;
    double right = 0.0;
    double left_effort = 0.0;
    double right_effort = 0.0;
    double left_velocity = 0.0;
    double right_velocity = 0.0;
    bool found_left = false;
    bool found_right = false;
    for (size_t index = 0; index < message->name.size(); ++index) {
      const bool has_position = index < message->position.size();
      const bool has_effort = index < message->effort.size();
      const bool has_velocity = index < message->velocity.size();
      if (message->name[index] == "gripper_left_joint") {
        if (has_position) {
          left = message->position[index];
          found_left = true;
        }
        if (has_effort) {
          left_effort = message->effort[index];
        }
        if (has_velocity) {
          left_velocity = message->velocity[index];
        }
      } else if (message->name[index] == "gripper_right_joint") {
        if (has_position) {
          right = message->position[index];
          found_right = true;
        }
        if (has_effort) {
          right_effort = message->effort[index];
        }
        if (has_velocity) {
          right_velocity = message->velocity[index];
        }
      }
    }
    if (!message->effort.empty()) {
      has_effort_state_ = true;
    }
    if (found_left && found_right) {
      finger_left_ = left;
      finger_right_ = right;
      // 关节值 = 每根指的**合拢行程**（0 = 全开），所以净开口 = 全开开口 - 两指行程之和
      finger_gap_ = finger_open_gap_ - (left + right);
      // M7 力矩反馈：取两指出力的均值（对向运动，取绝对值再平均）
      finger_left_effort_ = left_effort;
      finger_right_effort_ = right_effort;
      grip_effort_ = 0.5 * (std::fabs(left_effort) + std::fabs(right_effort));
      // M8 失败快照用：指关节速度。闭环超时时若速度也为 0，说明控制器根本没出力；
      // 若速度非 0 而位置不动，则是机械卡阻 —— 两者排查方向完全不同。
      finger_left_velocity_ = left_velocity;
      finger_right_velocity_ = right_velocity;
      has_gripper_state_ = true;
      // 记下收到状态的时刻。has_gripper_state_ 只代表"曾经收到过"，判断"现在还在更新"
      // 必须看时间戳：M8 残留故障里出现过 15 s 零行程、指速度恒为 0，正是一帧停更的假象。
      last_gripper_state_time_ = std::chrono::steady_clock::now();
      has_gripper_state_time_ = true;
    }
  }

  void PublishGripperPair(double left, double right)
  {
    std_msgs::msg::Float64MultiArray command;
    // 控制器按 joints 顺序接收：先左后右，位置同为正（各自沿 +y 合拢）
    command.data = {left, right};
    gripper_publisher_->publish(command);
  }

  void PublishGripperOnce(double position)
  {
    PublishGripperPair(position, position);
  }

  void SleepFor(double seconds)
  {
    std::this_thread::sleep_for(std::chrono::duration<double>(seconds));
  }

  // 等夹爪关节状态到位。为什么必须单独等：命令闭环判定依赖**实测行程**，
  // 没有状态就无从判定。M7 实测出现过"两指零行程"，事后发现根因可能是**压根没收到
  // gripper_left/right_joint 的关节状态**，却被笼统报成"控制器未驱动" —— 两者的排查方向
  // 完全不同（一个查 joint_states 订阅，一个查控制器），所以这里把它分成独立一步。
  bool WaitForGripperState()
  {
    const auto deadline = std::chrono::steady_clock::now() +
      std::chrono::duration<double>(gripper_timeout_s_);
    while (std::chrono::steady_clock::now() < deadline && rclcpp::ok()) {
      if (has_gripper_state_ && GripperStateFresh()) {
        return true;
      }
      SleepFor(gripper_poll_s_);
    }
    return false;
  }

  // 关节状态的"新鲜度"。has_gripper_state_ 只说明收到过状态，不代表此刻还在更新；
  // 夹爪闭环判定完全依赖实测行程，旧帧会让"零行程"与"抓空"两种判断同时失真。
  bool GripperStateFresh() const
  {
    if (!has_gripper_state_time_) {
      return false;
    }
    const double age = std::chrono::duration<double>(
      std::chrono::steady_clock::now() - last_gripper_state_time_).count();
    return age <= gripper_state_timeout_s_;
  }

  // 最新一帧关节状态距今多少秒（-1 表示从未收到）。诊断信息必须带上它，否则
  // "控制器没驱动"与"状态停更"两种根因在日志上长得一模一样。
  double GripperStateAge() const
  {
    if (!has_gripper_state_time_) {
      return -1.0;
    }
    return std::chrono::duration<double>(
      std::chrono::steady_clock::now() - last_gripper_state_time_).count();
  }

  // 抓取前预热夹爪：先压到半行程、再全开，确认两指都能被驱动。
  // 为什么要在真动作之前做：M8 里夹爪"偶发无响应"（命令 0.056、15 s 零行程）时有时无，
  // 等到 CLOSE 阶段才发现，代价是白等 15 s、箱子被推歪、整轮验收作废。预热只花 1~2 s，
  // 却能在手臂还没靠近箱子时就把"控制器没接上 / 关节状态停更 / 单指卡死"暴露出来。
  // 判据按**每根指单独**看：只看两指平均值的话，一根卡死、另一根走满，平均行程照样合格。
  bool WarmUpGripper()
  {
    // 2026-11-10 分指实测（tools/gripper_probe.py）结论：
    //   · 两指同压 0.028 → 只有左指走满、右指 0 行程；
    //   · 只给右指下 0.028 → 右指照走；两指同压 0.056 → 两指都走满。
    // 也就是说右指卡在"组合命令 + 小行程"这一格：静摩擦死区，单指命令能把它捅开。
    // 因此预热不再靠"换量级碰运气"，而是：组合压 → 卡住的那根单独点动 → 组合复验。
    // 仍按每根指单独判（平均值会把一根卡死、另一根走满掩盖掉）。
    const double amplitudes[2] = {0.5 * closed_position_, closed_position_};
    for (int index = 0; index < 2 && rclcpp::ok(); ++index) {
      const double amplitude = amplitudes[index];
      if (!WarmUpStroke(amplitude)) {
        RCLCPP_WARN(get_logger(), "夹爪预热 %0.4f m：%s", amplitude,
          last_gripper_error_.c_str());
        continue;
      }
      RCLCPP_INFO(get_logger(),
        "夹爪预热完成（行程 %0.4f m）：两指均被带动，开口 %0.4f m，状态龄 %0.2f s",
        amplitude, finger_gap_, GripperStateAge());
      return true;
    }
    if (last_gripper_error_.empty()) {
      last_gripper_error_ = "预热未能在 2 个量级内完成（控制器未驱动或关节状态停更）";
    }
    return false;
  }

  // 一次完整的"压—验—救—回位"。返回 true 表示两指这一步都被确认带动过。
  bool WarmUpStroke(double amplitude)
  {
    if (!has_gripper_state_ && !WaitForGripperState()) {
      last_gripper_error_ = "未收到 gripper_left/right_joint 的关节状态（/joint_states 里没有这两路）";
      return false;
    }
    const double before_left = finger_left_;
    const double before_right = finger_right_;
    CommandGripper(amplitude, warmup_timeout_s_);   // 组合命令，成败逐指读数看，不看返回值
    double moved_left = std::fabs(finger_left_ - before_left);
    double moved_right = std::fabs(finger_right_ - before_right);
    bool jogged = false;
    if (moved_left < gripper_tolerance_) {
      const double start = finger_left_;
      JogFinger(true, amplitude);
      moved_left = std::fabs(finger_left_ - start);
      jogged = true;
    }
    if (moved_right < gripper_tolerance_) {
      const double start = finger_right_;
      JogFinger(false, amplitude);
      moved_right = std::fabs(finger_right_ - start);
      jogged = true;
    }
    const bool ok = moved_left >= gripper_tolerance_ && moved_right >= gripper_tolerance_;
    if (ok && jogged) {
      // 复验：点动救回来之后，组合命令下还能不能一起走（否则只是"能单动"）
      const double again_left = finger_left_;
      const double again_right = finger_right_;
      CommandGripper(amplitude, warmup_timeout_s_);
      const double combo_left = std::fabs(finger_left_ - again_left);
      const double combo_right = std::fabs(finger_right_ - again_right);
      RCLCPP_INFO(get_logger(),
        "夹爪预热：单指点动补救后复验，组合命令行程 左 %0.4f m / 右 %0.4f m",
        combo_left, combo_right);
    }
    RCLCPP_INFO(get_logger(),
      "夹爪预热 %0.4f m：组合命令后左 %0.4f m / 右 %0.4f m（阈值 %0.4f，点动补救 %s）",
      amplitude, moved_left, moved_right, gripper_tolerance_, jogged ? "是" : "否");
    std::string failure;
    if (!ok) {
      failure = "预热时两指行程不对称（左 " + std::to_string(moved_left) +
        " m，右 " + std::to_string(moved_right) + " m，阈值 " +
        std::to_string(gripper_tolerance_) + " m）";
    }
    // 无论成败都回全开，不把指留在半程；用短超时，避免死区时又等满 15 s
    CommandGripper(open_position_, warmup_timeout_s_);
    // 回位那次 CommandGripper 会清空 last_gripper_error_，所以失败信息要在它之后写回，
    // 否则外层只看到一句空消息（2026-11-10 实测过这个坑）。
    if (!ok) {
      last_gripper_error_ = failure;
    }
    return ok;
  }

  // 只驱动一根指（另一指回到全开），用来越过静摩擦死区。
  bool JogFinger(bool left_finger, double amplitude)
  {
    const double before = left_finger ? finger_left_ : finger_right_;
    const auto deadline = std::chrono::steady_clock::now() +
      std::chrono::duration<double>(warmup_timeout_s_);
    while (std::chrono::steady_clock::now() < deadline && rclcpp::ok()) {
      if (left_finger) {
        PublishGripperPair(amplitude, open_position_);
      } else {
        PublishGripperPair(open_position_, amplitude);
      }
      SleepFor(gripper_poll_s_);
      if (!GripperStateFresh()) {
        continue;
      }
      const double now = left_finger ? finger_left_ : finger_right_;
      if (std::fabs(now - before) >= gripper_tolerance_) {
        RCLCPP_INFO(get_logger(), "夹爪预热：%s指单指点动生效（%0.4f m）",
          left_finger ? "左" : "右", std::fabs(now - before));
        return true;
      }
    }
    return false;
  }

  // 下发夹爪位置并**闭环确认它真的动了**。
  // 为什么不能只 publish 一次：位置命令话题**没有锁存（latched）**，控制器还没就绪或消息
  // 丢失时，单次下发会静默失效 —— M7 故障注入实测到这一幕：闭合命令后开口纹丝不动在 0.3400
  // （全开），三次尝试全被判"夹爪未动作"，而表面上状态机走得好好的。
  // 因此这里在超时窗口内重复下发，直到实测行程"到位"或"确实开始动（被东西挡住）"。
  bool CommandGripper(double position, double timeout_s = -1.0)
  {
    last_gripper_error_.clear();
    // timeout_s > 0 时覆盖默认窗口（预热/点动传短超时；正常开合仍用 gripper_timeout_s_）
    const double timeout = timeout_s > 0.0 ? timeout_s : gripper_timeout_s_;
    if (!has_gripper_state_ && !WaitForGripperState()) {
      last_gripper_error_ =
        "未收到 gripper_left/right_joint 的关节状态（/joint_states 里没有这两路）";
      RCLCPP_ERROR(get_logger(), "%s", last_gripper_error_.c_str());
      return false;
    }
    const double initial_left = finger_left_;
    const double initial_right = finger_right_;
    const bool opening = position <= (open_position_ + 1e-6);
    int publish_count = 0;
    const auto deadline = std::chrono::steady_clock::now() +
      std::chrono::duration<double>(timeout);
    int stale_ticks = 0;
    while (std::chrono::steady_clock::now() < deadline && rclcpp::ok()) {
      PublishGripperOnce(position);
      ++publish_count;
      SleepFor(gripper_poll_s_);
      // 状态停更时看到的"零行程"是假象（位置冻结在旧帧）。累计 3 个轮询周期仍无新帧就
      // 提前收手：把 15 s 的静默等待换成约 0.5 s 的快速失败，外层重试才有意义。
      if (!GripperStateFresh()) {
        if (++stale_ticks >= 3) {
          last_gripper_error_ = "命令 " + std::to_string(position) + " 期间关节状态停更 " +
            std::to_string(GripperStateAge()) + "s（/joint_states 不再更新，已下发 " +
            std::to_string(publish_count) + " 次）";
          RCLCPP_ERROR(get_logger(), "%s", last_gripper_error_.c_str());
          return false;
        }
      } else {
        stale_ticks = 0;
      }
      const bool both_reached =
        std::fabs(finger_left_ - position) <= gripper_tolerance_ &&
        std::fabs(finger_right_ - position) <= gripper_tolerance_;
      if (opening) {
        // 张开指令必须确认两指都回到全开位，不能刚动 5 mm 就返回，避免单指半闭挂箱。
        if (both_reached) {
          SleepFor(0.3);
          return true;
        }
        continue;
      }
      const bool left_responded = std::fabs(finger_left_ - initial_left) >= gripper_tolerance_;
      const bool right_responded = std::fabs(finger_right_ - initial_right) >= gripper_tolerance_;
      if (both_reached || left_responded || right_responded) {
        SleepFor(settle_time_s_);        // 让关节状态稳定下来，供 VERIFY_GRIP 判定
        return true;
      }
    }
    last_gripper_error_ = "命令 " + std::to_string(position) + " 在 " +
      std::to_string(timeout) + "s 内未产生任何行程（" +
      (has_gripper_state_ ? ("关节状态正常，最新一帧 " + std::to_string(GripperStateAge()) +
      "s 前") : std::string("未收到关节状态")) + "，实测 left=" +
      std::to_string(finger_left_) + " right=" + std::to_string(finger_right_) +
      "，开口=" + std::to_string(finger_gap_) + "，已下发 " +
      std::to_string(publish_count) + " 次，指速度 left=" +
      std::to_string(finger_left_velocity_) + " right=" +
      std::to_string(finger_right_velocity_) + "）";
    RCLCPP_ERROR(get_logger(), "%s", last_gripper_error_.c_str());
    return false;
  }

  double NormalizedEffort() const
  {
    // feedback.grip_effort 约定是 0~1 的归一化值，所以按指关节的出力上限归一化
    if (effort_limit_ <= 0.0) {
      return 0.0;
    }
    const double normalized = grip_effort_ / effort_limit_;
    return normalized > 1.0 ? 1.0 : normalized;
  }

  void ReportState(const std::shared_ptr<GoalHandleGraspBox> & goal_handle,
    const std::string & state, float progress)
  {
    auto feedback = std::make_shared<GraspBox::Feedback>();
    feedback->state = state;
    feedback->progress = progress;
    feedback->grip_effort = static_cast<float>(NormalizedEffort());
    feedback->grip_position = static_cast<float>(finger_gap_);
    goal_handle->publish_feedback(feedback);
    RCLCPP_INFO(get_logger(), "[%s] progress=%.2f 开口=%.4f m 出力=%.2f N", state.c_str(),
      progress, finger_gap_, grip_effort_);
  }

  // 返回 MoveIt 错误码而不是 bool：M7 要区分"规划失败"与"规划超时"
  // （PDF §8 要求给出明确的 error_code；把超时混进"规划失败"会让上位机无法区分
  //  "这个位姿不行"和"时间不够，可以加时间重试"）。
  moveit::core::MoveItErrorCode MoveTo(const geometry_msgs::msg::PoseStamped & target,
    const std::string & label)
  {
    // 每次规划都重读超时参数：这样 `ros2 param set /grasp_action_server plan_timeout_s ...`
    // 立刻生效。只在 initialize() 里设一次的话，运行时改参数完全无效 ——
    // M7 的超时故障注入就是靠这一条（实测：注入前场景 C 根本没测到超时）。
    if (get_parameter("plan_timeout_s", plan_timeout_s_)) {
      move_group_->setPlanningTime(plan_timeout_s_);
    }
    move_group_->setStartStateToCurrentState();
    move_group_->setPoseTarget(target);
    moveit::planning_interface::MoveGroupInterface::Plan plan;
    const auto planning = move_group_->plan(plan);
    if (planning != moveit::core::MoveItErrorCode::SUCCESS) {
      RCLCPP_ERROR(get_logger(), "%s 规划失败（MoveIt 码 %d；-6=TIMED_OUT，-1=PLANNING_FAILED）",
        label.c_str(), planning.val);
      return planning;
    }
    const auto execution = move_group_->execute(plan);
    if (execution != moveit::core::MoveItErrorCode::SUCCESS) {
      RCLCPP_ERROR(get_logger(), "%s 执行失败（MoveIt 码 %d）", label.c_str(), execution.val);
      return execution;
    }
    return moveit::core::MoveItErrorCode::SUCCESS;
  }

  // 直线（笛卡尔）规划：接近段从预抓取位到抓取位只差 10 cm 的直线，必须走笛卡尔路径。
  // 自由规划（setPoseTarget -> OMPL）在关节空间插值，末端会绕弧线；箱子/托盘没有加进
  // 规划场景，弧线擦到箱体就会把它推走 —— 2026-12-17 M6 连续两次实测：接近末段指爪出力
  // 6.35 / 12.59 N，箱子被推深约 4 cm（感知点 0.470 -> 0.509），随后空中合爪、开口 0.2280。
  // 笛卡尔直线让指爪只沿箱体两侧滑入、掌板停在近端面，不再横向摆进箱体。
  moveit::core::MoveItErrorCode MoveLinear(const geometry_msgs::msg::PoseStamped & target,
    const std::string & label)
  {
    move_group_->setStartStateToCurrentState();
    const geometry_msgs::msg::PoseStamped current = move_group_->getCurrentPose();
    RCLCPP_INFO(get_logger(),
      "%s 直线参考系=%s（目标系=%s） 当前=(%.3f, %.3f, %.3f) 目标=(%.3f, %.3f, %.3f)",
      label.c_str(), move_group_->getPoseReferenceFrame().c_str(),
      target.header.frame_id.c_str(),
      current.pose.position.x, current.pose.position.y, current.pose.position.z,
      target.pose.position.x, target.pose.position.y, target.pose.position.z);
    // computeCartesianPath 的 waypoint 是在 setPoseReferenceFrame 指定的参考系里解释的，
    // 默认值是机器人模型帧（本工程 SRDF 虚拟关节挂在 odom 上），而目标位姿在 base_link 下：
    // 两个系原点差 0.075 m（base_footprint 贴地、base_link 离地 0.075 m）。不显式指认，
    // 直线段会被解释成低 7.5 cm 的路径 —— 指爪切进箱子下半部把箱子撞歪（M6 实测）。
    move_group_->setPoseReferenceFrame(target.header.frame_id.empty() ?
      "base_link" : target.header.frame_id);
    std::vector<geometry_msgs::msg::Pose> waypoints;
    waypoints.push_back(target.pose);
    moveit_msgs::msg::RobotTrajectory trajectory;
    const double fraction = move_group_->computeCartesianPath(waypoints, 0.01, 0.0,
      trajectory, false);
    if (fraction < 0.95) {
      RCLCPP_WARN(get_logger(), "%s 直线规划完成度 %.2f（不足 0.95），回退到自由规划",
        label.c_str(), fraction);
      return MoveTo(target, label);
    }
    const auto execution = move_group_->execute(trajectory);
    if (execution != moveit::core::MoveItErrorCode::SUCCESS) {
      RCLCPP_ERROR(get_logger(), "%s 执行失败（MoveIt 码 %d）", label.c_str(), execution.val);
      return execution;
    }
    return moveit::core::MoveItErrorCode::SUCCESS;
  }

  // MoveIt 错误码 -> 本工程的 error_code：超时单列，其余用调用方给的兜底码
  static uint8_t MapErrorCode(int64_t moveit_code, uint8_t fallback)
  {
    if (moveit_code == moveit::core::MoveItErrorCode::TIMED_OUT) {
      return GraspBox::Result::ERROR_TIMEOUT;
    }
    return fallback;
  }

  // M7 视觉重定位：失败后重新向感知要一次目标位姿（/perception/detect_object 服务），
  // 而不是拿着同一个可能已经过时/测偏的位姿反复重试 —— 抓空与打滑的常见原因就是
  // 目标已移动或首次测量有偏差。
  // 用 future.wait_for 而不是 spin_until_future_complete：本节点跑在 MultiThreadedExecutor 上，
  // 执行器线程会处理响应回调，这里只需等结果；嵌套 spin 反而容易死锁。
  bool Relocalize(geometry_msgs::msg::PoseStamped & target)
  {
    if (!detection_client_->service_is_ready() &&
      !detection_client_->wait_for_service(
        std::chrono::duration<double>(relocalize_timeout_s_)))
    {
      RCLCPP_WARN(get_logger(), "视觉重定位跳过：/perception/detect_object 不可用");
      return false;
    }
    auto request = std::make_shared<warehouse_msgs::srv::DetectObject::Request>();
    request->target_class = target_class_;
    // 要**全部**候选而不是"最优"：场景里可能有多个同类蓝箱（货架上的周转箱），
    // 服务返回的"最优"很可能是货架上那个 —— 实测踩过：重定位把目标从 (0.47,0,0.31)
    // 换成了货架箱 (0.90,-0.14,0.72)，随后预抓取规划必然失败（MoveIt 码 -27 ABORT）。
    // 重定位的语义是"**同一个箱子**再看一次"，所以按离当前目标的距离挑。
    request->return_all = true;
    request->min_confidence = static_cast<float>(min_confidence_);
    auto future = detection_client_->async_send_request(request);
    if (future.wait_for(std::chrono::duration<double>(relocalize_timeout_s_)) !=
      std::future_status::ready)
    {
      RCLCPP_WARN(get_logger(), "视觉重定位超时（%.1f s）", relocalize_timeout_s_);
      return false;
    }
    const auto response = future.get();
    if (!response || !response->found || response->detections.empty()) {
      RCLCPP_WARN(get_logger(), "视觉重定位未找到目标（%s），沿用原位姿",
        response ? response->message.c_str() : "无响应");
      return false;
    }
    // 选离当前目标**最近**的候选：重定位的语义是"同一个箱子再看一次"，
    // 而不是"随便找一个同类箱子"。移动过的箱子位移通常在厘米级，
    // 货架上的另一个箱子则会离得很远（后面用 relocalize_max_shift_ 兜住）。
    const auto * best_candidate = &response->detections.front();
    double best_distance = 1e9;
    for (const auto & candidate : response->detections) {
      const double ddx = candidate.pose.pose.position.x - target.pose.position.x;
      const double ddy = candidate.pose.pose.position.y - target.pose.position.y;
      const double ddz = candidate.pose.pose.position.z - target.pose.position.z;
      const double distance = std::sqrt(ddx * ddx + ddy * ddy + ddz * ddz);
      if (distance < best_distance) {
        best_distance = distance;
        best_candidate = &candidate;
      }
    }
    const auto & fresh = best_candidate->pose;
    if (fresh.header.frame_id != "base_link") {
      RCLCPP_WARN(get_logger(), "视觉重定位返回的坐标系不是 base_link（%s），忽略",
        fresh.header.frame_id.c_str());
      return false;
    }
    const double dx = fresh.pose.position.x - target.pose.position.x;
    const double dy = fresh.pose.position.y - target.pose.position.y;
    const double dz = fresh.pose.position.z - target.pose.position.z;
    const double shift = std::sqrt(dx * dx + dy * dy + dz * dz);
    if (shift > relocalize_max_shift_) {
      // 最近的候选也离得太远：宁可沿用原位姿，也不要"改抓另一个箱子"
      RCLCPP_WARN(get_logger(),
        "视觉重定位位移 %.3f m 超过允许的 %.3f m（最近候选在 (%.3f, %.3f, %.3f)），沿用原位姿",
        shift, relocalize_max_shift_, fresh.pose.position.x, fresh.pose.position.y,
        fresh.pose.position.z);
      return false;
    }
    RCLCPP_INFO(get_logger(),
      "视觉重定位：(%+.3f, %+.3f, %+.3f) -> (%+.3f, %+.3f, %+.3f)，位移 %.4f m"
      "（%zu 个候选，耗时 %.1f ms）",
      target.pose.position.x, target.pose.position.y, target.pose.position.z,
      fresh.pose.position.x, fresh.pose.position.y, fresh.pose.position.z,
      shift, response->detections.size(), static_cast<double>(response->elapsed_ms));
    target = fresh;
    return true;
  }

  // 沿**工具自身 Z 轴**平移：负值 = 从目标往后退（夹爪的伸入方向就是工具 +Z）。
  // 旧实现只会沿世界 +Z 抬高，而本任务的抓取姿态是水平伸入，于是"预抓取点"落在
  // 箱子正上方、最终点正好落在箱子内部 —— 规划器报 "Invalid goal state"。
  geometry_msgs::msg::PoseStamped OffsetAlongTool(
    const geometry_msgs::msg::PoseStamped & pose, double distance) const
  {
    const auto & rotation = pose.pose.orientation;
    // 四元数对应旋转矩阵的第三列，就是姿态的 Z 轴
    const double axis_x = 2.0 * (rotation.x * rotation.z + rotation.w * rotation.y);
    const double axis_y = 2.0 * (rotation.y * rotation.z - rotation.w * rotation.x);
    const double axis_z = 1.0 - 2.0 * (rotation.x * rotation.x + rotation.y * rotation.y);
    auto shifted = pose;
    shifted.pose.position.x += distance * axis_x;
    shifted.pose.position.y += distance * axis_y;
    shifted.pose.position.z += distance * axis_z;
    return shifted;
  }

  // 沿世界 Z 平移：抬起动作必须竖直向上，而不是沿工具轴（工具轴是水平的）
  geometry_msgs::msg::PoseStamped OffsetWorldZ(
    const geometry_msgs::msg::PoseStamped & pose, double dz) const
  {
    auto shifted = pose;
    shifted.pose.position.z += dz;
    return shifted;
  }

  // M7 第一步：接单前先离开"六轴全零"这个肘部奇异位形。
  // 为什么放在这里而不是 initialize()：MoveGroupInterface 的规划/执行要在 executor 已在跑
  // 的时候才安全（要收 TF 与关节状态回调），放到动作线程里最稳。
  void GoToReadyPose(const std::shared_ptr<GoalHandleGraspBox> & goal_handle)
  {
    if (homed_ || !home_on_first_goal_) {
      return;
    }
    homed_ = true;
    ReportState(goal_handle, "HOME", 0.05F);
    move_group_->setNamedTarget(home_state_);
    moveit::planning_interface::MoveGroupInterface::Plan plan;
    if (move_group_->plan(plan) != moveit::core::MoveItErrorCode::SUCCESS) {
      // 走不过去不算致命：只是失去"离奇异"的好处，后面照常尝试抓取
      RCLCPP_WARN(get_logger(), "准备姿态 %s 规划失败，直接从当前位形开始",
        home_state_.c_str());
      return;
    }
    if (move_group_->execute(plan) != moveit::core::MoveItErrorCode::SUCCESS) {
      RCLCPP_WARN(get_logger(), "准备姿态 %s 执行失败，直接从当前位形开始",
        home_state_.c_str());
      return;
    }
    RCLCPP_INFO(get_logger(), "已到达准备姿态 %s（离开零位奇异位形）", home_state_.c_str());
  }

  // ------------------------------------------------------------------ 主流程
  void Execute(const std::shared_ptr<GoalHandleGraspBox> goal_handle)
  {
    const auto goal = goal_handle->get_goal();
    const auto grasp_started = std::chrono::steady_clock::now();
    auto result = std::make_shared<GraspBox::Result>();
    result->success = false;
    result->attempts = 0;
    result->final_pose = goal->grasp_pose;
    result->error_code = GraspBox::Result::ERROR_NONE;

    // 夹爪预热放在最前面：此时手臂还没靠近箱子，失败也不会碰坏任何东西。
    // 关掉它（gripper_warmup:=false）只用于 M7 的故障注入实验。
    if (gripper_warmup_) {
      ReportState(goal_handle, "GRIPPER_WARMUP", 0.02F);
      if (!WarmUpGripper()) {
        // 预热只做**尽力而为**：历史上没有预热也能抓起箱子（0.3057 m / 62 N），
        // 把一次"确认不出来"当成硬失败，会把偶发抖动放大成整轮验收作废。
        // 真正的兜底在 CLOSE：闭合无响应时会再预热一次并重下命令。
        RCLCPP_WARN(get_logger(),
          "夹爪预热未确认两指都能动（%s）——继续执行，闭合阶段还会再补救一次",
          last_gripper_error_.c_str());
      }
    }

    GoToReadyPose(goal_handle);

    // 等 MoveGroupInterface 构造完成（最多 30 s）。构造要等 TF 与规划场景就绪，而调用方
    // 可能在服务刚出现时就发目标 —— M6 全量验收实测因"规划组尚未初始化"被拒过一次。
    for (int waited = 0; waited < 300 && rclcpp::ok() && move_group_ == nullptr; ++waited) {
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
    if (move_group_ == nullptr) {
      result->error_code = GraspBox::Result::ERROR_HARDWARE;
      result->message = "规划组 30 s 内仍未初始化（MoveIt 未就绪）";
      RCLCPP_ERROR(get_logger(), "%s", result->message.c_str());
      goal_handle->abort(result);
      return;
    }

    // M8 最后一步：放置 = 把箱子送到台面上方再松手。
    // 原实现只张开夹爪 —— 等于在持箱高度自由落体：M8 实测箱子从 0.45 m 掉到地上并侧翻
    // （Gazebo 真值 z=0.100、roll=1.5708），而验收判据只看"位移 > 0.5 m"，于是全程 PASS。
    // 这是被真值抓出来的假通过，所以放置必须变成真正的伸臂动作。
    if (goal->release_only) {
      geometry_msgs::msg::PoseStamped place_target;
      bool placed = false;
      if (!has_carry_pose_) {
        // 没抓过东西（或从未成功抬起）：退化为原来的"只松手"，但要说清楚，别让调用方
        // 以为箱子被放到了台面上。
        RCLCPP_WARN(get_logger(),
          "release_only 收到，但没有载箱位姿记录，退化为原地松手（箱子会从当前高度落下）");
      } else {
        place_target = last_carry_pose_;
        place_target.header.stamp = now();
        // 位置换成参数给定的落点；朝向保留抓取时的载箱朝向（箱子被侧面夹住，
        // 工具朝向即箱体姿态，凭空换朝向等于在空中翻箱）。
        place_target.pose.position.x = place_forward_;
        place_target.pose.position.y = place_lateral_;
        place_target.pose.position.z = place_tool_z_;

        // 分两段走：先抬到台面上方（转场），再下放到落点。一段直插在靠近台子时
        // 会把箱子蹭着台沿推进去。
        ReportState(goal_handle, "PLACE_TRANSIT", 0.5F);
        // place_target 已在最大前伸位，此处再垂直抬高 place_transit_lift 会越过可达工作空间
        // 边界：规划直接失败（MoveIt 实测返回 -2），表现为箱子举在台面上方却始终没有松手。
        // 改为沿工具轴后退 place_retreat —— 该方向必然可达，语义仍是先退到台面上方再下放。
        const auto transit_result = MoveTo(OffsetAlongTool(place_target, -place_retreat_),
          "放置转场");
        if (transit_result != moveit::core::MoveItErrorCode::SUCCESS) {
          result->error_code = MapErrorCode(transit_result.val,
            GraspBox::Result::ERROR_PLACE_FAILED);
          result->message = "放置失败：无法抬到台面上方（转场规划失败）";
          RCLCPP_ERROR(get_logger(), "%s", result->message.c_str());
          goal_handle->abort(result);
          return;
        }

        ReportState(goal_handle, "PLACE_LOWER", 0.65F);
        const auto lower_result = MoveTo(place_target, "放置就位");
        if (lower_result != moveit::core::MoveItErrorCode::SUCCESS) {
          result->error_code = MapErrorCode(lower_result.val,
            GraspBox::Result::ERROR_PLACE_FAILED);
          result->message = "放置失败：无法下放到台面（台面过高或落点不可达）";
          RCLCPP_ERROR(get_logger(), "%s", result->message.c_str());
          goal_handle->abort(result);
          return;
        }
        placed = true;
      }

      ReportState(goal_handle, "RELEASE", 0.8F);
      if (!CommandGripper(open_position_)) {
        result->error_code = GraspBox::Result::ERROR_HARDWARE;
        result->message = "放置失败：" + last_gripper_error_;
        goal_handle->abort(result);
        return;
      }
      has_carry_pose_ = false;  // 已松手，记录作废（下一次抓取会重新记录）

      if (placed) {
        // 松手后沿工具轴后退：指爪还贴着箱体侧壁，直接抬臂会把刚放好的箱子带倒。
        // 这一步失败不影响"已放置"的结论，所以只告警、不算失败。
        const auto retreat_result = MoveTo(OffsetAlongTool(place_target, -place_retreat_), "撤离");
        if (retreat_result != moveit::core::MoveItErrorCode::SUCCESS) {
          RCLCPP_WARN(get_logger(), "撤离规划失败（放置已完成，继续后续流程）");
        }
      }

      result->success = true;
      result->error_code = GraspBox::Result::ERROR_NONE;
      result->final_pose = placed ? place_target : goal->grasp_pose;
      result->message = placed ? "已伸臂把箱子放到台面并松手" : "已张开夹爪（原地放置）";
      ReportState(goal_handle, "DONE", 1.0F);
      goal_handle->succeed(result);
      return;
    }

    // 安全兜底：目标位姿必须在 base_link 下（感知节点已保证，这里再挡一道）
    if (goal->grasp_pose.header.frame_id != "base_link") {
      result->message = "grasp_pose 必须在 base_link 下，实际为 " +
        goal->grasp_pose.header.frame_id;
      result->error_code = GraspBox::Result::ERROR_NO_TARGET;
      goal_handle->abort(result);
      return;
    }

    if (goal->dry_run) {
      ReportState(goal_handle, "DRY_RUN_PLAN", 0.5F);
      move_group_->setStartStateToCurrentState();
      move_group_->setPoseTarget(OffsetAlongTool(goal->grasp_pose, -tool_stand_off_));
      moveit::planning_interface::MoveGroupInterface::Plan plan;
      const bool planned = move_group_->plan(plan) == moveit::core::MoveItErrorCode::SUCCESS;
      result->success = planned;
      result->error_code = planned ? GraspBox::Result::ERROR_NONE :
        GraspBox::Result::ERROR_PLAN_FAILED;
      result->message = planned ? "dry_run：预抓取位姿规划成功" : "dry_run：预抓取位姿规划失败";
      if (planned) {
        goal_handle->succeed(result);
      } else {
        goal_handle->abort(result);
      }
      return;
    }

    auto target_pose = goal->grasp_pose;
    bool has_last_pre_grasp = false;
    geometry_msgs::msg::PoseStamped last_pre_grasp;

    for (int attempt = 1; attempt <= max_attempts_; ++attempt) {
      if (goal_handle->is_canceling()) {
        result->error_code = GraspBox::Result::ERROR_CANCELLED;
        result->message = "任务被取消";
        goal_handle->canceled(result);
        return;
      }
      if (attempt > 1) {
        const double spent = std::chrono::duration<double>(
          std::chrono::steady_clock::now() - grasp_started).count();
        if (spent >= grasp_budget_s_) {
          RCLCPP_WARN(get_logger(),
            "抓取已耗时 %.1f s，超过总预算 %.1f s，放弃剩余尝试并按当前失败码返回",
            spent, grasp_budget_s_);
          break;
        }
      }
      result->attempts = attempt;
      RCLCPP_INFO(get_logger(), "=== 第 %d/%d 次尝试 ===", attempt, max_attempts_);

      // 每次尝试都先确保夹爪全开，再退避并重定位。
      // 20261110-202308 实测：上一轮失败若未张开夹爪且未撤回机械臂就做 RE_LOCALIZE，
      // 腕部与指爪会挡住相机视野，导致重定位拿到被遮挡偏移点或 (0.200, 0.000, 0.450) 幽灵点。
      ReportState(goal_handle, "OPEN_GRIPPER", 0.1F);
      if (!CommandGripper(open_position_)) {
        // 不 break：夹爪控制器偶发无响应（M7 实测过一次"3 s 零行程"而控制器进程正常），
        // 用外层已有的重试去兜 —— 重试会重新张开/接近/闭合，等于把整条夹爪动作重做一遍。
        result->error_code = GraspBox::Result::ERROR_HARDWARE;
        result->message = "张开夹爪失败：" + last_gripper_error_;
        continue;
      }

      // M7 视觉重定位：第 2 次起先撤开机械臂让出相机视野，再重新问一次感知，
      // 而不是在夹爪仍贴着箱子时读被遮挡的图像。
      if (attempt > 1 && relocalize_on_retry_) {
        if (has_last_pre_grasp) {
          const auto retreat_res = MoveTo(last_pre_grasp, "重试退避");
          if (retreat_res != moveit::core::MoveItErrorCode::SUCCESS) {
            RCLCPP_WARN(get_logger(), "重试退避到预抓取位失败，尝试退回准备姿态");
            move_group_->setNamedTarget(home_state_);
            moveit::planning_interface::MoveGroupInterface::Plan home_plan;
            if (move_group_->plan(home_plan) == moveit::core::MoveItErrorCode::SUCCESS) {
              move_group_->execute(home_plan);
            }
          }
          SleepFor(0.4);  // 等 10 Hz 感知刷新出无遮挡帧
        }
        ReportState(goal_handle, "RE_LOCALIZE", 0.15F);
        Relocalize(target_pose);
      }

      // 感知给的位姿是**箱子可见表面中心**。工具位姿 = 从该点沿接近方向退 tool_stand_off_，
      // 退到"掌板前端面刚好贴在箱子近端面外、指还探进去约 3 cm"的位置。
      // 再沿世界 Z 抬 grasp_z_offset_ 补到箱体中线：感知采到的是箱子下沿，直接用会把
      // 指爪指到箱子底下。默认 0（抬高会让抬起规划稳定 -27，见参数声明处的实测记录）。
      // 放在这里而不是循环外，重定位改过 target_pose 后依然生效。
      const auto grasp_center = OffsetWorldZ(target_pose, grasp_z_offset_);
      const auto tool_pose = OffsetAlongTool(grasp_center, -tool_stand_off_);
      const auto pre_grasp = OffsetAlongTool(tool_pose, -approach_retreat_);
      last_pre_grasp = pre_grasp;
      has_last_pre_grasp = true;
      ReportState(goal_handle, "PRE_GRASP", 0.25F);
      const auto pre_grasp_result = MoveTo(pre_grasp, "预抓取");
      if (pre_grasp_result != moveit::core::MoveItErrorCode::SUCCESS) {
        result->error_code = MapErrorCode(pre_grasp_result.val,
          GraspBox::Result::ERROR_PLAN_FAILED);
        result->message = "预抓取位姿不可达";
        continue;
      }

      ReportState(goal_handle, "APPROACH", 0.45F);
      const auto approach_result = MoveLinear(tool_pose, "接近");
      if (approach_result != moveit::core::MoveItErrorCode::SUCCESS) {
        result->error_code = MapErrorCode(approach_result.val,
          GraspBox::Result::ERROR_COLLISION_RISK);
        result->message = "接近过程规划失败（疑似碰撞风险）";
        continue;
      }
      if (has_effort_state_ && NormalizedEffort() >= min_grip_effort_ratio_) {
        RCLCPP_WARN(get_logger(),
          "接近到位时指爪已受力（归一化出力 %.3f，开口 %.4f m）——疑似接近途中碰到箱子，"
          "抓取可能已经把目标推离原位", NormalizedEffort(), finger_gap_);
      }

      ReportState(goal_handle, "CLOSE", 0.6F);
      if (!CommandGripper(closed_position_)) {
        // 零行程偶发（历史签名：error_code=8 "命令 0.056 在 15 s 内未产生任何行程"）：
        // 先做一次预热把两指"唤醒"再重下闭合命令。预热本身就是"压一下再全开"，
        // 正好越过静摩擦死区；仍失败才交给外层重试 / 判硬件故障。
        RCLCPP_WARN(get_logger(), "闭合夹爪无响应（%s），先预热再重试一次",
          last_gripper_error_.c_str());
        if (WarmUpGripper() && CommandGripper(closed_position_)) {
          RCLCPP_INFO(get_logger(), "预热后重新闭合成功");
        } else {
          // M7 场景 A 实测（2026-12-17）：空夹时静摩擦死区会让"闭合零行程"反复出现。
          // 两指有接触力说明是卡住/夹紧（硬件故障 8）；此刻两指仍停在全开位且几乎
          // 无接触力，说明夹爪根本没碰到任何东西 —— 这正是"抓空"，按 GRIP_SLIP(3)
          // 上报，否则 M7 的抓空场景会拿到 ERROR_HARDWARE(8)（脚本允许复跑一次，
          // 但语义不对，也会随死区随机失败）。
          const bool jaws_at_open = finger_gap_ >= (finger_open_gap_ - gripper_tolerance_);
          const bool no_contact = !has_effort_state_ ||
            NormalizedEffort() < min_grip_effort_ratio_;
          if (jaws_at_open && no_contact) {
            result->error_code = GraspBox::Result::ERROR_GRIP_SLIP;
            result->message = "抓空：闭合夹爪无行程且两指无接触力（夹爪停在开口 " +
              std::to_string(finger_gap_) + " m，归一化出力 " +
              std::to_string(NormalizedEffort()) + "）";
            RCLCPP_WARN(get_logger(), "%s", result->message.c_str());
            CommandGripper(open_position_, warmup_timeout_s_);
            continue;
          }
          result->error_code = GraspBox::Result::ERROR_HARDWARE;
          result->message = "闭合夹爪失败：" + last_gripper_error_;
          continue;
        }
      }

      ReportState(goal_handle, "VERIFY_GRIP", 0.75F);
      // 判定前先确认关节状态是新的：旧帧上算出来的开口与出力会把"抓空"读成"夹住"。
      if (!GripperStateFresh()) {
        result->error_code = GraspBox::Result::ERROR_HARDWARE;
        result->message = "夹取判定前关节状态已停更 " + std::to_string(GripperStateAge()) +
          "s，无法确认开口（/joint_states 不再更新）";
        RCLCPP_ERROR(get_logger(), "%s", result->message.c_str());
        continue;
      }
      // 判据用**净开口**而不是"命令减实测"：空夹时净开口应到 finger_open_gap_ - 2*closed_position_，
      // 两指之间夹住东西则开口更大。这样量纲一致，也不受控制器"半程"特性的影响。
      // 旧实现拿命令直接减实测关节值，里面恒定含 50% 的系统偏差 —— 空夹也会报"夹住了"，
      // 于是把一次真实的抓空当成了成功（M6 实测：开口 0.312 > 箱子 0.30，根本没碰到箱子）。
      // 系数 2 是**实测标定**的：tools/gripper_check.py 逐点记录给出 位置 0.0350 -> 开口 0.2700，
      // 即 开口 = 0.340 - 2 x 位置；只减一个位置会得到 0.284 的假"空夹开口"，把阈值语义搞错
      // （判决结果恰好不变，但日志会误导排查方向）。
      const double expected_gap = finger_open_gap_ - 2.0 * closed_position_;
      const double extra_gap = finger_gap_ - expected_gap;
      RCLCPP_INFO(get_logger(),
        "闭合判定：命令 %.4f，实测开口 %.4f（空夹应为 %.4f），多出 %.4f（阈值 %.4f），"
        "两指位置 左 %.4f / 右 %.4f，出力 左 %.2f / 右 %.2f N",
        closed_position_, finger_gap_, expected_gap, extra_gap, grip_contact_threshold_,
        finger_left_, finger_right_, finger_left_effort_, finger_right_effort_);
      // 区分两种"单指行程 < kMinimumFingerTravel"的场景：
      //   1. 单指静摩擦卡死（假夹持）：卡住指=0，活动指走满 closed_position_(0.056) 停在空夹位
      //      （开口 0.284、出力≈0~2 N）—— 必须拒判；
      //   2. 轻微偏心真夹持（20261110-202308 实测）：箱宽 0.30 vs 全开 0.34，单侧仅 20 mm 余量，
      //      一指全开即贴箱壁（0.000），另一指走 ~0.035（远未到 0.056）即夹紧箱子（开口 0.304~0.305，
      //      出力 62~67 N）。满足"活动指提前受阻 + 高夹持力 + 净开口大于空夹"时允许进入抬升复核。
      const bool left_moved = finger_left_ >= kMinimumFingerTravel;
      const bool right_moved = finger_right_ >= kMinimumFingerTravel;
      if (!has_gripper_state_ || (!left_moved && !right_moved)) {
        result->error_code = GraspBox::Result::ERROR_GRIP_SLIP;
        result->message = "夹爪未动作：两指行程几乎为 0（控制器未驱动或关节名不匹配）";
        RCLCPP_WARN(get_logger(), "%s", result->message.c_str());
        CommandGripper(open_position_);
        continue;
      }
      if (!left_moved || !right_moved) {
        const double active_travel = std::max(finger_left_, finger_right_);
        const bool stopped_short = active_travel <= (closed_position_ - gripper_tolerance_);
        const bool strong_clamp = has_effort_state_ &&
          NormalizedEffort() >= asymmetric_min_effort_ratio_;
        if (!(stopped_short && strong_clamp && extra_gap > grip_contact_threshold_)) {
          result->error_code = GraspBox::Result::ERROR_GRIP_SLIP;
          result->message = "抓空：单指未动作且未形成有效夹持（左 " +
            std::to_string(finger_left_) + " m，右 " + std::to_string(finger_right_) +
            " m，归一化出力 " + std::to_string(NormalizedEffort()) + "）";
          RCLCPP_WARN(get_logger(), "%s", result->message.c_str());
          CommandGripper(open_position_);
          continue;
        }
        RCLCPP_INFO(get_logger(),
          "偏心有效夹持确认：单指贴壁（左 %.4f / 右 %.4f m），开口 %.4f m，出力 %.2f N，继续抬升复核",
          finger_left_, finger_right_, finger_gap_, grip_effort_);
      }
      if (extra_gap <= grip_contact_threshold_) {
        result->error_code = GraspBox::Result::ERROR_GRIP_SLIP;
        result->message = "抓空：净开口到了空夹位置（多出 " + std::to_string(extra_gap) + " m）";
        RCLCPP_WARN(get_logger(), "%s", result->message.c_str());
        CommandGripper(open_position_);
        continue;
      }
      // M7 力矩判据：位置到了接触位置还不够 —— 若两指出力几乎为零，说明只是"贴住"而没夹紧，
      // 抬起时必滑。这类故障位置上看不出来，只有力矩能看出来（PDF §8 要的正是这个）。
      if (has_effort_state_ && NormalizedEffort() < min_grip_effort_ratio_) {
        result->error_code = GraspBox::Result::ERROR_GRIP_SLIP;
        result->message = "夹持力不足：归一化出力 " + std::to_string(NormalizedEffort()) +
          " 低于阈值 " + std::to_string(min_grip_effort_ratio_) + "（疑似只贴住未夹紧）";
        RCLCPP_WARN(get_logger(), "%s", result->message.c_str());
        CommandGripper(open_position_);
        continue;
      }
      effort_at_close_ = grip_effort_;

      ReportState(goal_handle, "LIFT", 0.9F);
      // 抬起 = 沿工具轴后退 lift_retreat_ + 竖直上升 lift_height_。为什么不是单纯竖直上抬：
      // 竖直上抬（工具 z 0.308 -> 0.388）**离线逆解是存在的**（tools/arm_workspace.py 给出
      // j5≈-0.20），但实测规划器连续三次都失败（每次耗满 10 s 搜索）—— 逆解存在不等于
      // 存在一条无碰撞的可行路径。叠加 0.10 m 沿轴后退后立刻可规划，且箱子被整体带离托盘。
      // 更早还踩过一次：竖直抬到 0.458 时逆解恰落在腕部奇异（j5≈0.04），规划器只报
      // "Invalid goal state" 且**不含碰撞信息**，极易误判成碰撞问题。
      const auto lifted = OffsetWorldZ(OffsetAlongTool(tool_pose, -lift_retreat_),
        lift_height_);
      const auto lift_result = MoveTo(lifted, "抬起");
      if (lift_result != moveit::core::MoveItErrorCode::SUCCESS) {
        result->error_code = MapErrorCode(lift_result.val,
          GraspBox::Result::ERROR_PLAN_FAILED);
        result->message = "抬起失败（货物可能过重或卡住）";
        CommandGripper(open_position_);
        continue;
      }

      // M7 抬升后复核（力矩判打滑）：货物滑脱时夹持力会明显掉下来，而位置可能还看不出来
      // —— 这正是"位置判据不够、必须上力矩"的场景。阈值用相对掉落比例，避免依赖绝对标定。
      if (has_effort_state_ && effort_at_close_ > 0.0 &&
        grip_effort_ < slip_effort_drop_ratio_ * effort_at_close_)
      {
        result->error_code = GraspBox::Result::ERROR_GRIP_SLIP;
        result->message = "抬起过程中打滑：出力从 " + std::to_string(effort_at_close_) +
          " N 掉到 " + std::to_string(grip_effort_) + " N";
        RCLCPP_WARN(get_logger(), "%s", result->message.c_str());
        CommandGripper(open_position_);
        continue;
      }

      // **不要**在这里按 place_target 非空就松手。M8 实测：任务管理器把 dest_station 填进
      // place_target 只是"告知目的地"，而这里立刻松手会把箱子丢在货架前的地上
      // （实测：箱子被带出 0.33 m 后落到世界 z=0.15，任务随即失败，且动作还以**空结果** abort）。
      // 松手必须由调用方在到达工位后用 release_only=true 显式请求 —— Task Manager 正是这么做的。

      // 记住载箱位姿：后面的放置（release_only）要复用它 —— 位置会换成台面上方的落点，
      // 但**朝向必须沿用这里**，因为箱子是被侧面夹住的，工具朝向就是箱体姿态。
      last_carry_pose_ = lifted;
      has_carry_pose_ = true;

      result->success = true;
      result->error_code = GraspBox::Result::ERROR_NONE;
      result->message = "抓取成功（尝试 " + std::to_string(attempt) + " 次）";
      result->final_pose = lifted;
      ReportState(goal_handle, "DONE", 1.0F);
      goal_handle->succeed(result);
      return;
    }

    if (result->message.empty()) {
      result->message = "超过最大尝试次数仍未抓稳";
    }
    if (result->error_code == GraspBox::Result::ERROR_NONE) {
      // 实测踩过：success=false 却 error_code=0（ERROR_NONE），任务端只能打印
      // "抓取失败 error_code=0"，排查时完全看不出原因。这里必须给一个明确码。
      result->error_code = GraspBox::Result::ERROR_GRIP_SLIP;
    }
    RCLCPP_WARN(get_logger(), "抓取失败（%d 次尝试后放弃，error_code=%d）：%s",
      result->attempts, result->error_code, result->message.c_str());
    goal_handle->abort(result);
  }

  // 参数
  double open_position_{0.0};
  double closed_position_{0.056};
  double finger_open_gap_{0.34};
  double tool_stand_off_{0.058};
  double grasp_z_offset_{0.0};
  double approach_retreat_{0.10};
  double lift_height_{0.12};
  double lift_retreat_{0.10};
  // 放置（M8 最后一步）用。release_only 不再只是"张开夹爪"：要把箱子真的送到台面上方。
  // 朝向沿用抓取时的载箱位姿 —— 朝向不能凭空造：箱子是被侧面夹住的，工具朝向即箱体姿态，
  // 换一个朝向等于在空中翻箱。
  double place_forward_{0.48};
  double place_lateral_{0.0};
  double place_tool_z_{0.35};
  double place_transit_lift_{0.04};
  double place_retreat_{0.10};
  bool has_carry_pose_{false};
  geometry_msgs::msg::PoseStamped last_carry_pose_;
  std::string home_state_{"ready"};
  bool home_on_first_goal_{true};
  bool homed_{false};
  double grip_contact_threshold_{0.005};
  int max_attempts_{3};
  double velocity_scaling_{0.2};
  double acceleration_scaling_{0.2};
  double plan_timeout_s_{10.0};
  double settle_time_s_{1.5};
  double gripper_timeout_s_{15.0};
  // M8 失败快照用：指关节速度（0 = 控制器没出力；非 0 而位置不动 = 机械卡阻）
  double finger_left_velocity_{0.0};
  double finger_right_velocity_{0.0};
  double gripper_poll_s_{0.15};
  double gripper_tolerance_{0.005};
  // 关节状态新鲜度阈值：超过这个时长没有新帧就认为 /joint_states 停更
  double gripper_state_timeout_s_{0.5};
  std::chrono::steady_clock::time_point last_gripper_state_time_;
  bool has_gripper_state_time_{false};
  // 抓取前是否先预热夹爪（压半程再全开，验证两指分别受控）
  bool gripper_warmup_{true};
  // 预热/点动用的短超时，以及整个抓取动作的总时间预算（M7：故障要有界返回）
  double warmup_timeout_s_{2.5};
  double grasp_budget_s_{120.0};

  double finger_left_{0.0};
  double finger_right_{0.0};
  double finger_gap_{0.34};
  double finger_left_effort_{0.0};
  double finger_right_effort_{0.0};
  double grip_effort_{0.0};
  double effort_at_close_{0.0};
  bool has_effort_state_{false};
  double effort_limit_{60.0};
  double min_grip_effort_ratio_{0.05};
  double asymmetric_min_effort_ratio_{0.30};
  double slip_effort_drop_ratio_{0.5};
  bool has_gripper_state_{false};
  std::string last_gripper_error_;

  std::shared_ptr<moveit::planning_interface::MoveGroupInterface> move_group_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr gripper_publisher_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_state_subscription_;
  rclcpp_action::Server<GraspBox>::SharedPtr action_server_;
  rclcpp::Client<warehouse_msgs::srv::DetectObject>::SharedPtr detection_client_;
  bool relocalize_on_retry_{true};
  double relocalize_timeout_s_{3.0};
  double relocalize_max_shift_{0.15};
  std::string target_class_{"blue_tote"};
  double min_confidence_{0.5};
};

}  // namespace warehouse_manipulation

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::NodeOptions options;
  auto node = std::make_shared<warehouse_manipulation::GraspActionServer>(options);
  node->initialize(node);

  // 多线程执行器：execute 里的阻塞式规划/执行不能饿死 joint_states 与反馈回调
  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(node);
  executor.spin();

  rclcpp::shutdown();
  return 0;
}
