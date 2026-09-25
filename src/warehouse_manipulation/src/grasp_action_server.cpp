// C++ 抓取动作服务器：MoveIt2 + MoveGroupInterface（PDF §7，容错骨架为 §8 预留）
//
// 为什么是 C++ 而不是 Python：Humble 的 apt 源里没有 ros-humble-moveit-py（已实测），
// MoveGroupInterface 是本机唯一"零额外依赖且成熟"的路径。这一决策记录在 docs/milestones.md。
//
// 状态机（显式枚举，便于 M7 在其上加重试与恢复）：
//   OPEN_GRIPPER -> PRE_GRASP -> APPROACH -> CLOSE -> VERIFY_GRIP -> LIFT -> [RELEASE] -> DONE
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
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>

#include "warehouse_msgs/action/grasp_box.hpp"

namespace warehouse_manipulation
{

using GraspBox = warehouse_msgs::action::GraspBox;
using GoalHandleGraspBox = rclcpp_action::ServerGoalHandle<GraspBox>;

class GraspActionServer : public rclcpp::Node
{
public:
  explicit GraspActionServer(const rclcpp::NodeOptions & options)
  : Node("grasp_action_server", options)
  {
    // 参数默认值刻意保守：宁可慢一点，也不要撞货架（PDF §7 的安全要求）
    open_position_ = declare_parameter("open_position", 0.0);
    closed_position_ = declare_parameter("closed_position", 0.035);
    approach_height_ = declare_parameter("approach_height", 0.12);
    lift_height_ = declare_parameter("lift_height", 0.15);
    grasp_width_threshold_ = declare_parameter("grasp_width_threshold", 0.012);
    max_attempts_ = declare_parameter("max_attempts", 3);
    velocity_scaling_ = declare_parameter("velocity_scaling", 0.2);
    acceleration_scaling_ = declare_parameter("acceleration_scaling", 0.2);
    plan_timeout_s_ = declare_parameter("plan_timeout_s", 10.0);
    settle_time_s_ = declare_parameter("settle_time_s", 0.8);

    gripper_publisher_ = create_publisher<std_msgs::msg::Float64MultiArray>(
      "/gripper_controller/commands", 10);
    joint_state_subscription_ = create_subscription<sensor_msgs::msg::JointState>(
      "/joint_states", 10,
      std::bind(&GraspActionServer::OnJointState, this, std::placeholders::_1));

    action_server_ = rclcpp_action::create_server<GraspBox>(
      this, "grasp_box",
      std::bind(&GraspActionServer::HandleGoal, this, std::placeholders::_1,
                std::placeholders::_2),
      std::bind(&GraspActionServer::HandleCancel, this, std::placeholders::_1),
      std::bind(&GraspActionServer::HandleAccepted, this, std::placeholders::_1));

    RCLCPP_INFO(get_logger(),
      "grasp_action_server 已启动：动作名 /grasp_box，夹爪阈值 %.4f m，最大尝试 %d 次",
      grasp_width_threshold_, max_attempts_);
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
    if (goal->grasp_pose.header.frame_id.empty()) {
      RCLCPP_WARN(get_logger(), "拒绝目标：grasp_pose 缺少 frame_id");
      return rclcpp_action::GoalResponse::REJECT;
    }
    if (move_group_ == nullptr) {
      RCLCPP_WARN(get_logger(), "拒绝目标：规划组尚未初始化");
      return rclcpp_action::GoalResponse::REJECT;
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
    bool found_left = false;
    bool found_right = false;
    for (size_t index = 0; index < message->name.size(); ++index) {
      if (message->name[index] == "gripper_left_joint" && index < message->position.size()) {
        left = message->position[index];
        found_left = true;
      } else if (message->name[index] == "gripper_right_joint" &&
        index < message->position.size())
      {
        right = message->position[index];
        found_right = true;
      }
    }
    if (found_left && found_right) {
      // 两个指对向运动，开口宽度 = 两指行程之和
      finger_opening_ = left + right;
      has_gripper_state_ = true;
    }
  }

  void PublishGripper(double position)
  {
    std_msgs::msg::Float64MultiArray command;
    // 控制器按 joints 顺序接收：先左后右，位置同为正（各自沿 +y 合拢）
    command.data = {position, position};
    gripper_publisher_->publish(command);
    std::this_thread::sleep_for(std::chrono::duration<double>(settle_time_s_));
  }

  void ReportState(const std::shared_ptr<GoalHandleGraspBox> & goal_handle,
    const std::string & state, float progress)
  {
    auto feedback = std::make_shared<GraspBox::Feedback>();
    feedback->state = state;
    feedback->progress = progress;
    feedback->grip_effort = 0.0F;          // M7 接入力矩/电流反馈后填充
    feedback->grip_position = static_cast<float>(finger_opening_);
    goal_handle->publish_feedback(feedback);
    RCLCPP_INFO(get_logger(), "[%s] progress=%.2f opening=%.4f", state.c_str(), progress,
      finger_opening_);
  }

  bool MoveTo(const geometry_msgs::msg::PoseStamped & target, const std::string & label)
  {
    move_group_->setStartStateToCurrentState();
    move_group_->setPoseTarget(target);
    moveit::planning_interface::MoveGroupInterface::Plan plan;
    const auto result = move_group_->plan(plan);
    if (result != moveit::core::MoveItErrorCode::SUCCESS) {
      RCLCPP_ERROR(get_logger(), "%s 规划失败（可能是不可达或碰撞）", label.c_str());
      return false;
    }
    const auto execution = move_group_->execute(plan);
    if (execution != moveit::core::MoveItErrorCode::SUCCESS) {
      RCLCPP_ERROR(get_logger(), "%s 执行失败", label.c_str());
      return false;
    }
    return true;
  }

  geometry_msgs::msg::PoseStamped OffsetZ(
    const geometry_msgs::msg::PoseStamped & pose, double dz) const
  {
    auto shifted = pose;
    shifted.pose.position.z += dz;
    return shifted;
  }

  // ------------------------------------------------------------------ 主流程
  void Execute(const std::shared_ptr<GoalHandleGraspBox> goal_handle)
  {
    const auto goal = goal_handle->get_goal();
    auto result = std::make_shared<GraspBox::Result>();
    result->success = false;
    result->attempts = 0;
    result->final_pose = goal->grasp_pose;
    result->error_code = GraspBox::Result::ERROR_NONE;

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
      move_group_->setPoseTarget(OffsetZ(goal->grasp_pose, approach_height_));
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

    for (int attempt = 1; attempt <= max_attempts_; ++attempt) {
      result->attempts = attempt;
      if (goal_handle->is_canceling()) {
        result->error_code = GraspBox::Result::ERROR_CANCELLED;
        result->message = "任务被取消";
        goal_handle->canceled(result);
        return;
      }
      RCLCPP_INFO(get_logger(), "=== 第 %d/%d 次尝试 ===", attempt, max_attempts_);

      ReportState(goal_handle, "OPEN_GRIPPER", 0.1F);
      PublishGripper(open_position_);

      const auto pre_grasp = OffsetZ(goal->grasp_pose, approach_height_);
      ReportState(goal_handle, "PRE_GRASP", 0.25F);
      if (!MoveTo(pre_grasp, "预抓取")) {
        result->error_code = GraspBox::Result::ERROR_PLAN_FAILED;
        result->message = "预抓取位姿不可达";
        continue;
      }

      ReportState(goal_handle, "APPROACH", 0.45F);
      if (!MoveTo(goal->grasp_pose, "接近")) {
        result->error_code = GraspBox::Result::ERROR_COLLISION_RISK;
        result->message = "接近过程规划失败（疑似碰撞风险）";
        continue;
      }

      ReportState(goal_handle, "CLOSE", 0.6F);
      PublishGripper(closed_position_);

      ReportState(goal_handle, "VERIFY_GRIP", 0.75F);
      if (has_gripper_state_ && finger_opening_ < grasp_width_threshold_) {
        // 两指几乎合拢 = 中间没有东西 = 抓空
        result->error_code = GraspBox::Result::ERROR_GRIP_SLIP;
        result->message = "抓空：夹爪完全闭合（开口 " + std::to_string(finger_opening_) + " m）";
        RCLCPP_WARN(get_logger(), "%s", result->message.c_str());
        PublishGripper(open_position_);
        continue;
      }

      ReportState(goal_handle, "LIFT", 0.9F);
      if (!MoveTo(pre_grasp, "抬起")) {
        result->error_code = GraspBox::Result::ERROR_PLAN_FAILED;
        result->message = "抬起失败（货物可能过重或卡住）";
        continue;
      }

      if (!goal->place_target.empty()) {
        // M6 只做到"抓起并抬离"；真正的工位放置由 M8 的 Task Manager 指定目标点后完成
        ReportState(goal_handle, "RELEASE_IN_PLACE", 0.95F);
        PublishGripper(open_position_);
      }

      result->success = true;
      result->error_code = GraspBox::Result::ERROR_NONE;
      result->message = "抓取成功（尝试 " + std::to_string(attempt) + " 次）";
      result->final_pose = pre_grasp;
      ReportState(goal_handle, "DONE", 1.0F);
      goal_handle->succeed(result);
      return;
    }

    if (result->message.empty()) {
      result->message = "超过最大尝试次数仍未抓稳";
    }
    goal_handle->abort(result);
  }

  // 参数
  double open_position_{0.0};
  double closed_position_{0.035};
  double approach_height_{0.12};
  double lift_height_{0.15};
  double grasp_width_threshold_{0.012};
  int max_attempts_{3};
  double velocity_scaling_{0.2};
  double acceleration_scaling_{0.2};
  double plan_timeout_s_{10.0};
  double settle_time_s_{0.8};

  double finger_opening_{0.0};
  bool has_gripper_state_{false};

  std::shared_ptr<moveit::planning_interface::MoveGroupInterface> move_group_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr gripper_publisher_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_state_subscription_;
  rclcpp_action::Server<GraspBox>::SharedPtr action_server_;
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
