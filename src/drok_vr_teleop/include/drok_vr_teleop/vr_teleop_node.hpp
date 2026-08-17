#ifndef DROK_VR_TELEOP__VR_TELEOP_NODE_HPP_
#define DROK_VR_TELEOP__VR_TELEOP_NODE_HPP_

#include "drok_arm_kinematics/forward_kinematics.hpp"
#include "drok_arm_kinematics/inverse_kinematics.hpp"
#include "drok_arm_kinematics/robot_model.hpp"

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <sensor_msgs/msg/joy.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float64.hpp>

#include <Eigen/Geometry>

#include <array>
#include <chrono>
#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

namespace drok_vr_teleop
{

class VrTeleopNode : public rclcpp::Node
{
public:
  explicit VrTeleopNode(
    const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  static constexpr std::size_t kArmDof = 6;
  using SteadyClock = std::chrono::steady_clock;
  using SteadyTime = SteadyClock::time_point;

  enum class RuntimeState
  {
    kWaiting,
    kReady,
    kActive,
    kIkFailed,
    kTimeout
  };

  void controllerPoseCallback(
    const geometry_msgs::msg::PoseStamped::SharedPtr message);
  void controllerInputCallback(
    const sensor_msgs::msg::Joy::SharedPtr message);
  void jointStateCallback(
    const sensor_msgs::msg::JointState::SharedPtr message);
  void controlLoop();

  void loadParameters();
  void validateRobotModel() const;
  void deactivateLocked();

  bool poseToTransform(
    const geometry_msgs::msg::Pose & pose,
    Eigen::Isometry3d & transform) const;
  geometry_msgs::msg::PoseStamped transformToPoseMessage(
    const Eigen::Isometry3d & transform,
    const rclcpp::Time & stamp) const;
  Eigen::Isometry3d mapVrDelta(
    const Eigen::Isometry3d & vr_delta) const;
  bool targetIsFinite(const Eigen::Isometry3d & target) const;
  bool targetIsInsideWorkspace(const Eigen::Isometry3d & target) const;
  bool vectorIsFinite(const std::vector<double> & values) const;

  void publishActive(bool active);
  void publishIkSuccess(bool success);
  void publishIkErrors(
    double position_error,
    double orientation_error);
  void setRuntimeState(
    RuntimeState state,
    const std::string & detail = "");
  static const char * runtimeStateName(RuntimeState state);

  const std::array<std::string, kArmDof> arm_joint_names_{
    "JOINT1", "JOINT2", "JOINT3", "JOINT4", "JOINT5", "JOINT6"};

  double control_rate_hz_{50.0};
  int deadman_axis_index_{3};
  double deadman_threshold_{0.7};
  double controller_timeout_sec_{0.25};
  double joint_state_timeout_sec_{0.25};
  double max_joint_step_rad_{0.02};
  std::string controller_input_reliability_{"best_effort"};
  int controller_input_qos_depth_{10};

  Eigen::Vector3d position_scale_{Eigen::Vector3d::Ones()};
  Eigen::Vector3d position_sign_{Eigen::Vector3d::Ones()};
  std::array<int, 3> position_axis_{0, 1, 2};
  Eigen::Matrix3d orientation_mapping_{Eigen::Matrix3d::Identity()};
  Eigen::Vector3d workspace_min_{-0.9, -0.9, -0.15};
  Eigen::Vector3d workspace_max_{0.9, 0.9, 1.0};

  drok_arm_kinematics::RobotModel robot_model_;
  std::unique_ptr<drok_arm_kinematics::ForwardKinematics> forward_kinematics_;
  std::unique_ptr<drok_arm_kinematics::InverseKinematics> inverse_kinematics_;

  rclcpp::Node::OnSetParametersCallbackHandle::SharedPtr parameter_callback_handle_;
  rclcpp::CallbackGroup::SharedPtr state_callback_group_;
  rclcpp::CallbackGroup::SharedPtr control_callback_group_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr pose_subscription_;
  rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr input_subscription_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_state_subscription_;

  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr command_publisher_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr target_pose_publisher_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr current_pose_publisher_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr ik_success_publisher_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr active_publisher_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr position_error_publisher_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr orientation_error_publisher_;
  rclcpp::TimerBase::SharedPtr control_timer_;

  mutable std::mutex data_mutex_;

  bool pose_received_{false};
  bool pose_valid_{false};
  Eigen::Isometry3d latest_controller_transform_{Eigen::Isometry3d::Identity()};
  std::string latest_controller_frame_;
  SteadyTime pose_received_at_{};

  bool controller_input_received_{false};
  bool controller_input_valid_{false};
  bool deadman_pressed_{false};
  bool activation_requested_{false};
  SteadyTime controller_input_received_at_{};
  SteadyTime activation_requested_at_{};
  SteadyTime pending_anchor_pose_received_at_{};
  SteadyTime pending_anchor_joint_received_at_{};
  Eigen::Isometry3d pending_vr_anchor_{Eigen::Isometry3d::Identity()};
  std::vector<double> pending_anchor_joint_positions_;
  std::string pending_anchor_controller_frame_;

  bool joint_state_received_{false};
  bool joint_state_valid_{false};
  std::vector<double> latest_joint_positions_;
  SteadyTime joint_state_received_at_{};

  bool active_{false};
  bool anchor_valid_{false};
  std::uint64_t activation_epoch_{0};
  Eigen::Isometry3d vr_anchor_{Eigen::Isometry3d::Identity()};
  Eigen::Isometry3d robot_anchor_{Eigen::Isometry3d::Identity()};
  std::string anchor_controller_frame_;
  std::vector<double> previous_solution_;
  std::vector<double> last_command_;

  std::optional<RuntimeState> runtime_state_;
};

}  // namespace drok_vr_teleop

#endif  // DROK_VR_TELEOP__VR_TELEOP_NODE_HPP_
