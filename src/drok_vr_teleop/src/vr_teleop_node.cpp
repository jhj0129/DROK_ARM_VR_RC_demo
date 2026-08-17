#include "drok_vr_teleop/vr_teleop_node.hpp"

#include "drok_arm_kinematics/robot_model_loader.hpp"

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <rcl_interfaces/msg/set_parameters_result.hpp>
#include <rclcpp/executors/multi_threaded_executor.hpp>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <functional>
#include <limits>
#include <stdexcept>
#include <utility>

namespace drok_vr_teleop
{

VrTeleopNode::VrTeleopNode(const rclcpp::NodeOptions & options)
: Node("drok_vr_teleop", options)
{
  loadParameters();

  parameter_callback_handle_ = add_on_set_parameters_callback(
    [](const std::vector<rclcpp::Parameter> & parameters) {
      rcl_interfaces::msg::SetParametersResult result;
      result.successful = std::all_of(
        parameters.begin(), parameters.end(),
        [](const rclcpp::Parameter & parameter) {
          return parameter.get_name() == "use_sim_time";
        });
      if (!result.successful) {
        result.reason =
        "VR teleoperation parameters are startup-only; restart to apply changes";
      }
      return result;
    });

  const auto sensor_qos = rclcpp::SensorDataQoS().keep_last(1);
  rclcpp::QoS controller_input_qos(
    rclcpp::KeepLast(static_cast<std::size_t>(controller_input_qos_depth_)));
  if (controller_input_reliability_ == "reliable") {
    controller_input_qos.reliable();
  } else {
    controller_input_qos.best_effort();
  }
  state_callback_group_ = create_callback_group(
    rclcpp::CallbackGroupType::MutuallyExclusive);
  control_callback_group_ = create_callback_group(
    rclcpp::CallbackGroupType::MutuallyExclusive);

  rclcpp::SubscriptionOptions subscription_options;
  subscription_options.callback_group = state_callback_group_;

  pose_subscription_ = create_subscription<geometry_msgs::msg::PoseStamped>(
    "right_controller_pose",
    sensor_qos,
    std::bind(
      &VrTeleopNode::controllerPoseCallback,
      this,
      std::placeholders::_1),
    subscription_options);

  input_subscription_ = create_subscription<sensor_msgs::msg::Joy>(
    "right_controller_input",
    controller_input_qos,
    std::bind(
      &VrTeleopNode::controllerInputCallback,
      this,
      std::placeholders::_1),
    subscription_options);

  joint_state_subscription_ = create_subscription<sensor_msgs::msg::JointState>(
    "/joint_states",
    sensor_qos,
    std::bind(
      &VrTeleopNode::jointStateCallback,
      this,
      std::placeholders::_1),
    subscription_options);

  command_publisher_ = create_publisher<sensor_msgs::msg::JointState>(
    "/drok_arm/joint_command", rclcpp::QoS(1).reliable());
  target_pose_publisher_ = create_publisher<geometry_msgs::msg::PoseStamped>(
    "/drok_vr/target_pose", rclcpp::QoS(10));
  current_pose_publisher_ = create_publisher<geometry_msgs::msg::PoseStamped>(
    "/drok_vr/current_ee_pose", rclcpp::QoS(10));
  ik_success_publisher_ = create_publisher<std_msgs::msg::Bool>(
    "/drok_vr/ik_success", rclcpp::QoS(1));
  active_publisher_ = create_publisher<std_msgs::msg::Bool>(
    "/drok_vr/active", rclcpp::QoS(1));
  position_error_publisher_ = create_publisher<std_msgs::msg::Float64>(
    "/drok_vr/position_error", rclcpp::QoS(10));
  orientation_error_publisher_ = create_publisher<std_msgs::msg::Float64>(
    "/drok_vr/orientation_error", rclcpp::QoS(10));

  const auto period = std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::duration<double>(1.0 / control_rate_hz_));
  control_timer_ = create_wall_timer(
    period,
    std::bind(&VrTeleopNode::controlLoop, this),
    control_callback_group_);

  setRuntimeState(RuntimeState::kWaiting, "waiting for controller and joint data");
}

void VrTeleopNode::loadParameters()
{
  control_rate_hz_ = declare_parameter<double>("control_rate_hz", 50.0);
  deadman_axis_index_ = declare_parameter<int>("deadman_axis_index", 3);
  deadman_threshold_ = declare_parameter<double>("deadman_threshold", 0.7);
  controller_timeout_sec_ = declare_parameter<double>("controller_timeout_sec", 0.25);
  joint_state_timeout_sec_ = declare_parameter<double>("joint_state_timeout_sec", 0.25);
  max_joint_step_rad_ = declare_parameter<double>("max_joint_step_rad", 0.02);
  controller_input_reliability_ = declare_parameter<std::string>(
    "controller_input_reliability", "best_effort");
  controller_input_qos_depth_ = declare_parameter<int>("controller_input_qos_depth", 10);

  const auto position_scale = declare_parameter<std::vector<double>>(
    "position_scale", {1.0, 1.0, 1.0});
  const auto position_axis = declare_parameter<std::vector<std::int64_t>>(
    "position_axis", {0, 1, 2});
  const auto position_sign = declare_parameter<std::vector<double>>(
    "position_sign", {1.0, 1.0, 1.0});
  const auto orientation_mapping = declare_parameter<std::vector<double>>(
    "orientation_mapping_matrix",
    {1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0});
  const auto workspace_min = declare_parameter<std::vector<double>>(
    "workspace_min", {-0.9, -0.9, -0.15});
  const auto workspace_max = declare_parameter<std::vector<double>>(
    "workspace_max", {0.9, 0.9, 1.0});

  const auto finite_positive = [](double value) {
      return std::isfinite(value) && value > 0.0;
    };

  if (!finite_positive(control_rate_hz_)) {
    throw std::invalid_argument("control_rate_hz must be finite and positive");
  }
  if (deadman_axis_index_ < 0 || !std::isfinite(deadman_threshold_) ||
    deadman_threshold_ < 0.0 || deadman_threshold_ > 1.0)
  {
    throw std::invalid_argument("deadman parameters are invalid");
  }
  if (!finite_positive(controller_timeout_sec_) ||
    !finite_positive(joint_state_timeout_sec_))
  {
    throw std::invalid_argument("message timeouts must be finite and positive");
  }
  if (!finite_positive(max_joint_step_rad_)) {
    throw std::invalid_argument("max_joint_step_rad must be finite and positive");
  }
  if ((controller_input_reliability_ != "best_effort" &&
    controller_input_reliability_ != "reliable") || controller_input_qos_depth_ <= 0)
  {
    throw std::invalid_argument(
            "controller input QoS must have positive depth and valid reliability");
  }

  if (position_scale.size() != 3 || position_axis.size() != 3 ||
    position_sign.size() != 3)
  {
    throw std::invalid_argument(
            "position_scale, position_axis, and position_sign must have 3 entries");
  }

  std::array<bool, 3> axis_seen{false, false, false};
  for (std::size_t index = 0; index < 3; ++index) {
    if (!std::isfinite(position_scale[index])) {
      throw std::invalid_argument("position_scale entries must be finite");
    }
    if (!std::isfinite(position_sign[index]) ||
      std::abs(std::abs(position_sign[index]) - 1.0) > 1.0e-9)
    {
      throw std::invalid_argument("position_sign entries must be -1.0 or 1.0");
    }
    if (position_axis[index] < 0 || position_axis[index] > 2) {
      throw std::invalid_argument("position_axis entries must be in [0, 2]");
    }

    const auto axis = static_cast<std::size_t>(position_axis[index]);
    if (axis_seen[axis]) {
      throw std::invalid_argument("position_axis must be a permutation of [0, 1, 2]");
    }
    axis_seen[axis] = true;

    position_scale_[static_cast<Eigen::Index>(index)] = position_scale[index];
    position_sign_[static_cast<Eigen::Index>(index)] = position_sign[index];
    position_axis_[index] = static_cast<int>(position_axis[index]);
  }

  if (orientation_mapping.size() != 9) {
    throw std::invalid_argument("orientation_mapping_matrix must have 9 entries");
  }
  for (std::size_t row = 0; row < 3; ++row) {
    for (std::size_t column = 0; column < 3; ++column) {
      const double value = orientation_mapping[row * 3 + column];
      if (!std::isfinite(value)) {
        throw std::invalid_argument("orientation_mapping_matrix entries must be finite");
      }
      orientation_mapping_(
        static_cast<Eigen::Index>(row),
        static_cast<Eigen::Index>(column)) = value;
    }
  }

  const Eigen::Matrix3d mapping_orthogonality =
    orientation_mapping_.transpose() * orientation_mapping_;
  if (!mapping_orthogonality.isApprox(Eigen::Matrix3d::Identity(), 1.0e-6) ||
    std::abs(std::abs(orientation_mapping_.determinant()) - 1.0) > 1.0e-6)
  {
    throw std::invalid_argument("orientation_mapping_matrix must be orthonormal");
  }

  if (workspace_min.size() != 3 || workspace_max.size() != 3) {
    throw std::invalid_argument("workspace_min and workspace_max must have 3 entries");
  }
  for (std::size_t index = 0; index < 3; ++index) {
    if (!std::isfinite(workspace_min[index]) ||
      !std::isfinite(workspace_max[index]) ||
      workspace_min[index] >= workspace_max[index])
    {
      throw std::invalid_argument(
              "each workspace_min entry must be finite and less than workspace_max");
    }
    workspace_min_[static_cast<Eigen::Index>(index)] = workspace_min[index];
    workspace_max_[static_cast<Eigen::Index>(index)] = workspace_max[index];
  }

  drok_arm_kinematics::IkOptions ik_options;
  const auto ik_max_iterations = declare_parameter<int>("ik.max_iterations", 200);
  ik_options.position_tolerance =
    declare_parameter<double>("ik.position_tolerance", 1.0e-4);
  ik_options.orientation_tolerance =
    declare_parameter<double>("ik.orientation_tolerance", 1.0e-3);
  ik_options.damping = declare_parameter<double>("ik.damping", 1.0e-2);
  ik_options.numerical_delta =
    declare_parameter<double>("ik.numerical_delta", 1.0e-6);
  ik_options.position_weight =
    declare_parameter<double>("ik.position_weight", 1.0);
  ik_options.orientation_weight =
    declare_parameter<double>("ik.orientation_weight", 0.5);
  ik_options.maximum_joint_step =
    declare_parameter<double>("ik.maximum_joint_step", 0.10);
  ik_options.seed_continuity_gain =
    declare_parameter<double>("ik.seed_continuity_gain", 0.0);
  ik_options.seed_continuity_activation_error =
    declare_parameter<double>("ik.seed_continuity_activation_error", 0.25);

  if (ik_max_iterations <= 0) {
    throw std::invalid_argument("ik.max_iterations must be positive");
  }
  if (!std::isfinite(ik_options.position_tolerance) ||
    ik_options.position_tolerance < 0.0 ||
    !std::isfinite(ik_options.orientation_tolerance) ||
    ik_options.orientation_tolerance < 0.0 ||
    !finite_positive(ik_options.damping) ||
    !finite_positive(ik_options.numerical_delta) ||
    !finite_positive(ik_options.position_weight) ||
    !finite_positive(ik_options.orientation_weight) ||
    !finite_positive(ik_options.maximum_joint_step) ||
    !std::isfinite(ik_options.seed_continuity_gain) ||
    ik_options.seed_continuity_gain < 0.0 ||
    !finite_positive(ik_options.seed_continuity_activation_error))
  {
    throw std::invalid_argument("one or more IK options are invalid");
  }
  ik_options.max_iterations = static_cast<std::size_t>(ik_max_iterations);

  const std::string configured_model_path =
    declare_parameter<std::string>("robot_model_config", "");
  const std::filesystem::path model_path = configured_model_path.empty() ?
    std::filesystem::path(
    ament_index_cpp::get_package_share_directory("drok_arm_kinematics")) /
    "config" / "robot_geometry.yaml" :
    std::filesystem::path(configured_model_path);

  robot_model_ =
    drok_arm_kinematics::RobotModelLoader::loadFromYaml(model_path);
  validateRobotModel();

  forward_kinematics_ =
    std::make_unique<drok_arm_kinematics::ForwardKinematics>(robot_model_);
  inverse_kinematics_ =
    std::make_unique<drok_arm_kinematics::InverseKinematics>(
    robot_model_, ik_options);

  RCLCPP_DEBUG(
    get_logger(),
    "Loaded kinematic model from %s",
    model_path.string().c_str());
}

void VrTeleopNode::validateRobotModel() const
{
  if (robot_model_.base_frame != "ARM_BASE_LINK" ||
    robot_model_.tool_frame != "gripper_tcp")
  {
    throw std::runtime_error(
            "The kinematic model must describe ARM_BASE_LINK to gripper_tcp");
  }

  std::vector<std::string> movable_joint_names;
  for (const auto & joint : robot_model_.chain) {
    if (joint.type == "revolute" || joint.type == "continuous" ||
      joint.type == "prismatic")
    {
      movable_joint_names.push_back(joint.name);
    }
  }

  if (movable_joint_names.size() != kArmDof ||
    robot_model_.movable_joint_count != static_cast<int>(kArmDof))
  {
    throw std::runtime_error("The kinematic model must contain exactly six movable joints");
  }

  for (std::size_t index = 0; index < kArmDof; ++index) {
    if (movable_joint_names[index] != arm_joint_names_[index]) {
      throw std::runtime_error(
              "Kinematic movable joint order must be JOINT1 through JOINT6");
    }
  }
}

void VrTeleopNode::controllerPoseCallback(
  const geometry_msgs::msg::PoseStamped::SharedPtr message)
{
  Eigen::Isometry3d transform = Eigen::Isometry3d::Identity();
  const bool valid = poseToTransform(message->pose, transform);
  bool frame_changed_while_active = false;

  {
    std::lock_guard<std::mutex> lock(data_mutex_);
    pose_received_ = true;
    pose_valid_ = valid;
    pose_received_at_ = SteadyClock::now();
    latest_controller_frame_ = message->header.frame_id;

    if (valid) {
      latest_controller_transform_ = transform;
    } else {
      deactivateLocked();
    }

    if (active_ && latest_controller_frame_ != anchor_controller_frame_) {
      frame_changed_while_active = true;
      deactivateLocked();
    }
  }

  if (!valid) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 2000,
      "Ignoring non-finite controller pose or zero-norm quaternion");
  } else if (frame_changed_while_active) {
    RCLCPP_WARN(
      get_logger(),
      "Controller pose frame changed; the active anchor was reset");
  }
}

void VrTeleopNode::controllerInputCallback(
  const sensor_msgs::msg::Joy::SharedPtr message)
{
  const auto axis_index = static_cast<std::size_t>(deadman_axis_index_);
  const bool valid = axis_index < message->axes.size() &&
    std::isfinite(message->axes[axis_index]);
  const bool pressed = valid && message->axes[axis_index] > deadman_threshold_;
  const SteadyTime receipt_time = SteadyClock::now();

  {
    std::lock_guard<std::mutex> lock(data_mutex_);
    const bool rising_edge = pressed && !deadman_pressed_;
    controller_input_received_ = true;
    controller_input_valid_ = valid;
    controller_input_received_at_ = receipt_time;
    deadman_pressed_ = pressed;

    if (rising_edge) {
      const bool anchor_sources_available =
        pose_received_ && pose_valid_ && joint_state_received_ && joint_state_valid_ &&
        latest_joint_positions_.size() == kArmDof;
      const bool anchor_sources_fresh = anchor_sources_available &&
        std::chrono::duration<double>(
        receipt_time - pose_received_at_).count() <= controller_timeout_sec_ &&
        std::chrono::duration<double>(
        receipt_time - joint_state_received_at_).count() <= joint_state_timeout_sec_;

      if (anchor_sources_fresh) {
        activation_requested_ = true;
        activation_requested_at_ = receipt_time;
        pending_anchor_pose_received_at_ = pose_received_at_;
        pending_anchor_joint_received_at_ = joint_state_received_at_;
        pending_vr_anchor_ = latest_controller_transform_;
        pending_anchor_joint_positions_ = latest_joint_positions_;
        pending_anchor_controller_frame_ = latest_controller_frame_;
      } else {
        activation_requested_ = false;
        pending_anchor_joint_positions_.clear();
        pending_anchor_controller_frame_.clear();
      }
    } else if (!pressed) {
      deactivateLocked();
    }
  }

  if (!valid) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 2000,
      "Joy message has no finite axes[%d] deadman value",
      deadman_axis_index_);
  }
}

void VrTeleopNode::jointStateCallback(
  const sensor_msgs::msg::JointState::SharedPtr message)
{
  std::vector<double> ordered_positions(kArmDof, 0.0);
  bool valid = message->position.size() >= message->name.size();

  if (valid) {
    for (std::size_t joint_index = 0; joint_index < kArmDof; ++joint_index) {
      const auto iterator = std::find(
        message->name.begin(), message->name.end(), arm_joint_names_[joint_index]);
      if (iterator == message->name.end()) {
        valid = false;
        break;
      }

      const auto message_index = static_cast<std::size_t>(
        std::distance(message->name.begin(), iterator));
      const double position = message->position[message_index];
      if (!std::isfinite(position)) {
        valid = false;
        break;
      }
      ordered_positions[joint_index] = position;
    }
  }

  {
    std::lock_guard<std::mutex> lock(data_mutex_);
    joint_state_received_ = true;
    joint_state_valid_ = valid;
    joint_state_received_at_ = SteadyClock::now();

    if (valid) {
      latest_joint_positions_ = std::move(ordered_positions);
    } else {
      deactivateLocked();
    }
  }

  if (!valid) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 2000,
      "JointState must contain finite positions for JOINT1 through JOINT6");
  }
}

void VrTeleopNode::deactivateLocked()
{
  if (active_ || anchor_valid_) {
    ++activation_epoch_;
  }
  active_ = false;
  anchor_valid_ = false;
  activation_requested_ = false;
  pending_anchor_joint_positions_.clear();
  pending_anchor_controller_frame_.clear();
  anchor_controller_frame_.clear();
  previous_solution_.clear();
  last_command_.clear();
}

bool VrTeleopNode::poseToTransform(
  const geometry_msgs::msg::Pose & pose,
  Eigen::Isometry3d & transform) const
{
  const Eigen::Vector3d position(pose.position.x, pose.position.y, pose.position.z);
  Eigen::Quaterniond orientation(
    pose.orientation.w,
    pose.orientation.x,
    pose.orientation.y,
    pose.orientation.z);

  if (!position.allFinite() || !orientation.coeffs().allFinite() ||
    orientation.norm() <= std::numeric_limits<double>::epsilon())
  {
    return false;
  }

  orientation.normalize();
  transform = Eigen::Isometry3d::Identity();
  transform.linear() = orientation.toRotationMatrix();
  transform.translation() = position;
  return true;
}

geometry_msgs::msg::PoseStamped VrTeleopNode::transformToPoseMessage(
  const Eigen::Isometry3d & transform,
  const rclcpp::Time & stamp) const
{
  geometry_msgs::msg::PoseStamped message;
  message.header.stamp = stamp;
  message.header.frame_id = robot_model_.base_frame;
  message.pose.position.x = transform.translation().x();
  message.pose.position.y = transform.translation().y();
  message.pose.position.z = transform.translation().z();

  Eigen::Quaterniond orientation(transform.linear());
  orientation.normalize();
  message.pose.orientation.x = orientation.x();
  message.pose.orientation.y = orientation.y();
  message.pose.orientation.z = orientation.z();
  message.pose.orientation.w = orientation.w();
  return message;
}

Eigen::Isometry3d VrTeleopNode::mapVrDelta(
  const Eigen::Isometry3d & vr_delta) const
{
  Eigen::Isometry3d mapped = Eigen::Isometry3d::Identity();

  for (std::size_t output_axis = 0; output_axis < 3; ++output_axis) {
    mapped.translation()[static_cast<Eigen::Index>(output_axis)] =
      position_scale_[static_cast<Eigen::Index>(output_axis)] *
      position_sign_[static_cast<Eigen::Index>(output_axis)] *
      vr_delta.translation()[position_axis_[output_axis]];
  }

  mapped.linear() = orientation_mapping_ * vr_delta.linear() *
    orientation_mapping_.transpose();
  return mapped;
}

bool VrTeleopNode::targetIsFinite(const Eigen::Isometry3d & target) const
{
  if (!target.matrix().allFinite()) {
    return false;
  }

  const Eigen::Matrix3d rotation = target.linear();
  return (rotation.transpose() * rotation).isApprox(
    Eigen::Matrix3d::Identity(), 1.0e-6) &&
         std::abs(rotation.determinant() - 1.0) <= 1.0e-6;
}

bool VrTeleopNode::targetIsInsideWorkspace(const Eigen::Isometry3d & target) const
{
  const Eigen::Vector3d position = target.translation();
  return (position.array() >= workspace_min_.array()).all() &&
         (position.array() <= workspace_max_.array()).all();
}

bool VrTeleopNode::vectorIsFinite(const std::vector<double> & values) const
{
  return std::all_of(
    values.begin(), values.end(),
    [](double value) {return std::isfinite(value);});
}

void VrTeleopNode::controlLoop()
{
  const SteadyTime steady_now = SteadyClock::now();
  const rclcpp::Time ros_now = now();

  Eigen::Isometry3d controller_transform = Eigen::Isometry3d::Identity();
  Eigen::Isometry3d vr_anchor = Eigen::Isometry3d::Identity();
  Eigen::Isometry3d robot_anchor = Eigen::Isometry3d::Identity();
  Eigen::Isometry3d current_ee = Eigen::Isometry3d::Identity();
  std::vector<double> seed;
  std::uint64_t cycle_epoch = 0;
  SteadyTime cycle_pose_received_at{};
  SteadyTime cycle_joint_received_at{};
  bool prerequisites_ready = false;
  RuntimeState stopped_state = RuntimeState::kWaiting;
  std::string stopped_detail;

  {
    std::lock_guard<std::mutex> lock(data_mutex_);

    if (!pose_received_ || !controller_input_received_ || !joint_state_received_) {
      deactivateLocked();
      stopped_state = RuntimeState::kWaiting;
      stopped_detail = "waiting for controller pose, controller input, and joint states";
    } else if (!pose_valid_ || !controller_input_valid_ || !joint_state_valid_) {
      deactivateLocked();
      stopped_state = RuntimeState::kWaiting;
      stopped_detail = "latest input message is invalid";
    } else {
      const double pose_age =
        std::chrono::duration<double>(steady_now - pose_received_at_).count();
      const double input_age =
        std::chrono::duration<double>(steady_now - controller_input_received_at_).count();
      const double joint_age =
        std::chrono::duration<double>(steady_now - joint_state_received_at_).count();

      if (pose_age > controller_timeout_sec_ || input_age > controller_timeout_sec_ ||
        joint_age > joint_state_timeout_sec_)
      {
        deactivateLocked();
        stopped_state = RuntimeState::kTimeout;
        stopped_detail = "controller or joint feedback message timed out";
      } else if (!deadman_pressed_) {
        deactivateLocked();
        stopped_state = RuntimeState::kReady;
        stopped_detail = "deadman released";
      } else if (!active_ && !activation_requested_) {
        stopped_state = RuntimeState::kReady;
        stopped_detail = "release and press the deadman again to re-anchor";
      } else if (!active_ &&
        (pending_anchor_joint_positions_.size() != kArmDof ||
        pending_anchor_controller_frame_ != latest_controller_frame_))
      {
        deactivateLocked();
        stopped_state = RuntimeState::kWaiting;
        stopped_detail = "anchor source changed before activation";
      } else if (!active_ &&
        (std::chrono::duration<double>(
          steady_now - activation_requested_at_).count() > controller_timeout_sec_ ||
        std::chrono::duration<double>(
          steady_now - pending_anchor_pose_received_at_).count() > controller_timeout_sec_ ||
        std::chrono::duration<double>(
          steady_now - pending_anchor_joint_received_at_).count() > joint_state_timeout_sec_))
      {
        deactivateLocked();
        stopped_state = RuntimeState::kTimeout;
        stopped_detail = "deadman-edge anchor data timed out before activation";
      } else {
        try {
          current_ee.matrix() = forward_kinematics_->compute(latest_joint_positions_);
        } catch (const std::exception & exception) {
          deactivateLocked();
          stopped_state = RuntimeState::kIkFailed;
          stopped_detail = std::string("forward kinematics failed: ") + exception.what();
        }

        if (stopped_detail.empty() && !targetIsFinite(current_ee)) {
          deactivateLocked();
          stopped_state = RuntimeState::kIkFailed;
          stopped_detail = "forward kinematics produced a non-finite pose";
        }

        if (stopped_detail.empty()) {
          if (active_ && latest_controller_frame_ != anchor_controller_frame_) {
            deactivateLocked();
          }

          if (!active_) {
            Eigen::Isometry3d edge_robot_anchor = Eigen::Isometry3d::Identity();
            try {
              edge_robot_anchor.matrix() =
                forward_kinematics_->compute(pending_anchor_joint_positions_);
            } catch (const std::exception & exception) {
              deactivateLocked();
              stopped_state = RuntimeState::kIkFailed;
              stopped_detail =
                std::string("anchor forward kinematics failed: ") + exception.what();
            }

            if (stopped_detail.empty() && !targetIsFinite(edge_robot_anchor)) {
              deactivateLocked();
              stopped_state = RuntimeState::kIkFailed;
              stopped_detail = "anchor forward kinematics produced an invalid pose";
            }

            if (stopped_detail.empty()) {
              vr_anchor_ = pending_vr_anchor_;
              robot_anchor_ = edge_robot_anchor;
              anchor_controller_frame_ = pending_anchor_controller_frame_;
              previous_solution_ = pending_anchor_joint_positions_;
              last_command_ = latest_joint_positions_;
              anchor_valid_ = true;
              active_ = true;
              activation_requested_ = false;
              pending_anchor_joint_positions_.clear();
              pending_anchor_controller_frame_.clear();
              ++activation_epoch_;
            }
          }

          if (stopped_detail.empty()) {
            controller_transform = latest_controller_transform_;
            vr_anchor = vr_anchor_;
            robot_anchor = robot_anchor_;
            seed = previous_solution_.size() == kArmDof ?
              previous_solution_ : latest_joint_positions_;
            cycle_epoch = activation_epoch_;
            cycle_pose_received_at = pose_received_at_;
            cycle_joint_received_at = joint_state_received_at_;
            prerequisites_ready = anchor_valid_;
          }
        }
      }
    }
  }

  if (!prerequisites_ready) {
    publishActive(false);
    publishIkSuccess(false);
    setRuntimeState(stopped_state, stopped_detail);
    return;
  }

  current_pose_publisher_->publish(transformToPoseMessage(current_ee, ros_now));
  publishActive(true);

  const Eigen::Isometry3d vr_delta = vr_anchor.inverse() * controller_transform;
  const Eigen::Isometry3d target = robot_anchor * mapVrDelta(vr_delta);

  if (!targetIsFinite(target)) {
    publishIkSuccess(false);
    setRuntimeState(RuntimeState::kIkFailed, "target pose is non-finite or invalid");
    return;
  }

  target_pose_publisher_->publish(transformToPoseMessage(target, ros_now));

  if (!targetIsInsideWorkspace(target)) {
    publishIkSuccess(false);
    setRuntimeState(RuntimeState::kIkFailed, "target is outside the configured workspace");
    RCLCPP_DEBUG_THROTTLE(
      get_logger(), *get_clock(), 2000,
      "No command: target is outside workspace bounds");
    return;
  }

  drok_arm_kinematics::IkResult ik_result;
  try {
    ik_result = inverse_kinematics_->solve(target.matrix(), seed);
  } catch (const std::exception & exception) {
    publishIkSuccess(false);
    setRuntimeState(
      RuntimeState::kIkFailed,
      std::string("IK threw an exception: ") + exception.what());
    return;
  }

  if (std::isfinite(ik_result.position_error) &&
    std::isfinite(ik_result.orientation_error))
  {
    publishIkErrors(ik_result.position_error, ik_result.orientation_error);
  }

  if (!ik_result.success || ik_result.joint_positions.size() != kArmDof ||
    !vectorIsFinite(ik_result.joint_positions))
  {
    publishIkSuccess(false);
    setRuntimeState(RuntimeState::kIkFailed, ik_result.message);
    RCLCPP_DEBUG_THROTTLE(
      get_logger(), *get_clock(), 2000,
      "No command: IK failed (%s)", ik_result.message.c_str());
    return;
  }

  bool command_published = false;
  bool still_active = false;
  RuntimeState final_state = RuntimeState::kWaiting;
  std::string final_detail;

  {
    std::lock_guard<std::mutex> lock(data_mutex_);
    const SteadyTime final_now = SteadyClock::now();
    const double snapshot_pose_age =
      std::chrono::duration<double>(final_now - cycle_pose_received_at).count();
    const double input_age =
      std::chrono::duration<double>(final_now - controller_input_received_at_).count();
    const double snapshot_joint_age =
      std::chrono::duration<double>(final_now - cycle_joint_received_at).count();

    if (!active_ || !anchor_valid_ || !deadman_pressed_ ||
      activation_epoch_ != cycle_epoch)
    {
      if (!activation_requested_) {
        deactivateLocked();
      }
      final_state = RuntimeState::kReady;
      final_detail = activation_requested_ ?
        "new deadman activation queued while old IK was discarded" :
        "deadman released or anchor changed during IK";
    } else if (!pose_valid_ || !controller_input_valid_ || !joint_state_valid_) {
      deactivateLocked();
      final_state = RuntimeState::kWaiting;
      final_detail = "input became invalid during IK";
    } else if (latest_controller_frame_ != anchor_controller_frame_) {
      deactivateLocked();
      final_state = RuntimeState::kWaiting;
      final_detail = "controller frame changed during IK";
    } else if (snapshot_pose_age > controller_timeout_sec_ ||
      input_age > controller_timeout_sec_ || snapshot_joint_age > joint_state_timeout_sec_)
    {
      deactivateLocked();
      final_state = RuntimeState::kTimeout;
      final_detail = "controller or joint feedback timed out during IK";
    } else {
      const std::vector<double> & step_reference =
        last_command_.size() == kArmDof ? last_command_ : latest_joint_positions_;
      std::vector<double> bounded_command(kArmDof, 0.0);

      for (std::size_t index = 0; index < kArmDof; ++index) {
        const double delta = std::clamp(
          ik_result.joint_positions[index] - step_reference[index],
          -max_joint_step_rad_,
          max_joint_step_rad_);
        bounded_command[index] = step_reference[index] + delta;
      }

      if (!vectorIsFinite(bounded_command)) {
        deactivateLocked();
        final_state = RuntimeState::kIkFailed;
        final_detail = "joint command became non-finite";
      } else {
        sensor_msgs::msg::JointState command;
        command.header.stamp = now();
        command.name.assign(arm_joint_names_.begin(), arm_joint_names_.end());
        command.position = bounded_command;

        previous_solution_ = ik_result.joint_positions;
        last_command_ = std::move(bounded_command);

        // Keep the lock through publish so a deadman-release callback cannot
        // complete before a command that was already approved here.
        command_publisher_->publish(command);
        command_published = true;
        still_active = true;
      }
    }
  }

  if (!command_published) {
    publishActive(false);
    publishIkSuccess(false);
    setRuntimeState(final_state, final_detail);
    return;
  }

  publishActive(still_active);
  publishIkSuccess(true);
  setRuntimeState(RuntimeState::kActive, "relative VR control enabled");
}

void VrTeleopNode::publishActive(bool active)
{
  std_msgs::msg::Bool message;
  message.data = active;
  active_publisher_->publish(message);
}

void VrTeleopNode::publishIkSuccess(bool success)
{
  std_msgs::msg::Bool message;
  message.data = success;
  ik_success_publisher_->publish(message);
}

void VrTeleopNode::publishIkErrors(
  double position_error,
  double orientation_error)
{
  std_msgs::msg::Float64 position_message;
  position_message.data = position_error;
  position_error_publisher_->publish(position_message);

  std_msgs::msg::Float64 orientation_message;
  orientation_message.data = orientation_error;
  orientation_error_publisher_->publish(orientation_message);
}

void VrTeleopNode::setRuntimeState(
  RuntimeState state,
  const std::string & detail)
{
  if (runtime_state_.has_value() && runtime_state_.value() == state) {
    return;
  }

  runtime_state_ = state;
  if (detail.empty()) {
    RCLCPP_INFO(get_logger(), "State: %s", runtimeStateName(state));
  } else {
    RCLCPP_INFO(
      get_logger(), "State: %s (%s)", runtimeStateName(state), detail.c_str());
  }
}

const char * VrTeleopNode::runtimeStateName(RuntimeState state)
{
  switch (state) {
    case RuntimeState::kWaiting:
      return "WAITING";
    case RuntimeState::kReady:
      return "READY";
    case RuntimeState::kActive:
      return "ACTIVE";
    case RuntimeState::kIkFailed:
      return "IK_FAILED";
    case RuntimeState::kTimeout:
      return "TIMEOUT";
  }

  return "UNKNOWN";
}

}  // namespace drok_vr_teleop

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);

  try {
    const auto node = std::make_shared<drok_vr_teleop::VrTeleopNode>();
    rclcpp::executors::MultiThreadedExecutor executor(
      rclcpp::ExecutorOptions(), 2);
    executor.add_node(node);
    executor.spin();
  } catch (const std::exception & exception) {
    RCLCPP_FATAL(
      rclcpp::get_logger("drok_vr_teleop"),
      "VR teleoperation node failed: %s",
      exception.what());
    rclcpp::shutdown();
    return 1;
  }

  rclcpp::shutdown();
  return 0;
}
