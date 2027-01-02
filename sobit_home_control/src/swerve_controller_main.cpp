#include "sobit_home_control/swerve_controller_main.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <thread>

namespace sobit_home
{

SwerveController::SwerveController(const rclcpp::NodeOptions & options)
: Node("swerve_controller", options)
{
  declare_parameter("robot_base_frame", "base_footprint");
  declare_parameter("twist_topic", "cmd_vel");
  declare_parameter("cmd_vel_timeout", 0.5);
  declare_parameter("position_controller_name", "wheel_steer_position_controller");
  declare_parameter("velocity_controller_name", "wheel_drive_velocity_controller");
  declare_parameter("cycle_fequency", 10);
  declare_parameter("steering_joints", std::vector<std::string>{
    "wheel_steer_f_l_joint", "wheel_steer_f_r_joint",
    "wheel_steer_b_l_joint", "wheel_steer_b_r_joint"});
  declare_parameter("drive_joints", std::vector<std::string>{
    "wheel_drive_f_l_joint", "wheel_drive_f_r_joint",
    "wheel_drive_b_l_joint", "wheel_drive_b_r_joint"});
  declare_parameter("mobile_base.wheel_radius",      0.075);
  declare_parameter("mobile_base.wheel_x_distance",  0.35355339);
  declare_parameter("mobile_base.wheel_y_distance",  0.35355339);
  declare_parameter("mobile_base.steer_max_vel",     10.0);
  declare_parameter("mobile_base.drive_max_vel",     10.0);
  // NOTE: the config nests this under mobile_base; the old top-level
  // "driving_status_threshold" was never populated from swerve_config.yaml,
  // so the robot silently ran with the 0.26 rad default.
  declare_parameter("mobile_base.driving_status_threshold", 0.05);
  declare_parameter("mobile_base.steer_settle_vel",         0.5);
  // Drive joint turns per steer joint turn that keep the wheel still; 0: independent steering and drive
  declare_parameter("mobile_base.steer_drive_coupling", std::vector<double>(4, 0.0));

  steering_joints_names = get_parameter("steering_joints").as_string_array();
  drive_joints_names    = get_parameter("drive_joints").as_string_array();

  if ((steering_joints_names.size() != 4) || (drive_joints_names.size() != 4)) return;

  steer_drive_coupling = get_parameter("mobile_base.steer_drive_coupling").as_double_array();
  if (steer_drive_coupling.size() != 4 ||
      !std::all_of(steer_drive_coupling.begin(), steer_drive_coupling.end(), [](double c) { return std::isfinite(c); })) {
    RCLCPP_ERROR(get_logger(), "'mobile_base.steer_drive_coupling' needs 4 finite values (f_l, f_r, b_l, b_r); aborting init.");
    return;
  }

  CYCLE_FEQUENCY           = get_parameter("cycle_fequency").as_int();
  STEER_MAX_VEL            = get_parameter("mobile_base.steer_max_vel").as_double();
  DRIVING_STATUS_THRESHOLD = get_parameter("mobile_base.driving_status_threshold").as_double();
  CMD_VEL_TIMEOUT          = get_parameter("cmd_vel_timeout").as_double();

  // Initialize the control and odometry classes
  sobit_home_control_ = std::make_unique<SobitHomeControl>(this);
  sobit_home_odometry_ = std::make_unique<SobitHomeOdometry>(this);

  // Configure the QoS profile
  rclcpp::QoS qos_profile(1);
  // qos_profile.reliability(RMW_QOS_POLICY_RELIABILITY_BEST_EFFORT);
  qos_profile.reliability(RMW_QOS_POLICY_RELIABILITY_RELIABLE);
  qos_profile.history(RMW_QOS_POLICY_HISTORY_KEEP_LAST);
  qos_profile.durability(RMW_QOS_POLICY_DURABILITY_VOLATILE);

  sub_vel_ = create_subscription<geometry_msgs::msg::Twist>(
    get_parameter("twist_topic").as_string(), qos_profile,
    [this](const geometry_msgs::msg::Twist::SharedPtr msg) {
      last_cmd_vel_time_ = get_clock()->now();
      sobit_home_control_->twist_callback(msg);
    });
  sub_joint_info_ = create_subscription<sensor_msgs::msg::JointState>(
    "joint_states", qos_profile,
    [this](const sensor_msgs::msg::JointState::SharedPtr msg) { joint_callback(msg); });

  pub_odometry_    = create_publisher<nav_msgs::msg::Odometry>("odom", qos_profile);
  pub_steer_joint_ = create_publisher<std_msgs::msg::Float64MultiArray>(
    get_parameter("position_controller_name").as_string() + "/commands", qos_profile);
  pub_wheel_joint_ = create_publisher<std_msgs::msg::Float64MultiArray>(
    get_parameter("velocity_controller_name").as_string() + "/commands", qos_profile);

  joints_pos.clear();
  RCLCPP_INFO(this->get_logger(), "Waiting for joint_states...");
  const double joint_states_timeout = declare_parameter("joint_states_timeout_sec", 30.0);
  const auto wait_deadline = std::chrono::steady_clock::now() +
    std::chrono::duration<double>(joint_states_timeout);
  while (joints_pos.empty()) {
    rclcpp::spin_some(get_node_base_interface());
    if (std::chrono::steady_clock::now() > wait_deadline) {
      RCLCPP_ERROR(this->get_logger(), "Timed out waiting for 'joint_states' topic; aborting init.");
      return;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
  }

  for (size_t i=0; i < drive_joints_names.size(); i++) {
    // operator[] would insert 0.0 for a missing joint and corrupt initial
    // odometry; a missing joint here is a fatal configuration error.
    auto steer_it = joints_pos.find(steering_joints_names[i]);
    auto drive_it = joints_pos.find(drive_joints_names[i]);
    if (steer_it == joints_pos.end() || drive_it == joints_pos.end()) {
      RCLCPP_ERROR(this->get_logger(), "Joint '%s' not found in joint_states; aborting init.",
        (steer_it == joints_pos.end()) ? steering_joints_names[i].c_str() : drive_joints_names[i].c_str());
      return;
    }
    sobit_home_control_->current_steer_pos[i] = sobit_home_odometry_->current_steer_pos[i] = sobit_home_control_->goal_steer_pos[i] = steer_it->second;
    sobit_home_odometry_->prev_steer_pos[i] = steer_it->second;
    sobit_home_control_->goal_drive_vel[i] = 0.0;
    sobit_home_odometry_->prev_drive_pos[i] = sobit_home_odometry_->current_drive_pos[i] = drive_it->second;
  }

  prev_cycle_time_ = get_clock()->now();
  last_cmd_vel_time_ = get_clock()->now();

  control_timer_ = create_wall_timer(
    std::chrono::milliseconds(static_cast<int>(1000.0 / CYCLE_FEQUENCY)),
    [this]() { control_callback(); });

  sobit_home_odometry_->odom_.header.stamp    = get_clock()->now();
  sobit_home_odometry_->odom_.header.frame_id = "odom";
  sobit_home_odometry_->odom_.child_frame_id  = get_parameter("robot_base_frame").as_string();

  RCLCPP_INFO(this->get_logger(), "SOBIT HOME Wheel Main initialized.");
}

SwerveController::~SwerveController()
{
  RCLCPP_INFO(this->get_logger(), "SOBIT HOME Wheel Main destroyed.");
}

void SwerveController::joint_callback(const sensor_msgs::msg::JointState::SharedPtr joint_info)
{
  // position may be shorter than name (or empty) per sensor_msgs/JointState
  if (joint_info->position.size() < joint_info->name.size()) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
      "JointState has %zu names but %zu positions; ignoring the remainder",
      joint_info->name.size(), joint_info->position.size());
  }
  for (size_t i = 0; i < joint_info->name.size(); ++i) {
    if (i < joint_info->position.size())
      joints_pos[joint_info->name[i]] = joint_info->position[i];
  }
}


// Control wheel
void SwerveController::control_callback()
{
  // Wait until joint_states topic is populated (needed for steering and odometry calculations)
  if (joints_pos.empty()) return;

  // Measured cycle time — the wall timer and the joint_states publisher are
  // unsynchronized, so the nominal period is up to one joint_states period off.
  rclcpp::Time now = get_clock()->now();
  double dt = (now - prev_cycle_time_).seconds();
  prev_cycle_time_ = now;
  if (dt <= 1e-6 || dt > 1.0) dt = 1.0 / CYCLE_FEQUENCY;

  // Update current steer positions
  for (size_t i=0; i < steering_joints_names.size(); i++) {
    // operator[] would silently insert 0.0 for a missing joint and corrupt
    // odometry; skip this cycle's update instead of feeding a fake value in.
    auto steer_it = joints_pos.find(steering_joints_names[i]);
    auto drive_it = joints_pos.find(drive_joints_names[i]);
    if (steer_it == joints_pos.end() || drive_it == joints_pos.end()) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000,
        "Joint '%s' not found in joint_states; skipping this cycle's update.",
        (steer_it == joints_pos.end()) ? steering_joints_names[i].c_str() : drive_joints_names[i].c_str());
      continue;
    }
    sobit_home_control_->current_steer_pos[i] = sobit_home_odometry_->current_steer_pos[i] = steer_it->second;
    sobit_home_odometry_->current_drive_pos[i] = drive_it->second;
  }

  // Watchdog: force STOP if cmd_vel goes stale so a dead publisher can't leave the
  // base driving forever (the ESCs latch the last command; nothing downstream times it out).
  if (CMD_VEL_TIMEOUT > 0.0 &&
      sobit_home_control_->motion_mode != SobitHomeControl::MODE::STOP_MOTION_MODE) {
    double cmd_age = (now - last_cmd_vel_time_).seconds();
    if (cmd_age > CMD_VEL_TIMEOUT) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
        "cmd_vel watchdog: no Twist for %.2fs (timeout %.2fs); forcing STOP.",
        cmd_age, CMD_VEL_TIMEOUT);
      sobit_home_control_->twist_callback(std::make_shared<geometry_msgs::msg::Twist>());
    }
  }

  // Determine steering state:
  //   1 = steers at goal → publish goal drive velocities
  //   0 = steers adjusting within threshold → publish 0 (drives stop)
  //  -1 = steers far from goal → publish 0 (drives stop)
  //
  // Previously, state==0 did NOT publish, leaving the velocity controller at
  // its last setpoint while the steer was at an intermediate angle.  This
  // caused odometry to integrate a wrong heading and produced localization
  // drift during every mode transition (swivel/rotation).  Now we always
  // publish an explicit command so the controller is never in open-loop.
  //
  // NOTE: the gate is deliberately position-error-only and moderate. Teleop
  // nudges the steering goals continuously, so a strict gate (tight error +
  // steer-speed condition) chops drive power several times per second — jerky
  // base. Odometry accuracy during transitions does NOT depend on this gate:
  // update_odom() excludes still-steering wheels per wheel (steer_settle_vel).
  int steering_state = 1;
  // Tracked over all four joints (unlike steering_state, which stops early) only for
  // the gate warning below; never feeds back into steering_state or a published value.
  double worst_err = 0.0;
  size_t worst_idx = 0;
  wheel_joint_pos.data.clear();
  for (size_t i=0; i < steering_joints_names.size(); i++) {
    wheel_joint_pos.data.push_back(sobit_home_control_->goal_steer_pos[i]);
    double err = fabs(sobit_home_control_->goal_steer_pos[i] - sobit_home_control_->current_steer_pos[i]);
    if (err > worst_err) {
      worst_err = err;
      worst_idx = i;
    }
    if (steering_state != -1) {
      if (err > (DRIVING_STATUS_THRESHOLD + STEER_MAX_VEL / CYCLE_FEQUENCY))
        steering_state = -1;
      else if (err > DRIVING_STATUS_THRESHOLD)
        steering_state = 0;
    }
  }

  pub_steer_joint_->publish(wheel_joint_pos);

  // Always publish drive command — never leave the velocity controller without
  // an authoritative setpoint.  Drives run only when steer is settled (state 1).
  wheel_joint_vel.data.clear();
  for (size_t i=0; i < drive_joints_names.size(); i++) {
    // Coupled modules: the drive motor follows the steering, also while the gate holds the wheel still
    double steer_rate = wrap_pi(sobit_home_odometry_->current_steer_pos[i] - sobit_home_odometry_->prev_steer_pos[i]) / dt;
    wheel_joint_vel.data.push_back(
      ((steering_state == 1) ? sobit_home_control_->goal_drive_vel[i] : 0.0) + steer_drive_coupling[i] * steer_rate);
  }
  pub_wheel_joint_->publish(wheel_joint_vel);

  // Drive command above is silently zeroed whenever the gate blocks; warn (throttled)
  // when that's actually discarding a real non-zero drive request.
  if (steering_state != 1) {
    bool any_drive_requested = false;
    for (size_t i=0; i < drive_joints_names.size(); i++) {
      if (fabs(sobit_home_control_->goal_drive_vel[i]) > 1e-6) {
        any_drive_requested = true;
        break;
      }
    }
    if (any_drive_requested) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
        "Steering gate blocking drive command (steering_state=%d): worst steer error is "
        "'%s' at %.4f rad (threshold %.4f rad)",
        steering_state, steering_joints_names[worst_idx].c_str(), worst_err,
        DRIVING_STATUS_THRESHOLD);
    }
  }

  // Integrate only when steering has settled (mid-transition angles corrupt the
  // odom solve). Otherwise hold pose + zero twist (drives are 0, base isn't moving).
  // Always publish odom + TF so Nav2 never sees a transform gap.
  if (steering_state == 1) {
    sobit_home_odometry_->update_odom(dt);
  } else {
    sobit_home_odometry_->odom_.twist.twist = geometry_msgs::msg::Twist();
    sobit_home_odometry_->odom_.header.stamp = get_clock()->now();
  }
  sobit_home_odometry_->pose_broadcaster();
  pub_odometry_->publish(sobit_home_odometry_->odom_);

  // Sync every cycle so coast during settling isn't integrated as a jump on resume.
  for (int i=0; i<4; i++) {
    sobit_home_odometry_->prev_drive_pos[i] = sobit_home_odometry_->current_drive_pos[i];
    sobit_home_odometry_->prev_steer_pos[i] = sobit_home_odometry_->current_steer_pos[i];
  }
}

} // namespace sobit_home