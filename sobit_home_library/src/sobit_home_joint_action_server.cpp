#include "sobit_home_library/sobit_home_joint_action_server.hpp"

#include <sstream>

namespace sobit_home
{
JointActionServer::JointActionServer(const rclcpp::NodeOptions & options)
: Node("joint_action_server", options),
  poses_(),
  curt_joint_state_(),
  curt_joint_effort_(),
  curt_joint_velocity_(), 
  hand_left_target_joint_rad_(),    
  hand_right_target_joint_rad_(),  
  kinematics_(std::make_unique<Kinematics>()),
  tf_buffer_(std::make_shared<tf2_ros::Buffer>(get_clock())),
  tf_listener_(std::make_shared<tf2_ros::TransformListener>(*tf_buffer_)),
  urdf_loaded_(false)
{
  rclcpp::QoS qos_profile(1);

  action_server_move_joints_ = rclcpp_action::create_server<MoveJoint>(
      this, "move_joint",
    [this](const rclcpp_action::GoalUUID &, std::shared_ptr<const MoveJoint::Goal>) {
      return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
      },
    [this](const std::shared_ptr<GoalHandleMoveJoints>) {
      return rclcpp_action::CancelResponse::ACCEPT;
      },
    [this](const std::shared_ptr<GoalHandleMoveJoints> goal_handle) {
      RCLCPP_INFO(get_logger(), "Accepted move_joints goal request");
      std::thread{[this, goal_handle]() {exe_move_joints(goal_handle);}}.detach();
      });

  action_server_move_to_pose_ = rclcpp_action::create_server<MoveToPose>(
      this, "move_to_pose",
    [this](const rclcpp_action::GoalUUID &, std::shared_ptr<const MoveToPose::Goal>) {
      return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
      },
    [this](const std::shared_ptr<GoalHandleMoveToPose>) {
      return rclcpp_action::CancelResponse::ACCEPT;
      },
    [this](const std::shared_ptr<GoalHandleMoveToPose> goal_handle) {
      RCLCPP_INFO(get_logger(), "Accepted move_to_pose goal request");
      std::thread{[this, goal_handle]() {exe_move_to_pose(goal_handle);}}.detach();
      });

  action_server_move_right_hand_to_pose_ = rclcpp_action::create_server<MoveToPose>(
      this, "move_right_hand_to_pose",
    [this](const rclcpp_action::GoalUUID &, std::shared_ptr<const MoveToPose::Goal>) {
      return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
      },
    [this](const std::shared_ptr<GoalHandleMoveToPose>) {
      return rclcpp_action::CancelResponse::ACCEPT;
      },
    [this](const std::shared_ptr<GoalHandleMoveToPose> goal_handle) {
      RCLCPP_INFO(get_logger(), "Accepted move_right_hand_to_pose goal request");
      std::thread{[this, goal_handle]() {exe_move_right_hand_to_pose(goal_handle);}}.detach();
      });

  action_server_move_left_hand_to_pose_ = rclcpp_action::create_server<MoveToPose>(
      this, "move_left_hand_to_pose",
    [this](const rclcpp_action::GoalUUID &, std::shared_ptr<const MoveToPose::Goal>) {
      return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
      },
    [this](const std::shared_ptr<GoalHandleMoveToPose>) {
      return rclcpp_action::CancelResponse::ACCEPT;
      },
    [this](const std::shared_ptr<GoalHandleMoveToPose> goal_handle) {
      RCLCPP_INFO(get_logger(), "Accepted move_left_hand_to_pose goal request");
      std::thread{[this, goal_handle]() {exe_move_left_hand_to_pose(goal_handle);}}.detach();
      });

  service_get_hand_to_coord_left_ = create_service<GetHandToTargetCoord>(
      "get_hand_to_coord/left",
    [this](
      const std::shared_ptr<GetHandToTargetCoord::Request> req,
      std::shared_ptr<GetHandToTargetCoord::Response> res) {
      get_pos_to_coord(req, res, false);
      });

  service_get_hand_to_tf_left_ = create_service<GetHandToTargetTF>(
      "get_hand_to_tf/left",
    [this](
      const std::shared_ptr<GetHandToTargetTF::Request> req,
      std::shared_ptr<GetHandToTargetTF::Response> res) {
      get_pos_to_tf(req, res, false);
      });

  service_get_hand_to_coord_right_ = create_service<GetHandToTargetCoord>(
      "get_hand_to_coord/right",
    [this](
      const std::shared_ptr<GetHandToTargetCoord::Request> req,
      std::shared_ptr<GetHandToTargetCoord::Response> res) {
      get_pos_to_coord(req, res, true);
      });

  service_get_hand_to_tf_right_ = create_service<GetHandToTargetTF>(
      "get_hand_to_tf/right",
    [this](
      const std::shared_ptr<GetHandToTargetTF::Request> req,
      std::shared_ptr<GetHandToTargetTF::Response> res) {
      get_pos_to_tf(req, res, true);
      });

  service_get_head_to_coord_ = create_service<GetHandToTargetCoord>(
      "get_head_to_coord",
    [this](
      const std::shared_ptr<GetHandToTargetCoord::Request> req,
      std::shared_ptr<GetHandToTargetCoord::Response> res) {
      get_head_to_coord(req, res);
      });

  service_get_head_to_tf_ = create_service<GetHandToTargetTF>(
      "get_head_to_tf",
    [this](
      const std::shared_ptr<GetHandToTargetTF::Request> req,
      std::shared_ptr<GetHandToTargetTF::Response> res) {
      get_head_to_tf(req, res);
      });

  service_server_get_finger_angle_ = create_service<GetFingerAngle>(
      "get_finger_angle",
    [this](
      const std::shared_ptr<GetFingerAngle::Request> req,
      std::shared_ptr<GetFingerAngle::Response> res) {
      serve_get_finger_angle(req, res);
      });

  sub_joint_state_ = create_subscription<sensor_msgs::msg::JointState>(
      "joint_states", qos_profile,
    [this](const sensor_msgs::msg::JointState::SharedPtr msg) {
      joint_state_callback(msg);
      });

  pub_left_arm_joint_control_ = create_publisher<trajectory_msgs::msg::JointTrajectory>(
      "arm_left_position_controller/joint_trajectory", qos_profile);
  pub_right_arm_joint_control_ = create_publisher<trajectory_msgs::msg::JointTrajectory>(
      "arm_right_position_controller/joint_trajectory", qos_profile);
  pub_body_joint_control_ = create_publisher<trajectory_msgs::msg::JointTrajectory>(
      "body_position_controller/joint_trajectory", qos_profile);
  pub_head_joint_control_ = create_publisher<trajectory_msgs::msg::JointTrajectory>(
      "head_position_controller/joint_trajectory", qos_profile);
  declare_parameter("robot_description", "");
  load_joint_limits();
  if (!urdf_loaded_) {
    urdf_timer_ = create_wall_timer(
      std::chrono::milliseconds(500),
      [this]() {load_joint_limits();});
  }

  // Robot descriptor (path or id) and the xacro args the URDF was built with, e.g. hand_left_type=yubi.
  declare_parameter("descriptor", "sobit_home");
  declare_parameter("descriptor_args", std::vector<std::string>());
  load_hands();
  for (Hand * hand : {&hand_left_, &hand_right_}) {
    if (hand->type.empty()) {continue;}
    hand->pub = create_publisher<trajectory_msgs::msg::JointTrajectory>(hand->pub_topic, qos_profile);
    // Added new publisher: t.tsukada
    hand->pub_grasp_state = create_publisher<std_msgs::msg::Bool>(
      hand->group + "/grasp_state", qos_profile);
  }

  // Added timer for  grasp state monitor: t.tsukada
  grasp_monitor_timer_ = create_wall_timer(
    std::chrono::milliseconds(100),
    [this]() {
      check_grasp(hand_right_);
      check_grasp(hand_left_);});

  declare_parameter("poses", std::vector<std::string>());
  declare_parameter("right_hand_poses", std::vector<std::string>());
  declare_parameter("left_hand_poses", std::vector<std::string>());
  declare_parameter("enable_tf_prefix", false);

  load_poses_from_params();

  service_reload_poses_ = create_service<Trigger>(
      "reload_poses",
    [this](
      const std::shared_ptr<Trigger::Request> req,
      std::shared_ptr<Trigger::Response> res) {
      serve_reload_poses(req, res);
      });

  RCLCPP_INFO(get_logger(), "JointActionServer has been initialized.");
}

JointActionServer::~JointActionServer() {}

void JointActionServer::load_hands()
{
  hand_left_.side = "left";
  hand_left_.group = "hand_left";
  hand_right_.side = "right";
  hand_right_.group = "hand_right";

  sobits_robot_descriptor::Args args;
  const auto descriptor_args = get_parameter("descriptor_args").as_string_array();
  for (const auto & kv : descriptor_args) {
    const auto eq = kv.find('=');
    if (eq == std::string::npos) {
      RCLCPP_WARN(get_logger(), "descriptor_args entry '%s' is not key=value; ignored", kv.c_str());
      continue;
    }
    args[kv.substr(0, eq)] = kv.substr(eq + 1);
  }
  const std::string id = get_parameter("descriptor").as_string();
  sobits_robot_descriptor::RobotDescriptor desc;
  try {
    desc = sobits_robot_descriptor::load(id, "", args);
  } catch (const std::exception & e) {
    RCLCPP_ERROR(get_logger(), "Robot descriptor '%s' failed to load, hand actions disabled: %s",
      id.c_str(), e.what());
    return;
  }

  for (Hand * hand : {&hand_left_, &hand_right_}) {
    const auto it = std::find_if(desc.groups.begin(), desc.groups.end(),
        [&](const auto & g) {return g.name == hand->group;});
    if (it == desc.groups.end()) {
      RCLCPP_INFO(get_logger(), "No hand on the %s arm (%s)", hand->side.c_str(), desc.path.c_str());
      continue;
    }
    const auto type_it = desc.args.find("hand_" + hand->side + "_type");
    hand->type = type_it != desc.args.end() ? type_it->second : it->name;
    hand->joints = it->joints;
    hand->pub_topic = it->command_topic;
    for (const auto & [state, positions] : it->states) {
      HandPose pose{state, {}};
      for (const auto & joint : hand->joints) {
        const auto p = positions.find(joint);
        pose.values.push_back(p != positions.end() ? p->second : "");
      }
      hand->descriptor_poses.push_back(pose);
    }
    // EN02-OP joints hand_<side>_finger_<f>_<joint> share finger <f>; any other joint is a finger of its own.
    std::map<std::string, std::vector<std::string>> fingers;
    for (const auto & joint : hand->joints) {
      std::string key = joint;
      if (const auto pos = joint.find("_finger_"); pos != std::string::npos) {
        if (const auto u = joint.find('_', pos + 8); u != std::string::npos) {key = joint.substr(0, u);}
      }
      fingers[key].push_back(joint);
    }
    for (auto & [key, joints] : fingers) {hand->fingers.push_back(joints);}
    std::string names;
    for (const auto & j : hand->joints) {names += " " + j;}
    RCLCPP_INFO(get_logger(), "%s hand: %s, joints:%s, %zu descriptor states", hand->side.c_str(),
      hand->type.c_str(), names.c_str(), hand->descriptor_poses.size());
  }
}

std::vector<HandPose> JointActionServer::load_hand_poses(const Hand & hand)
{
  std::vector<HandPose> out = hand.descriptor_poses;
  if (hand.type.empty()) {
    return out;
  }
  const std::string list_param = hand.side + "_hand_poses";
  const auto & overrides = get_node_parameters_interface()->get_parameter_overrides();
  const auto names = get_parameter(list_param).as_string_array();
  for (const auto & name : names) {
    // Pose list keys are the joint names without "_joint", e.g. hand_left_finger_l_mcp.
    HandPose pose{name, {}};
    std::string missing;
    for (const auto & joint : hand.joints) {
      const std::string key = name + "." +
        (joint.size() > 6 && joint.compare(joint.size() - 6, 6, "_joint") == 0 ?
        joint.substr(0, joint.size() - 6) : joint);
      if (!has_parameter(key)) {
        // Unset when absent (like a whole-body pose key), so `ros2 param set` + reload_poses can add it.
        const auto ov = overrides.find(key);
        rcl_interfaces::msg::ParameterDescriptor any_type;
        any_type.dynamic_typing = true;
        declare_parameter(key, ov != overrides.end() ? ov->second : rclcpp::ParameterValue(), any_type);
      }
      const auto value = get_parameter(key);
      switch (value.get_type()) {
        case rclcpp::ParameterType::PARAMETER_DOUBLE: {
            std::ostringstream text;
            text.precision(17);
            text << value.as_double();
            pose.values.push_back(text.str());
            break;
          }
        case rclcpp::ParameterType::PARAMETER_INTEGER:
          pose.values.push_back(std::to_string(value.as_int()));
          break;
        case rclcpp::ParameterType::PARAMETER_STRING:
          pose.values.push_back(value.as_string());
          break;
        case rclcpp::ParameterType::PARAMETER_NOT_SET:
          missing += " " + key;
          break;
        default:
          missing += " " + key + "(bad type)";
      }
    }
    if (!missing.empty()) {
      RCLCPP_ERROR(get_logger(), "%s pose '%s' does not fit the %s hand, missing:%s; skipping",
        hand.group.c_str(), name.c_str(), hand.type.c_str(), missing.c_str());
      continue;
    }
    auto same = std::find_if(out.begin(), out.end(),
        [&](const HandPose & p) {return p.pose_name == name;});
    if (same != out.end()) {
      *same = pose;
    } else {
      out.push_back(pose);
    }
  }
  return out;
}

void JointActionServer::load_poses_from_params()
{
  auto try_declare = [this](const std::string & name, double default_val) {
      try {
        declare_parameter(name, default_val);
      } catch (const rclcpp::exceptions::ParameterAlreadyDeclaredException &) {
      }
    };

  const auto pose_names = get_parameter("poses").as_string_array();
  std::vector<PoseParams> new_poses;

  for (const auto & pose_name : pose_names) {
    try {
      for (const auto & key : {
          "arm_right_shoulder_tilt", "arm_right_upper_roll", "arm_right_upper_flex",
          "arm_right_elbow", "arm_right_lower_flex", "arm_right_wrist_tilt", "arm_right_wrist_roll",
          "arm_left_shoulder_tilt", "arm_left_upper_roll", "arm_left_upper_flex",
          "arm_left_elbow", "arm_left_lower_flex", "arm_left_wrist_tilt", "arm_left_wrist_roll",
          "body_lift", "head_pan", "head_tilt"})
      {
        try_declare(pose_name + "." + key, 0.0);
      }

      auto get = [&](const std::string & key) {
          return get_parameter(pose_name + "." + key).as_double();
        };

      PoseParams p;
      p.pose_name = pose_name;
      p.arm_right_shoulder_tilt = get("arm_right_shoulder_tilt");
      p.arm_right_upper_roll = get("arm_right_upper_roll");
      p.arm_right_upper_flex = get("arm_right_upper_flex");
      p.arm_right_elbow = get("arm_right_elbow");
      p.arm_right_lower_flex = get("arm_right_lower_flex");
      p.arm_right_wrist_tilt = get("arm_right_wrist_tilt");
      p.arm_right_wrist_roll = get("arm_right_wrist_roll");
      p.arm_left_shoulder_tilt = get("arm_left_shoulder_tilt");
      p.arm_left_upper_roll = get("arm_left_upper_roll");
      p.arm_left_upper_flex = get("arm_left_upper_flex");
      p.arm_left_elbow = get("arm_left_elbow");
      p.arm_left_lower_flex = get("arm_left_lower_flex");
      p.arm_left_wrist_tilt = get("arm_left_wrist_tilt");
      p.arm_left_wrist_roll = get("arm_left_wrist_roll");
      p.body_lift = get("body_lift");
      p.head_pan = get("head_pan");
      p.head_tilt = get("head_tilt");
      new_poses.push_back(p);
    } catch (const rclcpp::exceptions::InvalidParameterTypeException & e) {
      // One bad field must not lose every other correctly-specified pose.
      RCLCPP_ERROR(get_logger(), "Pose '%s' has a bad parameter type: %s; skipping",
        pose_name.c_str(), e.what());
      continue;
    } catch (const std::exception & e) {
      RCLCPP_ERROR(get_logger(), "Pose '%s' failed to load: %s; skipping",
        pose_name.c_str(), e.what());
      continue;
    }
  }

  auto new_right = load_hand_poses(hand_right_);
  auto new_left = load_hand_poses(hand_left_);

  std::lock_guard<std::mutex> lock(poses_mutex_);
  poses_ = std::move(new_poses);
  hand_right_.poses = std::move(new_right);
  hand_left_.poses = std::move(new_left);
}

void JointActionServer::serve_reload_poses(
  const std::shared_ptr<Trigger::Request>/*req*/,
  std::shared_ptr<Trigger::Response> res)
{
  try {
    load_poses_from_params();
    std::string names;
    {
      std::lock_guard<std::mutex> lock(poses_mutex_);
      for (const auto & p : poses_) {
        names += " " + p.pose_name;
      }
      res->message = "Reloaded " + std::to_string(poses_.size()) + " poses, " +
        std::to_string(hand_right_.poses.size()) + " right-hand poses, " +
        std::to_string(hand_left_.poses.size()) + " left-hand poses. Whole-body poses:" + names;
    }
    res->success = true;
    RCLCPP_INFO(get_logger(), "%s", res->message.c_str());
  } catch (const std::exception & e) {
    res->success = false;
    res->message = std::string("reload_poses failed: ") + e.what();
    RCLCPP_ERROR(get_logger(), "%s", res->message.c_str());
  }
}

void JointActionServer::exe_move_joints(const std::shared_ptr<GoalHandleMoveJoints> goal_handle)
{
  const auto goal = goal_handle->get_goal();
  auto result = std::make_shared<MoveJoint::Result>();

  if (goal->target_joint_names.size() != goal->target_joint_rad.size()) {
    RCLCPP_ERROR(get_logger(), "Joint names and rad size mismatch.");
    result->success = false;
    goal_handle->abort(result);
    return;
  }

  auto publish_group = [&](auto & pub, const std::string & grp) {
      auto traj = set_joints(goal->target_joint_names, goal->target_joint_rad, goal->time_allowance,
        grp);
      if (!traj.joint_names.empty()) {
        try {
          pub->publish(traj);
        } catch (const std::exception & e) {
          RCLCPP_ERROR(get_logger(), "Publish failed in %s: %s", grp.c_str(), e.what());
        }
      }
    };

  publish_group(pub_left_arm_joint_control_, "arm_left");
  publish_group(pub_right_arm_joint_control_, "arm_right");
  for (Hand * hand : {&hand_left_, &hand_right_}) {
    if (hand->pub) {publish_group(hand->pub, hand->group);}
  }
  publish_group(pub_body_joint_control_, "body");
  publish_group(pub_head_joint_control_, "head");

  auto start_time = now();
  while (now() - start_time < goal->time_allowance) {
    if (goal_handle->is_canceling()) {
      result->success = false;
      goal_handle->canceled(result);
      return;
    }

    auto feedback = std::make_shared<MoveJoint::Feedback>();
    feedback->current_joint_names = goal->target_joint_names;
    {
      std::lock_guard<std::mutex> lock(joint_state_mutex_);
      for (const auto & name : goal->target_joint_names) {
        auto it = curt_joint_state_.find(name);
        feedback->current_joint_rad.push_back(it != curt_joint_state_.end() ? it->second : 0.0);
      }
    }
    goal_handle->publish_feedback(feedback);
    rclcpp::sleep_for(std::chrono::milliseconds(100));
  }

  result->success = true;
  goal_handle->succeed(result);
}

bool JointActionServer::lookup_pose(
  const std::vector<PoseParams> & list, const std::string & name, PoseParams & out) const
{
  std::lock_guard<std::mutex> lock(poses_mutex_);
  auto it = std::find_if(list.begin(), list.end(), [&](const PoseParams & p) {
        return p.pose_name == name;
    });
  if (it == list.end()) {
    return false;
  }
  out = *it;
  return true;
}

bool JointActionServer::wait_until_done(
  const std::shared_ptr<GoalHandleMoveToPose> & goal_handle,
  const builtin_interfaces::msg::Duration & time_allowance,
  const std::shared_ptr<MoveToPose::Result> & result)
{
  auto start_time = now();
  while (now() - start_time < time_allowance) {
    if (goal_handle->is_canceling()) {
      result->success = false;
      goal_handle->canceled(result);
      return false;
    }
    rclcpp::sleep_for(std::chrono::milliseconds(100));
  }
  return true;
}

void JointActionServer::exe_move_to_pose(const std::shared_ptr<GoalHandleMoveToPose> goal_handle)
{
  const auto goal = goal_handle->get_goal();
  auto result = std::make_shared<MoveToPose::Result>();

  PoseParams pose;
  if (!lookup_pose(poses_, goal->pose_name, pose)) {
    RCLCPP_WARN(get_logger(), "Pose '%s' not found.", goal->pose_name.c_str());
    result->success = false;
    goal_handle->abort(result);
    return;
  }

  std::vector<std::string> names;
  std::vector<double> rads;
  auto add = [&](const std::vector<std::string> & n, const std::vector<double> & r) {
      names.insert(names.end(), n.begin(), n.end());
      rads.insert(rads.end(), r.begin(), r.end());
    };

  add(JointNamesArmRight,
    {pose.arm_right_shoulder_tilt, pose.arm_right_upper_roll, pose.arm_right_upper_flex,
      pose.arm_right_elbow, pose.arm_right_lower_flex, pose.arm_right_wrist_tilt,
      pose.arm_right_wrist_roll});
  add(JointNamesArmLeft,
    {pose.arm_left_shoulder_tilt, pose.arm_left_upper_roll, pose.arm_left_upper_flex,
      pose.arm_left_elbow, pose.arm_left_lower_flex, pose.arm_left_wrist_tilt,
      pose.arm_left_wrist_roll});
  add(JointNamesBody, {pose.body_lift});
  add(JointNamesHead, {pose.head_pan, pose.head_tilt});

  auto publish_group = [&](auto & pub, const std::string & grp) {
      auto traj = set_joints(names, rads, goal->time_allowance, grp);
      if (!traj.joint_names.empty()) {
        pub->publish(traj);
      }
    };

  publish_group(pub_left_arm_joint_control_, "arm_left");
  publish_group(pub_right_arm_joint_control_, "arm_right");
  publish_group(pub_body_joint_control_, "body");
  publish_group(pub_head_joint_control_, "head");

  if (!wait_until_done(goal_handle, goal->time_allowance, result)) {
    return;
  }
  result->success = true;
  goal_handle->succeed(result);
}

bool JointActionServer::lookup_hand_pose(
  const Hand & hand, const std::string & name, HandPose & out) const
{
  std::lock_guard<std::mutex> lock(poses_mutex_);
  auto it = std::find_if(hand.poses.begin(), hand.poses.end(), [&](const HandPose & p) {
        return p.pose_name == name;
    });
  if (it == hand.poses.end()) {
    return false;
  }
  out = *it;
  return true;
}

bool JointActionServer::resolve_hand_pose(
  const Hand & hand, const HandPose & pose, std::vector<double> & rads, std::string & error) const
{
  rads.clear();
  for (size_t i = 0; i < hand.joints.size(); ++i) {
    const std::string & v = i < pose.values.size() ? pose.values[i] : std::string();
    if (v == "upper" || v == "lower") {
      std::lock_guard<std::mutex> lock(joint_limits_mutex_);
      const auto lim = joint_limits_.find(hand.joints[i]);
      if (lim == joint_limits_.end() || !lim->second.has) {
        error = "no URDF limit for " + hand.joints[i] + " (robot_description not loaded?)";
        return false;
      }
      rads.push_back(v == "upper" ? lim->second.upper : lim->second.lower);
      continue;
    }
    try {
      size_t used = 0;
      rads.push_back(std::stod(v, &used));
      if (used != v.size()) {throw std::invalid_argument(v);}
    } catch (const std::exception &) {
      error = "pose '" + pose.pose_name + "': bad value '" + v + "' for " + hand.joints[i];
      return false;
    }
  }
  return true;
}

void JointActionServer::exe_move_hand_to_pose(
  const std::shared_ptr<GoalHandleMoveToPose> goal_handle, Hand & hand)
{
  const auto goal = goal_handle->get_goal();
  auto result = std::make_shared<MoveToPose::Result>();

  HandPose pose;
  std::vector<double> target_joint_rad;
  std::string error;
  if (hand.type.empty()) {
    error = "no hand on the " + hand.side + " arm (hand_" + hand.side + "_type none)";
  } else if (!lookup_hand_pose(hand, goal->pose_name, pose)) {
    error = hand.group + " pose '" + goal->pose_name + "' not found for the " + hand.type + " hand";
  } else {
    resolve_hand_pose(hand, pose, target_joint_rad, error);
  }
  if (!error.empty()) {
    RCLCPP_WARN(get_logger(), "%s", error.c_str());
    result->success = false;
    goal_handle->abort(result);
    return;
  }

  auto traj = set_joints(hand.joints, target_joint_rad, goal->time_allowance, hand.group);
  if (!traj.joint_names.empty()) {
    // keep final goal position for compare with current position: t.tsukada
    update_commanded_joint_position(traj.joint_names, traj.points[0].positions, hand.side == "right");
    hand.pub->publish(traj);
  }

  if (!wait_until_done(goal_handle, goal->time_allowance, result)) {
    return;
  }
  result->success = true;
  goal_handle->succeed(result);
}

void JointActionServer::exe_move_right_hand_to_pose(
  const std::shared_ptr<GoalHandleMoveToPose> goal_handle)
{
  exe_move_hand_to_pose(goal_handle, hand_right_);
}

void JointActionServer::exe_move_left_hand_to_pose(
  const std::shared_ptr<GoalHandleMoveToPose> goal_handle)
{
  exe_move_hand_to_pose(goal_handle, hand_left_);
}

void JointActionServer::get_pos_to_coord(
  const std::shared_ptr<GetHandToTargetCoord::Request> request,
  std::shared_ptr<GetHandToTargetCoord::Response> response,
  bool is_right)
{
  const std::string base_frame = get_tf_frame("base_footprint");
  const std::string lift_frame = get_tf_frame("body_lift_link");

  geometry_msgs::msg::TransformStamped goal_in_base;
  geometry_msgs::msg::TransformStamped goal_in_lift;
  try {
    goal_in_base = tf_buffer_->transform(request->target_coord, base_frame,
        tf2::durationFromSec(1.0));
    goal_in_lift = tf_buffer_->transform(request->target_coord, lift_frame,
        tf2::durationFromSec(1.0));
  } catch (const std::exception & ex) {
    RCLCPP_ERROR(get_logger(), "TF transform failed: %s", ex.what());
    response->success = false;
    response->message = "TF error: " + std::string(ex.what());
    return;
  }

    // Height gate: base_footprint is on the floor, so goal_in_base.z is the
    // target height. Outside the graspable band -> unreachable by any move.
  const double target_height = goal_in_base.transform.translation.z;
  if (target_height > MAX_GRASP_HEIGHT || target_height < MIN_GRASP_HEIGHT) {
    response->success = false;
    response->message = "Target out of range: height " +
      std::to_string(target_height) + " m is outside graspable band [" +
      std::to_string(MIN_GRASP_HEIGHT) + ", " + std::to_string(MAX_GRASP_HEIGHT) + "] m.";
    return;
  }

  auto rads = kinematics_->inverse_kinematics(goal_in_lift, is_right);

    // move_pose = base/lift reposition (zero if reachable in place). When not
    // reachable in place, post_move_rads holds the arm config after the move.
  std::vector<double> post_move_rads;
  response->move_pose =
    kinematics_->forward_kinematics(rads, goal_in_base, goal_in_lift, is_right, &post_move_rads);

    // success == IK solvable: in place (rads) or after move (post_move_rads);
    // false only when no arm config reaches it even after the optimal move.
  const bool in_place = !rads.empty();
  const std::vector<double> & joints = in_place ? rads : post_move_rads;

  if (joints.empty()) {
    response->success = false;
    response->message = "Target unreachable: no arm solution within workspace.";
    return;
  }

  response->target_joint_names = is_right ? JointNamesArmRight : JointNamesArmLeft;
  response->target_joint_rad = joints;
  response->success = true;

  if (in_place) {
    response->message = "Success: target reachable in place.";
  } else {
    const double dx = response->move_pose.position.x;
    const double dz = response->move_pose.position.z;
    std::string msg = "Success: reachable after move:";
    if (std::abs(dz) > 0.001) {
      msg += " adjust lift " + std::to_string(std::abs(dz)) + " m " +
        (dz > 0 ? "up" : "down") + ";";
    }
    if (std::abs(dx) > 0.001) {
      msg += " drive base " + std::to_string(std::abs(dx)) + " m " +
        (dx > 0 ? "forward" : "backward") + ";";
    }
    response->message = msg;
  }
}

void JointActionServer::get_pos_to_tf(
  const std::shared_ptr<GetHandToTargetTF::Request> request,
  std::shared_ptr<GetHandToTargetTF::Response> response,
  bool is_right)
{
  const std::string base_frame = get_tf_frame("base_footprint");
  const std::string lift_frame = get_tf_frame("body_lift_link");

  geometry_msgs::msg::TransformStamped goal_in_base;
  geometry_msgs::msg::TransformStamped goal_in_lift;
  try {
    goal_in_base = tf_buffer_->lookupTransform(base_frame, request->target_frame,
        tf2::TimePointZero, tf2::durationFromSec(1.0));
    goal_in_lift = tf_buffer_->lookupTransform(lift_frame, request->target_frame,
        tf2::TimePointZero, tf2::durationFromSec(1.0));
  } catch (const std::exception & ex) {
    RCLCPP_ERROR(get_logger(), "TF lookup failed: %s", ex.what());
    response->success = false;
    response->message = "TF error: " + std::string(ex.what());
    return;
  }

  const auto & diff = request->tf_differential.transform.translation;
  goal_in_base.transform.translation.x += diff.x;
  goal_in_base.transform.translation.y += diff.y;
  goal_in_base.transform.translation.z += diff.z;
  goal_in_lift.transform.translation.x += diff.x;
  goal_in_lift.transform.translation.y += diff.y;
  goal_in_lift.transform.translation.z += diff.z;

    // Height gate: base_footprint is on the floor, so goal_in_base.z is the
    // target height. Outside the graspable band -> unreachable by any move.
  const double target_height = goal_in_base.transform.translation.z;
  if (target_height > MAX_GRASP_HEIGHT || target_height < MIN_GRASP_HEIGHT) {
    response->success = false;
    response->message = "Target out of range: height " +
      std::to_string(target_height) + " m is outside graspable band [" +
      std::to_string(MIN_GRASP_HEIGHT) + ", " + std::to_string(MAX_GRASP_HEIGHT) + "] m.";
    return;
  }

  const auto rads = kinematics_->inverse_kinematics(goal_in_lift, is_right);

    // move_pose = base/lift reposition (zero if reachable in place). When not
    // reachable in place, post_move_rads holds the arm config after the move.
  std::vector<double> post_move_rads;
  response->move_pose =
    kinematics_->forward_kinematics(rads, goal_in_base, goal_in_lift, is_right, &post_move_rads);

    // success == IK solvable: in place (rads) or after move (post_move_rads);
    // false only when no arm config reaches it even after the optimal move.
  const bool in_place = !rads.empty();
  const std::vector<double> & joints = in_place ? rads : post_move_rads;

  if (joints.empty()) {
    response->success = false;
    response->message = "Target unreachable: no arm solution within workspace.";
    return;
  }

  response->target_joint_names = is_right ? JointNamesArmRight : JointNamesArmLeft;
  response->target_joint_rad = joints;
  response->success = true;

  if (in_place) {
    response->message = "Success: TF target reachable in place.";
  } else {
    const double dx = response->move_pose.position.x;
    const double dz = response->move_pose.position.z;
    std::string msg = "Success: reachable after move:";
    if (std::abs(dz) > 0.001) {
      msg += " adjust lift " + std::to_string(std::abs(dz)) + " m " +
        (dz > 0 ? "up" : "down") + ";";
    }
    if (std::abs(dx) > 0.001) {
      msg += " drive base " + std::to_string(std::abs(dx)) + " m " +
        (dx > 0 ? "forward" : "backward") + ";";
    }
    response->message = msg;
  }
}

void JointActionServer::get_head_to_coord(
  const std::shared_ptr<GetHandToTargetCoord::Request> request,
  std::shared_ptr<GetHandToTargetCoord::Response> response)
{
  geometry_msgs::msg::TransformStamped goal_head;
  try {
    goal_head = tf_buffer_->transform(request->target_coord, get_tf_frame("head_base_link"),
        tf2::durationFromSec(1.0));
  } catch (const std::exception & ex) {
    RCLCPP_ERROR(get_logger(), "TF lookup failed: %s", ex.what());
    response->success = false;
    return;
  }

  response->target_joint_names = JointNamesHead;
  response->target_joint_rad = kinematics_->look_at(goal_head);
  response->success = true;
}

void JointActionServer::get_head_to_tf(
  const std::shared_ptr<GetHandToTargetTF::Request> request,
  std::shared_ptr<GetHandToTargetTF::Response> response)
{
  geometry_msgs::msg::TransformStamped goal_head;
  try {
    goal_head = tf_buffer_->lookupTransform(get_tf_frame("head_base_link"), request->target_frame,
        tf2::TimePointZero);
  } catch (const std::exception & ex) {
    RCLCPP_ERROR(get_logger(), "TF lookup failed: %s", ex.what());
    response->success = false;
    return;
  }

  response->target_joint_names = JointNamesHead;
  response->target_joint_rad = kinematics_->look_at(goal_head);
  response->success = true;
}

void JointActionServer::serve_get_finger_angle(
  const std::shared_ptr<GetFingerAngle::Request> request,
  std::shared_ptr<GetFingerAngle::Response> response)
{
  // open = the hand's "open" pose; closed = the pose named grasp_mode if the hand has one, else "close".
  const Hand & hand = request->is_right ? hand_right_ : hand_left_;
  response->success = false;
  if (hand.type.empty()) {
    response->message = "no hand on the " + hand.side + " arm";
    return;
  }
  if (request->grasp_form != 0) {
    response->message = "grasp_form " + std::to_string(request->grasp_form) +
      " not supported; the " + hand.type + " hand grasps in two-finger form (0)";
    return;
  }
  HandPose open, closed;
  if (!lookup_hand_pose(hand, "open", open) ||
    !((!request->grasp_mode.empty() && lookup_hand_pose(hand, request->grasp_mode, closed)) ||
    lookup_hand_pose(hand, "close", closed)))
  {
    response->message = "the " + hand.type + " hand has no open / close pose";
    return;
  }
  std::string error;
  if (!resolve_hand_pose(hand, open, response->opened_target_joint_rad, error) ||
    !resolve_hand_pose(hand, closed, response->closed_target_joint_rad, error))
  {
    response->message = error;
    return;
  }
  response->target_joint_names = hand.joints;
  response->message = hand.type + " hand: open = '" + open.pose_name + "', closed = '" +
    closed.pose_name + "'";
  response->success = true;
}

void JointActionServer::joint_state_callback(const sensor_msgs::msg::JointState::SharedPtr msg)
{
  std::lock_guard<std::mutex> lock(joint_state_mutex_);
  // position/velocity/effort may each be shorter than name (or empty) per sensor_msgs/JointState
  if (msg->position.size() < msg->name.size() || msg->effort.size() < msg->name.size() ||
      msg->velocity.size() < msg->name.size()) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
      "JointState has %zu names but %zu positions, %zu velocities, %zu efforts; ignoring the remainder",
      msg->name.size(), msg->position.size(), msg->velocity.size(), msg->effort.size());
  }
  for (size_t i = 0; i < msg->name.size(); ++i) {
    if (i < msg->position.size()) curt_joint_state_[msg->name[i]] = msg->position[i];
    // Added effort and velosity parameter to judge open/close of hand: t.tsukada
    if (i < msg->effort.size()) curt_joint_effort_[msg->name[i]] = msg->effort[i];
    if (i < msg->velocity.size()) curt_joint_velocity_[msg->name[i]] = msg->velocity[i];
  }
}

//Keep commanded radian of hand joints
void JointActionServer::update_commanded_joint_position(
    const std::vector<std::string>& names,
    const std::vector<double>& rads,
    bool is_right)
{
    std::map<std::string, double>& target_map =
        is_right ? hand_right_target_joint_rad_
                : hand_left_target_joint_rad_;

    // Guards the map against concurrent iteration in check_grasp() (timer callback).
    std::lock_guard<std::mutex> lock(hand_target_mutex_);
    for(size_t i = 0; i < names.size(); i++)
    {
        target_map[names[i]] = rads[i];
    }
}

// check grasp result
void JointActionServer::check_grasp(Hand & hand)
{
  if (!hand.pub_grasp_state) {
    return;
  }
  const bool is_right = hand.side == "right";
  // Copy out under lock: target_map is read for the whole function, so a
  // reference would keep hand_target_mutex_ needed well past this scope.
  std::map<std::string, double> target_map;
  {
    std::lock_guard<std::mutex> lock(hand_target_mutex_);
    target_map = is_right ? hand_right_target_joint_rad_ : hand_left_target_joint_rad_;
  }

  if (target_map.empty()) {
    std_msgs::msg::Bool msg;
    msg.data = false;

    hand.pub_grasp_state->publish(msg);
    return;
  }

  constexpr double angle_th = 0.025;
  constexpr double vel_th = 0.035;
  
  constexpr double current_th_mA = 20.0;   
  constexpr double current_scale = 2.69;   

  const auto & fingers = hand.fingers;

  int valid_fingers = 0;

  for (const auto & finger : fingers)
  {
    int blocked_joint = 0;

    for (const auto & joint : finger)
    {
      double q = 0.0, v = 0.0, e = 0.0;
      bool found = false;
      {
        // Small critical section: races the joint_state_callback subscriber.
        std::lock_guard<std::mutex> lock(joint_state_mutex_);
        auto it_q = curt_joint_state_.find(joint);
        auto it_v = curt_joint_velocity_.find(joint);
        auto it_e = curt_joint_effort_.find(joint);
        if (it_q != curt_joint_state_.end() &&
            it_v != curt_joint_velocity_.end() &&
            it_e != curt_joint_effort_.end()) {
          q = it_q->second; v = it_v->second; e = it_e->second;
          found = true;
        }
      }
      auto it_t = target_map.find(joint);
      if (!found || it_t == target_map.end()) {
        continue;
      }

      const double q_err = std::abs(q - it_t->second);
      const double v_abs = std::abs(v);

      const double e_mA_raw = std::abs(e);
      const double e_mA = e_mA_raw /current_scale;

      const bool position_blocked = (q_err > angle_th);
      const bool nearly_stopped = (v_abs < vel_th);
      const bool current_increased = (e_mA > current_th_mA);

      if (position_blocked && nearly_stopped && current_increased) {
        blocked_joint++;
      }
    }

    const bool finger_grasped = (blocked_joint >= 1);

    if (finger_grasped) {
      valid_fingers++;
    }
  }

  // two fingers blocked (one-finger hands such as YUBI: that finger)
  const int needed = std::min<int>(2, static_cast<int>(fingers.size()));
  bool is_grasped = (valid_fingers >= needed);

  std_msgs::msg::Bool msg;
  msg.data = is_grasped;

  hand.pub_grasp_state->publish(msg);
}

trajectory_msgs::msg::JointTrajectory JointActionServer::set_joints(
  const std::vector<std::string> & names,
  const std::vector<double> & rads,
  const builtin_interfaces::msg::Duration & dur,
  const std::string & grp)
{
  // Not static: a function-local static would cache pointers into THIS instance's
  // members, corrupting other component instances (RCLCPP_COMPONENTS_REGISTER_NODE).
  const std::unordered_map<std::string, const std::vector<std::string> *> group_map = {
    {"arm_left", &JointNamesArmLeft},
    {"arm_right", &JointNamesArmRight},
    {"hand_left", &hand_left_.joints},
    {"hand_right", &hand_right_.joints},
    {"head", &JointNamesHead},
    {"body", &JointNamesBody},
  };

  trajectory_msgs::msg::JointTrajectory traj;
  trajectory_msgs::msg::JointTrajectoryPoint point;

  auto it = group_map.find(grp);
  if (it != group_map.end()) {
    const auto & target_names = *it->second;
    for (size_t i = 0; i < names.size(); ++i) {
      if (std::find(target_names.begin(), target_names.end(), names[i]) != target_names.end()) {
        traj.joint_names.push_back(names[i]);
        double rad = rads[i];
        // joint_limits_ is loaded from the URDF but was never enforced here,
        // so out-of-range pose values reached the trajectory unclamped.
        std::unique_lock<std::mutex> lim_lock(joint_limits_mutex_);
        auto lim_it = joint_limits_.find(names[i]);
        if (lim_it != joint_limits_.end() && lim_it->second.has) {
          const auto & lim = lim_it->second;
          double clamped = std::clamp(rad, lim.lower, lim.upper);
          if (clamped != rad) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
              "Joint '%s' target %f out of range [%f, %f]; clamped to %f",
              names[i].c_str(), rad, lim.lower, lim.upper, clamped);
          }
          rad = clamped;
        }
        point.positions.push_back(rad);
      }
    }
  }

  if (!traj.joint_names.empty()) {
    point.time_from_start = dur;
    traj.points.push_back(point);
  }

  return traj;
}

void JointActionServer::load_joint_limits()
{
  if (urdf_loaded_) {
    return;
  }
  const std::string xml = get_parameter("robot_description").as_string();
  if (xml.empty()) {
    return;
  }
  if (!parse_urdf_limits(xml)) {
    return;
  }
  urdf_loaded_ = true;
  if (urdf_timer_) {
    urdf_timer_->cancel();
  }
}

bool JointActionServer::parse_urdf_limits(const std::string & xml)
{
  urdf::Model model;
  if (!model.initString(xml)) {
    return false;
  }
  std::lock_guard<std::mutex> lock(joint_limits_mutex_);
  for (const auto & [name, joint] : model.joints_) {
    if (joint->limits) {
      joint_limits_[name] = Limit{
        joint->limits->lower,
        joint->limits->upper,
        joint->limits->velocity,
        joint->limits->effort,
        true};
    }
  }
  return true;
}

std::string JointActionServer::get_tf_frame(const std::string & frame_name)
{
  if (!get_parameter("enable_tf_prefix").as_bool()) {
    return frame_name;
  }
  std::string ns = get_namespace();
  if (!ns.empty() && ns.front() == '/') {
    ns = ns.substr(1);
  }
  return ns.empty() ? frame_name : ns + "/" + frame_name;
}
}

RCLCPP_COMPONENTS_REGISTER_NODE(sobit_home::JointActionServer)
