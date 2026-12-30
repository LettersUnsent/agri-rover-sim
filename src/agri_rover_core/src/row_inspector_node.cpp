#include "agri_rover_core/diff_drive_model.hpp"
#include "agri_rover_core/greenhouse_world.hpp"
#include "agri_rover_core/grid_astar.hpp"
#include "agri_rover_core/obstacle_avoidance.hpp"
#include "agri_rover_core/pure_pursuit.hpp"

#include "agri_rover_interfaces/action/inspect_greenhouse.hpp"
#include "agri_rover_interfaces/msg/crop_observation.hpp"
#include "agri_rover_interfaces/msg/crop_observation_array.hpp"
#include "agri_rover_interfaces/msg/obstacle_array.hpp"
#include "agri_rover_interfaces/msg/rover_telemetry.hpp"
#include "agri_rover_interfaces/msg/world_status.hpp"
#include "agri_rover_interfaces/srv/set_control_mode.hpp"
#include "agri_rover_interfaces/srv/trigger_world_event.hpp"

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

using namespace std::chrono_literals;

namespace agri_rover {

class RowInspectorNode : public rclcpp::Node {
public:
  using InspectAction = agri_rover_interfaces::action::InspectGreenhouse;
  using GoalHandleInspect = rclcpp_action::ServerGoalHandle<InspectAction>;

  RowInspectorNode() : Node("row_inspector_node") {
    declareParameters();
    loadConfig();

    world_ = std::make_unique<GreenhouseWorld>(world_cfg_);
    tracker_ = std::make_unique<PurePursuitTracker>(pursuit_cfg_);
    avoider_ = std::make_unique<LocalObstacleAvoider>(avoid_cfg_);
    astar_ = std::make_unique<GridAStarPlanner>();
    current_pose_ = world_->startPose();

    cmd_pub_ = this->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 20);
    planned_path_pub_ = this->create_publisher<nav_msgs::msg::Path>("/agri/planned_path", 10);
    traversed_path_pub_ = this->create_publisher<nav_msgs::msg::Path>("/agri/traversed_path", 10);
    telemetry_pub_ = this->create_publisher<agri_rover_interfaces::msg::RoverTelemetry>(
        "/agri/telemetry", 10);

    odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
        "/odom", 20, std::bind(&RowInspectorNode::onOdom, this, std::placeholders::_1));
    scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
        "/scan", rclcpp::SensorDataQoS(),
        std::bind(&RowInspectorNode::onScan, this, std::placeholders::_1));
    crop_sub_ = this->create_subscription<agri_rover_interfaces::msg::CropObservationArray>(
        "/agri/crop_map", 10,
        std::bind(&RowInspectorNode::onCropMap, this, std::placeholders::_1));
    obs_sub_ = this->create_subscription<agri_rover_interfaces::msg::ObstacleArray>(
        "/agri/obstacles", 10,
        std::bind(&RowInspectorNode::onObstacles, this, std::placeholders::_1));
    world_status_sub_ = this->create_subscription<agri_rover_interfaces::msg::WorldStatus>(
        "/agri/world_status", 10,
        std::bind(&RowInspectorNode::onWorldStatus, this, std::placeholders::_1));
    manual_cmd_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
        "/agri/manual_cmd_vel", 20,
        std::bind(&RowInspectorNode::onManualCmd, this, std::placeholders::_1));

    mode_srv_ = this->create_service<agri_rover_interfaces::srv::SetControlMode>(
        "/agri/set_control_mode",
        std::bind(&RowInspectorNode::onSetControlMode, this,
                  std::placeholders::_1, std::placeholders::_2));

    controller_event_srv_ = this->create_service<agri_rover_interfaces::srv::TriggerWorldEvent>(
        "/agri/controller_event",
        std::bind(&RowInspectorNode::onControllerEvent, this,
                  std::placeholders::_1, std::placeholders::_2));

    reset_sim_client_ = this->create_client<std_srvs::srv::Trigger>("/agri/reset_sim");
    reset_obs_client_ = this->create_client<std_srvs::srv::Trigger>("/agri/reset_observations");
    world_event_client_ =
        this->create_client<agri_rover_interfaces::srv::TriggerWorldEvent>("/agri/trigger_event");

    action_server_ = rclcpp_action::create_server<InspectAction>(
        this, "/agri/inspect_greenhouse",
        std::bind(&RowInspectorNode::handleGoal, this, std::placeholders::_1, std::placeholders::_2),
        std::bind(&RowInspectorNode::handleCancel, this, std::placeholders::_1),
        std::bind(&RowInspectorNode::handleAccepted, this, std::placeholders::_1));

    last_manual_time_ = this->now();
    last_control_time_ = this->now();
    mission_start_time_ = this->now();

    planSerpentine(0, false);
    if (this->get_parameter("auto_start").as_bool()) {
      control_mode_ = "AUTO";
      mission_state_ = "INSPECTING";
    } else {
      control_mode_ = "PAUSED";
      mission_state_ = "IDLE";
    }

    control_timer_ = this->create_wall_timer(
        50ms, std::bind(&RowInspectorNode::onControlStep, this));
    telemetry_timer_ = this->create_wall_timer(
        100ms, std::bind(&RowInspectorNode::publishTelemetry, this));
    path_timer_ = this->create_wall_timer(
        500ms, std::bind(&RowInspectorNode::publishPaths, this));

    RCLCPP_INFO(this->get_logger(), "Row inspector started (mode=%s, strategy=%s)",
                control_mode_.c_str(), strategy_.c_str());
  }

private:
  void declareParameters() {
    this->declare_parameter("greenhouse.width", 16.0);
    this->declare_parameter("greenhouse.height", 10.8);
    this->declare_parameter("greenhouse.bed_x_min", 2.8);
    this->declare_parameter("greenhouse.bed_x_max", 13.2);
    this->declare_parameter("greenhouse.bed_width", 0.80);
    this->declare_parameter("greenhouse.aisle_width", 2.10);
    this->declare_parameter("greenhouse.num_beds", 3);
    this->declare_parameter("rover.radius", 0.26);
    this->declare_parameter("controller.cruise_speed", 0.78);
    this->declare_parameter("controller.avoid_speed", 0.52);
    this->declare_parameter("controller.trigger_distance", 1.55);
    this->declare_parameter("controller.stop_distance", 0.24);
    this->declare_parameter("auto_start", true);
  }

  void loadConfig() {
    world_cfg_.width = this->get_parameter("greenhouse.width").as_double();
    world_cfg_.height = this->get_parameter("greenhouse.height").as_double();
    world_cfg_.bed_x_min = this->get_parameter("greenhouse.bed_x_min").as_double();
    world_cfg_.bed_x_max = this->get_parameter("greenhouse.bed_x_max").as_double();
    world_cfg_.bed_width = this->get_parameter("greenhouse.bed_width").as_double();
    world_cfg_.aisle_width = this->get_parameter("greenhouse.aisle_width").as_double();
    world_cfg_.num_beds = static_cast<uint8_t>(this->get_parameter("greenhouse.num_beds").as_int());
    world_cfg_.rover_radius = this->get_parameter("rover.radius").as_double();

    pursuit_cfg_.cruise_speed = this->get_parameter("controller.cruise_speed").as_double();
    avoid_cfg_.rover_radius = world_cfg_.rover_radius;
    avoid_cfg_.avoid_speed = this->get_parameter("controller.avoid_speed").as_double();
    avoid_cfg_.trigger_distance = this->get_parameter("controller.trigger_distance").as_double();
    avoid_cfg_.stop_distance = this->get_parameter("controller.stop_distance").as_double();
  }

  void sendWorldEventAsync(const std::string& event_type, uint32_t plant_id = 0) {
    if (!world_event_client_->service_is_ready()) {
      return;
    }
    auto req = std::make_shared<agri_rover_interfaces::srv::TriggerWorldEvent::Request>();
    req->event_type = event_type;
    req->plant_id = plant_id;
    world_event_client_->async_send_request(req);
  }

  void planSerpentine(uint8_t target_aisle, bool from_current_pose) {
    const Pose2D* start_ptr = from_current_pose ? &current_pose_ : nullptr;
    auto waypoints = generateInspectionPath(*world_, target_aisle, start_ptr, 0.16);
    tracker_->setPath(std::move(waypoints));
    avoider_->reset();
    target_plant_id_ = -1;
    returning_to_dock_ = false;
    recharging_ = false;
    treating_plant_id_ = -1;
    treating_timer_ = 0.0;
    active_aisle_ = (target_aisle == 0) ? 1 : target_aisle;
    mission_start_time_ = this->now();
    publishPlannedPath();
  }

  bool planAStarTo(const Pose2D& goal) {
    auto path = astar_->plan(*world_, current_pose_, goal);
    if (path.size() < 2) {
      return false;
    }
    tracker_->setPath(std::move(path));
    avoider_->reset();
    publishPlannedPath();
    return true;
  }

  // Chooses the highest-priority known abnormal plant under current strategy.
  int32_t pickTriagePlant() const {
    using Obs = agri_rover_interfaces::msg::CropObservation;
    if (strategy_ == "SERPENTINE") {
      return -1;
    }

    int32_t best_id = -1;
    double best_score = -1e9;
    bool has_diseased = false;
    for (const auto& p : latest_plants_) {
      if (p.status == Obs::STATUS_DISEASED) {
        has_diseased = true;
        break;
      }
    }

    for (const auto& p : latest_plants_) {
      if (p.status != Obs::STATUS_DRY && p.status != Obs::STATUS_DISEASED) {
        continue;
      }
      if (strategy_ == "DISEASE_FIRST" && has_diseased && p.status != Obs::STATUS_DISEASED) {
        continue;
      }
      const double dist = std::hypot(p.x - current_pose_.x, p.y - current_pose_.y);
      const double severity = (p.status == Obs::STATUS_DISEASED) ? 38.0 : 14.0;
      const double health_urgency = (1.0 - static_cast<double>(p.health_score)) * 18.0;
      const double score = severity + health_urgency - dist * 1.40;
      if (score > best_score) {
        best_score = score;
        best_id = static_cast<int32_t>(p.plant_id);
      }
    }
    return best_id;
  }

  const agri_rover_interfaces::msg::CropObservation* findPlantById(int32_t id) const {
    if (id <= 0) return nullptr;
    for (const auto& p : latest_plants_) {
      if (static_cast<int32_t>(p.plant_id) == id) {
        return &p;
      }
    }
    return nullptr;
  }

  int32_t findNearbyTreatablePlant(double max_range) const {
    using Obs = agri_rover_interfaces::msg::CropObservation;
    double best_d = max_range;
    int32_t best_id = -1;
    for (const auto& p : latest_plants_) {
      if (p.status != Obs::STATUS_DRY && p.status != Obs::STATUS_DISEASED) {
        continue;
      }
      const double d = std::hypot(p.x - current_pose_.x, p.y - current_pose_.y);
      if (d <= best_d) {
        best_d = d;
        best_id = static_cast<int32_t>(p.plant_id);
      }
    }
    return best_id;
  }

  void onOdom(const nav_msgs::msg::Odometry::SharedPtr msg) {
    std::lock_guard<std::mutex> lock(mutex_);
    current_pose_.x = msg->pose.pose.position.x;
    current_pose_.y = msg->pose.pose.position.y;

    tf2::Quaternion q(
        msg->pose.pose.orientation.x,
        msg->pose.pose.orientation.y,
        msg->pose.pose.orientation.z,
        msg->pose.pose.orientation.w);
    double roll = 0.0, pitch = 0.0, yaw = 0.0;
    tf2::Matrix3x3(q).getRPY(roll, pitch, yaw);
    current_pose_.yaw = yaw;

    current_vel_.linear = msg->twist.twist.linear.x;
    current_vel_.angular = msg->twist.twist.angular.z;
    has_odom_ = true;

    if (traversed_points_.empty() ||
        std::hypot(current_pose_.x - traversed_points_.back().x,
                   current_pose_.y - traversed_points_.back().y) >= 0.12) {
      traversed_points_.push_back(current_pose_);
      if (traversed_points_.size() > 2000) {
        traversed_points_.erase(traversed_points_.begin());
      }
    }
  }

  void onScan(const sensor_msgs::msg::LaserScan::SharedPtr msg) {
    std::lock_guard<std::mutex> lock(mutex_);
    latest_scan_ = *msg;
    has_scan_ = true;
  }

  void onCropMap(const agri_rover_interfaces::msg::CropObservationArray::SharedPtr msg) {
    std::lock_guard<std::mutex> lock(mutex_);
    latest_plants_ = msg->observations;
    total_plants_ = static_cast<uint32_t>(msg->observations.size());
    uint32_t scanned = 0;
    uint32_t dry = 0;
    uint32_t diseased = 0;
    using Obs = agri_rover_interfaces::msg::CropObservation;
    for (const auto& obs : msg->observations) {
      if (obs.status != Obs::STATUS_UNSCANNED) {
        ++scanned;
      }
      if (obs.status == Obs::STATUS_DRY) {
        ++dry;
      } else if (obs.status == Obs::STATUS_DISEASED) {
        ++diseased;
      }
    }
    scanned_plants_ = scanned;
    dry_plants_ = dry;
    diseased_plants_ = diseased;
  }

  void onObstacles(const agri_rover_interfaces::msg::ObstacleArray::SharedPtr msg) {
    std::lock_guard<std::mutex> lock(mutex_);
    dynamic_obstacles_ = msg->obstacles;

    // Mirror obstacles into local world copy so A* routes around current crates and puddles.
    world_->clearObstacles();
    for (const auto& o : msg->obstacles) {
      world_->addObstacle(o.x, o.y, o.radius, static_cast<ObstacleType>(o.obstacle_type));
    }
  }

  void onWorldStatus(const agri_rover_interfaces::msg::WorldStatus::SharedPtr msg) {
    std::lock_guard<std::mutex> lock(mutex_);
    const bool challenge_just_started = (!world_status_.challenge_active && msg->challenge_active);
    world_status_ = *msg;
    if (challenge_just_started) {
      battery_pct_ = 100.0f;
      tank_pct_ = 100.0f;
      traversed_points_.clear();
      current_pose_ = world_->startPose();
      treating_plant_id_ = -1;
      treating_timer_ = 0.0;
      target_plant_id_ = -1;
      returning_to_dock_ = false;
      recharging_ = false;
      control_mode_ = "AUTO";
      planSerpentine(0, false);
    }
  }

  void onManualCmd(const geometry_msgs::msg::Twist::SharedPtr msg) {
    std::lock_guard<std::mutex> lock(mutex_);
    manual_cmd_.linear = msg->linear.x;
    manual_cmd_.angular = msg->angular.z;
    last_manual_time_ = this->now();
  }

  void onSetControlMode(
      const std::shared_ptr<agri_rover_interfaces::srv::SetControlMode::Request> req,
      std::shared_ptr<agri_rover_interfaces::srv::SetControlMode::Response> res) {
    std::lock_guard<std::mutex> lock(mutex_);
    const std::string& mode = req->mode;
    const std::string& strat = req->strategy;

    if (!strat.empty()) {
      if (strat == "SMART" || strat == "DISEASE_FIRST" || strat == "SERPENTINE") {
        strategy_ = strat;
        target_plant_id_ = -1;
        if (strategy_ == "SERPENTINE" && !returning_to_dock_ && !recharging_) {
          planSerpentine(0, has_odom_);
        }
      } else {
        res->success = false;
        res->current_mode = control_mode_;
        res->current_strategy = strategy_;
        res->message = "Unknown strategy.";
        return;
      }
    }

    if (mode.empty()) {
      res->success = true;
      res->current_mode = control_mode_;
      res->current_strategy = strategy_;
      res->message = "Strategy updated.";
      return;
    }

    if (mode == "AUTO") {
      control_mode_ = "AUTO";
      if (mission_state_ == "COMPLETED" || mission_state_ == "IDLE" || mission_state_ == "MANUAL") {
        target_plant_id_ = -1;
        planSerpentine(0, has_odom_);
      }
      mission_state_ = "INSPECTING";
      res->success = true;
      res->current_mode = control_mode_;
      res->current_strategy = strategy_;
      res->message = "Switched to autonomous mode.";
    } else if (mode == "MANUAL") {
      control_mode_ = "MANUAL";
      mission_state_ = "MANUAL";
      treating_plant_id_ = -1;
      returning_to_dock_ = false;
      recharging_ = false;
      sendWorldEventAsync("SET_TREATING", 0);
      abortActiveGoal("Interrupted by manual takeover.");
      res->success = true;
      res->current_mode = control_mode_;
      res->current_strategy = strategy_;
      res->message = "Switched to manual teleoperation.";
    } else if (mode == "PAUSED") {
      control_mode_ = "PAUSED";
      mission_state_ = "PAUSED";
      res->success = true;
      res->current_mode = control_mode_;
      res->current_strategy = strategy_;
      res->message = "Rover paused.";
    } else if (mode == "RESET") {
      abortActiveGoal("Reset requested.");
      traversed_points_.clear();
      current_pose_ = world_->startPose();
      battery_pct_ = 100.0f;
      tank_pct_ = 100.0f;
      planSerpentine(0, false);
      control_mode_ = "AUTO";
      mission_state_ = "INSPECTING";
      if (reset_sim_client_->service_is_ready()) {
        auto trig = std::make_shared<std_srvs::srv::Trigger::Request>();
        reset_sim_client_->async_send_request(trig);
      }
      res->success = true;
      res->current_mode = control_mode_;
      res->current_strategy = strategy_;
      res->message = "Simulation and mission reset.";
    } else {
      res->success = false;
      res->current_mode = control_mode_;
      res->current_strategy = strategy_;
      res->message = "Unknown mode.";
    }
  }

  void onControllerEvent(
      const std::shared_ptr<agri_rover_interfaces::srv::TriggerWorldEvent::Request> req,
      std::shared_ptr<agri_rover_interfaces::srv::TriggerWorldEvent::Response> res) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (req->event_type == "RECALL_DOCK") {
      control_mode_ = "AUTO";
      treating_plant_id_ = -1;
      sendWorldEventAsync("SET_TREATING", 0);
      returning_to_dock_ = true;
      target_plant_id_ = -1;
      planAStarTo(world_->dockPose());
      mission_state_ = "RETURNING";
      res->success = true;
      res->message = "Returning to charging & refill dock.";
    } else if (req->event_type == "MANUAL_TREAT") {
      if (tank_pct_ < 10.0f) {
        res->success = false;
        res->message = "Tank empty! Return to dock to refill.";
        return;
      }
      const int32_t nearby = findNearbyTreatablePlant(2.05);
      if (nearby <= 0) {
        res->success = false;
        res->message = "No abnormal plant within spray range.";
        return;
      }
      tank_pct_ = std::max(0.0f, tank_pct_ - 12.0f);
      sendWorldEventAsync("TREAT_PLANT", static_cast<uint32_t>(nearby));
      res->success = true;
      res->message = "Sprayed and healed plant #P" + std::to_string(nearby);
    } else {
      res->success = false;
      res->message = "Unknown controller event.";
    }
  }

  rclcpp_action::GoalResponse handleGoal(
      const rclcpp_action::GoalUUID&,
      std::shared_ptr<const InspectAction::Goal> goal) {
    const uint8_t max_aisle = static_cast<uint8_t>(world_->aisleCentersY().size());
    if (goal->target_aisle > max_aisle) {
      return rclcpp_action::GoalResponse::REJECT;
    }
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
  }

  rclcpp_action::CancelResponse handleCancel(const std::shared_ptr<GoalHandleInspect>) {
    return rclcpp_action::CancelResponse::ACCEPT;
  }

  void handleAccepted(const std::shared_ptr<GoalHandleInspect> goal_handle) {
    std::lock_guard<std::mutex> lock(mutex_);
    abortActiveGoal("Preempted by a newer inspection mission.");
    active_goal_ = goal_handle;

    const auto goal = goal_handle->get_goal();
    if (goal->reset_observations && reset_obs_client_->service_is_ready()) {
      auto trig = std::make_shared<std_srvs::srv::Trigger::Request>();
      reset_obs_client_->async_send_request(trig);
    }

    planSerpentine(goal->target_aisle, has_odom_);
    control_mode_ = "AUTO";
    mission_state_ = "INSPECTING";
  }

  void abortActiveGoal(const std::string& reason) {
    if (!active_goal_) {
      return;
    }
    auto result = std::make_shared<InspectAction::Result>();
    result->completed = false;
    result->scanned_plants = scanned_plants_;
    result->anomaly_count = dry_plants_ + diseased_plants_;
    result->elapsed_sec = (this->now() - mission_start_time_).seconds();
    result->summary = reason;
    if (active_goal_->is_active()) {
      active_goal_->abort(result);
    }
    active_goal_.reset();
  }

  void updateBatteryAndTank(double dt) {
    const bool at_dock = world_->isAtDock(current_pose_);
    const bool stopped = std::abs(current_vel_.linear) < 0.08;

    if (at_dock && (recharging_ || (control_mode_ == "MANUAL" && stopped))) {
      battery_pct_ = std::min(100.0f, battery_pct_ + static_cast<float>(28.0 * dt));
      tank_pct_ = std::min(100.0f, tank_pct_ + static_cast<float>(36.0 * dt));
      return;
    }

    if (control_mode_ == "PAUSED" || world_status_.challenge_finished) {
      return;
    }
    const double speed_mag = std::abs(current_vel_.linear) + 0.25 * std::abs(current_vel_.angular);
    const double drain = (0.20 + 1.05 * speed_mag) * dt;
    battery_pct_ = std::max(0.0f, battery_pct_ - static_cast<float>(drain));
  }

  void onControlStep() {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto now = this->now();
    double dt = (now - last_control_time_).seconds();
    last_control_time_ = now;
    if (dt <= 0.0 || dt > 0.20) {
      dt = 0.05;
    }

    geometry_msgs::msg::Twist cmd_msg;

    if (active_goal_ && active_goal_->is_canceling()) {
      auto result = std::make_shared<InspectAction::Result>();
      result->completed = false;
      result->scanned_plants = scanned_plants_;
      result->anomaly_count = dry_plants_ + diseased_plants_;
      result->elapsed_sec = (now - mission_start_time_).seconds();
      result->summary = "Inspection goal canceled by client.";
      active_goal_->canceled(result);
      active_goal_.reset();
      control_mode_ = "PAUSED";
      mission_state_ = "PAUSED";
      cmd_pub_->publish(cmd_msg);
      return;
    }

    updateBatteryAndTank(dt);

    if (world_status_.challenge_finished) {
      mission_state_ = "COMPLETED";
      cmd_pub_->publish(cmd_msg);
      return;
    }

    if (control_mode_ == "PAUSED") {
      mission_state_ = "PAUSED";
      cmd_pub_->publish(cmd_msg);
      return;
    }

    if (control_mode_ == "MANUAL") {
      mission_state_ = world_->isAtDock(current_pose_) && (battery_pct_ < 99.5f || tank_pct_ < 99.5f)
                           ? "RECHARGING"
                           : "MANUAL";
      if ((now - last_manual_time_).seconds() <= 0.60 && battery_pct_ > 0.5f) {
        cmd_msg.linear.x = manual_cmd_.linear;
        cmd_msg.angular.z = manual_cmd_.angular;
      }
      if (has_scan_) {
        double min_d = latest_scan_.range_max;
        for (size_t i = 0; i < latest_scan_.ranges.size(); ++i) {
          const double a = normalizeAngle(
              latest_scan_.angle_min + static_cast<double>(i) * latest_scan_.angle_increment);
          if (std::abs(a) <= 0.62 && std::isfinite(latest_scan_.ranges[i])) {
            min_d = std::min(min_d, static_cast<double>(latest_scan_.ranges[i]));
          }
        }
        min_obstacle_distance_ = min_d;
      }
      cmd_pub_->publish(cmd_msg);
      return;
    }

    if (!has_odom_) {
      cmd_pub_->publish(cmd_msg);
      return;
    }

    // 1. Handle recharging at the dock
    if (recharging_) {
      mission_state_ = "RECHARGING";
      cmd_pub_->publish(cmd_msg);
      if (battery_pct_ >= 99.0f && tank_pct_ >= 99.0f) {
        recharging_ = false;
        returning_to_dock_ = false;
        target_plant_id_ = -1;
        planSerpentine(0, true);
      }
      return;
    }

    // 2. Handle active spray treatment dwell
    if (treating_plant_id_ > 0) {
      mission_state_ = "TREATING";
      treating_timer_ += dt;
      cmd_pub_->publish(cmd_msg);
      if (treating_timer_ >= 1.15) {
        tank_pct_ = std::max(0.0f, tank_pct_ - 12.0f);
        sendWorldEventAsync("TREAT_PLANT", static_cast<uint32_t>(treating_plant_id_));
        sendWorldEventAsync("SET_TREATING", 0);
        treating_plant_id_ = -1;
        treating_timer_ = 0.0;
        target_plant_id_ = -1;
      }
      return;
    }

    // 3. Low battery or empty tank -> return to dock via C++ A*
    if (!returning_to_dock_ && (battery_pct_ < 20.0f || tank_pct_ < 12.0f)) {
      returning_to_dock_ = true;
      target_plant_id_ = -1;
      planAStarTo(world_->dockPose());
    }

    if (returning_to_dock_) {
      if (world_->isAtDock(current_pose_)) {
        returning_to_dock_ = false;
        recharging_ = true;
        mission_state_ = "RECHARGING";
        cmd_pub_->publish(cmd_msg);
        return;
      }
    } else {
      // 4. Opportunistic treatment if passing right next to an abnormal plant
      if (tank_pct_ >= 12.0f) {
        const int32_t nearby = findNearbyTreatablePlant(1.72);
        const bool should_treat =
            (nearby > 0) &&
            (strategy_ != "DISEASE_FIRST" ||
             (findPlantById(nearby) &&
              (findPlantById(nearby)->status == agri_rover_interfaces::msg::CropObservation::STATUS_DISEASED ||
               diseased_plants_ == 0)));
        if (should_treat) {
          treating_plant_id_ = nearby;
          target_plant_id_ = nearby;
          treating_timer_ = 0.0;
          sendWorldEventAsync("SET_TREATING", static_cast<uint32_t>(nearby));
          mission_state_ = "TREATING";
          cmd_pub_->publish(cmd_msg);
          return;
        }
      }

      // 5. Strategy-driven A* triage dispatch (evaluated every 0.8s)
      replan_cooldown_ -= dt;
      if (strategy_ != "SERPENTINE" && replan_cooldown_ <= 0.0 && !active_goal_) {
        replan_cooldown_ = 0.80;
        const int32_t desired = pickTriagePlant();
        if (desired > 0 && desired != target_plant_id_) {
          const auto* obs = findPlantById(desired);
          if (obs) {
            CropPlant temp_plant;
            temp_plant.id = obs->plant_id;
            temp_plant.x = obs->x;
            temp_plant.y = obs->y;
            const Pose2D goal_pose = world_->servicePoseForPlant(temp_plant);
            if (planAStarTo(goal_pose)) {
              target_plant_id_ = desired;
            }
          }
        } else if (desired <= 0 && target_plant_id_ > 0) {
          // Previous target was resolved; resume continuous patrol
          target_plant_id_ = -1;
          planSerpentine(0, true);
        }
      }
    }

    // 6. Track current path with Pure Pursuit + LiDAR corridor avoidance
    const auto pursuit = tracker_->compute(current_pose_, current_vel_.linear);
    progress_ratio_ = pursuit.progress_ratio;
    active_aisle_ = pursuit.active_aisle;

    if (pursuit.reached_goal) {
      if (returning_to_dock_) {
        returning_to_dock_ = false;
        recharging_ = true;
        mission_state_ = "RECHARGING";
        cmd_pub_->publish(cmd_msg);
        return;
      }
      if (active_goal_ && active_goal_->is_active()) {
        auto result = std::make_shared<InspectAction::Result>();
        result->completed = true;
        result->scanned_plants = scanned_plants_;
        result->anomaly_count = dry_plants_ + diseased_plants_;
        result->elapsed_sec = (now - mission_start_time_).seconds();
        result->summary = "Greenhouse inspection completed.";
        active_goal_->succeed(result);
        active_goal_.reset();
      }
      // Keep the greenhouse alive: if a triage target is nearby treat it, else start next patrol loop
      target_plant_id_ = -1;
      planSerpentine(0, true);
      cmd_pub_->publish(cmd_msg);
      return;
    }

    Twist2D final_cmd = pursuit.command;
    std::string nominal_state =
        returning_to_dock_ ? "RETURNING" : (target_plant_id_ > 0 ? "TRIAGING" : "INSPECTING");

    if (has_scan_) {
      const auto avoid = avoider_->evaluate(
          pursuit.command, pursuit.target_heading_error,
          latest_scan_.ranges, latest_scan_.angle_min,
          latest_scan_.angle_increment, latest_scan_.range_max);
      min_obstacle_distance_ = avoid.min_front_distance;
      final_cmd = avoid.command;
      if (avoid.state == AvoidanceState::Blocked) {
        mission_state_ = "BLOCKED";
        // If blocked on a triage/dock A* route, attempt a fresh A* detour around the new obstacle
        blocked_timer_ += dt;
        if (blocked_timer_ > 1.8) {
          blocked_timer_ = 0.0;
          if (returning_to_dock_) {
            planAStarTo(world_->dockPose());
          } else if (target_plant_id_ > 0) {
            if (const auto* obs = findPlantById(target_plant_id_)) {
              CropPlant tp;
              tp.id = obs->plant_id;
              tp.x = obs->x;
              tp.y = obs->y;
              planAStarTo(world_->servicePoseForPlant(tp));
            }
          }
        }
      } else if (avoid.state == AvoidanceState::Avoiding) {
        blocked_timer_ = 0.0;
        mission_state_ = "AVOIDING";
      } else {
        blocked_timer_ = 0.0;
        mission_state_ = nominal_state;
      }
    } else {
      mission_state_ = nominal_state;
    }

    if (battery_pct_ <= 0.5f) {
      final_cmd = Twist2D{0.0, 0.0};
      mission_state_ = "BLOCKED";
    }

    cmd_msg.linear.x = final_cmd.linear;
    cmd_msg.angular.z = final_cmd.angular;
    cmd_pub_->publish(cmd_msg);

    if (active_goal_ && active_goal_->is_active()) {
      auto fb = std::make_shared<InspectAction::Feedback>();
      fb->progress_ratio = progress_ratio_;
      fb->current_aisle = active_aisle_;
      fb->mission_state = mission_state_;
      fb->scanned_plants = scanned_plants_;
      active_goal_->publish_feedback(fb);
    }
  }

  void publishTelemetry() {
    std::lock_guard<std::mutex> lock(mutex_);
    agri_rover_interfaces::msg::RoverTelemetry msg;
    msg.header.stamp = this->now();
    msg.header.frame_id = "map";
    msg.control_mode = control_mode_;
    msg.strategy = strategy_;
    msg.mission_state = mission_state_;
    msg.linear_velocity = current_vel_.linear;
    msg.angular_velocity = current_vel_.angular;
    msg.progress_ratio = progress_ratio_;
    msg.battery_pct = battery_pct_;
    msg.tank_pct = tank_pct_;
    msg.greenhouse_health_pct = world_status_.greenhouse_health_pct > 0.1f
                                    ? world_status_.greenhouse_health_pct
                                    : 94.0f;
    msg.total_plants = total_plants_;
    msg.scanned_plants = scanned_plants_;
    msg.dry_plants = dry_plants_;
    msg.diseased_plants = diseased_plants_;
    msg.treated_plants = world_status_.treated_plants;
    msg.spread_events = world_status_.spread_events;
    msg.min_obstacle_distance = min_obstacle_distance_;
    msg.active_aisle = active_aisle_;
    msg.target_plant_id = target_plant_id_;
    msg.on_puddle = world_status_.rover_on_puddle;
    msg.heatwave_active = world_status_.heatwave_active;
    msg.heatwave_remaining_sec = world_status_.heatwave_remaining_sec;
    msg.challenge_active = world_status_.challenge_active;
    msg.challenge_finished = world_status_.challenge_finished;
    msg.challenge_remaining_sec = world_status_.challenge_remaining_sec;
    msg.challenge_grade = world_status_.challenge_grade;
    msg.dynamic_obstacles = dynamic_obstacles_;
    telemetry_pub_->publish(msg);
  }

  void publishPlannedPath() {
    nav_msgs::msg::Path path_msg;
    path_msg.header.stamp = this->now();
    path_msg.header.frame_id = "map";
    path_msg.poses.reserve(tracker_->path().size());
    for (const auto& wp : tracker_->path()) {
      geometry_msgs::msg::PoseStamped ps;
      ps.header = path_msg.header;
      ps.pose.position.x = wp.x;
      ps.pose.position.y = wp.y;
      ps.pose.orientation.w = 1.0;
      path_msg.poses.push_back(ps);
    }
    planned_path_pub_->publish(path_msg);
  }

  void publishPaths() {
    std::lock_guard<std::mutex> lock(mutex_);
    publishPlannedPath();

    nav_msgs::msg::Path trail;
    trail.header.stamp = this->now();
    trail.header.frame_id = "map";
    trail.poses.reserve(traversed_points_.size());
    for (const auto& pt : traversed_points_) {
      geometry_msgs::msg::PoseStamped ps;
      ps.header = trail.header;
      ps.pose.position.x = pt.x;
      ps.pose.position.y = pt.y;
      ps.pose.orientation.w = 1.0;
      trail.poses.push_back(ps);
    }
    traversed_path_pub_->publish(trail);
  }

  GreenhouseConfig world_cfg_;
  PurePursuitConfig pursuit_cfg_;
  AvoidanceConfig avoid_cfg_;

  std::unique_ptr<GreenhouseWorld> world_;
  std::unique_ptr<PurePursuitTracker> tracker_;
  std::unique_ptr<LocalObstacleAvoider> avoider_;
  std::unique_ptr<GridAStarPlanner> astar_;

  std::mutex mutex_;
  Pose2D current_pose_;
  Twist2D current_vel_;
  Twist2D manual_cmd_;
  rclcpp::Time last_manual_time_;
  rclcpp::Time last_control_time_;
  rclcpp::Time mission_start_time_;
  bool has_odom_{false};
  bool has_scan_{false};
  sensor_msgs::msg::LaserScan latest_scan_;
  std::vector<Pose2D> traversed_points_;
  std::vector<agri_rover_interfaces::msg::CropObservation> latest_plants_;
  std::vector<agri_rover_interfaces::msg::ObstacleInfo> dynamic_obstacles_;
  agri_rover_interfaces::msg::WorldStatus world_status_;

  std::string control_mode_{"AUTO"};
  std::string strategy_{"SMART"};
  std::string mission_state_{"INSPECTING"};
  double progress_ratio_{0.0};
  double min_obstacle_distance_{6.5};
  uint8_t active_aisle_{1};
  uint32_t total_plants_{48};
  uint32_t scanned_plants_{0};
  uint32_t dry_plants_{0};
  uint32_t diseased_plants_{0};

  float battery_pct_{100.0f};
  float tank_pct_{100.0f};
  int32_t target_plant_id_{-1};
  int32_t treating_plant_id_{-1};
  double treating_timer_{0.0};
  double replan_cooldown_{0.0};
  double blocked_timer_{0.0};
  bool returning_to_dock_{false};
  bool recharging_{false};

  std::shared_ptr<GoalHandleInspect> active_goal_;

  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr planned_path_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr traversed_path_pub_;
  rclcpp::Publisher<agri_rover_interfaces::msg::RoverTelemetry>::SharedPtr telemetry_pub_;

  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Subscription<agri_rover_interfaces::msg::CropObservationArray>::SharedPtr crop_sub_;
  rclcpp::Subscription<agri_rover_interfaces::msg::ObstacleArray>::SharedPtr obs_sub_;
  rclcpp::Subscription<agri_rover_interfaces::msg::WorldStatus>::SharedPtr world_status_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr manual_cmd_sub_;

  rclcpp::Service<agri_rover_interfaces::srv::SetControlMode>::SharedPtr mode_srv_;
  rclcpp::Service<agri_rover_interfaces::srv::TriggerWorldEvent>::SharedPtr controller_event_srv_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr reset_sim_client_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr reset_obs_client_;
  rclcpp::Client<agri_rover_interfaces::srv::TriggerWorldEvent>::SharedPtr world_event_client_;
  rclcpp_action::Server<InspectAction>::SharedPtr action_server_;

  rclcpp::TimerBase::SharedPtr control_timer_;
  rclcpp::TimerBase::SharedPtr telemetry_timer_;
  rclcpp::TimerBase::SharedPtr path_timer_;
};

}  // namespace agri_rover

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<agri_rover::RowInspectorNode>());
  rclcpp::shutdown();
  return 0;
}
