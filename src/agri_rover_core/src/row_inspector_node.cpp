#include "agri_rover_core/diff_drive_model.hpp"
#include "agri_rover_core/greenhouse_world.hpp"
#include "agri_rover_core/obstacle_avoidance.hpp"
#include "agri_rover_core/pure_pursuit.hpp"

#include "agri_rover_interfaces/action/inspect_greenhouse.hpp"
#include "agri_rover_interfaces/msg/crop_observation.hpp"
#include "agri_rover_interfaces/msg/crop_observation_array.hpp"
#include "agri_rover_interfaces/msg/obstacle_array.hpp"
#include "agri_rover_interfaces/msg/rover_telemetry.hpp"
#include "agri_rover_interfaces/srv/set_control_mode.hpp"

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
    manual_cmd_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
        "/agri/manual_cmd_vel", 20,
        std::bind(&RowInspectorNode::onManualCmd, this, std::placeholders::_1));

    mode_srv_ = this->create_service<agri_rover_interfaces::srv::SetControlMode>(
        "/agri/set_control_mode",
        std::bind(&RowInspectorNode::onSetControlMode, this,
                  std::placeholders::_1, std::placeholders::_2));

    reset_sim_client_ = this->create_client<std_srvs::srv::Trigger>("/agri/reset_sim");
    reset_obs_client_ = this->create_client<std_srvs::srv::Trigger>("/agri/reset_observations");

    action_server_ = rclcpp_action::create_server<InspectAction>(
        this, "/agri/inspect_greenhouse",
        std::bind(&RowInspectorNode::handleGoal, this, std::placeholders::_1, std::placeholders::_2),
        std::bind(&RowInspectorNode::handleCancel, this, std::placeholders::_1),
        std::bind(&RowInspectorNode::handleAccepted, this, std::placeholders::_1));

    last_manual_time_ = this->now();
    mission_start_time_ = this->now();

    planMission(0, false);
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

    RCLCPP_INFO(this->get_logger(), "Row inspector controller started (mode=%s)",
                control_mode_.c_str());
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

  void planMission(uint8_t target_aisle, bool from_current_pose) {
    const Pose2D* start_ptr = from_current_pose ? &current_pose_ : nullptr;
    auto waypoints = generateInspectionPath(*world_, target_aisle, start_ptr, 0.16);
    tracker_->setPath(std::move(waypoints));
    avoider_->reset();
    progress_ratio_ = 0.0;
    active_aisle_ = (target_aisle == 0) ? 1 : target_aisle;
    mission_start_time_ = this->now();
    publishPlannedPath();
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
      if (traversed_points_.size() > 2500) {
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

    if (mode == "AUTO") {
      control_mode_ = "AUTO";
      if (mission_state_ == "COMPLETED" || mission_state_ == "IDLE") {
        planMission(0, true);
      }
      mission_state_ = "INSPECTING";
      res->success = true;
      res->current_mode = control_mode_;
      res->message = "Switched to autonomous inspection.";
    } else if (mode == "MANUAL") {
      control_mode_ = "MANUAL";
      mission_state_ = "MANUAL";
      abortActiveGoal("Interrupted by manual takeover.");
      res->success = true;
      res->current_mode = control_mode_;
      res->message = "Switched to manual teleoperation.";
    } else if (mode == "PAUSED") {
      control_mode_ = "PAUSED";
      mission_state_ = "PAUSED";
      res->success = true;
      res->current_mode = control_mode_;
      res->message = "Rover paused.";
    } else if (mode == "RESET") {
      abortActiveGoal("Reset requested.");
      traversed_points_.clear();
      current_pose_ = world_->startPose();
      planMission(0, false);
      control_mode_ = "AUTO";
      mission_state_ = "INSPECTING";
      if (reset_sim_client_->service_is_ready()) {
        auto trig = std::make_shared<std_srvs::srv::Trigger::Request>();
        reset_sim_client_->async_send_request(trig);
      }
      res->success = true;
      res->current_mode = control_mode_;
      res->message = "Simulation and mission reset.";
    } else {
      res->success = false;
      res->current_mode = control_mode_;
      res->message = "Unknown mode. Use AUTO, MANUAL, PAUSED, or RESET.";
    }
  }

  rclcpp_action::GoalResponse handleGoal(
      const rclcpp_action::GoalUUID&,
      std::shared_ptr<const InspectAction::Goal> goal) {
    const uint8_t max_aisle = static_cast<uint8_t>(world_->aisleCentersY().size());
    if (goal->target_aisle > max_aisle) {
      RCLCPP_WARN(this->get_logger(), "Rejected InspectGreenhouse goal for invalid aisle %u",
                  goal->target_aisle);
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

    planMission(goal->target_aisle, has_odom_);
    control_mode_ = "AUTO";
    mission_state_ = "INSPECTING";
    RCLCPP_INFO(this->get_logger(), "Accepted InspectGreenhouse goal (target_aisle=%u)",
                goal->target_aisle);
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

  void onControlStep() {
    std::lock_guard<std::mutex> lock(mutex_);
    geometry_msgs::msg::Twist cmd_msg;

    if (active_goal_ && active_goal_->is_canceling()) {
      auto result = std::make_shared<InspectAction::Result>();
      result->completed = false;
      result->scanned_plants = scanned_plants_;
      result->anomaly_count = dry_plants_ + diseased_plants_;
      result->elapsed_sec = (this->now() - mission_start_time_).seconds();
      result->summary = "Inspection goal canceled by client.";
      active_goal_->canceled(result);
      active_goal_.reset();
      control_mode_ = "PAUSED";
      mission_state_ = "PAUSED";
      cmd_pub_->publish(cmd_msg);
      return;
    }

    if (control_mode_ == "PAUSED") {
      mission_state_ = "PAUSED";
      cmd_pub_->publish(cmd_msg);
      return;
    }

    if (control_mode_ == "MANUAL") {
      mission_state_ = "MANUAL";
      if ((this->now() - last_manual_time_).seconds() <= 0.60) {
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

    // AUTO mode
    if (!has_odom_) {
      cmd_pub_->publish(cmd_msg);
      return;
    }

    const auto pursuit = tracker_->compute(current_pose_, current_vel_.linear);
    progress_ratio_ = pursuit.progress_ratio;
    active_aisle_ = pursuit.active_aisle;

    if (pursuit.reached_goal) {
      mission_state_ = "COMPLETED";
      cmd_pub_->publish(cmd_msg);
      if (active_goal_ && active_goal_->is_active()) {
        auto result = std::make_shared<InspectAction::Result>();
        result->completed = true;
        result->scanned_plants = scanned_plants_;
        result->anomaly_count = dry_plants_ + diseased_plants_;
        result->elapsed_sec = (this->now() - mission_start_time_).seconds();
        result->summary = "Greenhouse inspection completed.";
        active_goal_->succeed(result);
        active_goal_.reset();
      }
      return;
    }

    Twist2D final_cmd = pursuit.command;
    if (has_scan_) {
      const auto avoid = avoider_->evaluate(
          pursuit.command, pursuit.target_heading_error,
          latest_scan_.ranges, latest_scan_.angle_min,
          latest_scan_.angle_increment, latest_scan_.range_max);
      min_obstacle_distance_ = avoid.min_front_distance;
      final_cmd = avoid.command;
      if (avoid.state == AvoidanceState::Blocked) {
        mission_state_ = "BLOCKED";
      } else if (avoid.state == AvoidanceState::Avoiding) {
        mission_state_ = "AVOIDING";
      } else {
        mission_state_ = "INSPECTING";
      }
    } else {
      mission_state_ = "INSPECTING";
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
    msg.mission_state = mission_state_;
    msg.linear_velocity = current_vel_.linear;
    msg.angular_velocity = current_vel_.angular;
    msg.progress_ratio = progress_ratio_;
    msg.total_plants = total_plants_;
    msg.scanned_plants = scanned_plants_;
    msg.dry_plants = dry_plants_;
    msg.diseased_plants = diseased_plants_;
    msg.min_obstacle_distance = min_obstacle_distance_;
    msg.active_aisle = active_aisle_;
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

  std::mutex mutex_;
  Pose2D current_pose_;
  Twist2D current_vel_;
  Twist2D manual_cmd_;
  rclcpp::Time last_manual_time_;
  rclcpp::Time mission_start_time_;
  bool has_odom_{false};
  bool has_scan_{false};
  sensor_msgs::msg::LaserScan latest_scan_;
  std::vector<Pose2D> traversed_points_;
  std::vector<agri_rover_interfaces::msg::ObstacleInfo> dynamic_obstacles_;

  std::string control_mode_{"AUTO"};
  std::string mission_state_{"INSPECTING"};
  double progress_ratio_{0.0};
  double min_obstacle_distance_{6.5};
  uint8_t active_aisle_{1};
  uint32_t total_plants_{48};
  uint32_t scanned_plants_{0};
  uint32_t dry_plants_{0};
  uint32_t diseased_plants_{0};

  std::shared_ptr<GoalHandleInspect> active_goal_;

  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr planned_path_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr traversed_path_pub_;
  rclcpp::Publisher<agri_rover_interfaces::msg::RoverTelemetry>::SharedPtr telemetry_pub_;

  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Subscription<agri_rover_interfaces::msg::CropObservationArray>::SharedPtr crop_sub_;
  rclcpp::Subscription<agri_rover_interfaces::msg::ObstacleArray>::SharedPtr obs_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr manual_cmd_sub_;

  rclcpp::Service<agri_rover_interfaces::srv::SetControlMode>::SharedPtr mode_srv_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr reset_sim_client_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr reset_obs_client_;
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
