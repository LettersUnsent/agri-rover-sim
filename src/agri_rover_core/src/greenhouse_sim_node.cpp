#include "agri_rover_core/diff_drive_model.hpp"
#include "agri_rover_core/greenhouse_world.hpp"

#include "agri_rover_interfaces/msg/crop_observation.hpp"
#include "agri_rover_interfaces/msg/crop_observation_array.hpp"
#include "agri_rover_interfaces/msg/obstacle_array.hpp"
#include "agri_rover_interfaces/msg/obstacle_info.hpp"
#include "agri_rover_interfaces/srv/manage_obstacle.hpp"

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_ros/transform_broadcaster.h>
#include <visualization_msgs/msg/marker.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include <chrono>
#include <cmath>
#include <memory>
#include <string>
#include <vector>

using namespace std::chrono_literals;

namespace agri_rover {

class GreenhouseSimNode : public rclcpp::Node {
public:
  GreenhouseSimNode() : Node("greenhouse_sim_node") {
    declareParameters();
    loadConfig();

    world_ = std::make_unique<GreenhouseWorld>(world_cfg_);
    model_ = std::make_unique<DiffDriveModel>(drive_limits_);
    model_->reset(world_->startPose());

    // Place one default demo crate in aisle 1 so obstacle avoidance is visible shortly after startup.
    if (this->get_parameter("spawn_initial_obstacle").as_bool()) {
      const auto aisles = world_->aisleCentersY();
      if (!aisles.empty()) {
        world_->addObstacle(7.6, aisles[0] + 0.14, 0.28);
      }
    }

    odom_pub_ = this->create_publisher<nav_msgs::msg::Odometry>("/odom", 20);
    scan_pub_ = this->create_publisher<sensor_msgs::msg::LaserScan>("/scan", rclcpp::SensorDataQoS());
    joint_pub_ = this->create_publisher<sensor_msgs::msg::JointState>("/joint_states", 20);
    crop_map_pub_ = this->create_publisher<agri_rover_interfaces::msg::CropObservationArray>(
        "/agri/crop_map", 10);
    crop_event_pub_ = this->create_publisher<agri_rover_interfaces::msg::CropObservation>(
        "/agri/crop_observation", 20);
    obstacle_pub_ = this->create_publisher<agri_rover_interfaces::msg::ObstacleArray>(
        "/agri/obstacles", 10);
    marker_pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>(
        "/agri/world_markers", 10);

    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

    cmd_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
        "/cmd_vel", 20,
        std::bind(&GreenhouseSimNode::onCmdVel, this, std::placeholders::_1));

    manage_obs_srv_ = this->create_service<agri_rover_interfaces::srv::ManageObstacle>(
        "/agri/manage_obstacle",
        std::bind(&GreenhouseSimNode::onManageObstacle, this,
                  std::placeholders::_1, std::placeholders::_2));

    reset_sim_srv_ = this->create_service<std_srvs::srv::Trigger>(
        "/agri/reset_sim",
        std::bind(&GreenhouseSimNode::onResetSim, this,
                  std::placeholders::_1, std::placeholders::_2));

    reset_obs_srv_ = this->create_service<std_srvs::srv::Trigger>(
        "/agri/reset_observations",
        std::bind(&GreenhouseSimNode::onResetObservations, this,
                  std::placeholders::_1, std::placeholders::_2));

    last_cmd_time_ = this->now();
    last_physics_time_ = this->now();

    physics_timer_ = this->create_wall_timer(
        20ms, std::bind(&GreenhouseSimNode::onPhysicsStep, this));
    sensor_timer_ = this->create_wall_timer(
        66ms, std::bind(&GreenhouseSimNode::onSensorStep, this));
    marker_timer_ = this->create_wall_timer(
        250ms, std::bind(&GreenhouseSimNode::publishWorldMarkers, this));

    RCLCPP_INFO(this->get_logger(),
                "Greenhouse simulator ready (%.1fm x %.1fm, %zu plants)",
                world_cfg_.width, world_cfg_.height, world_->plants().size());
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
    this->declare_parameter("greenhouse.plants_per_side", 8);
    this->declare_parameter("greenhouse.plant_sensor_range", 1.65);
    this->declare_parameter("greenhouse.random_seed", 42);
    this->declare_parameter("rover.radius", 0.26);
    this->declare_parameter("rover.max_linear_vel", 0.95);
    this->declare_parameter("rover.max_angular_vel", 1.85);
    this->declare_parameter("lidar.num_beams", 180);
    this->declare_parameter("lidar.range_max", 6.50);
    this->declare_parameter("lidar.noise_stddev", 0.012);
    this->declare_parameter("spawn_initial_obstacle", false);
  }

  void loadConfig() {
    world_cfg_.width = this->get_parameter("greenhouse.width").as_double();
    world_cfg_.height = this->get_parameter("greenhouse.height").as_double();
    world_cfg_.bed_x_min = this->get_parameter("greenhouse.bed_x_min").as_double();
    world_cfg_.bed_x_max = this->get_parameter("greenhouse.bed_x_max").as_double();
    world_cfg_.bed_width = this->get_parameter("greenhouse.bed_width").as_double();
    world_cfg_.aisle_width = this->get_parameter("greenhouse.aisle_width").as_double();
    world_cfg_.num_beds = static_cast<uint8_t>(this->get_parameter("greenhouse.num_beds").as_int());
    world_cfg_.plants_per_side =
        static_cast<uint8_t>(this->get_parameter("greenhouse.plants_per_side").as_int());
    world_cfg_.plant_sensor_range = this->get_parameter("greenhouse.plant_sensor_range").as_double();
    world_cfg_.rover_radius = this->get_parameter("rover.radius").as_double();
    world_cfg_.random_seed =
        static_cast<uint32_t>(this->get_parameter("greenhouse.random_seed").as_int());
    current_seed_ = world_cfg_.random_seed;

    drive_limits_.max_linear_vel = this->get_parameter("rover.max_linear_vel").as_double();
    drive_limits_.max_angular_vel = this->get_parameter("rover.max_angular_vel").as_double();

    lidar_cfg_.num_beams = static_cast<int>(this->get_parameter("lidar.num_beams").as_int());
    lidar_cfg_.range_max = this->get_parameter("lidar.range_max").as_double();
    lidar_cfg_.noise_stddev = this->get_parameter("lidar.noise_stddev").as_double();
  }

  void onCmdVel(const geometry_msgs::msg::Twist::SharedPtr msg) {
    latest_cmd_.linear = msg->linear.x;
    latest_cmd_.angular = msg->angular.z;
    last_cmd_time_ = this->now();
  }

  void onManageObstacle(
      const std::shared_ptr<agri_rover_interfaces::srv::ManageObstacle::Request> req,
      std::shared_ptr<agri_rover_interfaces::srv::ManageObstacle::Response> res) {
    using Srv = agri_rover_interfaces::srv::ManageObstacle;
    if (req->action == Srv::Request::ACTION_ADD) {
      const double radius = req->radius > 0.05 ? req->radius : 0.28;
      const auto pose = model_->pose();
      const double dist_to_rover = std::hypot(req->x - pose.x, req->y - pose.y);
      if (dist_to_rover < world_cfg_.rover_radius + radius + 0.14) {
        res->success = false;
        res->obstacle_id = 0;
        res->active_count = static_cast<uint32_t>(world_->obstacles().size());
        res->message = "Placement too close to the rover.";
        return;
      }
      const uint32_t id = world_->addObstacle(req->x, req->y, radius);
      res->success = true;
      res->obstacle_id = id;
      res->active_count = static_cast<uint32_t>(world_->obstacles().size());
      res->message = "Obstacle added.";
    } else if (req->action == Srv::Request::ACTION_REMOVE_NEAREST) {
      const auto removed = world_->removeNearestObstacle(req->x, req->y, 0.95);
      res->success = removed.has_value();
      res->obstacle_id = removed.value_or(0);
      res->active_count = static_cast<uint32_t>(world_->obstacles().size());
      res->message = removed.has_value() ? "Obstacle removed." : "No obstacle near target point.";
    } else if (req->action == Srv::Request::ACTION_CLEAR_ALL) {
      world_->clearObstacles();
      res->success = true;
      res->obstacle_id = 0;
      res->active_count = 0;
      res->message = "All dynamic obstacles cleared.";
    } else {
      res->success = false;
      res->message = "Unsupported obstacle action.";
    }

    publishObstacles(this->now());
    publishWorldMarkers();
  }

  void onResetSim(const std::shared_ptr<std_srvs::srv::Trigger::Request>,
                  std::shared_ptr<std_srvs::srv::Trigger::Response> res) {
    current_seed_ += 7;
    world_->resetPlants(current_seed_);
    world_->clearObstacles();
    model_->reset(world_->startPose());
    latest_cmd_ = Twist2D{0.0, 0.0};

    const auto stamp = this->now();
    publishCropMap(stamp);
    publishObstacles(stamp);
    publishWorldMarkers();

    res->success = true;
    res->message = "Greenhouse simulation reset.";
  }

  void onResetObservations(const std::shared_ptr<std_srvs::srv::Trigger::Request>,
                           std::shared_ptr<std_srvs::srv::Trigger::Response> res) {
    world_->resetObservations();
    publishCropMap(this->now());
    publishWorldMarkers();
    res->success = true;
    res->message = "Crop observations cleared.";
  }

  void onPhysicsStep() {
    const auto now = this->now();
    double dt = (now - last_physics_time_).seconds();
    last_physics_time_ = now;
    if (dt <= 0.0 || dt > 0.15) {
      dt = 0.02;
    }

    Twist2D cmd = latest_cmd_;
    if ((now - last_cmd_time_).seconds() > 0.55) {
      cmd = Twist2D{0.0, 0.0};
    }

    model_->step(cmd, dt);
    Pose2D pose = model_->pose();
    if (world_->resolveCollision(pose, world_cfg_.rover_radius)) {
      model_->setPose(pose);
      model_->halt();
    }

    publishOdometryAndTf(now);
    publishJointStates(now);

    const auto newly_scanned = world_->scanNearbyPlants(model_->pose());
    if (!newly_scanned.empty()) {
      for (size_t idx : newly_scanned) {
        crop_event_pub_->publish(toCropMsg(world_->plants()[idx], now));
      }
      publishCropMap(now);
    }
  }

  void onSensorStep() {
    const auto now = this->now();
    publishLaserScan(now);
    publishCropMap(now);
    publishObstacles(now);
  }

  void publishOdometryAndTf(const rclcpp::Time& now) {
    const auto& pose = model_->pose();
    const auto& vel = model_->velocity();

    tf2::Quaternion q;
    q.setRPY(0.0, 0.0, pose.yaw);

    // map -> odom (identity in this simulator)
    geometry_msgs::msg::TransformStamped map_to_odom;
    map_to_odom.header.stamp = now;
    map_to_odom.header.frame_id = "map";
    map_to_odom.child_frame_id = "odom";
    map_to_odom.transform.rotation.w = 1.0;
    tf_broadcaster_->sendTransform(map_to_odom);

    // odom -> base_link
    geometry_msgs::msg::TransformStamped odom_to_base;
    odom_to_base.header.stamp = now;
    odom_to_base.header.frame_id = "odom";
    odom_to_base.child_frame_id = "base_link";
    odom_to_base.transform.translation.x = pose.x;
    odom_to_base.transform.translation.y = pose.y;
    odom_to_base.transform.translation.z = 0.0;
    odom_to_base.transform.rotation.x = q.x();
    odom_to_base.transform.rotation.y = q.y();
    odom_to_base.transform.rotation.z = q.z();
    odom_to_base.transform.rotation.w = q.w();
    tf_broadcaster_->sendTransform(odom_to_base);

    nav_msgs::msg::Odometry odom;
    odom.header.stamp = now;
    odom.header.frame_id = "odom";
    odom.child_frame_id = "base_link";
    odom.pose.pose.position.x = pose.x;
    odom.pose.pose.position.y = pose.y;
    odom.pose.pose.orientation = odom_to_base.transform.rotation;
    odom.twist.twist.linear.x = vel.linear;
    odom.twist.twist.angular.z = vel.angular;
    odom_pub_->publish(odom);
  }

  void publishJointStates(const rclcpp::Time& now) {
    sensor_msgs::msg::JointState js;
    js.header.stamp = now;
    js.name = {"left_wheel_joint", "right_wheel_joint"};
    js.position = {model_->leftWheelAngle(), model_->rightWheelAngle()};
    joint_pub_->publish(js);
  }

  void publishLaserScan(const rclcpp::Time& now) {
    sensor_msgs::msg::LaserScan scan;
    scan.header.stamp = now;
    scan.header.frame_id = "laser_link";
    scan.angle_min = static_cast<float>(lidar_cfg_.angle_min);
    scan.angle_max = static_cast<float>(lidar_cfg_.angle_max);
    scan.angle_increment = static_cast<float>(
        (lidar_cfg_.angle_max - lidar_cfg_.angle_min) /
        static_cast<double>(std::max(1, lidar_cfg_.num_beams - 1)));
    scan.time_increment = 0.0f;
    scan.scan_time = 0.066f;
    scan.range_min = static_cast<float>(lidar_cfg_.range_min);
    scan.range_max = static_cast<float>(lidar_cfg_.range_max);
    scan.ranges = world_->computeLaserScan(model_->pose(), lidar_cfg_, true);
    scan_pub_->publish(scan);
  }

  agri_rover_interfaces::msg::CropObservation toCropMsg(
      const CropPlant& plant, const rclcpp::Time& now) const {
    agri_rover_interfaces::msg::CropObservation msg;
    msg.plant_id = plant.id;
    msg.row_index = plant.row_index;
    msg.x = plant.x;
    msg.y = plant.y;
    msg.status = static_cast<uint8_t>(plant.observed_status);
    msg.health_score = plant.health_score;
    msg.moisture_pct = plant.moisture_pct;
    msg.temperature_c = plant.temperature_c;
    msg.stamp = now;
    return msg;
  }

  void publishCropMap(const rclcpp::Time& now) {
    agri_rover_interfaces::msg::CropObservationArray arr;
    arr.header.stamp = now;
    arr.header.frame_id = "map";
    arr.observations.reserve(world_->plants().size());
    for (const auto& p : world_->plants()) {
      arr.observations.push_back(toCropMsg(p, now));
    }
    crop_map_pub_->publish(arr);
  }

  void publishObstacles(const rclcpp::Time& now) {
    agri_rover_interfaces::msg::ObstacleArray arr;
    arr.header.stamp = now;
    arr.header.frame_id = "map";
    for (const auto& o : world_->obstacles()) {
      agri_rover_interfaces::msg::ObstacleInfo info;
      info.obstacle_id = o.id;
      info.x = o.x;
      info.y = o.y;
      info.radius = o.radius;
      info.is_dynamic = true;
      arr.obstacles.push_back(info);
    }
    obstacle_pub_->publish(arr);
  }

  void publishWorldMarkers() {
    const auto now = this->now();
    visualization_msgs::msg::MarkerArray array;

    auto makeMarker = [&](const std::string& ns, int id, int type) {
      visualization_msgs::msg::Marker m;
      m.header.frame_id = "map";
      m.header.stamp = now;
      m.ns = ns;
      m.id = id;
      m.type = type;
      m.action = visualization_msgs::msg::Marker::ADD;
      m.pose.orientation.w = 1.0;
      return m;
    };

    // Greenhouse perimeter walls
    const double W = world_cfg_.width;
    const double H = world_cfg_.height;
    const double wall_t = 0.08;
    const double wall_h = 0.45;
    struct WallSpec { double x; double y; double sx; double sy; };
    const WallSpec walls[4] = {
        {W * 0.5, -wall_t * 0.5, W + wall_t * 2.0, wall_t},
        {W * 0.5, H + wall_t * 0.5, W + wall_t * 2.0, wall_t},
        {-wall_t * 0.5, H * 0.5, wall_t, H},
        {W + wall_t * 0.5, H * 0.5, wall_t, H},
    };
    for (int i = 0; i < 4; ++i) {
      auto m = makeMarker("walls", i, visualization_msgs::msg::Marker::CUBE);
      m.pose.position.x = walls[i].x;
      m.pose.position.y = walls[i].y;
      m.pose.position.z = wall_h * 0.5;
      m.scale.x = walls[i].sx;
      m.scale.y = walls[i].sy;
      m.scale.z = wall_h;
      m.color.r = 0.58f;
      m.color.g = 0.58f;
      m.color.b = 0.54f;
      m.color.a = 0.55f;
      array.markers.push_back(m);
    }

    // Raised crop beds
    int bed_id = 0;
    for (const auto& bed : world_->cropBeds()) {
      auto m = makeMarker("crop_beds", bed_id++, visualization_msgs::msg::Marker::CUBE);
      m.pose.position.x = 0.5 * (bed.x_min + bed.x_max);
      m.pose.position.y = 0.5 * (bed.y_min + bed.y_max);
      m.pose.position.z = 0.14;
      m.scale.x = bed.x_max - bed.x_min;
      m.scale.y = bed.y_max - bed.y_min;
      m.scale.z = 0.28;
      m.color.r = 0.78f;
      m.color.g = 0.83f;
      m.color.b = 0.75f;
      m.color.a = 0.92f;
      array.markers.push_back(m);
    }

    // Plants colored by observed health status
    for (const auto& p : world_->plants()) {
      auto m = makeMarker("plants", static_cast<int>(p.id), visualization_msgs::msg::Marker::SPHERE);
      m.pose.position.x = p.x;
      m.pose.position.y = p.y;
      m.pose.position.z = 0.38;
      m.scale.x = 0.26;
      m.scale.y = 0.26;
      m.scale.z = 0.22;
      m.color.a = 0.96f;
      switch (p.observed_status) {
        case CropStatus::Healthy:
          m.color.r = 0.30f; m.color.g = 0.49f; m.color.b = 0.35f; break;
        case CropStatus::Dry:
          m.color.r = 0.78f; m.color.g = 0.54f; m.color.b = 0.18f; break;
        case CropStatus::Diseased:
          m.color.r = 0.73f; m.color.g = 0.29f; m.color.b = 0.24f; break;
        case CropStatus::Unscanned:
        default:
          m.color.r = 0.72f; m.color.g = 0.76f; m.color.b = 0.71f; break;
      }
      array.markers.push_back(m);
    }

    // Dynamic obstacles (update active slots and delete stale slots without flickering)
    const auto& obstacles = world_->obstacles();
    for (size_t i = 0; i < obstacles.size(); ++i) {
      auto m = makeMarker("dynamic_obstacles", static_cast<int>(i),
                          visualization_msgs::msg::Marker::CYLINDER);
      m.pose.position.x = obstacles[i].x;
      m.pose.position.y = obstacles[i].y;
      m.pose.position.z = 0.24;
      m.scale.x = obstacles[i].radius * 2.0;
      m.scale.y = obstacles[i].radius * 2.0;
      m.scale.z = 0.48;
      m.color.r = 0.68f;
      m.color.g = 0.37f;
      m.color.b = 0.27f;
      m.color.a = 0.92f;
      array.markers.push_back(m);
    }
    for (size_t i = obstacles.size(); i < last_obstacle_marker_count_; ++i) {
      visualization_msgs::msg::Marker del;
      del.header.frame_id = "map";
      del.header.stamp = now;
      del.ns = "dynamic_obstacles";
      del.id = static_cast<int>(i);
      del.action = visualization_msgs::msg::Marker::DELETE;
      array.markers.push_back(del);
    }
    last_obstacle_marker_count_ = obstacles.size();

    marker_pub_->publish(array);
  }

  GreenhouseConfig world_cfg_;
  DiffDriveLimits drive_limits_;
  LidarConfig lidar_cfg_;
  uint32_t current_seed_{42};

  std::unique_ptr<GreenhouseWorld> world_;
  std::unique_ptr<DiffDriveModel> model_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

  Twist2D latest_cmd_;
  rclcpp::Time last_cmd_time_;
  rclcpp::Time last_physics_time_;
  size_t last_obstacle_marker_count_{0};

  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr scan_pub_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_pub_;
  rclcpp::Publisher<agri_rover_interfaces::msg::CropObservationArray>::SharedPtr crop_map_pub_;
  rclcpp::Publisher<agri_rover_interfaces::msg::CropObservation>::SharedPtr crop_event_pub_;
  rclcpp::Publisher<agri_rover_interfaces::msg::ObstacleArray>::SharedPtr obstacle_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;

  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;
  rclcpp::Service<agri_rover_interfaces::srv::ManageObstacle>::SharedPtr manage_obs_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reset_sim_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reset_obs_srv_;

  rclcpp::TimerBase::SharedPtr physics_timer_;
  rclcpp::TimerBase::SharedPtr sensor_timer_;
  rclcpp::TimerBase::SharedPtr marker_timer_;
};

}  // namespace agri_rover

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<agri_rover::GreenhouseSimNode>());
  rclcpp::shutdown();
  return 0;
}
