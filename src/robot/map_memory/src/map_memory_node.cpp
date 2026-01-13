#include <cmath>
#include <algorithm>

#include "map_memory_node.hpp"

MapMemoryNode::MapMemoryNode() : Node("map_memory")
{
  costmap_sub_ = this->create_subscription<nav_msgs::msg::OccupancyGrid>(
    "/costmap", 10,
    std::bind(&MapMemoryNode::costmapCallback, this, std::placeholders::_1));

  odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
    "/odom/filtered", 10,
    std::bind(&MapMemoryNode::odomCallback, this, std::placeholders::_1));

  map_pub_ = this->create_publisher<nav_msgs::msg::OccupancyGrid>("/map", 10);

  timer_ = this->create_wall_timer(
    std::chrono::duration<double>(timer_period_s_),
    std::bind(&MapMemoryNode::timerCallback, this));

  initGlobalMap();
  map_pub_->publish(global_map_); // publish once on startup
  RCLCPP_INFO(this->get_logger(), "MapMemoryNode started: /costmap + /odom/filtered -> /map");
}

void MapMemoryNode::initGlobalMap()
{
  const int width = static_cast<int>(std::round(map_size_m_ / map_resolution_));
  const int height = static_cast<int>(std::round(map_size_m_ / map_resolution_));

  global_map_.header.stamp = this->get_clock()->now();
  global_map_.header.frame_id = map_frame_id_;

  global_map_.info.resolution = map_resolution_;
  global_map_.info.width = width;
  global_map_.info.height = height;

  global_map_.info.origin.position.x = -map_size_m_ / 2.0;
  global_map_.info.origin.position.y = -map_size_m_ / 2.0;
  global_map_.info.origin.position.z = 0.0;
  global_map_.info.origin.orientation.w = 1.0;

  global_map_.data.assign(width * height, -1); // unknown
  global_map_initialized_ = true;
}

void MapMemoryNode::costmapCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
{
  latest_costmap_ = *msg;
  costmap_updated_ = true;
}

void MapMemoryNode::odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg)
{
  robot_x_ = msg->pose.pose.position.x;
  robot_y_ = msg->pose.pose.position.y;

  const auto &q = msg->pose.pose.orientation;
  robot_yaw_ = yawFromQuat(q.x, q.y, q.z, q.w);

  if (!have_odom_) {
    have_odom_ = true;
    last_fuse_x_ = robot_x_;
    last_fuse_y_ = robot_y_;
  }
}

double MapMemoryNode::yawFromQuat(double x, double y, double z, double w) const
{
  const double siny_cosp = 2.0 * (w * z + x * y);
  const double cosy_cosp = 1.0 - 2.0 * (y * y + z * z);
  return std::atan2(siny_cosp, cosy_cosp);
}

void MapMemoryNode::timerCallback()
{
  if (!global_map_initialized_ || !have_odom_ || !latest_costmap_.has_value()) return;

  const double dx = robot_x_ - last_fuse_x_;
  const double dy = robot_y_ - last_fuse_y_;
  const double dist = std::sqrt(dx * dx + dy * dy);

  if (dist < fuse_distance_m_) return;
  if (!costmap_updated_) return;

  fuseLatestCostmap();

  last_fuse_x_ = robot_x_;
  last_fuse_y_ = robot_y_;
  costmap_updated_ = false;

  global_map_.header.stamp = this->get_clock()->now();
  map_pub_->publish(global_map_);

  RCLCPP_INFO(this->get_logger(), "Fused costmap into global map (moved %.2fm)", dist);
}

void MapMemoryNode::fuseLatestCostmap()
{
  const auto &cm = *latest_costmap_;
  const int cm_w = static_cast<int>(cm.info.width);
  const int cm_h = static_cast<int>(cm.info.height);
  const double cm_res = cm.info.resolution;
  const double cm_ox = cm.info.origin.position.x;
  const double cm_oy = cm.info.origin.position.y;

  const int gm_w = static_cast<int>(global_map_.info.width);
  const int gm_h = static_cast<int>(global_map_.info.height);
  const double gm_res = global_map_.info.resolution;
  const double gm_ox = global_map_.info.origin.position.x;
  const double gm_oy = global_map_.info.origin.position.y;

  const double c = std::cos(robot_yaw_);
  const double s = std::sin(robot_yaw_);

  for (int y = 0; y < cm_h; y++) {
    for (int x = 0; x < cm_w; x++) {
      const int idx = y * cm_w + x;
      const int8_t v = cm.data[idx];
      if (v < 0) continue; // unknown -> don't overwrite global

      // cell center in robot frame (costmap local frame)
      const double xr = cm_ox + (x + 0.5) * cm_res;
      const double yr = cm_oy + (y + 0.5) * cm_res;

      // transform into global frame using odom pose (x,y,yaw)
      const double xg = robot_x_ + (c * xr - s * yr);
      const double yg = robot_y_ + (s * xr + c * yr);

      const int gx = static_cast<int>(std::floor((xg - gm_ox) / gm_res));
      const int gy = static_cast<int>(std::floor((yg - gm_oy) / gm_res));
      if (gx < 0 || gx >= gm_w || gy < 0 || gy >= gm_h) continue;

      global_map_.data[gy * gm_w + gx] = v; // overwrite known
    }
  }
}

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<MapMemoryNode>());
  rclcpp::shutdown();
  return 0;
}
