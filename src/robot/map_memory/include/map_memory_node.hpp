#ifndef MAP_MEMORY_NODE_HPP_
#define MAP_MEMORY_NODE_HPP_

#include <optional>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/odometry.hpp"

class MapMemoryNode : public rclcpp::Node {
public:
  MapMemoryNode();

private:
  // Callbacks
  void costmapCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg);
  void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg);
  void timerCallback();

  // Helpers
  void initGlobalMap();
  void fuseLatestCostmap();
  double yawFromQuat(double x, double y, double z, double w) const;

  // ROS constructs
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr costmap_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr map_pub_;
  rclcpp::TimerBase::SharedPtr timer_;

  // Data
  std::optional<nav_msgs::msg::OccupancyGrid> latest_costmap_;
  bool costmap_updated_ = false;

  bool have_odom_ = false;
  double robot_x_ = 0.0;
  double robot_y_ = 0.0;
  double robot_yaw_ = 0.0;

  double last_fuse_x_ = 0.0;
  double last_fuse_y_ = 0.0;

  nav_msgs::msg::OccupancyGrid global_map_;
  bool global_map_initialized_ = false;

  // Params (tune freely)
  double fuse_distance_m_ = 1.5;     // fuse only after moving this far
  double timer_period_s_ = 1.0;      // fuse check frequency

  // Global map geometry
  double map_resolution_ = 0.2;      // meters/cell (coarser than costmap)
  double map_size_m_ = 80.0;         // global map width/height in meters
  std::string map_frame_id_ = "odom"; // publish frame
};

#endif
