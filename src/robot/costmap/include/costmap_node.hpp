#ifndef COSTMAP_NODE_HPP_
#define COSTMAP_NODE_HPP_

#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"

#include "costmap_core.hpp"

class CostmapNode : public rclcpp::Node {
public:
  CostmapNode();

private:
  void lidarCallback(const sensor_msgs::msg::LaserScan::SharedPtr msg);
  nav_msgs::msg::OccupancyGrid buildCostmap(const sensor_msgs::msg::LaserScan &scan);
  void inflate(std::vector<int8_t> &data, int width, int height, int radius_cells);

  robot::CostmapCore costmap_;

  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr lidar_sub_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr costmap_pub_;

  // Costmap params
  double resolution_ = 0.1;
  double size_m_ = 20.0;
  double inflation_m_ = 1.5;
  std::string frame_id_ = "base_link";
};

#endif
