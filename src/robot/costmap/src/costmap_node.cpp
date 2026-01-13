#include <cmath>
#include <algorithm>

#include "costmap_node.hpp"

CostmapNode::CostmapNode()
: Node("costmap"),
  costmap_(robot::CostmapCore(this->get_logger()))
{
  // Subscriber: /lidar
  lidar_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
    "/lidar", rclcpp::QoS(rclcpp::KeepLast(10)).reliable(),
    std::bind(&CostmapNode::lidarCallback, this, std::placeholders::_1));

  // Publisher: /costmap
  costmap_pub_ = this->create_publisher<nav_msgs::msg::OccupancyGrid>("/costmap", 10);

  RCLCPP_INFO(this->get_logger(), "CostmapNode started: /lidar -> /costmap");
}

void CostmapNode::lidarCallback(const sensor_msgs::msg::LaserScan::SharedPtr msg)
{
  auto grid = buildCostmap(*msg);
  costmap_pub_->publish(grid);
}

nav_msgs::msg::OccupancyGrid CostmapNode::buildCostmap(const sensor_msgs::msg::LaserScan &scan)
{
  nav_msgs::msg::OccupancyGrid grid;
  grid.header.stamp = this->get_clock()->now();
  grid.header.frame_id = frame_id_;

  const int width = static_cast<int>(std::round(size_m_ / resolution_));
  const int height = static_cast<int>(std::round(size_m_ / resolution_));

  grid.info.resolution = resolution_;
  grid.info.width = width;
  grid.info.height = height;

  // Centered on robot: origin is bottom-left
  grid.info.origin.position.x = -size_m_ / 2.0;
  grid.info.origin.position.y = -size_m_ / 2.0;
  grid.info.origin.position.z = 0.0;
  grid.info.origin.orientation.w = 1.0;

  std::vector<int8_t> data(width * height, 0);

  // Mark obstacle endpoints as occupied
  for (size_t i = 0; i < scan.ranges.size(); i++) {
    const float r = scan.ranges[i];
    if (!std::isfinite(r)) continue;
    if (r <= scan.range_min || r >= scan.range_max) continue;

    const double angle = scan.angle_min + static_cast<double>(i) * scan.angle_increment;
    const double x = static_cast<double>(r) * std::cos(angle);
    const double y = static_cast<double>(r) * std::sin(angle);

    const int gx = static_cast<int>(std::floor((x - grid.info.origin.position.x) / resolution_));
    const int gy = static_cast<int>(std::floor((y - grid.info.origin.position.y) / resolution_));

    if (gx < 0 || gx >= width || gy < 0 || gy >= height) continue;

    data[gy * width + gx] = 100;
  }

  // Inflate occupied cells (binary inflation)
  const int radius_cells = static_cast<int>(std::ceil(inflation_m_ / resolution_));
  inflate(data, width, height, radius_cells);

  grid.data = std::move(data);
  return grid;
}

void CostmapNode::inflate(std::vector<int8_t> &data, int width, int height, int radius_cells)
{
  if (radius_cells <= 0) return;

  // We work on a copy to avoid reading our own inflation as a real wall
  std::vector<int8_t> out = data;

  for (int y = 0; y < height; y++) {
    for (int x = 0; x < width; x++) {
      // Only inflate from REAL obstacles (100)
      // Check 'data' (original), not 'out'
      if (data[y * width + x] != 100) continue;

      for (int dy = -radius_cells; dy <= radius_cells; dy++) {
        for (int dx = -radius_cells; dx <= radius_cells; dx++) {
          const int nx = x + dx;
          const int ny = y + dy;

          // Bounds check
          if (nx < 0 || nx >= width || ny < 0 || ny >= height) continue;

          // Euclidean Distance
          const double dist = std::hypot(dx, dy);

          if (dist <= radius_cells) {
            // Gradient Logic: 100 at center, 0 at edge
            int cost = static_cast<int>(100.0 * (1.0 - (dist / radius_cells)));
            
            // Safety: Don't lower the cost if it's already higher (e.g., another wall)
            if (cost > out[ny * width + nx]) {
              out[ny * width + nx] = static_cast<int8_t>(cost);
            }
          }
        }
      }
    }
  }

  data = std::move(out);
}

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<CostmapNode>());
  rclcpp::shutdown();
  return 0;
}
