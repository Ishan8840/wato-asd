#ifndef PLANNER_NODE_HPP_
#define PLANNER_NODE_HPP_

#include <vector>
#include <queue>
#include <unordered_map>
#include <cmath>
#include <optional>

#include "rclcpp/rclcpp.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "nav_msgs/msg/path.hpp"
#include "geometry_msgs/msg/point_stamped.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"

// ------------------- A* Helper Structures -------------------
struct CellIndex {
    int x;
    int y;
    CellIndex(int xx, int yy) : x(xx), y(yy) {}
    CellIndex() : x(0), y(0) {}

    bool operator==(const CellIndex &other) const {
        return (x == other.x && y == other.y);
    }
    bool operator!=(const CellIndex &other) const {
        return (x != other.x || y != other.y);
    }
};

// Hash function for CellIndex (required for std::unordered_map)
struct CellIndexHash {
    std::size_t operator()(const CellIndex &idx) const {
        return std::hash<int>()(idx.x) ^ (std::hash<int>()(idx.y) << 1);
    }
};

// A* Node
struct AStarNode {
    CellIndex index;
    double f_score; 
    AStarNode(CellIndex idx, double f) : index(idx), f_score(f) {}
};

// Priority Queue Comparator (Lowest f_score floats to top)
struct CompareF {
    bool operator()(const AStarNode &a, const AStarNode &b) {
        return a.f_score > b.f_score; 
    }
};

// ------------------- Planner Node Class -------------------
class PlannerNode : public rclcpp::Node {
public:
    PlannerNode();

private:
    enum class State { WAITING_FOR_GOAL, WAITING_FOR_ROBOT_TO_REACH_GOAL };

    // --- Callbacks ---
    void mapCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg);
    void goalCallback(const geometry_msgs::msg::PointStamped::SharedPtr msg);
    void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg);
    void timerCallback();

    // --- Core Logic ---
    void planPath();
    bool isValid(const CellIndex &idx);
    std::vector<CellIndex> getNeighbors(const CellIndex &current);
    double heuristic(const CellIndex &a, const CellIndex &b);
    
    // --- Utils ---
    CellIndex worldToGrid(double x, double y);
    geometry_msgs::msg::PoseStamped gridToPose(const CellIndex &index);

    // --- ROS Variables ---
    rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
    rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr goal_sub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
    rclcpp::TimerBase::SharedPtr timer_;

    // --- State Variables ---
    State state_;
    nav_msgs::msg::OccupancyGrid current_map_;
    geometry_msgs::msg::PointStamped current_goal_;
    geometry_msgs::msg::Pose robot_pose_;
    
    // Flags
    bool map_received_ = false;
    bool goal_received_ = false;
    bool odom_received_ = false;
};

#endif // PLANNER_NODE_HPP_