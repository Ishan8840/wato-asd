#ifndef CONTROL_NODE_HPP_
#define CONTROL_NODE_HPP_

#include "rclcpp/rclcpp.hpp"
#include "nav_msgs/msg/path.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include <cmath>
#include <optional>

class ControlNode : public rclcpp::Node {
public:
    ControlNode();

private:
    // --- Callbacks ---
    void pathCallback(const nav_msgs::msg::Path::SharedPtr msg);
    void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg);
    void controlLoop();

    // --- Helper Functions ---
    // Finds the point on the path that is 'lookahead_dist' away from the robot
    std::optional<geometry_msgs::msg::Point> findLookaheadPoint();
    
    // Converts Quaternion to Yaw (Heading)
    double extractYaw(const geometry_msgs::msg::Quaternion &quat);

    // --- ROS Variables ---
    rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr path_sub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;
    rclcpp::TimerBase::SharedPtr timer_;

    // --- State Variables ---
    nav_msgs::msg::Path latest_path_;
    nav_msgs::msg::Odometry robot_odom_;
    bool path_received_ = false;
    bool odom_received_ = false;

    // --- Tuning Parameters ---
    double lookahead_distance_ = 1.0; // Distance to "aim" at
    double linear_speed_ = 0.5;       // Constant forward speed (m/s)
    double goal_tolerance_ = 0.5;     // Stop if closer than this to the end
};

#endif // CONTROL_NODE_HPP_