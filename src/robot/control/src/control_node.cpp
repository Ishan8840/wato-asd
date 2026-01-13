#include "control_node.hpp"

ControlNode::ControlNode() : Node("control_node") {
    // 1. Subscribe to the Planner's Path
    path_sub_ = this->create_subscription<nav_msgs::msg::Path>(
        "/path", 10, std::bind(&ControlNode::pathCallback, this, std::placeholders::_1));

    // 2. Subscribe to Odometry (to know where we are)
    odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
        "/odom/filtered", 10, std::bind(&ControlNode::odomCallback, this, std::placeholders::_1));

    // 3. Publish Velocity Commands
    cmd_vel_pub_ = this->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);

    // 4. Control Loop (20 Hz)
    timer_ = this->create_wall_timer(
        std::chrono::milliseconds(50), std::bind(&ControlNode::controlLoop, this));

    RCLCPP_INFO(this->get_logger(), "Pure Pursuit Control Node Started");
}

void ControlNode::pathCallback(const nav_msgs::msg::Path::SharedPtr msg) {
    latest_path_ = *msg;
    path_received_ = true;
}

void ControlNode::odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg) {
    robot_odom_ = *msg;
    odom_received_ = true;
}

void ControlNode::controlLoop() {
    // Safety Check: Do nothing if we don't have data
    if (!path_received_ || !odom_received_ || latest_path_.poses.empty()) {
        return;
    }

    auto cmd = geometry_msgs::msg::Twist();
    
    // 1. Find the Lookahead Point
    auto target_opt = findLookaheadPoint();

    if (!target_opt.has_value()) {
        // Case: No valid point found (usually means we reached the end)
        // Stop the robot
        cmd.linear.x = 0.0;
        cmd.angular.z = 0.0;
        cmd_vel_pub_->publish(cmd);
        return;
    }

    geometry_msgs::msg::Point target = target_opt.value();

    // 2. Transform Target to Robot Frame
    // We need the target's (x,y) relative to the robot's position and rotation.
    double robot_x = robot_odom_.pose.pose.position.x;
    double robot_y = robot_odom_.pose.pose.position.y;
    double robot_yaw = extractYaw(robot_odom_.pose.pose.orientation);

    double dx = target.x - robot_x;
    double dy = target.y - robot_y;

    // Rotation Matrix to convert World (dx, dy) -> Robot Local (x, y)
    // local_x = dx * cos(-yaw) - dy * sin(-yaw)
    // local_y = dx * sin(-yaw) + dy * cos(-yaw)
    double local_y = -dx * std::sin(robot_yaw) + dy * std::cos(robot_yaw);
    
    // 3. Pure Pursuit Curvature Calculation
    // Curvature = 2 * y / L^2
    double curvature = (2.0 * local_y) / (lookahead_distance_ * lookahead_distance_);

    // 4. Set Commands
    cmd.linear.x = linear_speed_;
    cmd.angular.z = curvature * linear_speed_; // omega = v * k

    // Clamp Angular Velocity (Optional safety)
    double max_turn = 1.0;
    if (cmd.angular.z > max_turn) cmd.angular.z = max_turn;
    if (cmd.angular.z < -max_turn) cmd.angular.z = -max_turn;

    cmd_vel_pub_->publish(cmd);
}

std::optional<geometry_msgs::msg::Point> ControlNode::findLookaheadPoint() {
    double robot_x = robot_odom_.pose.pose.position.x;
    double robot_y = robot_odom_.pose.pose.position.y;

    // Iterate through the path to find the first point beyond lookahead_distance
    for (const auto& pose_stamped : latest_path_.poses) {
        double dist = std::hypot(pose_stamped.pose.position.x - robot_x, 
                                 pose_stamped.pose.position.y - robot_y);
        
        if (dist >= lookahead_distance_) {
            return pose_stamped.pose.position;
        }
    }

    // If no point is far enough, check if we are close to the goal
    if (!latest_path_.poses.empty()) {
        auto final_point = latest_path_.poses.back().pose.position;
        double dist_to_goal = std::hypot(final_point.x - robot_x, final_point.y - robot_y);
        
        if (dist_to_goal < goal_tolerance_) {
            return std::nullopt; // Stop, we are there
        }
        // Otherwise, aim for the final point
        return final_point;
    }

    return std::nullopt;
}

double ControlNode::extractYaw(const geometry_msgs::msg::Quaternion &quat) {
    // Standard conversion from Quaternion to Euler Yaw
    double siny_cosp = 2.0 * (quat.w * quat.z + quat.x * quat.y);
    double cosy_cosp = 1.0 - 2.0 * (quat.y * quat.y + quat.z * quat.z);
    return std::atan2(siny_cosp, cosy_cosp);
}

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<ControlNode>());
    rclcpp::shutdown();
    return 0;
}