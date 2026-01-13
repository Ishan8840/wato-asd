#include <algorithm> // for std::reverse
#include "planner_node.hpp"

PlannerNode::PlannerNode() : Node("planner_node"), state_(State::WAITING_FOR_GOAL) {
    // 1. Subscribers
    map_sub_ = this->create_subscription<nav_msgs::msg::OccupancyGrid>(
        "/map", 10, std::bind(&PlannerNode::mapCallback, this, std::placeholders::_1));

    goal_sub_ = this->create_subscription<geometry_msgs::msg::PointStamped>(
        "/goal_point", 10, std::bind(&PlannerNode::goalCallback, this, std::placeholders::_1));

    odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
        "/odom/filtered", 10, std::bind(&PlannerNode::odomCallback, this, std::placeholders::_1));

    // 2. Publisher
    path_pub_ = this->create_publisher<nav_msgs::msg::Path>("/path", 10);

    // 3. Timer (Check loop)
    timer_ = this->create_wall_timer(
        std::chrono::milliseconds(500), std::bind(&PlannerNode::timerCallback, this));
        
    RCLCPP_INFO(this->get_logger(), "Planner Node Started. Waiting for /map and /goal_point...");
}

void PlannerNode::mapCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg) {
    current_map_ = *msg;
    map_received_ = true;
    
    // If we have a goal and the map changes, we should replan
    if (state_ == State::WAITING_FOR_ROBOT_TO_REACH_GOAL) {
        planPath();
    }
}

void PlannerNode::goalCallback(const geometry_msgs::msg::PointStamped::SharedPtr msg) {
    current_goal_ = *msg;
    goal_received_ = true;
    state_ = State::WAITING_FOR_ROBOT_TO_REACH_GOAL;
    
    RCLCPP_INFO(this->get_logger(), "New goal received: (%.2f, %.2f)", msg->point.x, msg->point.y);
    planPath();
}

void PlannerNode::odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg) {
    robot_pose_ = msg->pose.pose;
    odom_received_ = true;
}

void PlannerNode::timerCallback() {
    // Only check progress if we are actively trying to reach a goal
    if (state_ == State::WAITING_FOR_ROBOT_TO_REACH_GOAL) {
        if (!odom_received_ || !goal_received_) return;

        // Check distance to goal
        double dx = current_goal_.point.x - robot_pose_.position.x;
        double dy = current_goal_.point.y - robot_pose_.position.y;
        double dist = std::sqrt(dx * dx + dy * dy);

        if (dist < 0.5) { // 0.5 meter tolerance
            RCLCPP_INFO(this->get_logger(), "Goal Reached!");
            state_ = State::WAITING_FOR_GOAL;
            
            // Optional: Publish empty path to clear visualization
            nav_msgs::msg::Path empty_path;
            empty_path.header.frame_id = current_map_.header.frame_id;
            empty_path.header.stamp = this->get_clock()->now();
            path_pub_->publish(empty_path);
        } else {
            // Replan periodically to handle dynamic changes
            planPath();
        }
    }
}

void PlannerNode::planPath() {
    if (!map_received_ || !goal_received_ || !odom_received_) {
        // Can't plan if we don't know where we are, where to go, or what the map looks like
        return;
    }

    // Convert world coordinates to grid indices
    CellIndex start_idx = worldToGrid(robot_pose_.position.x, robot_pose_.position.y);
    CellIndex goal_idx = worldToGrid(current_goal_.point.x, current_goal_.point.y);

    // Basic Bounds Check
    if (!isValid(start_idx)) {
        RCLCPP_WARN(this->get_logger(), "Robot is outside the map or in an obstacle!");
        return;
    }
    if (!isValid(goal_idx)) {
         RCLCPP_WARN(this->get_logger(), "Goal is outside the map or inside an obstacle!");
         return;
    }

    // ---------------- A* ALGORITHM ----------------
    std::priority_queue<AStarNode, std::vector<AStarNode>, CompareF> open_set;
    std::unordered_map<CellIndex, CellIndex, CellIndexHash> came_from;
    std::unordered_map<CellIndex, double, CellIndexHash> g_score;

    open_set.push(AStarNode(start_idx, 0.0));
    g_score[start_idx] = 0.0;

    CellIndex current;
    bool path_found = false;

    while (!open_set.empty()) {
        current = open_set.top().index;
        open_set.pop();

        if (current == goal_idx) {
            path_found = true;
            break;
        }

        // Check neighbors (Up, Down, Left, Right)
        for (CellIndex neighbor : getNeighbors(current)) {
            double tent_g = g_score[current] + 1.0; // Distance cost = 1 per grid cell
            
            if (g_score.find(neighbor) == g_score.end() || tent_g < g_score[neighbor]) {
                came_from[neighbor] = current;
                g_score[neighbor] = tent_g;
                double f = tent_g + heuristic(neighbor, goal_idx);
                open_set.push(AStarNode(neighbor, f));
            }
        }
    }
    // ----------------------------------------------

    if (path_found) {
        nav_msgs::msg::Path path;
        path.header.stamp = this->get_clock()->now();
        path.header.frame_id = current_map_.header.frame_id; // "odom" or "map"

        // Reconstruct path: Backtrack from Goal -> Start
        std::vector<geometry_msgs::msg::PoseStamped> poses;
        CellIndex track = current;
        while (track != start_idx) {
            poses.push_back(gridToPose(track));
            track = came_from[track];
        }
        // Add start point
        poses.push_back(gridToPose(start_idx));
        
        // Reverse so it goes Start -> Goal
        std::reverse(poses.begin(), poses.end());

        path.poses = poses;
        path_pub_->publish(path);
    } else {
        RCLCPP_WARN(this->get_logger(), "A* failed to find a path!");
    }
}

// --- Helpers ---

bool PlannerNode::isValid(const CellIndex &idx) {
    if (idx.x < 0 || idx.x >= (int)current_map_.info.width || 
        idx.y < 0 || idx.y >= (int)current_map_.info.height) {
        return false;
    }
    // Check map data: 0 = Free, 100 = Occupied, -1 = Unknown
    // We treat anything >= 50 as an obstacle
    int map_idx = idx.y * current_map_.info.width + idx.x;
    return current_map_.data[map_idx] < 10 && current_map_.data[map_idx] >= 0; 
}

std::vector<CellIndex> PlannerNode::getNeighbors(const CellIndex &current) {
    std::vector<CellIndex> neighbors;
    int dx[] = {0, 0, 1, -1};
    int dy[] = {1, -1, 0, 0};

    for (int i = 0; i < 4; i++) {
        CellIndex next(current.x + dx[i], current.y + dy[i]);
        if (isValid(next)) {
            neighbors.push_back(next);
        }
    }
    return neighbors;
}

double PlannerNode::heuristic(const CellIndex &a, const CellIndex &b) {
    // Euclidean distance
    return std::hypot(a.x - b.x, a.y - b.y);
}

CellIndex PlannerNode::worldToGrid(double x, double y) {
    int gx = std::floor((x - current_map_.info.origin.position.x) / current_map_.info.resolution);
    int gy = std::floor((y - current_map_.info.origin.position.y) / current_map_.info.resolution);
    return CellIndex(gx, gy);
}

geometry_msgs::msg::PoseStamped PlannerNode::gridToPose(const CellIndex &index) {
    geometry_msgs::msg::PoseStamped pose;
    pose.header.frame_id = current_map_.header.frame_id;
    pose.header.stamp = this->get_clock()->now();
    
    // Convert back to center of the pixel
    pose.pose.position.x = index.x * current_map_.info.resolution + current_map_.info.origin.position.x + (current_map_.info.resolution / 2.0);
    pose.pose.position.y = index.y * current_map_.info.resolution + current_map_.info.origin.position.y + (current_map_.info.resolution / 2.0);
    pose.pose.orientation.w = 1.0;
    
    return pose;
}

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<PlannerNode>());
    rclcpp::shutdown();
    return 0;
}