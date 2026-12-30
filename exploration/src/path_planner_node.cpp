#include "exploration/path_planner_node.hpp"
#include "exploration/constants.hpp"
#include "exploration/clearance.hpp"
#include <functional>
#include <cmath>
#include <limits>
#include <string>
#include <octomap_msgs/conversions.h>


namespace exploration{

    namespace{

        octomap::point3d bodyPositionFromCameraPose(const geometry_msgs::msg::PoseStamped& camera_pose){                // The planner works with the centre of the drone, not with the camera that is mounted in front of and above it

            const double qx = camera_pose.pose.orientation.x;
            const double qy = camera_pose.pose.orientation.y;
            const double qz = camera_pose.pose.orientation.z;
            const double qw = camera_pose.pose.orientation.w;

            const double vx = constants::camera_offset_flu_x;                                                          // Camera offset in the drone frame
            const double vy = constants::camera_offset_flu_y;
            const double vz = constants::camera_offset_flu_z;

            const double tx = 2.0 * (qy * vz - qz * vy);                                                               // Rotate the offset into the world frame:  v' = v + w*t + q x t   with   t = 2 (q x v)
            const double ty = 2.0 * (qz * vx - qx * vz);
            const double tz = 2.0 * (qx * vy - qy * vx);

            const double ox = vx + qw * tx + (qy * tz - qz * ty);
            const double oy = vy + qw * ty + (qz * tx - qx * tz);

            return octomap::point3d(static_cast<float>(camera_pose.pose.position.x - ox),                              // Camera position minus the rotated offset is the drone centre
                                    static_cast<float>(camera_pose.pose.position.y - oy),
                                    static_cast<float>(constants::target_z));
        }

    }

    PathPlannerNode::PathPlannerNode() : Node("path_planner_node"),                                                 // Generate the objects
          astar_(constants::maxmimum_search_distance_astar),
          latest_map_received_(false),
          latest_camera_pose_received_(false),
          active_viewpoint_received_(false),
          planning_enabled_(false)
    {

        octomap_sub_ = this->create_subscription<
                octomap_msgs::msg::Octomap>(
                "/octomap_binary",
                rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local(),
                std::bind(&PathPlannerNode::octomapCallback, this, std::placeholders::_1));
        
        camera_pose_sub_ = this->create_subscription<
                geometry_msgs::msg::PoseStamped>(
                "/mapper/camera_pose",
                10,
                std::bind(&PathPlannerNode::cameraPoseCallback, this, std::placeholders::_1));

        active_viewpoint_sub_ = this->create_subscription<
                geometry_msgs::msg::PoseStamped>(
                "/mission_controller/active_viewpoint",
                10,
                std::bind(&PathPlannerNode::activeViewpointCallback, this, std::placeholders::_1));

        planning_enabled_sub_ = this->create_subscription<
                std_msgs::msg::Bool>(
                "/mission_controller/enable_exploration", 
                10,
                std::bind(&PathPlannerNode::planningEnabledCallback, this, std::placeholders::_1));

        planned_path_pub_ =
            this->create_publisher<
                nav_msgs::msg::Path>(
                "/path_planner/planned_path",
                10);

        status_pub_ = this->create_publisher<
                std_msgs::msg::String>(
                "/path_planner/status",
                10);

        RCLCPP_INFO(
            this->get_logger(),
            "Path Planner started.");

        publishStatus("WAITING_FOR_VIEWPOINT");
    }

    void PathPlannerNode::octomapCallback(const octomap_msgs::msg::Octomap::SharedPtr msg){

        std::unique_ptr<octomap::AbstractOcTree> abstract_tree(octomap_msgs::binaryMsgToMap(*msg));             // Convert the ROS msg back into octomap 

        if (!abstract_tree){                                                                                    // If fail the return with error
            RCLCPP_WARN(this->get_logger(), "[OMCB] Failed to convert OctoMap message.");
            return;
        }

        octomap::OcTree* octree = dynamic_cast<octomap::OcTree*>(abstract_tree.get());                          // Convert to octree

        if (!octree){
            RCLCPP_WARN(this->get_logger(), "[OMCBB] Received OctoMap is not an OcTree.");
            return;
        }

        std::shared_ptr<octomap::OcTree> new_tree(octree);                                                      // Transfer ownership to shared ptr
        abstract_tree.release();    

        {
            std::lock_guard<std::mutex> lock(data_mutex_);                                                      // Lock the data and update the tree
            latest_tree_ = std::move(new_tree);
            latest_map_received_ = true;
        }

        bool ready = false;                                                                                     // Check whether we can start the path planner
        bool path_empty = false;

        {
            std::lock_guard<std::mutex> lock(data_mutex_);                                                      
            ready = latest_camera_pose_received_ && active_viewpoint_received_ && planning_enabled_;
            path_empty = current_path_.empty();
        }
        if (!ready)
            return;

        if (path_empty)                                                                                         // If path is empty meaning this is the first time recieving the viewpoint so generate the path
            planToActiveViewpoint();
        else
            monitorCurrentPath();                                                                               // If path is not empty continuosly monitor the path
    }

    void PathPlannerNode::cameraPoseCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg){

        {                                                                                                       // Lock the camera data and update it
            std::lock_guard<std::mutex> lock(data_mutex_);
            latest_camera_pose_ = *msg;
            latest_camera_pose_received_ =true;
        }
    }

    void PathPlannerNode::activeViewpointCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg){

        {
            std::lock_guard<std::mutex> lock(data_mutex_);                                                      // Lock the data and the update the viewpoint
            active_viewpoint_ = *msg;
            active_viewpoint_received_ = true;
            current_path_.clear();                                                                              // The path belonged to the previous viewpoint so clear it 
        }

        RCLCPP_INFO(
            this->get_logger(),
            "[AVPCB] Received new active viewpoint: "
            "(%.2f, %.2f, %.2f)",
            msg->pose.position.x,
            msg->pose.position.y,
            msg->pose.position.z);

    }

    void PathPlannerNode::planningEnabledCallback(const std_msgs::msg::Bool::SharedPtr msg){

        if(!planning_enabled_ && msg->data)
            RCLCPP_INFO(this->get_logger(), "Planning ENABLED by Mission Controller. Ready to calculate paths.");
        
        {
            std::lock_guard<std::mutex> lock(data_mutex_);
            planning_enabled_ = msg->data;
        }
    }

    void PathPlannerNode::planToActiveViewpoint(){

        std::shared_ptr<octomap::OcTree> tree;                                                                  
        octomap::point3d start;                                                                                  
        geometry_msgs::msg::PoseStamped goal_message;                                                            

        {
            std::lock_guard<std::mutex> lock(data_mutex_);
            if (!latest_tree_ || !latest_camera_pose_received_ || !active_viewpoint_received_)
                return;

            tree = latest_tree_;                                                                                // Get the octree
            start = bodyPositionFromCameraPose(latest_camera_pose_);                                            // Get the starting position (centre of the drone)
            goal_message = active_viewpoint_;                                                                   // Get the active viewpoint
        }

        const octomap::point3d goal(static_cast<float>(goal_message.pose.position.x),                           // Convert the goal to point
                                    static_cast<float>(goal_message.pose.position.y),
                                    1.2f);

        publishStatus("PLANNING");

        std::vector<octomap::point3d> astar_path;
        std::vector<octomap::point3d> safe_path;
        std::vector<octomap::point3d> smoothed_path;
        bool path_found = false;
        const char* failed_stage = "A*";

        for(std::size_t level = 0; level < constants::clearance_level_count; ++level){                          // Try the safest clearance first, only accept less clearance if nothing safer exists

            const double occupied_clearance = constants::clearance_levels[level].occupied;
            const double unknown_clearance = constants::clearance_levels[level].unknown;

            const bool astar_success = astar_.findPath(*tree,start,goal,astar_path,occupied_clearance,unknown_clearance);       // Get the A* Path

            if (!astar_success){
                failed_stage = "A*";
                continue;
            }

            RCLCPP_INFO(this->get_logger(), "[PTAVP] A* generated a path to (%.2f,%.2f,%.2f) with %zu points (clearance %.2f m, unknown clearance %.2f m).", goal.x(), goal.y(), goal.z(), astar_path.size(), occupied_clearance, unknown_clearance);

            const bool safe_path_success = safe_corridor_.generateSafePath(*tree,astar_path,safe_path,occupied_clearance,unknown_clearance);   // Check if it is safe

            if (!safe_path_success){
                failed_stage = "Safe Corridor";
                continue;
            }

            const bool smooth_success = path_smoother_.smoothPath(*tree, safe_path, smoothed_path,occupied_clearance,unknown_clearance);      // Smoothen the path

            if (!smooth_success){
                failed_stage = "Path Smoother";
                continue;
            }

            path_found = true;
            break;
        }

        if (!path_found){                                                                                       // Nothing safe exists, do not fly any old path

            RCLCPP_WARN(this->get_logger(), "[PTAVP] %s failed to find a safe path to the active viewpoint: (%.2f,%.2f,%.2f)" , failed_stage, goal.x(), goal.y(), goal.z());
            publishStatus("PATH_FAILED");
            {
                std::lock_guard<std::mutex> lock(data_mutex_);
                active_viewpoint_received_ = false; 
                current_path_.clear();
                current_safe_path_.clear();
            }   
            return;
        }

        {
            std::lock_guard<std::mutex> lock(data_mutex_);                                                      // Store the current smoothened path as active path
            current_path_ = smoothed_path;
            current_safe_path_ = safe_path;
        }

        publishPath(smoothed_path);                                                                             // Send the path to mission controller
        publishStatus("PATH_GENERATED");

        RCLCPP_INFO( this->get_logger(), "Smoothed path generated with %zu points.", smoothed_path.size());
    }

    void PathPlannerNode::monitorCurrentPath(){

        std::shared_ptr<octomap::OcTree> tree;
        std::vector<octomap::point3d> flown_path;
        octomap::point3d drone_position;

        {
            std::lock_guard<std::mutex> lock(data_mutex_);
            if ( !latest_tree_ || current_path_.empty() || !latest_camera_pose_received_)
                return;

            tree = latest_tree_;                                                                                // Get the latest octomap
            flown_path = current_path_;                                                                         // Get the path the drone is actually flying (the smoothed one)
            drone_position = bodyPositionFromCameraPose(latest_camera_pose_);                                   // Where the drone is right now
        }

        std::size_t nearest = 0;                                                                                // Find where the drone is on the path, everything behind it no longer matters
        double nearest_distance = std::numeric_limits<double>::infinity();

        for (std::size_t i = 0; i < flown_path.size(); ++i){
            const double distance = std::hypot(static_cast<double>(flown_path[i].x()) - drone_position.x(), static_cast<double>(flown_path[i].y()) - drone_position.y());
            if (distance < nearest_distance){
                nearest_distance = distance;
                nearest = i;
            }
        }

        const ClearanceChecker checker(*tree);
        const ClearanceAnchor anchor = checker.makeAnchor(drone_position, constants::monitor_clearance);       // If the drone is already close to a wall, only getting closer counts as unsafe

        bool path_still_safe = true;
        octomap::point3d previous = drone_position;

        for (std::size_t i = nearest; i < flown_path.size(); ++i){                                              // Check the whole remaining path, every point and every line between points, with the full clearance circle
            if (!checker.isSegmentSafe(previous, flown_path[i], constants::monitor_clearance, constants::monitor_unknown_clearance, &anchor)){
                path_still_safe = false;
                break;
            }
            previous = flown_path[i];
        }

        if (path_still_safe)                                                                                    // If exsisting path is safe and no new path generated then return
            return;

        RCLCPP_WARN(this->get_logger(), "[MCP] Current path is no longer safe. Replanning with A*.");           // If safe corridor coudlnt generate a safe path, plan a new path with A*

        publishStatus("PATH_UNSAFE");                                                                           // Tell the controller to stop immediately while we replan

        planToActiveViewpoint();
    }

    void PathPlannerNode::publishPath(const std::vector<octomap::point3d>& path){

        nav_msgs::msg::Path path_message;                                                                       // Create an empty path msg
        path_message.header.stamp = this->now();
        path_message.header.frame_id = "map";
        path_message.poses.reserve(path.size());

        for (const auto& point : path){                                                                         // For every point in the path

            geometry_msgs::msg::PoseStamped pose;                                                               // Take the point and get its co ordinates
            pose.header = path_message.header;
            pose.pose.position.x = point.x();
            pose.pose.position.y = point.y();
            pose.pose.position.z = point.z();

            pose.pose.orientation.x = 0.0;                                                                      // Yaw will be not be handeled by path planner
            pose.pose.orientation.y = 0.0;
            pose.pose.orientation.z = 0.0;
            pose.pose.orientation.w = 1.0;

            path_message.poses.push_back(pose);
        }

        planned_path_pub_->publish(path_message);
    }

    void PathPlannerNode::publishStatus(const std::string& status){                                             // Publish the current status

        std_msgs::msg::String message;
        message.data = status;
        status_pub_->publish(message);
    }

    bool PathPlannerNode::pathChanged(const std::vector<octomap::point3d>& old_path,const std::vector<octomap::point3d>& new_path) const{

        if (old_path.size() != new_path.size())                                                                 // If size are not equal then return true
            return true;

        constexpr double position_tolerance = 0.001;
        const double tolerance_squared = position_tolerance * position_tolerance;

        for (std::size_t i = 0; i < old_path.size(); ++i){                                                      // For every point in the path

            const double dx = static_cast<double>(old_path[i].x()) - static_cast<double>(new_path[i].x());      // Get the distance between the two points in the path
            const double dy = static_cast<double>(old_path[i].y()) - static_cast<double>(new_path[i].y());
            const double dz = static_cast<double>(old_path[i].z()) - static_cast<double>(new_path[i].z());
            const double distance_squared = dx * dx + dy * dy + dz * dz;

            if (distance_squared > tolerance_squared)
                return true;
        }

        return false;
    }

}

int main(int argc, char* argv[]){

    rclcpp::init(argc,argv);
    rclcpp::spin(std::make_shared <exploration::PathPlannerNode>());
    rclcpp::shutdown();

    return 0;
}