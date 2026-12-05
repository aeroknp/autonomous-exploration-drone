#pragma once
#include <memory>
#include <mutex>
#include <vector>
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/path.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/bool.hpp>
#include <octomap/OcTree.h>
#include <octomap_msgs/msg/octomap.hpp>
#include "exploration/astar.hpp"
#include "exploration/safe_corridor.hpp"
#include "exploration/path_smoother.hpp"

namespace exploration{

    class PathPlannerNode : public rclcpp::Node{

        public:

            PathPlannerNode();                                                          // Constructor

        private:

            void octomapCallback(const octomap_msgs::msg::Octomap::SharedPtr msg);                              // Recieve the latest octomap
            void cameraPoseCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg);                      // Recieve the latest vehicle position
            void activeViewpointCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg);                 // Recieve the current active viewpoint
            void planningEnabledCallback(const std_msgs::msg::Bool::SharedPtr msg);

            void planToActiveViewpoint();                                                                       // Run A* to get the path
            void monitorCurrentPath();                                                                          // Continuosly check and monitor the path

            void publishPath(const std::vector<octomap::point3d>& path);                                        // Convert the path to nav msgs and publish
            void publishStatus(const std::string& status);                                                      // Publish the mode to controller

            bool pathChanged(const std::vector<octomap::point3d>& old_path,const std::vector<octomap::point3d>& new_path) const;    // Check whether too paths are different 

            AStar astar_;
            SafeCorridor safe_corridor_;
            PathSmoother path_smoother_;

            rclcpp::Subscription<octomap_msgs::msg::Octomap>::SharedPtr octomap_sub_;
            rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr camera_pose_sub_;
            rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr active_viewpoint_sub_;
            rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr planning_enabled_sub_;            
            rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr planned_path_pub_;
            rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;

            std::shared_ptr<octomap::OcTree> latest_tree_;
            geometry_msgs::msg::PoseStamped latest_camera_pose_;
            geometry_msgs::msg::PoseStamped active_viewpoint_;
            std::vector<octomap::point3d> current_path_;
            std::vector<octomap::point3d> current_safe_path_;

            bool planning_enabled_;
            bool latest_map_received_;
            bool latest_camera_pose_received_;
            bool active_viewpoint_received_;

            std::mutex data_mutex_;
    };

}