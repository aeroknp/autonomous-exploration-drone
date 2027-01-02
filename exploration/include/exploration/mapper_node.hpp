#pragma once
#include <memory>
#include <mutex>
#include <vector>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/pose_array.hpp>
#include <geometry_msgs/msg/point.hpp>
#include <px4_msgs/msg/vehicle_odometry.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <tf2/LinearMath/Quaternion.hpp>
#include <tf2/LinearMath/Vector3.hpp>
#include <octomap/OcTree.h>
#include <octomap_msgs/msg/octomap.hpp>
#include <std_msgs/msg/bool.hpp>
#include "frontier_detector.hpp"
#include "frontier_clustering.hpp"
#include "viewpoint_generation.hpp"
#include "information_gain.hpp"

namespace exploration{

    class MapperNode : public rclcpp::Node{

        public:

            MapperNode();                                                                   // Constructor

        private:

            void octomapCallback(const octomap_msgs::msg::Octomap::SharedPtr msg);          // Call back function for incoming octomap
            void odometryCallback(const px4_msgs::msg::VehicleOdometry::SharedPtr msg);     // Call back function to call on arrival of odometry data
            void mappingEnabledCallBack(const std_msgs::msg::Bool::SharedPtr msg);
            void blacklistCallback(const geometry_msgs::msg::Point::SharedPtr msg);
            nav_msgs::msg::OccupancyGrid publishProjectedMap(const octomap::OcTree& tree);

            FrontierDetector frontier_detector_;
            FrontierClustering frontier_clusterer_;
            CandidateViewpointGenerator candidate_viewpoint_generator_;
            InformationGain information_gain_;

            rclcpp::Subscription<octomap_msgs::msg::Octomap>::SharedPtr octomap_sub_;
            rclcpp::Subscription<px4_msgs::msg::VehicleOdometry>::SharedPtr odometry_sub_;
            rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr mapping_enabled_sub_;
            rclcpp::Subscription<geometry_msgs::msg::Point>::SharedPtr blacklist_sub_;

            rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr frontier_cluster_pub_;
            rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr candidate_viewpoints_pub_;
            rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr camera_pose_pub_;
            rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr optimal_viewpoints_pub_;
            rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr projected_map_pub_;

            bool mapping_enabled_;

            tf2::Vector3 latest_position_;                                                  // Stores the latest position
            tf2::Quaternion latest_orientation_;                                            // Stores the latest orientation
            bool latest_odom_received_;                                                     // Stores wether odom is recieved or not
            std::mutex odom_mutex_;                                                         // To prevent simulatneious usage of odom states
            std::vector<geometry_msgs::msg::Point> blacklisted_viewpoints_;
    };

}  // namespace exploration