#include "exploration/mapper_node.hpp"
#include <functional>
#include <limits>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <algorithm>
#include <memory>
#include <mutex>
#include <numeric>
#include <unordered_set>
#include <vector>
#include <octomap/AbstractOcTree.h>
#include <octomap/OcTree.h>
#include <octomap_msgs/conversions.h>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <tf2/LinearMath/Matrix3x3.hpp>
#include <tf2/LinearMath/Quaternion.hpp>
#include <tf2/LinearMath/Vector3.hpp>
#include "exploration/constants.hpp"

namespace exploration{

    MapperNode::MapperNode()
        : Node("mapper_node"),                                                  // Generate a ROS Node named mapper_node
        latest_odom_received_(false),
        mapping_enabled_(false)
    {
        octomap_sub_ =
            this->create_subscription<octomap_msgs::msg::Octomap>(
                "/octomap_binary",
                rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local(),
                std::bind(
                    &MapperNode::octomapCallback, this, std::placeholders::_1));
        odometry_sub_ =
            this->create_subscription<px4_msgs::msg::VehicleOdometry>(
                "/fmu/out/vehicle_odometry",
                rclcpp::SensorDataQoS(),
                std::bind(
                    &MapperNode::odometryCallback, this, std::placeholders::_1));
        mapping_enabled_sub_ =
            this->create_subscription<std_msgs::msg::Bool>(
                "/mission_controller/enable_exploration", 10,
                std::bind(
                    &MapperNode::mappingEnabledCallBack, this, std::placeholders::_1));
        blacklist_sub_ =
            this->create_subscription<geometry_msgs::msg::Point>(
                "/mission_controller/blacklist_point", 10,
                std::bind(
                    &MapperNode::blacklistCallback, this, std::placeholders::_1));
        frontier_cluster_pub_ =
            this->create_publisher<sensor_msgs::msg::PointCloud2>(
                "/mapper/frontier_clusters", 10);
        candidate_viewpoints_pub_ =
            this->create_publisher<sensor_msgs::msg::PointCloud2>(
                "/mapper/candidate_viewpoints", 10);
        camera_pose_pub_ =
            this->create_publisher<geometry_msgs::msg::PoseStamped>(
                "/mapper/camera_pose", 10);
        optimal_viewpoints_pub_ =
            this->create_publisher<geometry_msgs::msg::PoseArray>(
                "/mapper/optimal_viewpoints", 10);

        auto projected_map_qos = rclcpp::QoS(rclcpp::KeepLast(1));
        projected_map_qos.reliable().transient_local();

        projected_map_pub_ = this->create_publisher<nav_msgs::msg::OccupancyGrid>(
            "/mapper/projected_map", projected_map_qos);

        RCLCPP_INFO(this->get_logger(),"Mapper node started.");
    }


    void MapperNode::octomapCallback(const octomap_msgs::msg::Octomap::SharedPtr msg){

        /*
            Getting the position of the drone
        */

        tf2::Vector3 vehicle_position_enu;
        tf2::Quaternion vehicle_orientation_enu;

        {
            std::lock_guard<std::mutex> lock(odom_mutex_);

            if (!latest_odom_received_){
                RCLCPP_WARN_THROTTLE(
                    this->get_logger(),
                    *this->get_clock(),
                    2000,
                    "[OMCB] Latest odometry not received");

                return;
            }

            vehicle_position_enu = latest_position_;
            vehicle_orientation_enu = latest_orientation_;
        }

        /*
            Converting the incoming OctoMap message into an OcTree
        */

        std::unique_ptr<octomap::AbstractOcTree> abstract_tree(octomap_msgs::binaryMsgToMap(*msg));

        if (!abstract_tree){
            RCLCPP_WARN_THROTTLE(
                this->get_logger(),
                *this->get_clock(),
                2000,
                "[OMCB] Failed to convert incoming OctoMap message");
            return;
        }

        octomap::OcTree* tree_ptr = dynamic_cast<octomap::OcTree*>(abstract_tree.get());

        if (tree_ptr == nullptr){
            RCLCPP_WARN_THROTTLE(
                this->get_logger(),
                *this->get_clock(),
                2000,
                "[OMCB] Incoming map is not an OcTree");
            return;
        }

        const octomap::OcTree& tree = *tree_ptr;

        /*
            Calculating the camera position
        */

        const tf2::Matrix3x3 R_enu_from_camera(vehicle_orientation_enu);

        const tf2::Vector3 camera_offset_flu(constants::camera_offset_flu_x,
                                             constants::camera_offset_flu_y,
                                             constants::camera_offset_flu_z);

        const tf2::Vector3 camera_offset_enu = R_enu_from_camera * camera_offset_flu;
        const tf2::Vector3 camera_position_enu = vehicle_position_enu + camera_offset_enu;

        /*
            Publishing the camera position
        */

        geometry_msgs::msg::PoseStamped camera_pose_msg;
        camera_pose_msg.header.frame_id = "map";
        camera_pose_msg.header.stamp = this->get_clock()->now();

        camera_pose_msg.pose.position.x = camera_position_enu.x();
        camera_pose_msg.pose.position.y = camera_position_enu.y();
        camera_pose_msg.pose.position.z = camera_position_enu.z();
        camera_pose_msg.pose.orientation.x = vehicle_orientation_enu.x();
        camera_pose_msg.pose.orientation.y = vehicle_orientation_enu.y();
        camera_pose_msg.pose.orientation.z = vehicle_orientation_enu.z();
        camera_pose_msg.pose.orientation.w = vehicle_orientation_enu.w();

        camera_pose_pub_->publish(camera_pose_msg);
        
        const nav_msgs::msg::OccupancyGrid projected_map = publishProjectedMap(tree);

        /*
            Exploration processing is enabled only when requested by the mission controller.
            OctoMap construction continues independently inside octomap_server.
        */

        if (!mapping_enabled_)
            return;

        /*
            Generating the active region around the current vehicle position
        */

        const double active_range = constants::mapping_max_range;

        const octomap::point3d min_coord(static_cast<float>(vehicle_position_enu.x() - active_range),
                                         static_cast<float>(vehicle_position_enu.y() - active_range),
                                         static_cast<float>(vehicle_position_enu.z() - active_range));
        
        const octomap::point3d max_coord(static_cast<float>(vehicle_position_enu.x() + active_range),
                                         static_cast<float>(vehicle_position_enu.y() + active_range),
                                         static_cast<float>(vehicle_position_enu.z() + active_range));

        octomap::OcTreeKey min_key;
        octomap::OcTreeKey max_key;

        if (!tree.coordToKeyChecked(min_coord, min_key) || !tree.coordToKeyChecked(max_coord, max_key)){
            RCLCPP_WARN_THROTTLE(
                this->get_logger(),
                *this->get_clock(),
                2000,
                "[OMCB] Active region bounds are outside the OctoMap key range");
            return;
        }

        FrontierDetector::ActiveRegion active_region;

        for (std::uint32_t x = min_key[0]; x <= max_key[0]; ++x) {
            for (std::uint32_t y = min_key[1]; y <= max_key[1]; ++y) {
                for (std::uint32_t z = min_key[2]; z <= max_key[2]; ++z) {

                    active_region.insert(octomap::OcTreeKey(static_cast<octomap::key_type>(x),
                                                            static_cast<octomap::key_type>(y),
                                                            static_cast<octomap::key_type>(z)));
                }
            }
        }

        /*
            Generating the frontier clusters and candidate viewpoints on them
        */

        frontier_detector_.detectFrontiers(tree, active_region);
        const auto& detected_frontiers = frontier_detector_.getFrontierVoxels();

        /*
            Filtering 3D frontiers using the existing 2D projected map.
        */

        std::unordered_set< octomap::OcTreeKey, octomap::OcTreeKey::KeyHash> filtered_frontiers;

        std::size_t rejected_frontiers = 0;
        const double grid_resolution = projected_map.info.resolution;
        const std::uint32_t grid_width = projected_map.info.width;
        const std::uint32_t grid_height = projected_map.info.height;
        const double grid_origin_x = projected_map.info.origin.position.x;
        const double grid_origin_y = projected_map.info.origin.position.y;
        const bool valid_projected_map = grid_resolution > 0.0 && grid_width > 0 && grid_height > 0 && projected_map.data.size() == static_cast<std::size_t>(grid_width) * static_cast<std::size_t>(grid_height);

        if (valid_projected_map){

            for (const auto& frontier_key : detected_frontiers){

                const octomap::point3d frontier_position = tree.keyToCoord(frontier_key);

                const int grid_x = static_cast<int>( std::floor( (static_cast<double>(frontier_position.x()) - grid_origin_x) / grid_resolution) );
                const int grid_y = static_cast<int>( std::floor( (static_cast<double>(frontier_position.y()) - grid_origin_y) / grid_resolution) );

                // Retain frontiers outside projected-map bounds.
                if (grid_x < 0 || grid_y < 0 || grid_x >= static_cast<int>(grid_width) || grid_y >= static_cast<int>(grid_height)){
                    filtered_frontiers.insert(frontier_key);
                    continue;
                }

                const auto getCell = [&](int x, int y) -> std::int8_t {

                    if (x < 0 || y < 0 || x >= static_cast<int>(grid_width) || y >= static_cast<int>(grid_height))
                        return -1;

                    const std::size_t index = static_cast<std::size_t>(y) * grid_width + static_cast<std::size_t>(x);
                    return projected_map.data[index];
                };

                const std::int8_t current_state = getCell(grid_x, grid_y);

                // Preserve unknown and occupied cells.
                if (current_state != 0){
                    filtered_frontiers.insert(frontier_key);
                    continue;
                }

                // Current cell is FREE. Check its eight neighbours.
                bool has_unknown_neighbour = false;

                for (int dx = -1; dx <= 1; ++dx){
                    for (int dy = -1; dy <= 1; ++dy){

                        if (dx == 0 && dy == 0)
                            continue;

                        if (getCell(grid_x + dx, grid_y + dy) == -1){
                            has_unknown_neighbour = true;
                            break;
                        }
                    }

                    if (has_unknown_neighbour)
                        break;
                }

                if (has_unknown_neighbour)
                    filtered_frontiers.insert(frontier_key);
                else
                    ++rejected_frontiers;
            }
        }

        else{
            // Preserve existing behaviour if the projected map is invalid.
            filtered_frontiers = detected_frontiers;

            RCLCPP_WARN_THROTTLE(
                this->get_logger(),
                *this->get_clock(),
                5000,
                "[Frontier Filter] Invalid projected map. "
                "Skipping 2D frontier filtering."
            );
        }

        RCLCPP_INFO_THROTTLE(
            this->get_logger(),
            *this->get_clock(),
            5000,
            "[Frontier Filter] Detected: %zu | Rejected: %zu | Remaining: %zu",
            detected_frontiers.size(),
            rejected_frontiers,
            filtered_frontiers.size()
        );

        /*
            Cluster only the validated frontier voxels.
        */

        auto frontier_clusters = frontier_clusterer_.clusterFrontiers(tree, filtered_frontiers);

        /*
            Minimum frontier cluster size filtering.
        */

        std::vector<FrontierCluster> size_filtered_clusters;
        std::size_t rejected_small_clusters = 0;

        for (const auto& cluster : frontier_clusters){

            if (cluster.frontier_voxels.size() >= constants::minimum_frontier_cluster_size)
                size_filtered_clusters.push_back(cluster);
            else
                ++rejected_small_clusters;
        }

        RCLCPP_INFO_THROTTLE(
            this->get_logger(),
            *this->get_clock(),
            5000,
            "[Cluster Size Filter] Input: %zu | Removed: %zu | Remaining: %zu",
            frontier_clusters.size(),
            rejected_small_clusters,
            size_filtered_clusters.size()
        );

        frontier_clusters = std::move(size_filtered_clusters);

        const octomap::point3d uav_position(vehicle_position_enu.x(), vehicle_position_enu.y(), vehicle_position_enu.z());

        auto candidate_viewpoints = candidate_viewpoint_generator_.generateCandidates(tree, frontier_clusters, uav_position);

        // 1. Identify which clusters generated the blacklisted viewpoints
        std::unordered_set<std::size_t> blacklisted_cluster_indices;

        for (const auto& candidate : candidate_viewpoints){
            for (const auto& bad_pt : blacklisted_viewpoints_){

                // Match the viewpoint coordinate directly (no reliance on frontier voxel distance)
                double dist = std::hypot(candidate.position.x() - bad_pt.x,candidate.position.y() - bad_pt.y);

                if (dist < 0.5){ // 0.5m captures the viewpoint perfectly
                    blacklisted_cluster_indices.insert(candidate.cluster_index);
                    break;
                }
            }
        }

        // 2. Purge blacklisted clusters (removes them from RViz)
        std::vector<FrontierCluster> valid_clusters;

        for (std::size_t i = 0; i < frontier_clusters.size(); ++i){
            if (blacklisted_cluster_indices.find(i) == blacklisted_cluster_indices.end()){
                valid_clusters.push_back(frontier_clusters[i]);
            }
        }

        frontier_clusters = std::move(valid_clusters);

        // 3. Purge blacklisted candidates (removes them from Information Gain processing)
        std::vector<CandidateViewpoint> valid_candidates;

        for (const auto& candidate : candidate_viewpoints){
            if (blacklisted_cluster_indices.find(candidate.cluster_index) == blacklisted_cluster_indices.end()){
                valid_candidates.push_back(candidate);
            }
        }

        candidate_viewpoints = std::move(valid_candidates);

        /*
            Calculating the information gain and getting the best candidate
        */

        auto ig_results = information_gain_.evaluateCandidates(tree, candidate_viewpoints);

        std::sort(ig_results.begin(),ig_results.end(),[](const InformationGainResult& a, const InformationGainResult& b){
            return a.information_gain > b.information_gain;
        });

        geometry_msgs::msg::PoseArray viewpoints_msg;
        viewpoints_msg.header.frame_id = "map";
        viewpoints_msg.header.stamp = this->get_clock()->now();

        std::unordered_set<std::size_t> used_clusters;

        const double min_viewpoint_distance = constants::min_viewpoint_distance; // Viewpoints closer than this to the UAV give no new information

        for (const auto& res : ig_results){

            double dist_to_uav = std::hypot(res.candidate.position.x() - uav_position.x(),res.candidate.position.y() - uav_position.y());

            if (dist_to_uav < min_viewpoint_distance)
                continue;

            // Only take the best viewpoint from each distinct cluster to prevent retrying the same blocked room
            if (used_clusters.find(res.candidate.cluster_index) == used_clusters.end()) {

                geometry_msgs::msg::Pose pose;
                pose.position.x = res.candidate.position.x();
                pose.position.y = res.candidate.position.y();
                pose.position.z = res.candidate.position.z();

                tf2::Quaternion q;
                q.setRPY(0.0, 0.0, res.candidate.yaw);
                pose.orientation.x = q.x();
                pose.orientation.y = q.y();
                pose.orientation.z = q.z();
                pose.orientation.w = q.w();

                viewpoints_msg.poses.push_back(pose);
                used_clusters.insert(res.candidate.cluster_index);

                // Keep only the top 5 diverse clusters
                if (viewpoints_msg.poses.size() >= 15)
                    break;
            }
        }

        if(!viewpoints_msg.poses.empty())
            optimal_viewpoints_pub_->publish(viewpoints_msg);

        /*
            Publishing frontier clusters
        */

        sensor_msgs::msg::PointCloud2 cluster_msg;
        cluster_msg.header.frame_id = "map";
        cluster_msg.header.stamp = this->get_clock()->now();
        sensor_msgs::PointCloud2Modifier cluster_modifier(cluster_msg);
        cluster_modifier.setPointCloud2Fields(
            4,
            "x", 1, sensor_msgs::msg::PointField::FLOAT32,
            "y", 1, sensor_msgs::msg::PointField::FLOAT32,
            "z", 1, sensor_msgs::msg::PointField::FLOAT32,
            "rgb", 1, sensor_msgs::msg::PointField::FLOAT32);

        std::size_t total_cluster_voxels = 0;

        for (const auto& cluster : frontier_clusters)
            total_cluster_voxels += cluster.frontier_voxels.size();

        cluster_modifier.resize(total_cluster_voxels);

        sensor_msgs::PointCloud2Iterator<float> cluster_x(cluster_msg, "x");
        sensor_msgs::PointCloud2Iterator<float> cluster_y(cluster_msg, "y");
        sensor_msgs::PointCloud2Iterator<float> cluster_z(cluster_msg, "z");
        sensor_msgs::PointCloud2Iterator<float> cluster_rgb(cluster_msg, "rgb");

        const std::uint32_t cluster_colors[] = {
            0x00FF0000,   // Red
            0x0000FF00,   // Green
            0x000000FF,   // Blue
            0x00FFFF00,   // Yellow
            0x00FF00FF,   // Magenta
            0x0000FFFF,   // Cyan
            0x00FF8000,   // Orange
            0x008000FF    // Purple
        };

        const std::size_t number_of_colors = sizeof(cluster_colors) / sizeof(cluster_colors[0]);

        for (std::size_t cluster_index = 0; cluster_index < frontier_clusters.size(); ++cluster_index){

            const std::uint32_t color = cluster_colors[cluster_index % number_of_colors];

            for (const auto& key : frontier_clusters[cluster_index].frontier_voxels){

                const octomap::point3d point = tree.keyToCoord(key);

                *cluster_x = point.x();
                *cluster_y = point.y();
                *cluster_z = point.z();

                std::memcpy(&(*cluster_rgb), &color, sizeof(std::uint32_t));

                ++cluster_x;
                ++cluster_y;
                ++cluster_z;
                ++cluster_rgb;
            }
        }

        frontier_cluster_pub_->publish(cluster_msg);

        /*
            Publishing the candidate viewpoints
        */

        sensor_msgs::msg::PointCloud2 candidate_msg;
        candidate_msg.header.frame_id = "map";
        candidate_msg.header.stamp = this->get_clock()->now();

        sensor_msgs::PointCloud2Modifier candidate_modifier(candidate_msg);
        candidate_modifier.setPointCloud2FieldsByString(1, "xyz");
        candidate_modifier.resize(candidate_viewpoints.size());

        sensor_msgs::PointCloud2Iterator<float> candidate_x(candidate_msg, "x");
        sensor_msgs::PointCloud2Iterator<float> candidate_y(candidate_msg, "y");
        sensor_msgs::PointCloud2Iterator<float> candidate_z(candidate_msg, "z");

        for (const auto& candidate : candidate_viewpoints){

            *candidate_x = static_cast<float>(candidate.position.x());
            *candidate_y = static_cast<float>(candidate.position.y());
            *candidate_z = static_cast<float>(candidate.position.z());

            ++candidate_x;
            ++candidate_y;
            ++candidate_z;
        }

        candidate_viewpoints_pub_->publish(candidate_msg);
    }

    nav_msgs::msg::OccupancyGrid MapperNode::publishProjectedMap(const octomap::OcTree& tree){

        nav_msgs::msg::OccupancyGrid grid;

        if (tree.size() == 0)
            return grid;

        const double resolution = tree.getResolution();

        if (std::abs(resolution - constants::map_resolution) > 1e-6){
            RCLCPP_WARN_THROTTLE(
                this->get_logger(),
                *this->get_clock(),
                5000,
                "[2D Projection] OctoMap resolution %.3f differs from configured resolution %.3f.",
                resolution,
                constants::map_resolution);
        }

        // Dynamically obtain the currently observed XY bounds.
        double min_x, min_y, min_z;
        double max_x, max_y, max_z;

        tree.getMetricMin(min_x, min_y, min_z);
        tree.getMetricMax(max_x, max_y, max_z);

        // Convert the projection limits into OctoMap keys.
        octomap::OcTreeKey min_key;
        octomap::OcTreeKey max_key;

        const octomap::point3d lower(static_cast<float>(min_x),static_cast<float>(min_y),static_cast<float>(constants::projection_z_min));
        const octomap::point3d upper(static_cast<float>(max_x),static_cast<float>(max_y),static_cast<float>(constants::projection_z_max));

        if (!tree.coordToKeyChecked(lower, min_key) || !tree.coordToKeyChecked(upper, max_key)){
            RCLCPP_WARN_THROTTLE(
                this->get_logger(),
                *this->get_clock(),
                5000,
                "[2D Projection] Projection bounds are outside the OctoMap key range.");
            return grid;
        }

        const std::uint32_t width = static_cast<std::uint32_t>(max_key[0] - min_key[0]) + 1U;
        const std::uint32_t height = static_cast<std::uint32_t>(max_key[1] - min_key[1]) + 1U;
        const std::uint32_t vertical_count = static_cast<std::uint32_t>(max_key[2] - min_key[2]) + 1U;

        if (width == 0U || height == 0U || vertical_count == 0U){
            RCLCPP_WARN(
                this->get_logger(),
                "[2D Projection] Invalid projected grid dimensions.");
            return grid;
        }

        // Create the ROS OccupancyGrid.

        grid.header.frame_id = "map";
        grid.header.stamp = this->get_clock()->now();
        grid.info.map_load_time = grid.header.stamp;
        grid.info.resolution = static_cast<float>(resolution);
        grid.info.width = width;
        grid.info.height = height;

        const double half_resolution = 0.5 * resolution;

        const octomap::point3d min_cell_centre = tree.keyToCoord(min_key);

        grid.info.origin.position.x =static_cast<double>(min_cell_centre.x()) - half_resolution;
        grid.info.origin.position.y =static_cast<double>(min_cell_centre.y()) - half_resolution;
        grid.info.origin.position.z = 0.0;

        grid.info.origin.orientation.x = 0.0;
        grid.info.origin.orientation.y = 0.0;
        grid.info.origin.orientation.z = 0.0;
        grid.info.origin.orientation.w = 1.0;

        // -1 = unknown, 0 = free, 100 = occupied.
        grid.data.assign( static_cast<std::size_t>(width) * static_cast<std::size_t>(height), -1);

        const double occupied_threshold = constants::projection_occupied_threshold;
        const double free_threshold = constants::projection_free_threshold;

        // Project every XY column through the complete configured wall height.
        for (std::uint32_t ix = 0; ix < width; ++ix){
            for (std::uint32_t iy = 0; iy < height; ++iy){

                std::uint32_t occupied_count = 0;
                std::uint32_t free_count = 0;

                const octomap::key_type key_x = static_cast<octomap::key_type>(min_key[0] + ix);
                const octomap::key_type key_y = static_cast<octomap::key_type>(min_key[1] + iy);

                for (std::uint32_t iz = 0; iz < vertical_count; ++iz){

                    const octomap::OcTreeKey key( key_x, key_y, static_cast<octomap::key_type>(min_key[2] + iz));
                    const octomap::OcTreeNode* node = tree.search(key);

                    // Missing nodes remain unknown and count in the denominator.
                    if (node == nullptr)
                        continue;
                    if (tree.isNodeOccupied(node))
                        ++occupied_count;
                    else
                        ++free_count;
                }

                const double occupied_ratio = static_cast<double>(occupied_count) / static_cast<double>(vertical_count);
                const double free_ratio = static_cast<double>(free_count) / static_cast<double>(vertical_count);

                std::int8_t value = -1;

                // Occupied takes precedence in mixed columns.
                if (occupied_ratio >= occupied_threshold)
                    value = 100;
                else if (free_ratio >= free_threshold)
                    value = 0;

                // OccupancyGrid uses row-major indexing: X changes fastest.
                const std::size_t index = static_cast<std::size_t>(iy) * width + ix;
                grid.data[index] = value;
            }
        }

        projected_map_pub_->publish(grid);

        return grid;

    }

    void MapperNode::odometryCallback(const px4_msgs::msg::VehicleOdometry::SharedPtr msg){

        if (msg->pose_frame != px4_msgs::msg::VehicleOdometry::POSE_FRAME_NED){
            RCLCPP_WARN_THROTTLE(
                this->get_logger(),
                *this->get_clock(),
                2000,
                "VehicleOdometry pose is not in NED frame.");
            return;
        }

        const tf2::Vector3 px4_origin_in_gz_enu(constants::px_origin_x_enu,constants::px_origin_y_enu,constants::px_origin_z_enu);

        // ENU X -> NED Y , ENU Y -> NED X , ENU Z -> NED -Z
        const tf2::Vector3 drone_position_px4_enu(msg->position[1],msg->position[0],-msg->position[2]);
        const tf2::Vector3 drone_position_enu = drone_position_px4_enu + px4_origin_in_gz_enu; 

        // PX4 quaternion is [w, x, y, z].
        // tf2::Quaternion constructor expects [x, y, z, w].
        const tf2::Quaternion q_ned_frd(
            msg->q[1],
            msg->q[2],
            msg->q[3],
            msg->q[0]);

        // Rotation that converts vectors from NED to ENU.
        const tf2::Matrix3x3 R_ned_to_enu(
            0, 1,  0,
            1, 0,  0,
            0, 0, -1);

        // Rotation that converts PX4 body FRD to ROS body FLU.
        const tf2::Matrix3x3 R_frd_to_flu(
            1,  0,  0,
            0, -1,  0,
            0, 0, -1);

        // Convert PX4 attitude into a rotation matrix.
        const tf2::Matrix3x3 R_ned_frd(q_ned_frd);

        // Convert the quaternion into ENU FLU state
        const tf2::Matrix3x3 R_enu_flu =
            R_ned_to_enu *
            R_ned_frd *
            R_frd_to_flu;

        tf2::Quaternion drone_q_enu_flu;

        R_enu_flu.getRotation(drone_q_enu_flu);

        {
            std::lock_guard<std::mutex> lock(odom_mutex_); // Locks the odom so the map callback cannot use it while odometry is getting updated

            latest_position_ = drone_position_enu;
            latest_orientation_ = drone_q_enu_flu;
            latest_odom_received_ = true;
        }
    }

    void MapperNode::mappingEnabledCallBack(const std_msgs::msg::Bool::SharedPtr msg){

        if (!mapping_enabled_ && msg->data)
            RCLCPP_INFO(
                this->get_logger(),
                "Exploration ENABLED by Mission Controller.");

        mapping_enabled_ = msg->data;
    }

    void MapperNode::blacklistCallback(const geometry_msgs::msg::Point::SharedPtr msg){

        blacklisted_viewpoints_.push_back(*msg);

        RCLCPP_WARN(
            this->get_logger(),
            "[BLCB] Received Geofence breach! Cluster near X:%.2f, Y:%.2f permanently blacklisted.",
            msg->x,
            msg->y);
    }

}  // namespace exploration

int main(int argc, char* argv[]){

    rclcpp::init(argc, argv);
    auto node = std::make_shared<exploration::MapperNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();

    return 0;
}