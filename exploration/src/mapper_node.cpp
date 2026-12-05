#include "exploration/mapper_node.hpp"
#include <functional>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <mutex>
#include <numeric>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <tf2/LinearMath/Matrix3x3.hpp>
#include <tf2/LinearMath/Quaternion.hpp>
#include <tf2/LinearMath/Vector3.hpp>
#include <octomap_msgs/conversions.h>
#include "exploration/constants.hpp"

namespace exploration{

    MapperNode::MapperNode()
        : Node("mapper_node"),                                                  // Generate a ROS Node named mapper_node
        map_manager_(constants::map_resolution),                                // Resolution set to map resolution
        latest_odom_received_(false),
        mapping_enabled_(false)
    {
        pointcloud_sub_ =
            this->create_subscription<sensor_msgs::msg::PointCloud2>(
                "/depth_camera/points",
                rclcpp::SensorDataQoS(),
                std::bind(
                    &MapperNode::pointCloudCallback, this, std::placeholders::_1));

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
        
        octomap_pub_ =
            this->create_publisher<octomap_msgs::msg::Octomap>(
                "/mapper/octomap",
                10);
        
        frontier_cluster_pub_ =
            this->create_publisher<sensor_msgs::msg::PointCloud2>(
                "/mapper/frontier_clusters",
                10);

        candidate_viewpoints_pub_ =
            this->create_publisher<sensor_msgs::msg::PointCloud2>(
                "/mapper/candidate_viewpoints",
                10);

        camera_pose_pub_ =
            this->create_publisher<
                geometry_msgs::msg::PoseStamped>(
                "/mapper/camera_pose",
                10);
        
        optimal_viewpoints_pub_ = 
            this->create_publisher<geometry_msgs::msg::PoseArray>(
                "/mapper/optimal_viewpoints", 
                10);

        RCLCPP_INFO(this->get_logger(),"Mapper node started.");
    }

    void MapperNode::pointCloudCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg){

        if (!mapping_enabled_)                                                      // Dont start until mapping is enabled by mission controller 
            return; 

        /*
            Getting the position of the drone  
        */

        tf2::Vector3 camera_position_enu;
        tf2::Quaternion camera_orientation_enu;

        {
            std::lock_guard<std::mutex> lock(odom_mutex_);

            if (!latest_odom_received_)
            {
                RCLCPP_WARN_THROTTLE(
                    this->get_logger(),
                    *this->get_clock(),
                    2000,
                    "Waiting for camera pos...");

                return;
            }

            camera_position_enu = latest_position_;
            camera_orientation_enu = latest_orientation_;
        }
        
        /*
            Publishing the camera position
        */

        geometry_msgs::msg::PoseStamped camera_pose_msg;
        camera_pose_msg.header.frame_id = "map";
        camera_pose_msg.header.stamp = this->get_clock()->now();

        camera_pose_msg.pose.position.x = camera_position_enu.x();
        camera_pose_msg.pose.position.y = camera_position_enu.y();
        camera_pose_msg.pose.position.z = camera_position_enu.z();
        camera_pose_msg.pose.orientation.x = camera_orientation_enu.x();
        camera_pose_msg.pose.orientation.y = camera_orientation_enu.y();
        camera_pose_msg.pose.orientation.z = camera_orientation_enu.z();
        camera_pose_msg.pose.orientation.w = camera_orientation_enu.w();

        camera_pose_pub_->publish(camera_pose_msg);

        /*
            Updating the octomap
        */

        octomap::Pointcloud octomap_cloud;                                          // Creating an empty octomap cloud

        sensor_msgs::PointCloud2ConstIterator<float> iter_x(*msg, "x");             // Creating iterators for the x,y,z 
        sensor_msgs::PointCloud2ConstIterator<float> iter_y(*msg, "y");             // All three together represent all the points as xi, yi, zi
        sensor_msgs::PointCloud2ConstIterator<float> iter_z(*msg, "z");

        const tf2::Matrix3x3 R_enu_from_camera(camera_orientation_enu);             // Conveting camera orientation into rotation matrix  

        const size_t point_count = static_cast<size_t>(msg->width) * static_cast<size_t>(msg->height);  // Calculate the number of points 

        for(size_t i =0 ; i<point_count ; ++i, ++iter_x, ++iter_y, ++iter_z){                           // Processes all the points one by one  

            const float x = *iter_x;
            const float y = *iter_y;
            const float z = *iter_z;

            if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)){
                continue;                                                           // If any point has any co ordinate as NaN || +- infinity then skip that point
            }

            const tf2::Vector3 point_camera_frame(x,y,z);                                                                   // Position relative to camera ie in FLU

            const tf2::Vector3 point_world = camera_position_enu + R_enu_from_camera*point_camera_frame;                    // Converting to point in world frame 

            octomap_cloud.push_back(point_world.x(),point_world.y(),point_world.z());                                       // Adding the transformed point into octocloud
        }
        
        const octomap::point3d sensor_origin(camera_position_enu.x(),camera_position_enu.y(),camera_position_enu.z());      // Set the origin as the position of camera 

        map_manager_.insertPointCloud(octomap_cloud,sensor_origin);                                                         // Updating the octomap

        /*
            Generating the frontier clusters and candidate viewpoints on them        
        */

        const octomap::OcTree& tree = map_manager_.getTree();                                                               // Gettting the octomap

        frontier_detector_.detectFrontiers(tree,octomap_cloud);                                                             // Detecting frontiers by passing the map and latest reading

        const auto frontier_voxels = frontier_detector_.getFrontierVoxels();                                                // Getting frontier voxels
        auto frontier_clusters = frontier_clusterer_.clusterFrontiers(tree,frontier_voxels);                                // Clustering the frontier voxels into frontiers

        const octomap::point3d uav_position(camera_position_enu.x(), camera_position_enu.y(), camera_position_enu.z());     // Get the current position of the uav
        auto candidate_viewpoints = candidate_viewpoint_generator_.generateCandidates(tree,frontier_clusters,uav_position);        // Generates candidate viewpoints from the clusters

        // 1. Identify which clusters generated the blacklisted viewpoints
        std::unordered_set<std::size_t> blacklisted_cluster_indices;
        for (const auto& candidate : candidate_viewpoints) {
            for (const auto& bad_pt : blacklisted_centroids_) {
                // Match the viewpoint coordinate directly (no reliance on frontier voxel distance)
                double dist = std::hypot(candidate.position.x() - bad_pt.x, candidate.position.y() - bad_pt.y);
                if (dist < 0.5) { // 0.5m captures the viewpoint perfectly
                    blacklisted_cluster_indices.insert(candidate.cluster_index);
                    break;
                }
            }
        }

        // 2. Purge blacklisted clusters (removes them from RViz)
        std::vector<FrontierCluster> valid_clusters;
        for (std::size_t i = 0; i < frontier_clusters.size(); ++i) {
            if (blacklisted_cluster_indices.find(i) == blacklisted_cluster_indices.end()) {
                valid_clusters.push_back(frontier_clusters[i]);
            }
        }
        frontier_clusters = std::move(valid_clusters);

        // 3. Purge blacklisted candidates (removes them from Information Gain processing)
        std::vector<CandidateViewpoint> valid_candidates;
        for (const auto& candidate : candidate_viewpoints) {
            if (blacklisted_cluster_indices.find(candidate.cluster_index) == blacklisted_cluster_indices.end()) {
                valid_candidates.push_back(candidate);
            }
        }
        candidate_viewpoints = std::move(valid_candidates);

        /*
            Calculating the information gain and getting the best candidate
        */

        auto ig_results = information_gain_.evaluateCandidates(tree, candidate_viewpoints);
        
        std::sort(ig_results.begin(), ig_results.end(), [](const InformationGainResult& a, const InformationGainResult& b){ // Sort the candidates by highest IG first
            return a.information_gain > b.information_gain;
        });

        geometry_msgs::msg::PoseArray viewpoints_msg;
        viewpoints_msg.header.frame_id = "map";
        viewpoints_msg.header.stamp = this->get_clock()->now();

        std::unordered_set<std::size_t> used_clusters;
        
        const double min_viewpoint_distance = constants::min_viewpoint_distance;                        // Viewpoints closer than this to the UAV give no new information

        for(const auto& res : ig_results){

            double dist_to_uav = std::hypot(res.candidate.position.x() - uav_position.x(),              // Skip candidates right in front of / under the drone
                                            res.candidate.position.y() - uav_position.y());
            if(dist_to_uav < min_viewpoint_distance)
                continue;

            // Only take the best viewpoint from each distinct cluster to prevent retrying the same blocked room
            if(used_clusters.find(res.candidate.cluster_index) == used_clusters.end()){
                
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
                if (viewpoints_msg.poses.size() >= 5) break; 
            }
        }

        if (!viewpoints_msg.poses.empty()) {
            optimal_viewpoints_pub_->publish(viewpoints_msg);
        }

        /*
            Publishing frontier clusters
        */

        sensor_msgs::msg::PointCloud2 cluster_msg;                              // Creating an empty frontier cluster msg
        cluster_msg.header.frame_id = "map";                                    
        cluster_msg.header.stamp = this->get_clock()->now();
        sensor_msgs::PointCloud2Modifier cluster_modifier(cluster_msg);
        cluster_modifier.setPointCloud2Fields(
            4,
            "x", 1, sensor_msgs::msg::PointField::FLOAT32,
            "y", 1, sensor_msgs::msg::PointField::FLOAT32,
            "z", 1, sensor_msgs::msg::PointField::FLOAT32,
            "rgb", 1, sensor_msgs::msg::PointField::FLOAT32);

        std::size_t total_cluster_voxels = 0;                                   // Count the total no of voxels
        for (const auto& cluster : frontier_clusters)
            total_cluster_voxels += cluster.frontier_voxels.size();
        cluster_modifier.resize(total_cluster_voxels);                          // Allocate space for this much no. of voxels in the msg

        sensor_msgs::PointCloud2Iterator<float> cluster_x(cluster_msg, "x");    // Create iterators for x,y,z and rgb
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

        const std::size_t number_of_colors = sizeof(cluster_colors) / sizeof(cluster_colors[0]);        // Count the no. of colors

        for (std::size_t cluster_index = 0; cluster_index < frontier_clusters.size(); ++cluster_index){ // Go through every cluster

            const std::uint32_t color = cluster_colors[cluster_index % number_of_colors];               // Assign color to each cluster

            for (const auto& key : frontier_clusters[cluster_index].frontier_voxels){                   // Go through voxels in this cluster

                const octomap::point3d point = tree.keyToCoord(key);                                    // Convert key to co ords

                *cluster_x = point.x();                                                                 // Write those co ords in msg    
                *cluster_y = point.y();
                *cluster_z = point.z();
                std::memcpy(&(*cluster_rgb),&color,sizeof(std::uint32_t));                              // Write the color in msg

                ++cluster_x;                                                                            // Move the iterators forward    
                ++cluster_y;
                ++cluster_z;
                ++cluster_rgb;
            }
        }

        frontier_cluster_pub_->publish(cluster_msg);                                                    // Publish the frontier cluster msg

        /*
            Publishing the candidate viewpoints 
        */

        sensor_msgs::msg::PointCloud2 candidate_msg;                                                // Generate an empty candidate msg 
        candidate_msg.header.frame_id = "map";
        candidate_msg.header.stamp = this->get_clock()->now();
        sensor_msgs::PointCloud2Modifier candidate_modifier(candidate_msg);
        candidate_modifier.setPointCloud2FieldsByString(1, "xyz");                                  // Resize it and set the parameters for it
        candidate_modifier.resize(candidate_viewpoints.size());


        sensor_msgs::PointCloud2Iterator<float> candidate_x(candidate_msg, "x");                    // Creating iterators for the co ordiantes
        sensor_msgs::PointCloud2Iterator<float> candidate_y(candidate_msg, "y");
        sensor_msgs::PointCloud2Iterator<float> candidate_z(candidate_msg, "z");

        for (const auto& candidate : candidate_viewpoints){

            *candidate_x =static_cast<float>(candidate.position.x());                               // Assiging the co ordinate values
            *candidate_y =static_cast<float>(candidate.position.y());                               
            *candidate_z =static_cast<float>(candidate.position.z());                               

            ++candidate_x;                                                                          // Increase the iterator forward
            ++candidate_y;
            ++candidate_z;
        }

        candidate_viewpoints_pub_->publish(candidate_msg);                                          // Publish the candidate viewpoints

        /*
            Publishing the octomap        
        */

        octomap_msgs::msg::Octomap map_msg;                                     // Creating an empty octomap msg to be sent

        if (octomap_msgs::binaryMapToMsg(tree, map_msg)){                       // Publishing the octomap in the octomap msg

            map_msg.header.frame_id = "map";                            
            map_msg.header.stamp = this->get_clock()->now();

            octomap_pub_->publish(map_msg);
        }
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
        
        const tf2::Vector3 px4_origin_in_gz_enu(constants::px_origin_x_enu,constants::px_origin_y_enu,constants::px_origin_z_enu);  // Origin of PX4 in the gazebo world 

        // ENU X -> NED Y , ENU Y -> NED X , ENU Z -> NED -Z
        const tf2::Vector3 drone_position_px4_enu(msg->position[1],msg->position[0],-msg->position[2]);     // Position of drone relative to PX4 origin
        const tf2::Vector3 drone_position_enu = drone_position_px4_enu + px4_origin_in_gz_enu;              // Position of drone relative to gazebo origin

        // PX4 quaternion is [w, x, y, z].
        // tf2::Quaternion constructor expects [x, y, z, w].
        const tf2::Quaternion q_ned_frd(msg->q[1],msg->q[2],msg->q[3],msg->q[0]);

        // Rotation that converts vectors from NED to ENU.
        const tf2::Matrix3x3 R_ned_to_enu(
                                            0, 1,  0,
                                            1, 0,  0,
                                            0, 0, -1
                                        );

        // Rotation that converts PX4 body FRD to ROS body FLU.
        const tf2::Matrix3x3 R_frd_to_flu(
                                            1,  0,  0,
                                            0, -1,  0,
                                            0, 0, -1
                                        );

        // Convert PX4 attitude into a rotation matrix.
        const tf2::Matrix3x3 R_ned_frd(q_ned_frd);

        // Convert the quaternion into ENU FLU state
        const tf2::Matrix3x3 R_enu_flu =
            R_ned_to_enu *
            R_ned_frd *
            R_frd_to_flu;

        tf2::Quaternion drone_q_enu_flu;

        R_enu_flu.getRotation(drone_q_enu_flu);

        const tf2::Vector3 camera_offset_flu(constants::camera_offset_flu_x,constants::camera_offset_flu_y,constants::camera_offset_flu_z); // Relative position of camera wrt to drone's base link
        
        const tf2::Vector3 camera_offset_enu = R_enu_flu * camera_offset_flu;               // Convert the camera offset from FLU to ENU

        const tf2::Vector3 camera_position_enu = drone_position_enu + camera_offset_enu;    // Camera position in world frame in ENU

        {
            std::lock_guard<std::mutex> lock(odom_mutex_);                                  // Locks the odom so that pointcloud cant use it while odom is getting updated

            latest_position_ = camera_position_enu;
            latest_orientation_ = drone_q_enu_flu;                                          // As drone and camera are facing the same direction so they have same orientation
            latest_odom_received_ = true;
        }
    }

    void MapperNode::mappingEnabledCallBack(const std_msgs::msg::Bool::SharedPtr msg){

        if (!mapping_enabled_ && msg->data) 
            RCLCPP_INFO(this->get_logger(), "Mapping ENABLED by Mission Controller. Starting OctoMap generation.");
        
        mapping_enabled_ = msg->data;
    }

    void MapperNode::blacklistCallback(const geometry_msgs::msg::Point::SharedPtr msg){
        blacklisted_centroids_.push_back(*msg);
        RCLCPP_WARN(this->get_logger(), "[MAPPER] Received Geofence breach! Cluster near X:%.2f, Y:%.2f permanently blacklisted.", msg->x, msg->y);
    }

}  // namespace exploration

int main(int argc, char* argv[]){

    rclcpp::init(argc, argv);
    auto node = std::make_shared<exploration::MapperNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();

    return 0;
}