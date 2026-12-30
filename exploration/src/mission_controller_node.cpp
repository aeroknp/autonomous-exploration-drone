#include <exploration/mission_controller_node.hpp>
#include "exploration/constants.hpp"
#include <tf2/LinearMath/Matrix3x3.hpp>
#include <tf2/LinearMath/Quaternion.hpp>
#include <algorithm>

namespace exploration{

    MissionControllerNode::MissionControllerNode() : Node("mission_controller_node"),
        current_state_ (MissionState::TAKEOFF),                                                                     // Initially it is in takeoff 
        active_viewpoint_locked_(false),
        requires_map_update_(false),
        current_path_index_(0),
        hold_for_replan_(false),
        drone_yaw_enu_(0),
        odom_received_(false),
        geofence_armed_(false),
        commanded_yaw_enu_(0),
        commanded_yawspeed_enu_(0),
        offboard_setpoint_counter_(0)
    {
        this->declare_parameter<double>("max_horizontal_velocity", constants::max_horizontal_velocity);             // m/s (safe for 1m corridors)
        this->declare_parameter<double>("max_yaw_rate", constants::max_yaw_rate);                                   // rad/s (~34 deg/s)
        this->declare_parameter<double>("waypoint_acceptance_radius", constants::waypoint_acceptance_radius);       // m (kept below the clearance margin so corners are not cut)
        this->declare_parameter<double>("target_arrival_tolerance", constants::target_arrival_tolerance);           // m
        this->declare_parameter<double>("yaw_arrival_tolerance", constants::target_yaw_arrival_tolerance);          // rad (~11 deg, drone must be facing the viewpoint yaw within this before it counts as reached)
        this->declare_parameter<double>("px4_offset_x", constants::px_origin_x_enu);                                // m (Gazebo ENU origin offset)
        this->declare_parameter<double>("px4_offset_y", constants::px_origin_y_enu);                                // m
        this->declare_parameter<double>("px4_offset_z", constants::px_origin_z_enu);                                // m
        this->declare_parameter<double>("exploration_completion_timeout", constants::exploration_complete_timeout); // seconds without frontiers
        this->declare_parameter<double>("min_viewpoint_distance", constants::min_viewpoint_distance);               // m (viewpoints closer than this to the drone are useless, keep above target_arrival_tolerance)
        this->declare_parameter<double>("failed_viewpoint_radius", constants::failed_viewpoint_radius);             // m (anything within this of a failed viewpoint is treated as failed too)
        this->declare_parameter<double>("failed_viewpoint_ttl", constants::failed_viewpoint_ttl);                   // seconds a failed viewpoint stays blacklisted
        this->declare_parameter<double>("recovery_spin_rate", constants::max_yaw_rate);                             // rad/s during the recovery spin
        this->declare_parameter<double>("control_frequency", 20.0);                                                 // Hz for PX4 setpoints                                                // Hz for PX4 setpoints

        max_horizontal_velocity_ = this->get_parameter("max_horizontal_velocity").as_double();
        max_yaw_rate_ = this->get_parameter("max_yaw_rate").as_double();
        waypoint_acceptance_radius_ = this->get_parameter("waypoint_acceptance_radius").as_double();
        target_arrival_tolerance_ = this->get_parameter("target_arrival_tolerance").as_double();
        yaw_arrival_tolerance_ = this->get_parameter("yaw_arrival_tolerance").as_double();
        px4_offset_x_ = this->get_parameter("px4_offset_x").as_double();
        px4_offset_y_ = this->get_parameter("px4_offset_y").as_double();
        px4_offset_z_ = this->get_parameter("px4_offset_z").as_double();
        exploration_completion_timeout_ = this->get_parameter("exploration_completion_timeout").as_double();
        control_frequency_ = this->get_parameter("control_frequency").as_double();
        min_viewpoint_distance_ = this->get_parameter("min_viewpoint_distance").as_double();
        failed_viewpoint_radius_ = this->get_parameter("failed_viewpoint_radius").as_double();
        failed_viewpoint_ttl_ = this->get_parameter("failed_viewpoint_ttl").as_double();
        recovery_spin_rate_ = this->get_parameter("recovery_spin_rate").as_double();

        optimal_viewpoints_sub_ = this->create_subscription<geometry_msgs::msg::PoseArray>(
            "/mapper/optimal_viewpoints", 10,
            std::bind(&MissionControllerNode::optimalViewpointsCallback, this, std::placeholders::_1));

        planned_path_sub_ = this->create_subscription<nav_msgs::msg::Path>(
            "/path_planner/planned_path", 10,
            std::bind(&MissionControllerNode::plannedPathCallback, this, std::placeholders::_1));

        path_status_sub_ = this->create_subscription<std_msgs::msg::String>(
            "/path_planner/status", 10,
            std::bind(&MissionControllerNode::pathStatusCallback, this, std::placeholders::_1));

        odometry_sub_ = this->create_subscription<px4_msgs::msg::VehicleOdometry>(
            "/fmu/out/vehicle_odometry", rclcpp::SensorDataQoS(),
            std::bind(&MissionControllerNode::odometryCallback, this, std::placeholders::_1));

        active_viewpoint_pub_ = this->create_publisher<geometry_msgs::msg::PoseStamped>(
            "/mission_controller/active_viewpoint", 10);

        trajectory_setpoint_pub_ = this->create_publisher<px4_msgs::msg::TrajectorySetpoint>(
            "/fmu/in/trajectory_setpoint", 10);

        offboard_control_mode_pub_ = this->create_publisher<px4_msgs::msg::OffboardControlMode>(
            "/fmu/in/offboard_control_mode", 10);
        
        exploration_enabled_pub_ = this->create_publisher<std_msgs::msg::Bool>(
            "/mission_controller/enable_exploration", 10);
        
        vehicle_command_pub_ = this->create_publisher<px4_msgs::msg::VehicleCommand>(
            "/fmu/in/vehicle_command", 10);

        blacklist_pub_ = this->create_publisher<geometry_msgs::msg::Point>(
            "/mission_controller/blacklist_point", 10);

        // Control loop timer
        const auto timer_period = std::chrono::duration<double>(1.0 / control_frequency_);
        control_timer_ = this->create_wall_timer(
            std::chrono::duration_cast<std::chrono::nanoseconds>(timer_period), 
            std::bind(&MissionControllerNode::controlLoop, this));

        last_control_time_ = this->now();
        last_viewpoint_time_ = this->now();
        
        RCLCPP_INFO(this->get_logger(), "Mission Controller Initialized at %.1f Hz.", control_frequency_);
    }

    void MissionControllerNode::optimalViewpointsCallback(const geometry_msgs::msg::PoseArray::SharedPtr msg){

        std::lock_guard<std::mutex> lock(state_mutex_);                                                                     // First lock the data
        last_viewpoint_time_ = this->now();

        if(msg->poses.empty()){
            if (current_state_ != MissionState::RETURN_TO_HOME && current_state_ != MissionState::FINISHED) {
                RCLCPP_INFO(this->get_logger(), "[OVPCB] No frontiers remaining. Initiating Return to Launch.");
                
                // Bypass the normal list and directly command a path to the designated exit point
                active_viewpoint_list_.clear();
                
                geometry_msgs::msg::Pose rtl_pose;
                rtl_pose.position.x = home_position_.x;
                rtl_pose.position.y = home_position_.y;
                rtl_pose.position.z = home_position_.z;
                
                active_viewpoint_list_.push_back(rtl_pose);
                
                active_viewpoint_index_ = 0;
                active_viewpoint_locked_ = true;
                current_state_ = MissionState::RETURN_TO_HOME;
                
                publishActiveViewpoint();
            }
            return;
        }

        bool is_new_list = false;                                                                                           // Assume same list iniitally 

        // Double-Buffer: Compare the incoming list against our background feed
        if(background_viewpoint_list_.empty()){                                                                                       
            is_new_list = true; 
        }
        else {                                                                                                              // If we already have a background list, then check the compare the first element 
            
            const double viewpoint_change_threshold = constants::viewpoint_change_threshold;

            for (size_t i = 0; i < msg->poses.size(); ++i) {

                const double dx =
                    msg->poses[i].position.x -
                    background_viewpoint_list_[i].position.x;

                const double dy =
                    msg->poses[i].position.y -
                    background_viewpoint_list_[i].position.y;

                if (std::hypot(dx, dy) > viewpoint_change_threshold) {
                    is_new_list = true;                                                                                     // If any of the viewpoints shifted more than threshold, then consider this as new list
                    break;
                }
            }
        }

        if(is_new_list){                                                                                                    // If the list is new, then we replace the list with the new list                        
            background_viewpoint_list_ = msg->poses;      
            requires_map_update_ = false;                                                                                   // Since now we have a list we no longer require a map update
        }
            
        if(current_state_ == MissionState::WAITING_FOR_VIEWPOINT && !background_viewpoint_list_.empty() && !requires_map_update_){  // This is supposed to lock the viewpoint whenever we were waiting for viewpoint

            std::vector<geometry_msgs::msg::Pose> usable_viewpoints = filterViewpoints(background_viewpoint_list_);         // Remove viewpoints under the drone or the ones that recently failed

            if(usable_viewpoints.empty()){                                                                                  // Nothing worth flying to, so spin in place to refresh the map instead of looping
                RCLCPP_WARN(this->get_logger(), "[OVCB] No usable viewpoints (too close or recently failed). Starting recovery spin.");
                spin_accumulated_ = 0.0;
                current_state_ = MissionState::RECOVERY_SPIN;
                return;
            }

            active_viewpoint_list_ = usable_viewpoints;                                                                     // Transfer filtered background data safely into the locked active execution sequence
            active_viewpoint_index_ = 0;
            active_viewpoint_locked_ = true;                                                                                // Lock activated
            current_state_ = MissionState::WAITING_FOR_PATH;

            RCLCPP_INFO(this->get_logger(), "[OVCB] Index reseted to 0. Locking the top viewpoint and requesting the path.");
            publishActiveViewpoint();
        }

    }

    void MissionControllerNode::publishActiveViewpoint(){

        geometry_msgs::msg::PoseStamped active_msg;
        active_msg.header.frame_id = "map";
        active_msg.header.stamp = this->now();
        active_msg.pose = active_viewpoint_list_[active_viewpoint_index_];
        
        // Save the orientation for the carrot generator's final target yaw
        active_msg.pose.position.z = constants::target_z;
        active_viewpoint_ = active_msg; 

        RCLCPP_INFO(this->get_logger(), "[ViewPointPublisher] New active viewpoint published %zu/%zu at (%.2f, %.2f, %.2f)",
            active_viewpoint_index_ + 1, active_viewpoint_list_.size(),
            active_msg.pose.position.x, active_msg.pose.position.y, active_msg.pose.position.z);

        active_viewpoint_pub_->publish(active_msg);
    }

    void MissionControllerNode::plannedPathCallback(const nav_msgs::msg::Path::SharedPtr msg){

        std::lock_guard<std::mutex> lock(state_mutex_);                                                                     
        if(msg->poses.empty())                                                                                              // If the path is empty then return 
            return;

        if(current_state_ != MissionState::RETURN_TO_HOME && geofence_armed_){

            bool path_goes_outside = false;
            
            // Define an exit cuboid exactly at the entry point (Assuming take-off facing +X direction)
            double exit_min_x = home_position_.x - 0.5;
            double exit_max_x = home_position_.x + 0.5;
            double exit_min_y = home_position_.y - 0.5;
            double exit_max_y = home_position_.y + 0.5;

            for(const auto& pose_stamped : msg->poses){
                double px = pose_stamped.pose.position.x;
                double py = pose_stamped.pose.position.y;
                if (px > exit_min_x && px < exit_max_x && py > exit_min_y && py < exit_max_y) {
                    path_goes_outside = true;
                    break;
                }
            }

            if(path_goes_outside){
                RCLCPP_WARN(this->get_logger(), "[GEOFENCE] Path breaches the maze exit! Blacklisting cluster.");
                
                // Publish the current viewpoint so the Mapper can blacklist its parent cluster
                geometry_msgs::msg::Point blacklist_msg;
                blacklist_msg.x = active_viewpoint_list_[active_viewpoint_index_].position.x;
                blacklist_msg.y = active_viewpoint_list_[active_viewpoint_index_].position.y;
                blacklist_msg.z = active_viewpoint_list_[active_viewpoint_index_].position.z;
                blacklist_pub_->publish(blacklist_msg);

                // Drop the lock and immediately request a new list
                current_state_ = MissionState::WAITING_FOR_VIEWPOINT;
                active_viewpoint_locked_ = false;
                return; // Abort this path entirely
            }
        }

        if(current_state_ == MissionState::WAITING_FOR_PATH || current_state_ == MissionState::EXECUTING_PATH){             // If we are waiting for path or executing the path

            current_path_ = *msg;                                                                                           // Set this as the current path 
            current_path_index_ = 0;                                                                                        // Set it as zero
            hold_for_replan_ = false;                                                                                       // A fresh path has arrived, so we can move again

            current_state_ = MissionState::EXECUTING_PATH;                                                                  // Update it as executing path
            RCLCPP_INFO(this->get_logger(), "[PlannedPathCallBack] Executing path (%zu points).", current_path_.poses.size());    
        }
    }

    void MissionControllerNode::pathStatusCallback(const std_msgs::msg::String::SharedPtr msg){

        std::lock_guard<std::mutex> lock(state_mutex_);
        
        if(msg->data == "PATH_FAILED" && (current_state_ == MissionState::EXECUTING_PATH || current_state_ == MissionState::WAITING_FOR_PATH)){ // If the path is failed and we are executing it
            RCLCPP_WARN(this->get_logger(), "[CONTROLLER-PSCB] Path Planner unable to find collision free path for this viewpoint.");            
            
            hold_for_replan_ = false;
            commanded_position_enu_ = drone_position_enu_;                                                                  // Hold the current position                                          
            commanded_velocity_enu_.x = 0.0;
            commanded_velocity_enu_.y = 0.0;
            commanded_velocity_enu_.z = 0.0;
            commanded_yawspeed_enu_ = 0.0;

            if(active_viewpoint_index_ < active_viewpoint_list_.size()){                                                    // Blacklist the viewpoint we just failed on so it is not picked again immediately
                FailedViewpoint failed;
                failed.x = active_viewpoint_list_[active_viewpoint_index_].position.x;
                failed.y = active_viewpoint_list_[active_viewpoint_index_].position.y;
                failed.stamp = this->now();
                failed_viewpoints_.push_back(failed);
            }

            do{
                active_viewpoint_index_++;                                                                                  // Check the next viewpoint in the list
            } while(active_viewpoint_index_ < active_viewpoint_list_.size() &&
                    !isViewpointUsable(active_viewpoint_list_[active_viewpoint_index_]));                                   // Skip the ones that are right under the drone or already failed
            
            if(active_viewpoint_index_ < active_viewpoint_list_.size()){
                RCLCPP_WARN(this->get_logger(), "[PSCB] Path failed. Requesting path to alternative viewpoint %zu.", active_viewpoint_index_ + 1);
                current_state_ = MissionState::WAITING_FOR_PATH;
                publishActiveViewpoint();
            } 
            else{
                RCLCPP_WARN(this->get_logger(), "[PSCB] All alternative viewpoints failed or unusable. Starting recovery spin.");
                spin_accumulated_ = 0.0;
                current_state_ = MissionState::RECOVERY_SPIN;                                                               // Spin in place to see new data, failed viewpoints stay blacklisted until their timeout expires
                active_viewpoint_locked_ = false;
            }
        }

        if(msg->data == "PATH_UNSAFE" && current_state_ == MissionState::EXECUTING_PATH){                                   // Planner found an obstacle on the path we are flying
            RCLCPP_WARN(this->get_logger(), "[CONTROLLER-PSCB] Path is no longer safe. Hovering until the planner replans.");

            hold_for_replan_ = true;                                                                                        // Stop right here and wait for a new path
            commanded_position_enu_.x = drone_position_enu_.x;
            commanded_position_enu_.y = drone_position_enu_.y;
            commanded_velocity_enu_.x = 0.0;
            commanded_velocity_enu_.y = 0.0;
            commanded_velocity_enu_.z = 0.0;
            commanded_yawspeed_enu_ = 0.0;
        }
    }

    void MissionControllerNode::odometryCallback(const px4_msgs::msg::VehicleOdometry::SharedPtr msg){

        std::lock_guard<std::mutex> lock(state_mutex_);
        
        const double px4_ned_x = msg->position[0];                                                                          // Convert from ENU to NED
        const double px4_ned_y = msg->position[1];
        const double px4_ned_z = msg->position[2];

        drone_position_enu_.x = px4_ned_y + px4_offset_x_;
        drone_position_enu_.y = px4_ned_x + px4_offset_y_;
        drone_position_enu_.z = -px4_ned_z + px4_offset_z_;

        const tf2::Quaternion q_ned_frd(msg->q[1], msg->q[2], msg->q[3], msg->q[0]);
        const tf2::Matrix3x3 R_ned_to_enu(0, 1, 0, 1, 0, 0, 0, 0, -1);
        const tf2::Matrix3x3 R_frd_to_flu(1, 0, 0, 0, -1, 0, 0, 0, -1);
        const tf2::Matrix3x3 R_enu_flu = R_ned_to_enu * tf2::Matrix3x3(q_ned_frd) * R_frd_to_flu;
        
        double roll, pitch;
        R_enu_flu.getRPY(roll, pitch, drone_yaw_enu_);

        if(!odom_received_){
            commanded_position_enu_ = drone_position_enu_;
            commanded_position_enu_.z = constants::target_z;
            commanded_yaw_enu_ = drone_yaw_enu_;
            odom_received_ = true;
        }
    }

    void MissionControllerNode::controlLoop(){
        
        std::lock_guard<std::mutex> lock(state_mutex_); 
        if (!odom_received_)                                                                                                // If odometry is not there then return back
            return;

        rclcpp::Time current_time = this->now();                                                                            // Get the current time 
        double dt = (current_time - last_control_time_).seconds();                                          
        last_control_time_ = current_time;

        if(dt <= 0.0 || dt > 0.5){
            dt = 1.0 / control_frequency_;
        }

        if(!geofence_armed_ && ( current_state_ == MissionState::ENTERING_MAZE || 
                                 current_state_ == MissionState::WAITING_FOR_VIEWPOINT || 
                                 current_state_ == MissionState::WAITING_FOR_PATH || 
                                 current_state_ == MissionState::EXECUTING_PATH)){
            
            double dist_from_home = std::hypot(drone_position_enu_.x - home_position_.x, drone_position_enu_.y - home_position_.y);
            
            // 2.0 meters safely clears the 2ft x 2ft launch area and standard 2m x 2m room
            if (dist_from_home > constants::geofence_arming_distance) {
                geofence_armed_ = true;
                RCLCPP_INFO(this->get_logger(), "[GEOFENCE] Drone cleared launch zone (%.2fm). Exit geofence ARMED.", dist_from_home);
            }
        }

        if(current_state_ == MissionState::TAKEOFF){
            
            if (offboard_setpoint_counter_ < 20)                                                                            // Stream ~20 setpoints before switching mode (PX4 safety requirement)
                offboard_setpoint_counter_++;

            else if(offboard_setpoint_counter_ == 20){                                      
                engageOffboardMode();                                                                                       // Switch to offboard mode 
                arm();                                                                                                      // Arm the drone
                offboard_setpoint_counter_++;
                RCLCPP_INFO(this->get_logger(), "[TAKEOFF] Armed and Offboard engaged. Climbing to 1.2m.");
            }

            commanded_position_enu_.z = 1.2;                                                                                // Command position as 1.2 m
            
            if(std::abs(drone_position_enu_.z - 1.2) < 0.1){                                                                // When altitude is reached
                current_state_ = MissionState::HOVER_STABILIZE;                                                             // Change state to hover
                hover_start_time_ = current_time;                                                                           // Start timer
                RCLCPP_INFO(this->get_logger(), "[TAKEOFF] Target altitude reached. Hovering 3.0s to settle sensors.");
            }
        }

        else if(current_state_ == MissionState::HOVER_STABILIZE){                                                           // If we are in hover mode 
            
            commanded_velocity_enu_.x = 0.0;                                                                                // Cmd zero velocities    
            commanded_velocity_enu_.y = 0.0;
            commanded_velocity_enu_.z = 0.0;
            commanded_yawspeed_enu_ = 0.0;

            if((current_time - hover_start_time_).seconds() >= 3.0){                                                        // After 3 secs has passed send command to enable exploration nodes

                home_position_.x = drone_position_enu_.x;
                home_position_.y = drone_position_enu_.y;
                home_position_.z = drone_position_enu_.z;

                // Command the drone to move 0.6m forward along its initial heading
                constexpr double entry_distance = constants::forward_motion;

                commanded_position_enu_.x = home_position_.x + entry_distance * std::cos(drone_yaw_enu_);
                commanded_position_enu_.y = home_position_.y + entry_distance * std::sin(drone_yaw_enu_);
                commanded_position_enu_.z = constants::target_z;
                commanded_yaw_enu_ = drone_yaw_enu_;

                RCLCPP_INFO(this->get_logger(),"[HOVER_STABILIZE] Stabilisation complete. Home locked at (%.2f, %.2f). Entering maze: target (%.2f, %.2f).",
                    home_position_.x,
                    home_position_.y,
                    commanded_position_enu_.x,
                    commanded_position_enu_.y);

                current_state_ = MissionState::ENTERING_MAZE;
            }
        }

        else if(current_state_ == MissionState::ENTERING_MAZE){

            commanded_velocity_enu_.x = 0.0;
            commanded_velocity_enu_.y = 0.0;
            commanded_velocity_enu_.z = 0.0;
            commanded_yawspeed_enu_ = 0.0;

            const double distance_to_entry = distanceBetween(drone_position_enu_, commanded_position_enu_);

            if(distance_to_entry < 0.05 && geofence_armed_){

                RCLCPP_INFO(this->get_logger(), "[ENTERING_MAZE] Entry target reached. Geofence armed. Enabling exploration.");

                publishExplorationEnabled(true);
                current_state_ = MissionState::WAITING_FOR_VIEWPOINT;
                last_viewpoint_time_ = current_time;
            }
        }

        if(current_state_ == MissionState::WAITING_FOR_VIEWPOINT){                                                          // Check for exploration complete timeout
            if ((current_time - last_viewpoint_time_).seconds() > exploration_completion_timeout_) {
                if (current_state_ != MissionState::FINISHED) {
                    RCLCPP_INFO(this->get_logger(), "[LOOP] Exploration complete. Transitioning to FINISHED hover.");
                    current_state_ = MissionState::FINISHED;
                }
            }
        }

        if(current_state_ == MissionState::EXECUTING_PATH && !current_path_.poses.empty()){                                 // If we are executing a non empty path 

            if(hold_for_replan_){                                                                                           // The path was declared unsafe, stay still until the planner sends a new one
                commanded_velocity_enu_.x = 0.0;
                commanded_velocity_enu_.y = 0.0;
                commanded_velocity_enu_.z = 0.0;
                commanded_yawspeed_enu_ = 0.0;
            }
            else{

                geometry_msgs::msg::Point target_waypoint = current_path_.poses[current_path_index_].pose.position;         // Get the target waypoint
                target_waypoint.z = constants::target_z;                                                                    // Override z to target z
                double dist_to_waypoint = distanceBetween(drone_position_enu_, target_waypoint);                            // Calculate its distance

                bool is_last_point = (current_path_index_ == current_path_.poses.size() - 1);                               // Check if it is last one
                double acceptance_threshold = is_last_point ? target_arrival_tolerance_ : waypoint_acceptance_radius_;      // If it is last point then set tolerance to target arrival else waypoint acceptance 

                while(!is_last_point && dist_to_waypoint < acceptance_threshold){                                           // Once we reach that point, advance (skips every waypoint we are already inside)
                    current_path_index_++;                                                                                  // Advance the viewpoint
                    target_waypoint = current_path_.poses[current_path_index_].pose.position;                               // Set the next target waypoint
                    target_waypoint.z = constants::target_z;
                    dist_to_waypoint = distanceBetween(drone_position_enu_, target_waypoint);
                    is_last_point = (current_path_index_ == current_path_.poses.size() - 1);
                    acceptance_threshold = is_last_point ? target_arrival_tolerance_ : waypoint_acceptance_radius_;
                }

                tf2::Quaternion arrival_q(                                                                                  // Yaw that the active viewpoint wants the drone to face at the end
                    active_viewpoint_.pose.orientation.x,
                    active_viewpoint_.pose.orientation.y,
                    active_viewpoint_.pose.orientation.z,
                    active_viewpoint_.pose.orientation.w);
                double arrival_r, arrival_p, viewpoint_yaw;
                tf2::Matrix3x3(arrival_q).getRPY(arrival_r, arrival_p, viewpoint_yaw);
                double final_yaw_error = std::abs(shortestAngularDistance(drone_yaw_enu_, viewpoint_yaw));                  // Compare with the drone's actual yaw, not the commanded one

                if(is_last_point && dist_to_waypoint < acceptance_threshold && final_yaw_error >= yaw_arrival_tolerance_)   // Position reached but still turning, keep rotating (carrot keeps updating yaw below)
                    RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000, "[LOOP] At viewpoint position, waiting for yaw (error %.2f rad).", final_yaw_error);

                if(is_last_point && dist_to_waypoint < acceptance_threshold && final_yaw_error < yaw_arrival_tolerance_){   // Once we reach the last point (position AND yaw)
                    RCLCPP_INFO(this->get_logger(), "[LOOP] Arrived at active viewpoint. Releasing lock.");                 // Set it as reached 
                    current_state_ = MissionState::WAITING_FOR_VIEWPOINT;
                    active_viewpoint_locked_ = false;
                }

                double target_yaw = commanded_yaw_enu_;
                double speed_scale = 1.0;                                                                                   // 1 = full speed, 0 = do not translate at all
                if(!is_last_point){                                                                                        // If this is not the final point then calculate the yaw

                    const geometry_msgs::msg::Point segment_start = (current_path_index_ > 0)                               // Face along the path segment we are flying, this does not jump around when we get close to the waypoint
                                                                    ? current_path_.poses[current_path_index_ - 1].pose.position
                                                                    : drone_position_enu_;
                    const double segment_dx = target_waypoint.x - segment_start.x;
                    const double segment_dy = target_waypoint.y - segment_start.y;

                    if(std::hypot(segment_dx, segment_dy) > 1e-3)
                        target_yaw = std::atan2(segment_dy, segment_dx);
                    else
                        target_yaw = std::atan2(target_waypoint.y - drone_position_enu_.y, target_waypoint.x - drone_position_enu_.x);

                    const double yaw_error = std::abs(shortestAngularDistance(drone_yaw_enu_, target_yaw));                 // Slow down while the drone is not facing the way it is going, the camera only sees forward
                    speed_scale = std::clamp(1.0 - yaw_error / constants::yaw_gate_full_stop_angle, 0.0, 1.0);
                }
                
                else{                                                                                                       // If this is the final point then unpack the quaternion and get the required yaw of that viewpoint
                    tf2::Quaternion q(
                        active_viewpoint_.pose.orientation.x,
                        active_viewpoint_.pose.orientation.y,
                        active_viewpoint_.pose.orientation.z,
                        active_viewpoint_.pose.orientation.w);
                    double r, p;
                    tf2::Matrix3x3(q).getRPY(r, p, target_yaw);
                }

                updateCarrotSetpoint(target_waypoint, target_yaw, dt, speed_scale);                                         // Move the carrot setpoooint
            }

        } 
        
        else{                                                                                                               // If we are not executing a non empty path then hover
            commanded_velocity_enu_.x = 0.0;
            commanded_velocity_enu_.y = 0.0;
            commanded_velocity_enu_.z = 0.0;

            if(current_state_ == MissionState::RECOVERY_SPIN){                                                              // Slow 360 degree spin so the camera sees the surroundings again and the map/viewpoints get refreshed
                const double spin_step = recovery_spin_rate_ * dt;
                commanded_yaw_enu_ = normalizeAngle(commanded_yaw_enu_ + spin_step);                                        // Actually integrate the yaw, PX4 follows the yaw setpoint not just the yawspeed
                commanded_yawspeed_enu_ = recovery_spin_rate_;
                spin_accumulated_ += spin_step;

                if(spin_accumulated_ >= 2.0 * M_PI){                                                                        // Full rotation done
                    RCLCPP_INFO(this->get_logger(), "[LOOP] Recovery spin complete. Requesting new viewpoints.");
                    commanded_yawspeed_enu_ = 0.0;
                    current_state_ = MissionState::WAITING_FOR_VIEWPOINT;
                    last_viewpoint_time_ = current_time;
                }
            }
            else if(current_state_ == MissionState::WAITING_FOR_VIEWPOINT)
                commanded_yawspeed_enu_ = 0.4;                                                                              // If we are stuck waiting for viewpoint, do a spin at the current location 
            else 
                commanded_yawspeed_enu_ = 0.0;                                                                              // If WAITING_FOR_PATH (A* is currently calculating), hold perfectly still                                                                               
            
            
        }

        px4_msgs::msg::TrajectorySetpoint sp = convertENUtoNED(                                                             // Convert ENU to NED and publish
            commanded_position_enu_, 
            commanded_velocity_enu_, 
            commanded_yaw_enu_, 
            commanded_yawspeed_enu_);

        px4_msgs::msg::OffboardControlMode ocm_msg;                                                                         // Broadcast the Offboard Control Mode heartbeat
        ocm_msg.position = true;
        ocm_msg.velocity = false;
        ocm_msg.acceleration = false;
        ocm_msg.attitude = false;
        ocm_msg.body_rate = false;
        ocm_msg.timestamp = current_time.nanoseconds() / 1000ULL;
        offboard_control_mode_pub_->publish(ocm_msg);

        // Determine current state string for readable printing
        std::string state_str;
        switch(current_state_) {
            case MissionState::TAKEOFF:               state_str = "TAKEOFF"; break;
            case MissionState::HOVER_STABILIZE:       state_str = "HOVER_STABILIZE"; break;
            case MissionState::WAITING_FOR_VIEWPOINT: state_str = "WAITING_VIEWPOINT"; break;
            case MissionState::WAITING_FOR_PATH:      state_str = "WAITING_PATH"; break;
            case MissionState::EXECUTING_PATH:        state_str = "EXECUTING_PATH"; break;
            case MissionState::RECOVERY_SPIN:         state_str = "RECOVERY_SPIN"; break;
            case MissionState::RETURN_TO_HOME:        state_str = "RETURN_TO_HOME"; break;
            case MissionState::FINISHED:              state_str = "FINISHED_HOVER"; break;
            case MissionState::ENTERING_MAZE:         state_str = "ENTERING_MAZE"; break;
        }

        // Print system telemetry exactly once every 1.0 seconds (1000 ms)
        RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
            "[LOOP] State: %s | Path: %zu/%zu | CmdVel: (%.2f, %.2f, %.2f)",
            state_str.c_str(), 
            current_path_index_, 
            current_path_.poses.size(),
            commanded_velocity_enu_.x, 
            commanded_velocity_enu_.y, 
            commanded_velocity_enu_.z);

        sp.timestamp = current_time.nanoseconds() / 1000ULL;                                                                // Publish the setpoint
        trajectory_setpoint_pub_->publish(sp);
    }

    bool MissionControllerNode::isViewpointUsable(const geometry_msgs::msg::Pose& pose) const{

        double dist_to_drone = std::hypot(pose.position.x - drone_position_enu_.x, pose.position.y - drone_position_enu_.y);
        if(dist_to_drone < min_viewpoint_distance_)                                                                         // Too close to the drone, flying there gives no new information
            return false;

        const rclcpp::Time now = this->now();
        for(const auto& failed : failed_viewpoints_){                                                                       // Check against the temporary blacklist
            if((now - failed.stamp).seconds() < failed_viewpoint_ttl_ &&                                                    // Only entries which have not expired
               std::hypot(pose.position.x - failed.x, pose.position.y - failed.y) < failed_viewpoint_radius_)
                return false;
        }

        return true;
    }

    std::vector<geometry_msgs::msg::Pose> MissionControllerNode::filterViewpoints(const std::vector<geometry_msgs::msg::Pose>& in) const{

        std::vector<geometry_msgs::msg::Pose> out;
        for(const auto& pose : in){
            if(isViewpointUsable(pose))
                out.push_back(pose);
        }
        return out;
    }

    void MissionControllerNode::updateCarrotSetpoint(const geometry_msgs::msg::Point& target_pt, double target_yaw, double dt, double speed_scale){

        double dx = target_pt.x - commanded_position_enu_.x;                                                    
        double dy = target_pt.y - commanded_position_enu_.y;
        double dist_xy = std::hypot(dx, dy);

        double max_xy_step = max_horizontal_velocity_ * dt * speed_scale;                                                   // Calculate maximum allowable movement (reduced while the drone is still turning)

        const double carrot_lead = std::hypot(commanded_position_enu_.x - drone_position_enu_.x,                            // If the drone is lagging far behind the carrot, wait for it to catch up
                                              commanded_position_enu_.y - drone_position_enu_.y);
        if(carrot_lead > constants::carrot_lead_limit)
            max_xy_step = 0.0;

        if(dist_xy > 1e-4){
            double actual_xy_step = std::min(dist_xy, max_xy_step);                                                         // Caclulate the actual step 
            commanded_velocity_enu_.x = (dx / dist_xy) * (actual_xy_step / dt);                                             // Get the velocity and position from this
            commanded_velocity_enu_.y = (dy / dist_xy) * (actual_xy_step / dt);
            commanded_position_enu_.x += (dx / dist_xy) * actual_xy_step;
            commanded_position_enu_.y += (dy / dist_xy) * actual_xy_step;
        } 
        else{                                                                                                               // If drone is very close to target just hover
            commanded_position_enu_.x = target_pt.x;
            commanded_position_enu_.y = target_pt.y;
            commanded_velocity_enu_.x = 0.0;
            commanded_velocity_enu_.y = 0.0;
        }

        double yaw_diff = shortestAngularDistance(commanded_yaw_enu_, target_yaw);                                          // Get the yaw difference
        double max_yaw_step = max_yaw_rate_ * dt;                                                                           // Get the max yaw step
        if(std::abs(yaw_diff) > 1e-4){
            double actual_yaw_step = std::min(std::abs(yaw_diff), max_yaw_step);
            commanded_yawspeed_enu_ = std::copysign(actual_yaw_step / dt, yaw_diff);
            commanded_yaw_enu_ = normalizeAngle(commanded_yaw_enu_ + std::copysign(actual_yaw_step, yaw_diff));
        } 
        else{
            commanded_yaw_enu_ = target_yaw;
            commanded_yawspeed_enu_ = 0.0;
        }
    }

    double MissionControllerNode::distanceBetween(const geometry_msgs::msg::Point& a, const geometry_msgs::msg::Point& b) const{
        return std::sqrt(std::pow(a.x - b.x, 2) + std::pow(a.y - b.y, 2));
    }

    double MissionControllerNode::normalizeAngle(double angle) const{                                                       // Normalize any angle between -pi to pi

        while (angle > M_PI) 
            angle -= 2.0 * M_PI;
        while (angle < -M_PI) 
            angle += 2.0 * M_PI;

        return angle;
    }

    double MissionControllerNode::shortestAngularDistance(double from, double to) const{
        return normalizeAngle(to - from);                                                                                   // Calculate the distance between normalized angles
    }

    px4_msgs::msg::TrajectorySetpoint MissionControllerNode::convertENUtoNED(const geometry_msgs::msg::Point& pos_enu, const geometry_msgs::msg::Point& vel_enu,
                                                                             double yaw_enu, double yawspeed_enu) const{

        px4_msgs::msg::TrajectorySetpoint sp;                                                                               // Get an empty setpoint

        const double px4_enu_x = pos_enu.x - px4_offset_x_;                                                                 // Get the offsets
        const double px4_enu_y = pos_enu.y - px4_offset_y_;
        const double px4_enu_z = pos_enu.z - px4_offset_z_;

        sp.position[0] = static_cast<float>(px4_enu_y);                                                                     // Convert the position
        sp.position[1] = static_cast<float>(px4_enu_x);
        sp.position[2] = static_cast<float>(-px4_enu_z);

        sp.velocity[0] = static_cast<float>(vel_enu.y);                                                                     // Convert the velocities
        sp.velocity[1] = static_cast<float>(vel_enu.x);                                                             
        sp.velocity[2] = static_cast<float>(-vel_enu.z);

        sp.yaw = static_cast<float>(normalizeAngle(-yaw_enu + M_PI_2));                                                     // Convert the yaw rate and yaw
        sp.yawspeed = static_cast<float>(-yawspeed_enu);

        sp.acceleration = {NAN, NAN, NAN};                                                                                  // Leave acceleration and jerk 
        sp.jerk = {NAN, NAN, NAN};

        return sp;
    }

    void MissionControllerNode::publishVehicleCommand(uint16_t command, float param1, float param2) {
        px4_msgs::msg::VehicleCommand msg{};
        msg.param1 = param1;
        msg.param2 = param2;
        msg.command = command;
        msg.target_system = 1;
        msg.target_component = 1;
        msg.source_system = 1;
        msg.source_component = 1;
        msg.from_external = true;
        msg.timestamp = this->now().nanoseconds() / 1000ULL;
        vehicle_command_pub_->publish(msg);
    }

    void MissionControllerNode::arm() {
        publishVehicleCommand(px4_msgs::msg::VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0);
    }

    void MissionControllerNode::engageOffboardMode() {
        publishVehicleCommand(px4_msgs::msg::VehicleCommand::VEHICLE_CMD_DO_SET_MODE, 1.0, 6.0);
    }

    void MissionControllerNode::publishExplorationEnabled(bool enabled) {
        std_msgs::msg::Bool msg;
        msg.data = enabled;
        exploration_enabled_pub_->publish(msg);
    }
}   // Namespace exploration

int main(int argc, char* argv[]){

    rclcpp::init(argc, argv);
    auto node = std::make_shared<exploration::MissionControllerNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    
    return 0;
}