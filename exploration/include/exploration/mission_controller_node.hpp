#pragma once
#include <memory>
#include <mutex>
#include <string>
#include <vector>
#include <cmath>
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/pose_array.hpp>
#include <geometry_msgs/msg/point.hpp>
#include <nav_msgs/msg/path.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/bool.hpp>
#include <px4_msgs/msg/vehicle_odometry.hpp>
#include <px4_msgs/msg/vehicle_command.hpp>
#include <px4_msgs/msg/vehicle_status.hpp>
#include <px4_msgs/msg/trajectory_setpoint.hpp>
#include <px4_msgs/msg/offboard_control_mode.hpp>

namespace exploration{

    enum class MissionState{
        IDLE,
        TAKEOFF,
        HOVER_STABILIZE,
        ENTERING_MAZE,
        WAITING_FOR_VIEWPOINT,
        WAITING_FOR_PATH,
        EXECUTING_PATH,
        RECOVERY_SPIN,
        RETURN_TO_HOME,
        FINISHED
    };

    struct FailedViewpoint{                                                                                     // A viewpoint for which A* could not generate a safe path
        double x;
        double y;
        rclcpp::Time stamp;                                                                                     // When it failed, used to expire the blacklist entry
    };

    class MissionControllerNode : public rclcpp::Node{

        public:

            MissionControllerNode();

        private:

            void publishVehicleCommand(uint16_t command, float param1 = 0.0, float param2 = 0.0);
            void arm();
            void engageOffboardMode();
            void publishExplorationEnabled(bool enabled);

            void optimalViewpointsCallback(const geometry_msgs::msg::PoseArray::SharedPtr msg);
            void plannedPathCallback(const nav_msgs::msg::Path::SharedPtr msg);
            void pathStatusCallback(const std_msgs::msg::String::SharedPtr msg);
            void odometryCallback(const px4_msgs::msg::VehicleOdometry::SharedPtr msg);
            
            void controlLoop();
            void publishActiveViewpoint();

            double distanceBetween(const geometry_msgs::msg::Point& a, const geometry_msgs::msg::Point& b) const;
            double normalizeAngle(double angle) const;
            double shortestAngularDistance(double from, double to) const;
            bool isViewpointUsable(const geometry_msgs::msg::Pose& pose) const;                                         // False if too close to the drone or recently failed
            std::vector<geometry_msgs::msg::Pose> filterViewpoints(const std::vector<geometry_msgs::msg::Pose>& in) const;
            void updateCarrotSetpoint(const geometry_msgs::msg::Point& target_pt, double target_yaw, double dt, double speed_scale = 1.0);

            px4_msgs::msg::TrajectorySetpoint convertENUtoNED(const geometry_msgs::msg::Point& pos_enu, const geometry_msgs::msg::Point& vel_enu,  
                                                              double yaw_enu, double yawspeed_enu) const;

            rclcpp::Subscription<geometry_msgs::msg::PoseArray>::SharedPtr optimal_viewpoints_sub_;
            rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr planned_path_sub_;
            rclcpp::Subscription<std_msgs::msg::String>::SharedPtr path_status_sub_;
            rclcpp::Subscription<px4_msgs::msg::VehicleOdometry>::SharedPtr odometry_sub_;
            rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr exploration_enabled_pub_;
            rclcpp::Publisher<px4_msgs::msg::VehicleCommand>::SharedPtr vehicle_command_pub_;
            rclcpp::Publisher<px4_msgs::msg::OffboardControlMode>::SharedPtr offboard_control_mode_pub_;
            rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr active_viewpoint_pub_;
            rclcpp::Publisher<px4_msgs::msg::TrajectorySetpoint>::SharedPtr trajectory_setpoint_pub_;
            rclcpp::Publisher<geometry_msgs::msg::Point>::SharedPtr blacklist_pub_;

            rclcpp::TimerBase::SharedPtr control_timer_;
            rclcpp::Time hover_start_time_;
            uint8_t offboard_setpoint_counter_{0};

            MissionState current_state_;
            std::mutex state_mutex_;

            bool active_viewpoint_locked_;
            geometry_msgs::msg::PoseStamped active_viewpoint_;
            std::vector<geometry_msgs::msg::Pose> active_viewpoint_list_;
            std::vector<geometry_msgs::msg::Pose> background_viewpoint_list_;
            std::size_t active_viewpoint_index_;
            
            bool requires_map_update_;

            std::vector<FailedViewpoint> failed_viewpoints_;                                                            // Temporary blacklist of viewpoints A* failed on
            double spin_accumulated_{0.0};                                                                              // Angle spun so far during RECOVERY_SPIN

            nav_msgs::msg::Path current_path_;
            std::size_t current_path_index_;
            bool hold_for_replan_;                                                                                      // True while the planner says the path is unsafe and a new one is being generated

            geometry_msgs::msg::Point home_position_;
            geometry_msgs::msg::Point drone_position_enu_;
            double drone_yaw_enu_;
            bool odom_received_;
            bool geofence_armed_;

            geometry_msgs::msg::Point commanded_position_enu_;
            geometry_msgs::msg::Point commanded_velocity_enu_;
            double commanded_yaw_enu_;
            double commanded_yawspeed_enu_;

            rclcpp::Time last_control_time_;
            rclcpp::Time last_viewpoint_time_;

            double max_horizontal_velocity_;
            double max_yaw_rate_;
            double waypoint_acceptance_radius_;
            double target_arrival_tolerance_;
            double yaw_arrival_tolerance_;
            double px4_offset_x_;
            double px4_offset_y_;
            double px4_offset_z_;
            double exploration_completion_timeout_;
            double control_frequency_;
            double min_viewpoint_distance_;
            double failed_viewpoint_radius_;
            double failed_viewpoint_ttl_;
            double recovery_spin_rate_;
    };
}  // namespace exploration