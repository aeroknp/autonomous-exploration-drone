#pragma once
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <px4_msgs/msg/vehicle_odometry.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <tf2/LinearMath/Quaternion.hpp>
#include <tf2/LinearMath/Matrix3x3.hpp>
#include <tf2/LinearMath/Vector3.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/static_transform_broadcaster.h>

namespace exploration{

    class TFBroadcasterNode : public rclcpp::Node{

        public:

            TFBroadcasterNode();                                                                    // Constructor 

        private:

            void odometryCallback(const px4_msgs::msg::VehicleOdometry::SharedPtr msg);             
            void publishStaticTransform();

            rclcpp::Subscription<px4_msgs::msg::VehicleOdometry>::SharedPtr odometry_sub_;
            std::unique_ptr<tf2_ros::TransformBroadcaster> dynamic_tf_broadcaster_;
            std::unique_ptr<tf2_ros::StaticTransformBroadcaster> static_tf_broadcaster_;

    };
}  // namespace exploration
