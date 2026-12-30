#include "exploration/tf_broadcaster_node.hpp"
#include "exploration/constants.hpp"
#include <cmath>

namespace exploration{

    TFBroadcasterNode::TFBroadcasterNode() : Node("tf_broadcaster_node"){

        dynamic_tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);                       // Initialize the broadcasters
        static_tf_broadcaster_ = std::make_unique<tf2_ros::StaticTransformBroadcaster>(*this);

        odometry_sub_ =
            this->create_subscription<px4_msgs::msg::VehicleOdometry>(
                "/fmu/out/vehicle_odometry",
                rclcpp::SensorDataQoS(),
                std::bind(
                    &TFBroadcasterNode::odometryCallback,
                    this,
                    std::placeholders::_1
                )
            );

        publishStaticTransform();                                                                               // Publish the static camera transform once

        RCLCPP_INFO(this->get_logger(),"TF Broadcaster Node initialized.");

    }


    void TFBroadcasterNode::odometryCallback(const px4_msgs::msg::VehicleOdometry::SharedPtr msg){

        if(msg->pose_frame != px4_msgs::msg::VehicleOdometry::POSE_FRAME_NED){                                      // Ensure that odometery is in NED 
            RCLCPP_WARN_THROTTLE(
                this->get_logger(),
                *this->get_clock(),
                2000,
                "VehicleOdometry pose is not in NED frame."
            );
            return;
        }

        for(const auto& value : msg->position){                                                                     // Validate position
            if(!std::isfinite(value)){
                RCLCPP_WARN_THROTTLE(
                    this->get_logger(),
                    *this->get_clock(),
                    2000,
                    "Invalid PX4 position received."
                );
                return;
            }
        }

        for(const auto& value : msg->q){                                                                            // Validate quaternion
            if(!std::isfinite(value)){
                RCLCPP_WARN_THROTTLE(
                    this->get_logger(),
                    *this->get_clock(),
                    2000,
                    "Invalid PX4 quaternion received."
                );
                return;
            }
        }

        const tf2::Vector3 px4_origin_in_gz_enu(                                                                    // Position NED -> ENU
            constants::px_origin_x_enu,
            constants::px_origin_y_enu,
            constants::px_origin_z_enu
        );

        const tf2::Vector3 drone_position_px4_enu(                                                                  // Drone position in ENU wrt PX4 origin
            msg->position[1],
            msg->position[0],
            -msg->position[2]
        );

        const tf2::Vector3 drone_position_enu = drone_position_px4_enu + px4_origin_in_gz_enu;                      // PX4 position in ENU wrt world origin

        tf2::Quaternion q_ned_frd(                                                                                  // [w x y z] -> [x y z w]
            msg->q[1],
            msg->q[2],
            msg->q[3],
            msg->q[0]
        );

        const double quaternion_norm_squared = q_ned_frd.length2();                                                 // Normalise the quaternion and check if its valid 
        if(!std::isfinite(quaternion_norm_squared) ||
        quaternion_norm_squared < 1e-12){
            RCLCPP_WARN_THROTTLE(
                this->get_logger(),
                *this->get_clock(),
                2000,
                "Invalid PX4 quaternion norm."
            );
            return;
        }

        q_ned_frd.normalize();

        const tf2::Matrix3x3 R_ned_to_enu(                                                                          // NED -> ENU Rotation Matrix
            0,  1,  0,
            1,  0,  0,
            0,  0, -1
        );

        const tf2::Matrix3x3 R_frd_to_flu(                                                                          // FRD -> FLU Rotation Matrix
            1,  0,  0,
            0, -1,  0,
            0,  0, -1
        );

        const tf2::Matrix3x3 R_ned_frd(q_ned_frd);

        const tf2::Matrix3x3 R_enu_flu = R_ned_to_enu * R_ned_frd * R_frd_to_flu;

        tf2::Quaternion drone_q_enu_flu;

        R_enu_flu.getRotation(drone_q_enu_flu);
        drone_q_enu_flu.normalize();

        // -------------------------------------------------
        // PUBLISH DYNAMIC TRANSFORM: map -> base_link
        // -------------------------------------------------

        geometry_msgs::msg::TransformStamped transform;

        transform.header.stamp = this->get_clock()->now();
        transform.header.frame_id = "map";
        transform.child_frame_id = "base_link";

        transform.transform.translation.x = drone_position_enu.x();
        transform.transform.translation.y = drone_position_enu.y();
        transform.transform.translation.z = drone_position_enu.z();

        transform.transform.rotation.x = drone_q_enu_flu.x();
        transform.transform.rotation.y = drone_q_enu_flu.y();
        transform.transform.rotation.z = drone_q_enu_flu.z();
        transform.transform.rotation.w = drone_q_enu_flu.w();

        dynamic_tf_broadcaster_->sendTransform(transform);

    }

    void TFBroadcasterNode::publishStaticTransform(){

        // -------------------------------------------------
        // PUBLISH STATIC TRANSFORM: base_link -> camera_link
        // -------------------------------------------------

        geometry_msgs::msg::TransformStamped transform;
        transform.header.stamp = this->get_clock()->now();
        transform.header.frame_id = "base_link";
        transform.child_frame_id = "camera_link";

        transform.transform.translation.x = constants::camera_offset_flu_x;
        transform.transform.translation.y = constants::camera_offset_flu_y;
        transform.transform.translation.z = constants::camera_offset_flu_z;

        transform.transform.rotation.x = 0.0;
        transform.transform.rotation.y = 0.0;
        transform.transform.rotation.z = 0.0;
        transform.transform.rotation.w = 1.0;

        static_tf_broadcaster_->sendTransform(transform);

        RCLCPP_INFO(this->get_logger(), "Published static transform: base_link -> camera_link");
    }

}  // namespace exploration

int main(int argc, char* argv[]){

    rclcpp::init(argc, argv);
    auto node = std::make_shared<exploration::TFBroadcasterNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();

    return 0;
}
