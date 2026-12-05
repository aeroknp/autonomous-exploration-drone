#pragma once
#include "exploration/frontier.hpp"
#include "exploration/constants.hpp"
#include <octomap/OcTree.h>
#include <vector>
#include <cstddef>

namespace exploration{

    struct CandidateViewpoint{
        octomap::point3d position;                 // Candidate UAV position
        double yaw;                                // Candidate yaw angle in radians
        std::size_t cluster_index;                 // The cluster of which this view point is part of 
        std::size_t representative_index;          // Representative frontier voxel that generated this candidate
    };


    class CandidateViewpointGenerator{

        public:

            explicit CandidateViewpointGenerator(double minimum_radius = constants::minimum_viewpoint_generation_radius,double maximum_radius = constants::maximum_viewpoint_generation_radius,
                                                 double radius_increment = constants::viewpoint_radius_increment,double angle_increment_degrees = constants::viewpoint_angle_increment_degrees,
                                                 double minimum_frontier_distance = constants::viewpoint_minimum_distance_from_frontier,
                                                 double minimum_robot_distance = constants::viewpoint_minimum_distance_from_vehicle,
                                                 double minimum_obstacle_distance = constants::viewpoint_minimum_distance_from_obstacle);                                                                                                           // Constructor
            std::vector<CandidateViewpoint> generateCandidates(const octomap::OcTree& tree, const std::vector<FrontierCluster>& frontier_clusters,const octomap::point3d& robot_position) const;    // Generate view points around the clusters
            std::vector<CandidateViewpoint> filterCandidates(const octomap::OcTree& tree, const std::vector<FrontierCluster>& frontier_clusters,
                                                             const std::vector<CandidateViewpoint>& candidates, const octomap::point3d& uav_position) const;                                        // Filters the viewpoints  


        private:

            double minimum_radius_;
            double maximum_radius_;
            double radius_increment_;
            double angle_increment_radians_;
            double minimum_frontier_distance_;
            double minimum_robot_distance_;
            double minimum_obstacle_distance_;
    };

}  // namespace exploration