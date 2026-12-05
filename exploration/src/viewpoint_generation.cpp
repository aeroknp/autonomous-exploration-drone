#include "exploration/viewpoint_generation.hpp"
#include <cmath>
#include <limits>

namespace exploration{

    CandidateViewpointGenerator::CandidateViewpointGenerator(double minimum_radius,double maximum_radius,double radius_increment,double angle_increment_degrees,
                                                             double minimum_frontier_distance, double minimum_robot_distance, double minimum_obstacle_distance)
        : minimum_radius_(minimum_radius),
          maximum_radius_(maximum_radius),
          radius_increment_(radius_increment),
          angle_increment_radians_(angle_increment_degrees * M_PI / 180.0),
          minimum_frontier_distance_(minimum_frontier_distance),
          minimum_robot_distance_(minimum_robot_distance),
          minimum_obstacle_distance_(minimum_obstacle_distance)
    {}

    std::vector<CandidateViewpoint> CandidateViewpointGenerator::generateCandidates(const octomap::OcTree& tree,const std::vector<FrontierCluster>& frontier_clusters,const octomap::point3d& robot_position) const{

        std::vector<CandidateViewpoint> candidates;                                                                                 // Create an empty viewpoints vector

        for (std::size_t cluster_index = 0; cluster_index < frontier_clusters.size(); ++cluster_index){                             // Iterate over every cluster

            const auto& cluster = frontier_clusters[cluster_index];                                                                 // Select the frontier cluster

            for (std::size_t representative_index = 0; representative_index < cluster.representative_voxels.size(); ++representative_index){    // Iterate over every representative voxel of that cluster

            const auto& representative_key = cluster.representative_voxels[representative_index];                                               // Select the representative voxel

            const octomap::point3d frontier_point = tree.keyToCoord(representative_key);                                                        // Generate co ordinates from the key

            for (double radius = minimum_radius_; radius <= maximum_radius_ + 1e-6; radius += radius_increment_){                               // Increase radius by each step

                for (double theta = 0.0; theta < 2.0 * M_PI - 1e-6; theta += angle_increment_radians_){                                         // Increase theta 

                    CandidateViewpoint candidate;                                                                                               // Generate a viewpoint
                    candidate.position.x() = frontier_point.x() + radius * std::cos(theta);                                                     // Generate the co ordinates of the viewpoint
                    candidate.position.y() = frontier_point.y() + radius * std::sin(theta);                             
                    candidate.position.z() = constants::target_z;                                                                               // Put the height as target z  

                    candidate.yaw = std::atan2(frontier_point.y() - candidate.position.y(), frontier_point.x() - candidate.position.x());       // Get the required yaw angle 

                    candidate.cluster_index = cluster_index;                                                                                    // Save the index of this candidate
                    candidate.representative_index = representative_index;                                                                      // Save the representative that generated this candidate
                    candidates.push_back(candidate);                                                                                            // Add it to the list 
                }
            }
        }
        }

        const auto valid_candidates = filterCandidates(tree,frontier_clusters,candidates,robot_position);

        return valid_candidates;
    }

    std::vector<CandidateViewpoint> CandidateViewpointGenerator::filterCandidates(const octomap::OcTree& tree, const std::vector<FrontierCluster>& frontier_clusters,
                                                                                  const std::vector<CandidateViewpoint>& candidates, const octomap::point3d& robot_position) const{

        std::vector<CandidateViewpoint> valid_candidates;                               // Creating a list of filtered viewpoints

        valid_candidates.reserve(candidates.size());                                    // Pre allocate enough memory to accomodate all the candidates

        for (const auto& candidate : candidates){                                       // Check every candidate one by one

            const octomap::point3d candidate_point = candidate.position;                // Get the position of this candidate

            const octomap::OcTreeNode* candidate_node = tree.search(candidate_point);   // Search if the candidate is in known space 
            if (candidate_node == nullptr)                                              // If it is in unknown space then skip
                continue;

            const auto& cluster = frontier_clusters[candidate.cluster_index];                               // Get the cluster corresponding to this viewpoint
            const auto& representative_key = cluster.representative_voxels[candidate.representative_index]; // Get this representative voxel           
            const octomap::point3d frontier_point = tree.keyToCoord(representative_key);                    // Get the co ordinates of this representative voxel
            
            const double frontier_dx = candidate_point.x() - frontier_point.x();                            // Calculate the distance between this viewpoint and the frontier
            const double frontier_dy = candidate_point.y() - frontier_point.y();
            const double frontier_distance_squared = frontier_dx * frontier_dx + frontier_dy * frontier_dy;
            if (frontier_distance_squared < minimum_frontier_distance_ * minimum_frontier_distance_)        // If the distance is very low, then skip this point
                continue;

            const double robot_dx = candidate_point.x() - robot_position.x();                               // Calculate the distance between the point and the uav
            const double robot_dy = candidate_point.y() - robot_position.y();
            const double robot_distance_squared = robot_dx * robot_dx + robot_dy * robot_dy;
            if (robot_distance_squared < minimum_robot_distance_ * minimum_robot_distance_)                 // If the distance is very low, then skip this point
                continue;

            const double half_res = tree.getResolution()/2.0;
            const octomap::point3d search_min(candidate_point.x() - minimum_obstacle_distance_,             // Creates a corner of a box of minimum clearance region
                                              candidate_point.y() - minimum_obstacle_distance_,
                                              constants::target_z - half_res);
            const octomap::point3d search_max(candidate_point.x() + minimum_obstacle_distance_,             // Creates diagonally opposite corner of the same box
                                              candidate_point.y() + minimum_obstacle_distance_,
                                              constants::target_z + half_res);

            bool too_close_to_obstacle = false;                                                             // Assume that it is not very close initially 

            for (auto it = tree.begin_leafs_bbx(search_min,search_max); it != tree.end_leafs_bbx() && !too_close_to_obstacle; ++it){   // Start a leaf iterator for the voxels inside this box 
                                                                                                                                       // and continue until it is not very close to an obstacle 

                const octomap::OcTreeNode* node = &(*it);                                                   // Get the node of the current voxel 
                if (!tree.isNodeOccupied(node))                                                             // If node is not occupied skip
                    continue;

                const octomap::point3d obstacle_point = it.getCoordinate();                                 // As the node is occupied and in known region, get its coordinates

                const double obstacle_dx = candidate_point.x() - obstacle_point.x();                        // Calculate the distance between the viewpoint and obstacle
                const double obstacle_dy = candidate_point.y() - obstacle_point.y();
                const double obstacle_dz = candidate_point.z() - obstacle_point.z();
                const double obstacle_distance_squared = obstacle_dx * obstacle_dx + obstacle_dy * obstacle_dy + obstacle_dz * obstacle_dz;
                if (obstacle_distance_squared < minimum_obstacle_distance_ * minimum_obstacle_distance_){
                    too_close_to_obstacle = true;                                                           // If it is too close to obstacle then set it true
                }
            }

            if (too_close_to_obstacle)                                                                      // If this is viewpoint is too close to obstacle then skip it 
                continue;

            valid_candidates.push_back(candidate);                                                          // Since it passed every condition, so add this as valid candidate
        }

        return valid_candidates;                                                                            // Return the list of valid candidates
    }

}  // namespace exploration