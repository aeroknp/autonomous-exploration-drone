#pragma once
#include "exploration/viewpoint_generation.hpp"
#include "exploration/constants.hpp"
#include <octomap/OcTree.h>
#include <vector>
#include <cstddef>

namespace exploration{

    struct InformationGainResult{                                                                                   // Store the result of the gain
        CandidateViewpoint candidate;
        double information_gain;
    };

    class InformationGain{

        public:

            explicit InformationGain(double horizontal_fov_degrees = constants::horizontal_fov_degrees, double vertical_fov_degrees = constants::vertical_fov_degrees, 
                                     double maximum_range = constants::maximum_ray_range ,size_t horizontal_rays = constants::horizontal_rays, std::size_t vertical_rays = constants::vertical_rays);

            double calculateInformationGain(const octomap::OcTree& tree, const CandidateViewpoint& candidate) const;                                        // Based on the map and candidate, calculate its IG
            std::vector<InformationGainResult> evaluateCandidates(const octomap::OcTree& tree, const std::vector<CandidateViewpoint>& candidates) const;    // From the map and all the candidates, get the best candidate
            bool selectBestViewpoint(const octomap::OcTree& tree, const std::vector<CandidateViewpoint>& candidates,                                        
                                     CandidateViewpoint& best_candidate, double& best_information_gain) const;

        private:

            // Local-frame (FLU) direction of a single ray. Depends only on the fixed
            // FOV/ray-count parameters, never on a candidate's position or yaw, so it
            // is computed once in the constructor and reused for every candidate.
            struct RayDirection{
                double forward;
                double left;
                double up;
            };

            static double entropy(double probability);          // Calculate entropy based on its probability of every voxel (static: no instance state needed)

            double horizontal_fov_radians_;
            double vertical_fov_radians_;
            double maximum_range_;
            std::size_t horizontal_rays_;
            std::size_t vertical_rays_;

            std::vector<RayDirection> ray_directions_;          // Precomputed once: horizontal_rays_ * vertical_rays_ local ray directions
            double unknown_voxel_entropy_;                      // Precomputed entropy(0.5), reused for every unknown voxel hit
    };

}