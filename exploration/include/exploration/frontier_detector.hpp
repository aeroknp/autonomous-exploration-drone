#pragma once
#include "exploration/frontier.hpp"
#include "exploration/constants.hpp"
#include <octomap/OcTree.h>
#include <octomap/Pointcloud.h>
#include <unordered_set>
#include <vector>

namespace exploration{

    class FrontierDetector{

        public:

            using ActiveRegion = std::unordered_set<octomap::OcTreeKey, octomap::OcTreeKey::KeyHash>;               // To determine the active region which has been changed in the lateat octomap update
            explicit FrontierDetector(double active_area_margin = constants::map_resolution);                       // Constructor with the current margin set as the resolution 
            void detectFrontiers(const octomap::OcTree& tree,const ActiveRegion& active_region);                    // Pass the current map and active region to update all frontier information
            const std::unordered_set<octomap::OcTreeKey,octomap::OcTreeKey::KeyHash>& getFrontierVoxels() const;    // Gives the forntier voxels to other parts of the program

        private:

            double active_area_margin_;                                                                             // Safety margin of the active area
            std::unordered_set<octomap::OcTreeKey,octomap::OcTreeKey::KeyHash> frontier_voxels_;                    // Set storing all the current frontier voxels

            bool isFrontierVoxel(const octomap::OcTree& tree, const octomap::OcTreeKey& key) const;                 // Check if a given voxel is a valid frontier voxel
            bool isUnknown(const octomap::OcTree& tree, const octomap::OcTreeKey& key) const;                       // Check if a given voxel is a unknown voxel
    };

}  // namespace exploration
