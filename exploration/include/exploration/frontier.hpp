#pragma once
#include <vector>
#include <cstdint>
#include <cstddef>
#include <unordered_set>
#include <octomap/OcTreeKey.h>

namespace exploration{
    struct FrontierCluster{                                         // Frontier is a vector of voxels, therefore a collection of voxels
        std::vector<octomap::OcTreeKey> frontier_voxels;            // Collection of octomap keys, each key representing a voxel, thus a vector of multiple voxels
        std::vector<octomap::OcTreeKey> representative_voxels;      // Spatially separated representative voxels for the frontier 
    };
}  // namespace exploration