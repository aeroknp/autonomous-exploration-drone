#pragma once
#include "exploration/frontier.hpp"
#include "exploration/constants.hpp"
#include <octomap/OcTree.h>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace exploration{

    class FrontierClustering{

        public:

            explicit FrontierClustering(double frontier_ratio_threshold = constants::frontier_threshold_ratio, double minimum_representative_distance = constants::minimum_representative_distance, 
                                        std::size_t maximum_representatives = constants::maximum_frontier_representatives);                // Constructor
            std::vector<FrontierCluster> clusterFrontiers(const octomap::OcTree& tree, const std::unordered_set<octomap::OcTreeKey, octomap::OcTreeKey::KeyHash>& frontier_voxels);     // Give the map and the individual frontier voxels and it'll cluster them

        private:

            struct ColumnKey{unsigned int x; unsigned int y;
                bool operator==(const ColumnKey& other) const{ return x == other.x && y == other.y; }
            };
            struct ColumnKeyHash{
                std::size_t operator()(const ColumnKey& key) const{ return (static_cast<std::size_t>(key.x) << 32) ^ static_cast<std::size_t>(key.y); }
            };
            struct ColumnData{std::size_t total_voxels = 0; std::size_t frontier_voxels = 0; std::vector<octomap::OcTreeKey> frontier_keys; };

            double frontier_ratio_threshold_;                                                                  // Ratio to categorize column as frontier column
            double minimum_representative_distance_;                                                           // Minimum distance between representative frontier voxels
            std::size_t maximum_representatives_;                                                              // Maximum number of representatives selected from one cluster

            std::unordered_map<ColumnKey, ColumnData, ColumnKeyHash> buildColumns(const octomap::OcTree& tree, const std::unordered_set<octomap::OcTreeKey, octomap::OcTreeKey::KeyHash>& frontier_voxels) const;   // Build columns from the map
            std::vector<ColumnKey> getNeighbours(const ColumnKey& key) const;                                  // Generate all the 8 neighbouring columns of the current column
            void selectRepresentatives(const octomap::OcTree& tree, FrontierCluster& cluster);                 // Select spatially separated random representatives from the map and given frontier cluster 
    };
}  // namespace exploration
