#pragma once
#include <octomap/OcTree.h>
#include <octomap/OcTreeKey.h>
#include <octomap/Pointcloud.h>
#include <vector>
#include <unordered_map>
#include <unordered_set>
#include <cstddef>
#include "exploration/constants.hpp"
#include "exploration/clearance.hpp"

namespace exploration{

    struct AStarNode{                               // For A* to function, it needs to store the following information about every voxel

        octomap::OcTreeKey key;                     // What is the key of this voxel
        double g_cost;                              // How much we have actually tavelled till now in terms of cost
        double h_cost;                              // How far we are away from our goal in terms of cost
        double f_cost;                              // Total path cost uptill now
        octomap::OcTreeKey parent_key;              // The parent voxel of this voxel
        bool has_parent;                            // If this voxel even has some parent voxel
    };  


    class AStar{

        public:

            explicit AStar(double maximum_search_distance = constants::maxmimum_search_distance_astar); // Constructor limiting how far can the A* algorithm actually search

            bool findPath(const octomap::OcTree& tree, const octomap::point3d& start,                   // Give it the map, start, goal and it'll find the best path  
                          const octomap::point3d& goal, std::vector<octomap::point3d>& path) const;

            bool findPath(const octomap::OcTree& tree, const octomap::point3d& start,                   // Same, but the caller chooses how much clearance the path must keep from walls
                          const octomap::point3d& goal, std::vector<octomap::point3d>& path,
                          double occupied_clearance, double unknown_clearance) const;

        private:

            struct KeyHash{ std::size_t operator()(const octomap::OcTreeKey& key) const; };                                                             // Convert octreekey into hash
            struct KeyEqual{ bool operator()(const octomap::OcTreeKey& a, const octomap::OcTreeKey& b) const;};                                         // Checks if the two voxels are same
            
            double heuristic(const octomap::OcTreeKey& current, const octomap::OcTreeKey& goal, const octomap::OcTree& tree) const;                     // Get the value of h(n) for the voxels

            double distanceBetweenKeys(const octomap::OcTreeKey& a, const octomap::OcTreeKey& b, const octomap::OcTree& tree) const;                    // Calculate the euclidian distance between two voxels

            struct CellInfo{                                                                                                                            // What we know about one voxel
                bool traversable;                                                                                                                       // Can the vehicle move into this voxel safely
                double clearance;                                                                                                                       // Distance to the nearest blocked voxel centre (infinity if none is nearby)
            };

            struct CellContext{                                                                                                                         // Everything needed to judge a voxel during one search
                const ClearanceChecker* checker;
                octomap::OcTreeKey start_key;
                octomap::point3d start_centre;
                double start_clearance;
                double occupied_clearance;
                double unknown_clearance;
            };

            using CellCache = std::unordered_map<octomap::OcTreeKey, CellInfo, KeyHash, KeyEqual>;                                                      // Every voxel is judged only once per search

            const CellInfo& evaluateCell(const octomap::OcTreeKey& key, const octomap::OcTree& tree,                                                    // Checks whether the vehicle can move into this voxel safely (full circle, drone height, unknown counts as blocked)
                                         const CellContext& context, CellCache& cache) const;
            bool isWithinSearchDistance(const octomap::OcTreeKey& start_key, const octomap::OcTreeKey& current_key, const octomap::OcTree& tree) const; // Checks the search distance too avoid very long path searches

            std::vector<octomap::OcTreeKey> getNeighbours(const octomap::OcTreeKey& key) const;                                                         // To get the neighbours which we can enter into                                                          
            octomap::OcTreeKey pointToKey(const octomap::OcTree& tree, const octomap::point3d& point) const;                                            // To get the key of a point 

            std::vector<octomap::point3d> reconstructPath(const octomap::OcTree& tree,                                                                  // Once A* reaches the goal, we sum up all the generated checkponints in a path
                                                          const std::unordered_map<octomap::OcTreeKey, AStarNode, KeyHash, KeyEqual>& node_records,
                                                          const octomap::OcTreeKey& start_key,
                                                          const octomap::OcTreeKey& goal_key) const;

            double maximum_search_distance_;                                                                                                            // Maximum search distance used to avoid very long path searches
    };

}