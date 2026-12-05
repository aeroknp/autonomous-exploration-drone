#pragma once
#include <octomap/OcTree.h>
#include <vector>
#include "exploration/constants.hpp"
#include "exploration/clearance.hpp"

namespace exploration{

    class PathSmoother{
        
        public:

            bool smoothPath(const octomap::OcTree& tree, const std::vector<octomap::point3d>& safe_path, std::vector<octomap::point3d>& smoothed_path) const;                                  // Safest clearance level

            bool smoothPath(const octomap::OcTree& tree, const std::vector<octomap::point3d>& safe_path, std::vector<octomap::point3d>& smoothed_path,                                      // Same, but the caller chooses how much clearance the path must keep from walls
                            double occupied_clearance, double unknown_clearance) const;

        private:

            std::vector<octomap::point3d> densify(const std::vector<octomap::point3d>& path, double spacing) const;                                 // Put waypoints back every `spacing` metres along the path
    };
}