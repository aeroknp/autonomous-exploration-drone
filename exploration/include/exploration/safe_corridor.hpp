#pragma once
#include <octomap/OcTree.h>
#include <octomap/Pointcloud.h>
#include <vector>
#include <cstddef>
#include "exploration/constants.hpp"
#include "exploration/clearance.hpp"

namespace exploration{

    class SafeCorridor{

        public:

            bool generateSafePath(const octomap::OcTree& tree,const std::vector<octomap::point3d>& path,std::vector<octomap::point3d>& safe_path) const;        // Check the A* path and genearte a safer path (safest clearance level)

            bool generateSafePath(const octomap::OcTree& tree,const std::vector<octomap::point3d>& path,std::vector<octomap::point3d>& safe_path,           // Same, but the caller chooses how much clearance the path must keep from walls
                                  double occupied_clearance, double unknown_clearance) const;

        private:

            void centrePath(const ClearanceChecker& checker, std::vector<octomap::point3d>& points,                  // Move every waypoint sideways (never along the path) towards the middle of the corridor
                            double occupied_clearance, double unknown_clearance, const ClearanceAnchor& anchor) const;
    };
}