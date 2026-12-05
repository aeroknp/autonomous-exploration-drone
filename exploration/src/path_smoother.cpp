#include "exploration/path_smoother.hpp"
#include <algorithm>
#include <cmath>
#include <limits>

namespace exploration{

    bool PathSmoother::smoothPath(const octomap::OcTree& tree, const std::vector<octomap::point3d>& safe_path, std::vector<octomap::point3d>& smoothed_path) const{

        return smoothPath(tree, safe_path, smoothed_path, constants::clearance_levels[0].occupied, constants::clearance_levels[0].unknown);  // Default: the safest clearance level
    }


    bool PathSmoother::smoothPath(const octomap::OcTree& tree, const std::vector<octomap::point3d>& safe_path, std::vector<octomap::point3d>& smoothed_path,
                                  double occupied_clearance, double unknown_clearance) const{

        smoothed_path.clear();                                                                              // Clear the previous path

        if(safe_path.empty())
            return false;

        if(safe_path.size() <= 2){                                                                          // Nothing to shortcut
            smoothed_path = densify(safe_path, constants::path_waypoint_spacing);
            return true;
        }

        const ClearanceChecker checker(tree);
        const ClearanceAnchor anchor = checker.makeAnchor(safe_path.front(), occupied_clearance);
        const double comfort = constants::clearance_comfort_radius;
        const std::size_t count = safe_path.size();

        std::vector<double> segment_clearance(count - 1);                                                   // How close to a wall the original path gets on each of its segments
        for(std::size_t k = 0; k + 1 < count; ++k){
            segment_clearance[k] = std::min(comfort, checker.segmentMinimumClearance(safe_path[k], safe_path[k + 1], comfort, unknown_clearance));
        }

        std::vector<octomap::point3d> shortcut_path;
        shortcut_path.push_back(safe_path.front());

        std::size_t i = 0;
        while(i < count - 1){

            std::size_t best = i + 1;                                                                       // Worst case we keep the next waypoint
            const std::size_t farthest = std::min(count - 1, i + constants::shortcut_lookahead);

            for(std::size_t j = farthest; j >= i + 2; --j){                                                 // Try the farthest shortcut first

                double original_minimum = comfort;                                                          // The part of the path this shortcut would replace
                for(std::size_t k = i; k < j; ++k)
                    original_minimum = std::min(original_minimum, segment_clearance[k]);

                if(!checker.isSegmentSafe(safe_path[i], safe_path[j], occupied_clearance, unknown_clearance, &anchor))     // Must keep the full clearance circle free
                    continue;

                const double shortcut_minimum = std::min(comfort, checker.segmentMinimumClearance(safe_path[i], safe_path[j], comfort, unknown_clearance));

                if(shortcut_minimum >= original_minimum - constants::shortcut_clearance_tolerance){          // ...and must not get closer to a wall than the path it replaces, so corners are never cut
                    best = j;
                    break;
                }
            }

            shortcut_path.push_back(safe_path[best]);
            i = best;
        }

        smoothed_path = densify(shortcut_path, constants::path_waypoint_spacing);
        return true;
    }


    std::vector<octomap::point3d> PathSmoother::densify(const std::vector<octomap::point3d>& path, double spacing) const{

        std::vector<octomap::point3d> dense;
        if(path.empty())
            return dense;

        dense.push_back(path.front());

        for(std::size_t i = 0; i + 1 < path.size(); ++i){

            const double length = std::hypot(static_cast<double>(path[i + 1].x()) - path[i].x(), static_cast<double>(path[i + 1].y()) - path[i].y());
            const int pieces = std::max(1, static_cast<int>(std::ceil(length / spacing - 1e-9)));

            for(int p = 1; p <= pieces; ++p){
                const float t = static_cast<float>(p) / static_cast<float>(pieces);
                dense.push_back(octomap::point3d(path[i].x() + (path[i + 1].x() - path[i].x()) * t,
                                                 path[i].y() + (path[i + 1].y() - path[i].y()) * t,
                                                 path[i].z() + (path[i + 1].z() - path[i].z()) * t));
            }
        }

        return dense;
    }

}