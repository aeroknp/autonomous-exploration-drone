#include "exploration/safe_corridor.hpp"
#include <algorithm>
#include <cmath>
#include <limits>

namespace exploration{

    bool SafeCorridor::generateSafePath(const octomap::OcTree& tree, const std::vector<octomap::point3d>& path, std::vector<octomap::point3d>& safe_path) const{

        return generateSafePath(tree, path, safe_path, constants::clearance_levels[0].occupied, constants::clearance_levels[0].unknown);      // Default: the safest clearance level
    }


    bool SafeCorridor::generateSafePath(const octomap::OcTree& tree, const std::vector<octomap::point3d>& path, std::vector<octomap::point3d>& safe_path,
                                        double occupied_clearance, double unknown_clearance) const{

        safe_path.clear();                                                                                  // Clear the previous safe path

        if(path.empty())                                                                                    // Nothing to check
            return false;

        const ClearanceChecker checker(tree);
        const ClearanceAnchor anchor = checker.makeAnchor(path.front(), occupied_clearance);               // The start may already be close to a wall, remember how close

        safe_path = path;

        if(safe_path.size() > 2)                                                                            // Move the waypoints towards the middle of the corridor
            centrePath(checker, safe_path, occupied_clearance, unknown_clearance, anchor);

        for(const auto& point : safe_path){                                                                 // Every waypoint must keep the full clearance circle free
            if(!checker.isPointSafe(point, occupied_clearance, unknown_clearance, &anchor)){
                safe_path.clear();
                return false;
            }
        }

        for(std::size_t i = 0; i + 1 < safe_path.size(); ++i){                                              // ...and so must every straight line between two waypoints
            if(!checker.isSegmentSafe(safe_path[i], safe_path[i + 1], occupied_clearance, unknown_clearance, &anchor)){
                safe_path.clear();
                return false;
            }
        }

        return true;
    }


    void SafeCorridor::centrePath(const ClearanceChecker& checker, std::vector<octomap::point3d>& points,
                                  double occupied_clearance, double unknown_clearance, const ClearanceAnchor& anchor) const{

        const double step = 0.5 * checker.resolution();
        const double probe = constants::centering_probe_distance;                                           // How much distance to check on each side of the waypoint

        for(std::size_t i = 1; i + 1 < points.size(); ++i){                                                 // First and last point are never moved

            double tangent_x = static_cast<double>(points[i + 1].x()) - points[i - 1].x();                  // Direction of travel at this waypoint
            double tangent_y = static_cast<double>(points[i + 1].y()) - points[i - 1].y();
            const double tangent_length = std::hypot(tangent_x, tangent_y);

            if(tangent_length < 1e-6)
                continue;

            tangent_x /= tangent_length;
            tangent_y /= tangent_length;

            const double normal_x = -tangent_y;                                                             // Sideways direction (perpendicular to the path)
            const double normal_y = tangent_x;

            double free_left = probe;                                                                       // How far we can go sideways before hitting a wall (or unknown)
            double free_right = probe;

            for(double s = step; s <= probe + 1e-9; s += step){
                if(checker.isBlockedAt(points[i].x() + normal_x * s, points[i].y() + normal_y * s)){
                    free_left = s;
                    break;
                }
            }

            for(double s = step; s <= probe + 1e-9; s += step){
                if(checker.isBlockedAt(points[i].x() - normal_x * s, points[i].y() - normal_y * s)){
                    free_right = s;
                    break;
                }
            }

            double shift = 0.5 * (free_left - free_right);                                                  // Middle between the two walls
            shift = std::max(-constants::centering_max_shift, std::min(constants::centering_max_shift, shift));

            if(std::abs(shift) < 0.02)                                                                      // Already in the middle
                continue;

            const octomap::point3d candidate(static_cast<float>(points[i].x() + normal_x * shift),
                                             static_cast<float>(points[i].y() + normal_y * shift),
                                             points[i].z());

            const double old_clearance = checker.clearance(points[i], constants::clearance_comfort_radius, unknown_clearance);
            const double new_clearance = checker.clearance(candidate, constants::clearance_comfort_radius, unknown_clearance);

            if(new_clearance <= old_clearance + 1e-3)                                                       // Only move if it really gets farther from the walls
                continue;

            if(!checker.isPointSafe(candidate, occupied_clearance, unknown_clearance, &anchor))
                continue;

            if(!checker.isSegmentSafe(points[i - 1], candidate, occupied_clearance, unknown_clearance, &anchor) ||
               !checker.isSegmentSafe(candidate, points[i + 1], occupied_clearance, unknown_clearance, &anchor))
                continue;                                                                                   // The lines to both neighbours must stay clear too

            points[i] = candidate;
        }
    }

}