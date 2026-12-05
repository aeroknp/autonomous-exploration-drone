#pragma once
#include <octomap/OcTree.h>
#include <octomap/OcTreeKey.h>
#include <vector>
#include <cmath>
#include <limits>
#include <algorithm>
#include <cstddef>
#include "exploration/constants.hpp"

namespace exploration{

    struct ClearanceAnchor{                                                         // Describes where the drone is right now, used to avoid false failures when it starts close to a wall

        octomap::point3d position;                                                  // Where the drone is
        double clearance;                                                           // How much clearance it has at that position
        double radius;                                                              // Around the position, cells only need to be no closer to a wall than the drone already is
        double minimum_clearance;                                                   // ...but never closer than this
    };


    class ClearanceChecker{

        public:

            explicit ClearanceChecker(const octomap::OcTree& tree) : tree_(tree), resolution_(tree.getResolution()){

                const double half_height = constants::drone_height / 2.0;                           // The drone occupies several voxel layers in height, find all of them
                const double heights[3] = {constants::target_z - half_height, constants::target_z, constants::target_z + half_height};

                for(const double z : heights){
                    const octomap::key_type layer = tree_.coordToKey(octomap::point3d(0.0f, 0.0f, static_cast<float>(z)))[2];
                    if(std::find(layer_keys_.begin(), layer_keys_.end(), layer) == layer_keys_.end())
                        layer_keys_.push_back(layer);
                }
            }

            double resolution() const { return resolution_; }

            // Distance from the point to the centre of the nearest blocked voxel inside a full circle of radius max_radius, checked on every height layer of the drone.
            // Occupied voxels always block, unknown voxels block only if they are within unknown_radius. Returns infinity if nothing blocks inside the circle.
            double clearance(const octomap::point3d& point, double max_radius, double unknown_radius) const{

                const double px = point.x();
                const double py = point.y();
                const octomap::OcTreeKey base = tree_.coordToKey(octomap::point3d(point.x(), point.y(), static_cast<float>(constants::target_z)));
                const int reach = static_cast<int>(std::ceil(max_radius / resolution_)) + 1;
                double nearest = std::numeric_limits<double>::infinity();

                for(const octomap::key_type layer : layer_keys_){
                    for(int ix = -reach; ix <= reach; ++ix){
                        for(int iy = -reach; iy <= reach; ++iy){

                            const octomap::OcTreeKey key(static_cast<octomap::key_type>(base[0] + ix),
                                                         static_cast<octomap::key_type>(base[1] + iy),
                                                         layer);

                            const octomap::point3d centre = tree_.keyToCoord(key);
                            const double distance = std::hypot(static_cast<double>(centre.x()) - px, static_cast<double>(centre.y()) - py);

                            if(distance > max_radius)
                                continue;

                            const octomap::OcTreeNode* node = tree_.search(key);
                            const bool blocked = (node == nullptr) ? (unknown_radius > 0.0 && distance <= unknown_radius + 1e-6)
                                                                   : tree_.isNodeOccupied(node);

                            if(!blocked)
                                continue;

                            if(ix == 0 && iy == 0 && node != nullptr)                // The point is inside an occupied voxel
                                return 0.0;

                            nearest = std::min(nearest, distance);
                        }
                    }
                }

                return nearest;
            }

            // Is the point at least `required` away from every blocked voxel centre
            bool isPointSafe(const octomap::point3d& point, double required, double unknown_radius, const ClearanceAnchor* anchor = nullptr) const{

                double effective_required = required;
                double effective_unknown = unknown_radius;

                if(anchor != nullptr){
                    const double to_anchor = std::hypot(static_cast<double>(point.x()) - anchor->position.x(), static_cast<double>(point.y()) - anchor->position.y());
                    if(to_anchor <= anchor->radius){
                        effective_required = std::min(required, std::max(anchor->clearance, anchor->minimum_clearance));
                        effective_unknown = 0.0;
                    }
                }

                return clearance(point, effective_required, effective_unknown) >= effective_required - 1e-4;
            }

            // Is every point of the straight segment a to b safe (sampled every half voxel)
            bool isSegmentSafe(const octomap::point3d& a, const octomap::point3d& b, double required, double unknown_radius, const ClearanceAnchor* anchor = nullptr) const{

                const double length = std::hypot(static_cast<double>(b.x()) - a.x(), static_cast<double>(b.y()) - a.y());
                const int steps = std::max(1, static_cast<int>(std::ceil(length / (0.5 * resolution_))));

                for(int s = 0; s <= steps; ++s){
                    const float t = static_cast<float>(s) / static_cast<float>(steps);
                    const octomap::point3d sample(a.x() + (b.x() - a.x()) * t, a.y() + (b.y() - a.y()) * t, a.z() + (b.z() - a.z()) * t);
                    if(!isPointSafe(sample, required, unknown_radius, anchor))
                        return false;
                }

                return true;
            }

            // Smallest clearance found anywhere on the segment a to b (infinity if never blocked inside max_radius)
            double segmentMinimumClearance(const octomap::point3d& a, const octomap::point3d& b, double max_radius, double unknown_radius) const{

                const double length = std::hypot(static_cast<double>(b.x()) - a.x(), static_cast<double>(b.y()) - a.y());
                const int steps = std::max(1, static_cast<int>(std::ceil(length / (0.5 * resolution_))));
                double smallest = std::numeric_limits<double>::infinity();

                for(int s = 0; s <= steps; ++s){
                    const float t = static_cast<float>(s) / static_cast<float>(steps);
                    const octomap::point3d sample(a.x() + (b.x() - a.x()) * t, a.y() + (b.y() - a.y()) * t, a.z() + (b.z() - a.z()) * t);
                    smallest = std::min(smallest, clearance(sample, max_radius, unknown_radius));
                }

                return smallest;
            }

            // Is the voxel at this x,y blocked (occupied or unknown) on any height layer of the drone. Used to find the walls on both sides of a corridor
            bool isBlockedAt(double x, double y) const{

                const octomap::OcTreeKey base = tree_.coordToKey(octomap::point3d(static_cast<float>(x), static_cast<float>(y), static_cast<float>(constants::target_z)));

                for(const octomap::key_type layer : layer_keys_){
                    const octomap::OcTreeKey key(base[0], base[1], layer);
                    const octomap::OcTreeNode* node = tree_.search(key);
                    if(node == nullptr || tree_.isNodeOccupied(node))
                        return true;
                }

                return false;
            }

            ClearanceAnchor makeAnchor(const octomap::point3d& position, double occupied_clearance) const{

                ClearanceAnchor anchor;
                anchor.position = position;
                anchor.clearance = clearance(position, occupied_clearance, 0.0);
                anchor.radius = constants::escape_radius;
                anchor.minimum_clearance = constants::escape_min_clearance;
                return anchor;
            }

        private:

            const octomap::OcTree& tree_;
            double resolution_;
            std::vector<octomap::key_type> layer_keys_;
    };

}