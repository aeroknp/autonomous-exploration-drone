#include "exploration/frontier_detector.hpp"
#include <algorithm>
#include <cmath>
#include <limits>

namespace exploration{

    FrontierDetector::FrontierDetector(double active_area_margin) : active_area_margin_(active_area_margin)         // Initialising
    {}

    void FrontierDetector::detectFrontiers(const octomap::OcTree& tree, const octomap::Pointcloud& latest_cloud){

        if (latest_cloud.size() == 0)                                       // If the size of the cloud is zero then return     
        {return;}

        // Initialising the values of x,y,z 
        double min_x = std::numeric_limits<double>::max();
        double min_y = std::numeric_limits<double>::max();
        double min_z = std::numeric_limits<double>::max();

        double max_x = std::numeric_limits<double>::lowest();
        double max_y = std::numeric_limits<double>::lowest();
        double max_z = std::numeric_limits<double>::lowest();

        for (std::size_t i = 0; i < latest_cloud.size(); ++i){              // Iterate over the entire point cloud points

            const octomap::point3d& point = latest_cloud[i];                

            // Finding the minimum and maximum values of x,y,z from the sensor reading
            min_x = std::min(min_x, static_cast<double>(point.x()));
            min_y = std::min(min_y, static_cast<double>(point.y()));
            min_z = std::min(min_z, static_cast<double>(point.z()));

            max_x = std::max(max_x, static_cast<double>(point.x()));
            max_y = std::max(max_y, static_cast<double>(point.y()));
            max_z = std::max(max_z, static_cast<double>(point.z()));
        }

        // Convert the world co ordinates to voxel keys
        octomap::OcTreeKey sensor_max_key;
        octomap::OcTreeKey sensor_min_key;

        if (!tree.coordToKeyChecked(min_x, min_y, min_z, sensor_min_key))                  // Checks whether this key exsist in the map
        {return;}

        if (!tree.coordToKeyChecked(max_x, max_y, max_z, sensor_max_key))                  // Checks whether this key exsist in the map
        {return;}

        for (auto it = frontier_voxels_.begin(); it != frontier_voxels_.end();){           // Checks all the frontier voxels
            
            const octomap::OcTreeKey& key = *it;                                           // Take the key of the current voxel

            if (key.k[0] >= sensor_min_key.k[0] &&                                         // Check if the voxel is inside the active region
                key.k[0] <= sensor_max_key.k[0] &&
                key.k[1] >= sensor_min_key.k[1] &&
                key.k[1] <= sensor_max_key.k[1] &&
                key.k[2] >= sensor_min_key.k[2] &&
                key.k[2] <= sensor_max_key.k[2])
            {it = frontier_voxels_.erase(it);}                                             // If it is there then remove it as it is now explored
            else
            {++it;}                                                                        // If it is not there then move to the next point
        }

        // Add the margin to the active area to update the active area
        min_x -= active_area_margin_;
        min_y -= active_area_margin_;
        min_z -= active_area_margin_;

        max_x += active_area_margin_;
        max_y += active_area_margin_;
        max_z += active_area_margin_;

        // Convert the new world co ordinates to voxel keys
        octomap::OcTreeKey min_key;
        octomap::OcTreeKey max_key;

        if (!tree.coordToKeyChecked(min_x, min_y, min_z, min_key))                  // Checks whether this key exsist in the map
        {return;}

        if (!tree.coordToKeyChecked(max_x, max_y, max_z, max_key))                  // Checks whether this key exsist in the map
        {return;}

        // Iterate through the entire active area
        for (unsigned int x = min_key.k[0]; x <= max_key.k[0]; ++x){

            for (unsigned int y = min_key.k[1]; y <= max_key.k[1]; ++y){

                for (unsigned int z = min_key.k[2]; z <= max_key.k[2]; ++z){

                    octomap::OcTreeKey key(x, y, z);                    // Create a voxel key for each point

                    octomap::OcTreeNode* node = tree.search(key);       // Search for that voxel in the map

                    if (node == nullptr)                                // If voxel is not there then skip
                        continue;
                    
                    if (tree.isNodeOccupied(node))                      // If voxel is there and is occupied then go to next voxel
                        continue;

                    if (isFrontierVoxel(tree, key))                     // If voxel is there and is unoccupied then check if it is frontier
                        frontier_voxels_.insert(key);                   // Add it to the set if it is frontier
                }
            }
        }
    }


    bool FrontierDetector::isFrontierVoxel(const octomap::OcTree& tree, const octomap::OcTreeKey& key) const{

        // This gives all 8 voxels in the same xy plane with test voxel at centre 
        for (int dx = -1; dx <= 1; ++dx){

            for (int dy = -1; dy <= 1; ++dy){

                const int dz = 0;                                               // The z co ordinate of origin will be 0

                if (dx == 0 && dy == 0 && dz == 0)                              // Skip the test voxel
                    continue;

                const int nx = static_cast<int>(key.k[0]) + dx;                 // Construct the x,y,z of this neighbour voxel 
                const int ny = static_cast<int>(key.k[1]) + dy;
                const int nz = static_cast<int>(key.k[2]) + dz;

                if (nx < 0 || ny < 0 || nz < 0)                                 // key.k[] is unsigned so to avoid some techincal issue this has to be done 
                    continue;

                octomap::OcTreeKey neighbour(static_cast<unsigned int>(nx), static_cast<unsigned int>(ny), static_cast<unsigned int>(nz));  // Generate the key of this neighbour voxel

                if (isUnknown(tree, neighbour))                                 // Check if the neighbour is unknown
                    return true;                                                // Return true if any neighbour is unknown meaning this is a valid frontier voxel
            }
        }

        return false;                                                           // If no neighbour is unknown then return false meaning this is not a valid frontier voxel
    }


    bool FrontierDetector::isUnknown(const octomap::OcTree& tree, const octomap::OcTreeKey& key) const{

        const octomap::OcTreeNode* node = tree.search(key);     // Check if the given voxel exsist in the map

        return node == nullptr;                                 // If node is null pointer meaning voxel does not exsist then return true
    }

    const std::unordered_set<octomap::OcTreeKey, octomap::OcTreeKey::KeyHash>& FrontierDetector::getFrontierVoxels() const {return frontier_voxels_;}   // Return the set of the voxels till now

}  // namespace exploration