#include "exploration/frontier_detector.hpp"
#include <limits>

namespace exploration{

    FrontierDetector::FrontierDetector(double active_area_margin) : active_area_margin_(active_area_margin)         // Initialising
    {}

    void FrontierDetector::detectFrontiers(const octomap::OcTree& tree, const ActiveRegion& active_region){

        if (active_region.empty())                                          // If the active region is empty then return     
        {return;}

        const int margin_voxels = static_cast<int>(std::ceil(active_area_margin_ / tree.getResolution()));
        ActiveRegion affected_region;

        for (const auto& key : active_region){                              // Iterate over the entire active region

            for (int dx = -margin_voxels; dx <= margin_voxels; ++dx){
                for (int dy = -margin_voxels; dy <= margin_voxels; ++dy){
                    for (int dz = -margin_voxels; dz <= margin_voxels; ++dz){

                        const int nx = static_cast<int>(key.k[0]) + dx;
                        const int ny = static_cast<int>(key.k[1]) + dy;
                        const int nz = static_cast<int>(key.k[2]) + dz;

                        if (nx < 0 || ny < 0 || nz < 0)
                            continue;

                        if (nx > std::numeric_limits<octomap::key_type>::max() ||
                            ny > std::numeric_limits<octomap::key_type>::max() ||
                            nz > std::numeric_limits<octomap::key_type>::max())
                                continue;

                        affected_region.insert(octomap::OcTreeKey(static_cast<octomap::key_type>(nx),       // Add this negihbouring voxels to the affected region since it is necessary to check them too
                                                                  static_cast<octomap::key_type>(ny),
                                                                  static_cast<octomap::key_type>(nz)));

                    }
                }
            }
        }


        for (const auto& key : affected_region){                                // Check every voxel in this affected region                    

            const octomap::OcTreeKey& current_key = key;                        // Take the key of the current voxel
            const octomap::OcTreeNode* node = tree.search(current_key);         // Search for that voxel in the map

            if (node == nullptr)                                                // If voxel is not there meaning it is unknown then do this 
                frontier_voxels_.erase(current_key);                            // If it is not there then remove it as it is now explored
            
            else if (tree.isNodeOccupied(node))                                 // If voxel is there and is occupied then go to next voxel
                frontier_voxels_.erase(current_key);                            // If it is not occupied and it is there in the map meaning it is already known so remove it

            else if (isFrontierVoxel(tree, current_key))                        // If voxel is there and is unoccupied then check if it is frontier
                frontier_voxels_.insert(current_key);                           // Add it to the set if it is frontier
            
            else
                frontier_voxels_.erase(current_key);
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