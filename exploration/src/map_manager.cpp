#include "exploration/map_manager.hpp"

namespace exploration{

    MapManager::MapManager(double resolution)
        : tree_(std::make_unique<octomap::OcTree>(resolution))              // Create an object with the specified resolution
    {}

    void MapManager::insertPointCloud(
        const octomap::Pointcloud& cloud,
        const octomap::point3d& sensor_origin){
        tree_->insertPointCloud(cloud, sensor_origin);                     //  Insert the pointcloud to update the octomap
    }

    bool MapManager::isOccupied(const octomap::point3d& point) const{

        octomap::OcTreeNode* node = tree_->search(point);                  // Searches the octomap and returns the node of that point

        if (node == nullptr)                                               // If the node doesnt exsist in the map then it'll return a null pointer 
            return false;

        return tree_->isNodeOccupied(node);                                // Check if it is occupied
    }

    bool MapManager::isFree(const octomap::point3d& point) const{

        octomap::OcTreeNode* node = tree_->search(point);               

        if (node == nullptr)
            return false;

        return !tree_->isNodeOccupied(node);                              // Check if the node is free 
    }

    bool MapManager::isUnknown(const octomap::point3d& point) const{
        return tree_->search(point) == nullptr;                           // Check if a node is present in the map 
    }

    const octomap::OcTree& MapManager::getTree() const{
        return *tree_;                                                    // Get the octomap
    }

    double MapManager::getResolution() const{
        return tree_->getResolution();                                    // Get the resolution
    }

}  // namespace exploration