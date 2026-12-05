#pragma once
#include <memory>
#include <octomap/OcTree.h>

namespace exploration{

    class MapManager{

        public:
            explicit MapManager(double resolution);                     // Constructor -- resolution meaning how much resoluiton we want to have in our octomap

            void insertPointCloud(                                      // Take the pointcloud and current camera position and update the octomap acc to that 
                const octomap::Pointcloud& cloud,
                const octomap::point3d& sensor_origin);

            bool isOccupied(const octomap::point3d& point) const;       // Take the point and see if that is occupied 

            bool isFree(const octomap::point3d& point) const;           // Take the point and see if that is free

            bool isUnknown(const octomap::point3d& point) const;        // Take the point and see if that is unknown

            const octomap::OcTree& getTree() const;                     // If other parts of the program requires access to the map then with this we can give them the tree

            double getResolution() const;                               // Get the current resolution

        private:

            std::unique_ptr<octomap::OcTree> tree_;                     
    };

}  // namespace exploration