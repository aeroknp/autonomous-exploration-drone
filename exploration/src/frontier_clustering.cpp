#include "exploration/frontier_clustering.hpp"
#include <cmath>
#include <limits>
#include <queue>

namespace exploration{

    FrontierClustering::FrontierClustering(double frontier_ratio_threshold, double minimum_representative_distance, std::size_t maximum_representatives)
        : frontier_ratio_threshold_(frontier_ratio_threshold),
          minimum_representative_distance_(minimum_representative_distance),
          maximum_representatives_(maximum_representatives)
    {}

    std::vector<FrontierCluster> FrontierClustering::clusterFrontiers(const octomap::OcTree& tree, const std::unordered_set<octomap::OcTreeKey, octomap::OcTreeKey::KeyHash>& frontier_voxels){

        std::vector<FrontierCluster> clusters;                                          // Create an empty cluster 
        if (frontier_voxels.empty())                                                    // If there are no frontier voxels then return 
            return clusters;

        const auto columns = buildColumns(tree, frontier_voxels);                       // Get the columns from the frontier voxels and map 

        std::unordered_set<ColumnKey, ColumnKeyHash> frontier_columns;                  // Create an empty frontier columns list  
        for (const auto& [column_key, column_data] : columns){                          // Iterator over all columns

            if (column_data.total_voxels == 0)                                          // If there are no voxels in the column then skip
                continue;

            const double frontier_ratio = static_cast<double>(column_data.frontier_voxels) / static_cast<double>(column_data.total_voxels);     // Get the frontier ratio of the column 

            if (frontier_ratio >= frontier_ratio_threshold_)                            // If frontier ratio of the column more than threshold than add to the list
                frontier_columns.insert(column_key);
        }

        std::unordered_set<ColumnKey, ColumnKeyHash> visited;                           // Keep track of columns that have been visited in BFS

        for (const auto& start_column : frontier_columns){                              // Start BFS over the frontier columns 

            if (visited.find(start_column) != visited.end())                            // If the column has been already visited then skip
                continue;

            std::queue<ColumnKey> queue;                                                // Create a queue and put this column in the queue
            queue.push(start_column);
            visited.insert(start_column);                                               // Immedieatly mark this column as visited

            FrontierCluster cluster;                                                    // Create an empty cluster object

            while (!queue.empty()){                                                     // While there are voxels in the queue

                const ColumnKey current_column = queue.front();                         // Make the current column as front and then remove it  
                queue.pop();

                const auto column_it = columns.find(current_column);                    // Get the column information of this column from the columns list
                if (column_it == columns.end())                                         // If it doesnt exsist, then skip                                         
                    continue;

                for (const auto& frontier_key : column_it->second.frontier_keys){       // Add all the frontier voxels present in this column into the cluster 
                    cluster.frontier_voxels.push_back(frontier_key);
                }

                const auto neighbours = getNeighbours(current_column);                  // Get the neighbouring columns of this column

                for (const auto& neighbour : neighbours){                               // Check all the neighbouring columns of this column 

                    if (frontier_columns.find(neighbour) == frontier_columns.end())     // Check if the neighbour column is also a frontier column 
                        continue;

                    if (visited.find(neighbour) != visited.end())                       // Check if it has already been visitied 
                        continue;

                    visited.insert(neighbour);                                          // Add it in the visited list
                    queue.push(neighbour);                                              // Add it in the queue so BFS can process it later
                }
            }

            selectRepresentatives(tree, cluster);                                       // We give the map and cluster, and representative points are generated from it 
            clusters.push_back(std::move(cluster));                                     // Add this cluster to our clusters list
        }

        return clusters;                                                                // Return the list of clusters
    }

    std::unordered_map<FrontierClustering::ColumnKey, FrontierClustering::ColumnData, FrontierClustering::ColumnKeyHash> FrontierClustering::buildColumns(
        const octomap::OcTree& tree, const std::unordered_set<octomap::OcTreeKey, octomap::OcTreeKey::KeyHash>& frontier_voxels) const{

        std::unordered_map<ColumnKey, ColumnData, ColumnKeyHash> columns;       // Create an empty columns list

        for (const auto& frontier_key : frontier_voxels){                       // Iterate over every frontier voxel 

            const ColumnKey column_key{frontier_key.k[0],frontier_key.k[1]};    // Convert this voxel into a column 

            auto& column = columns[column_key];                                 // Add this column into the column list

            column.frontier_voxels++;                                           // Add this as frontier voxel in the column 

            column.frontier_keys.push_back(frontier_key);                       // Add the key of this voxel into the column
        }

        for (auto it = tree.begin_leafs(); it != tree.end_leafs(); ++it){       // Iterate over every voxel in the tree

            const octomap::OcTreeKey& key = it.getKey();                        // Get the key of this voxel
            const ColumnKey column_key{key.k[0],key.k[1]};                      // Create the column of this voxel

            auto column_it = columns.find(column_key);                          // Check if this column has any frontier in this 

            if (column_it == columns.end())                                     // If it was not found in the list then skip
                continue;

            column_it->second.total_voxels++;                                   // If it is found, then add this voxel as one of the total voxel of the column 
        }

        return columns;                                                         // Return the columns 
    }


    std::vector<FrontierClustering::ColumnKey> FrontierClustering::getNeighbours(const ColumnKey& key) const{

        std::vector<ColumnKey> neighbours;                                                                      // Create an empty list of neighbours
        neighbours.reserve(8);                                                                                  // Upto 8 elements

        const int x = static_cast<int>(key.x);                                                                  // Generate the co ords from the key 
        const int y = static_cast<int>(key.y);

        for (int dx = -1; dx <= 1; ++dx){                                                                       // Iterate over all 8 directions

            for (int dy = -1; dy <= 1; ++dy){

                if (dx == 0 && dy == 0)                                                                         // Skip the origin
                    continue;

                const int nx = x + dx;                                                                          // Get the next neighbour
                const int ny = y + dy;

                if (nx < 0 || ny < 0)                                                                           // To maintain safety
                    continue;

                neighbours.push_back( ColumnKey{static_cast<unsigned int>(nx),static_cast<unsigned int>(ny)});  // Add this column key at the end of the list
            }
        }

        return neighbours;                                                                                      // Return the list of neighbour
    }

    void FrontierClustering::selectRepresentatives(const octomap::OcTree& tree, FrontierCluster& cluster){

        cluster.representative_voxels.clear();                                              // Start with no initial representatives

        if (cluster.frontier_voxels.empty() || maximum_representatives_ == 0)               // If the cluster has no frontier voxels or max rep as 0 then return
            return;

        double centroid_x = 0.0;                                                            // Calculate the centroid of this frontier
        double centroid_y = 0.0;
        double centroid_z = 0.0;

        for (const auto& frontier_key : cluster.frontier_voxels){                           // For every voxel in this cluster

            const octomap::point3d frontier_point = tree.keyToCoord(frontier_key);          // Get the co ordinates of this voxel

            centroid_x += frontier_point.x();                                               // Add them to the centroid 
            centroid_y += frontier_point.y();
            centroid_z += frontier_point.z();
        }

        const double frontier_count = static_cast<double>(cluster.frontier_voxels.size());  // Get the total no. of voxels

        centroid_x /= frontier_count;                                                       // Get the co ordinates of the centroid 
        centroid_y /= frontier_count;
        centroid_z /= frontier_count;

        octomap::OcTreeKey centroid_key;                                                    // Create an empty key to get the actual frontier closest to the centroid 
        double closest_centroid_distance_squared = std::numeric_limits<double>::max();      // Set the distance as max initially

        for (const auto& frontier_key : cluster.frontier_voxels){                           // For every voxel in the cluster

            const octomap::point3d frontier_point = tree.keyToCoord(frontier_key);          // Get its co ordinates

            const double dx = static_cast<double>(frontier_point.x()) - centroid_x;         // Get the distance between them 
            const double dy = static_cast<double>(frontier_point.y()) - centroid_y;
            const double dz = static_cast<double>(frontier_point.z()) - centroid_z;
            const double distance_squared = dx * dx + dy * dy + dz * dz;

            if (distance_squared < closest_centroid_distance_squared){                      // If this distance is smaller than the current minimum distance then consider this as closest voxel
                closest_centroid_distance_squared = distance_squared;
                centroid_key = frontier_key;
            }
        }

        cluster.representative_voxels.push_back(centroid_key);                              // Make the frontier voxel nearest to centroid as the first voxel    

        const double minimum_distance_squared = minimum_representative_distance_ * minimum_representative_distance_;    // Get the minimum distance required between two representatives

        while (cluster.representative_voxels.size() < maximum_representatives_){

            double largest_minimum_distance_squared = -1.0;                                 // Any distance greater than 0 will be valid

            octomap::OcTreeKey best_key;                                                    // This will keep track of the best voxel
            bool found_candidate = false;                                                   // Keeps track of whether we found the cadidate voxel or not

            for (const auto& candidate_key : cluster.frontier_voxels){                      // Iterate over every voxel in the cluster

                bool already_selected = false;                                              // Assume that it isnt selected
                for (const auto& representative_key : cluster.representative_voxels){       // Compare this voxel with already selected voxel

                    if (candidate_key == representative_key){
                        already_selected = true;
                        break;
                    }
                }
                if (already_selected)                                                       // If already selected then skip
                    continue;

                const octomap::point3d candidate_point = tree.keyToCoord(candidate_key);                // Get the point from the key

                double minimum_distance_to_selected_squared = std::numeric_limits<double>::max();       // Assume the minimum distance to be maximum possible value initially 

                for (const auto& representative_key : cluster.representative_voxels){                   // Check the distance of this key from every representative key

                    const octomap::point3d representative_point = tree.keyToCoord(representative_key);

                    const double dx = static_cast<double>(candidate_point.x()) - static_cast<double>(representative_point.x());
                    const double dy = static_cast<double>(candidate_point.y()) - static_cast<double>(representative_point.y());
                    const double dz = static_cast<double>(candidate_point.z()) - static_cast<double>(representative_point.z());
                    const double distance_squared = dx * dx + dy * dy + dz * dz;                        // Get the distance between this voxel and the representative voxel

                    if (distance_squared < minimum_distance_to_selected_squared){
                        minimum_distance_to_selected_squared = distance_squared;                        // Assign the minimum distance 
                    }
                }

                if (minimum_distance_to_selected_squared < minimum_distance_squared){                   // If this minimum distance is less than the minimum distance required than skip it 
                    continue;
                }

                if (minimum_distance_to_selected_squared > largest_minimum_distance_squared){           // Now compare this with the previous possible candidate to get the most spatially outward candidate

                    largest_minimum_distance_squared = minimum_distance_to_selected_squared;            // Store its distance
                    best_key = candidate_key;                                                           // Store the key
                    found_candidate = true;                                                             
                }
            }

            if (!found_candidate)                                                                       // If no candidate is found the break
                break;

            cluster.representative_voxels.push_back(best_key);                                          // Add the current candidate as representative
        }
    }

}  // namespace exploration
