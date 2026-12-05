#include "exploration/astar.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
#include <queue>
#include <stdexcept>

namespace exploration{

    std::size_t AStar::KeyHash::operator()( const octomap::OcTreeKey& key) const{                       // For a given key, generated a number that can be used in the map

        std::size_t hash_x = std::hash<unsigned int>{}(key.k[0]);                                       // Generate hash for each axis
        std::size_t hash_y = std::hash<unsigned int>{}(key.k[1]);
        std::size_t hash_z = std::hash<unsigned int>{}(key.k[2]);

        return hash_x ^ (hash_y << 1) ^ (hash_z << 2);                                                  // Combine them using bitwise operators
    }

    bool AStar::KeyEqual::operator()(const octomap::OcTreeKey& a, const octomap::OcTreeKey& b) const{   // Check if both the keys are equal
        return a == b;
    }

    AStar::AStar(double maximum_search_distance) : maximum_search_distance_(maximum_search_distance)    // Constructor
    {}


    octomap::OcTreeKey AStar::pointToKey(const octomap::OcTree& tree, const octomap::point3d& point) const{                             // Return the key of the point 
        return tree.coordToKey(point);
    }

    double AStar::distanceBetweenKeys(const octomap::OcTreeKey& a, const octomap::OcTreeKey& b, const octomap::OcTree& tree) const{     // Return the distance between the two points 

        const octomap::point3d point_a = tree.keyToCoord(a);
        const octomap::point3d point_b = tree.keyToCoord(b);

        const double dx = static_cast<double>(point_a.x()) - static_cast<double>(point_b.x());
        const double dy = static_cast<double>(point_a.y()) - static_cast<double>(point_b.y());
        const double dz = static_cast<double>(point_a.z()) - static_cast<double>(point_b.z());

        return std::sqrt(dx * dx + dy * dy + dz * dz);
    }

    double AStar::heuristic(const octomap::OcTreeKey& current, const octomap::OcTreeKey& goal, const octomap::OcTree& tree) const{      // Calculates the lower bound of the euclidian distance
        return distanceBetweenKeys(current, goal, tree);
    }

    const AStar::CellInfo& AStar::evaluateCell(const octomap::OcTreeKey& key, const octomap::OcTree& tree, const CellContext& context, CellCache& cache) const{   // Check if we can entre some voxel

        const auto cached = cache.find(key);                                                                // Every voxel is judged only once
        if(cached != cache.end())
            return cached->second;

        CellInfo info;
        info.traversable = false;
        info.clearance = std::numeric_limits<double>::infinity();

        const octomap::OcTreeNode* node = tree.search(key);
        const bool is_start = (key == context.start_key);

        const bool known_free = (node != nullptr) && !tree.isNodeOccupied(node);                            // Unknown and occupied voxels can never be entered
        const bool start_unknown = is_start && (node == nullptr);                                           // The drone is physically in its own voxel, so that one is allowed to be unknown

        if(known_free || start_unknown){

            const octomap::point3d centre = tree.keyToCoord(key);

            double required = context.occupied_clearance;
            double unknown = context.unknown_clearance;

            const double to_start = std::hypot(static_cast<double>(centre.x()) - context.start_centre.x(), static_cast<double>(centre.y()) - context.start_centre.y());

            if(to_start <= constants::escape_radius){                                                       // Near the start the drone may already be close to a wall, it only must not get closer
                required = std::min(required, std::max(context.start_clearance, constants::escape_min_clearance));
                unknown = 0.0;
            }

            const double scan_radius = std::max(constants::clearance_comfort_radius, context.occupied_clearance);
            info.clearance = context.checker->clearance(centre, scan_radius, unknown);                      // Full circle check around the voxel
            info.traversable = info.clearance >= required - 1e-4;
        }

        return cache.emplace(key, info).first->second;
    }


    bool AStar::isWithinSearchDistance(const octomap::OcTreeKey& start_key, const octomap::OcTreeKey& current_key, const octomap::OcTree& tree) const{  // Check if we are within the search area

        if(maximum_search_distance_ <= 0.0)
            return true;

        const double distance = distanceBetweenKeys(start_key, current_key, tree);                          // Calculate the distance between current key and start

        return distance <= maximum_search_distance_;                                                        
    }


    std::vector<octomap::OcTreeKey> AStar::getNeighbours(const octomap::OcTreeKey& key) const{              // Get the 6 neighbours of this voxel

        std::vector<octomap::OcTreeKey> neighbours;                                                         // Empty neighbours list
        neighbours.reserve(4);

        octomap::OcTreeKey neighbour;                                                                       // Add all the six neighbours 
        neighbour = key; ++neighbour.k[0]; neighbours.push_back(neighbour);                                 // +X
        neighbour = key; --neighbour.k[0]; neighbours.push_back(neighbour);                                 // -X
        neighbour = key; ++neighbour.k[1]; neighbours.push_back(neighbour);                                 // +Y
        neighbour = key; --neighbour.k[1]; neighbours.push_back(neighbour);                                 // -Y

        return neighbours;
    }


    std::vector<octomap::point3d> AStar::reconstructPath(const octomap::OcTree& tree,                       // When the exploration is done, add all the checkpoints to generate the path 
                                                         const std::unordered_map<octomap::OcTreeKey, AStarNode, KeyHash, KeyEqual>& node_records,
                                                         const octomap::OcTreeKey& start_key,
                                                         const octomap::OcTreeKey& goal_key) const{

        std::vector<octomap::point3d> reversed_path;                                                        // Generate an empty path
        octomap::OcTreeKey current_key = goal_key;                                                          // Currently we are at the goal key 

        while(true){                                                                                        // Infinite loop

            reversed_path.push_back(tree.keyToCoord(current_key));                                          // Add the co ordiantes of the last key 

            if(current_key == start_key)                                                                    // If we reached the start then break the loop
                break;

            const auto iterator = node_records.find(current_key);                                           // Find the current key in the records of the path

            if(iterator == node_records.end()){                                                             // If we cant find it, return an empty path
                return {};
            }

            const AStarNode& current_node = iterator->second;                                               // Get the AStarNode associated with this key

            if(!current_node.has_parent)                                                                    // If it doesnt have any parent then return it
                return {};

            current_key = current_node.parent_key;                                                          // Move the current key to the parent key                             
        }


        std::reverse(reversed_path.begin(), reversed_path.end());                                           // After the loop, reverse the path

        return reversed_path;                                                                               // Return the reversed path
    }

    bool AStar::findPath(const octomap::OcTree& tree, const octomap::point3d& start, const octomap::point3d& goal, std::vector<octomap::point3d>& path) const{

        return findPath(tree, start, goal, path, constants::clearance_levels[0].occupied, constants::clearance_levels[0].unknown);       // Default: the safest clearance level
    }

    bool AStar::findPath(const octomap::OcTree& tree, const octomap::point3d& start, const octomap::point3d& goal, std::vector<octomap::point3d>& path,
                         double occupied_clearance, double unknown_clearance) const{

        path.clear();                                                                                       // Clear the previous path to generate a new one

        if(tree.size() == 0) 
            return false;                                                                                   // If no voxels in the octomap then return 


        const octomap::OcTreeKey start_key = pointToKey(tree,start);                                        // Get the start key 
        const octomap::OcTreeKey goal_key = pointToKey(tree,goal);                                          // Get the goal key

        const ClearanceChecker checker(tree);                                                               // Full circle clearance checker shared by the whole search
        CellContext context;
        context.checker = &checker;
        context.start_key = start_key;
        context.start_centre = tree.keyToCoord(start_key);
        context.start_clearance = checker.clearance(context.start_centre, occupied_clearance, 0.0);         // How close to a wall the drone already is
        context.occupied_clearance = occupied_clearance;
        context.unknown_clearance = unknown_clearance;

        CellCache cell_cache;

        if(!evaluateCell(start_key, tree, context, cell_cache).traversable)                                 // Check if the start and goal key are free voxels
            return false;

        if(!evaluateCell(goal_key, tree, context, cell_cache).traversable)
            return false;

        if(start_key == goal_key){                                                                          // If the start and goal are the same voxel, path only consist of that voxel
            path.push_back(tree.keyToCoord(start_key));
            return true;
        }

        struct OpenEntry{                                                                                   // AStarNode stores info about all voxels this only stores about the next one
            octomap::OcTreeKey key;
            double f_cost;
        };

        struct OpenEntryCompare{                                                                            // Compare the two nodes, total cost
            bool operator()(const OpenEntry& a, const OpenEntry& b) const{
                return a.f_cost > b.f_cost;
            }
        };

        std::priority_queue<OpenEntry, std::vector<OpenEntry>, OpenEntryCompare> open_set;                  // Create an open set of voxels which we could explore next acc to minimum total cost ie priority
        std::unordered_map<octomap::OcTreeKey, AStarNode, KeyHash, KeyEqual> node_records;                  // Create a list of nodes for path generation
        std::unordered_set<octomap::OcTreeKey, KeyHash, KeyEqual> closed_set;                               // Create a list of voxels which we have processed

        AStarNode start_node;                                                                               // Create the first node
        start_node.key = start_key;
        start_node.g_cost = 0.0;
        start_node.h_cost = heuristic(start_key,goal_key,tree);
        start_node.f_cost = start_node.g_cost + start_node.h_cost;
        start_node.has_parent = false;

        node_records[start_key] = start_node;                                                               // Store the start node in the record 
        open_set.push({start_key,start_node.f_cost});                                                       // Store it in the open set

        while(!open_set.empty()){                                                                           // As long as there are nodes available to explore, keep on searching

            const OpenEntry current_entry = open_set.top();                                                 // Take the current entry as the top of the priority set
            open_set.pop();                                                                                 // Remove it from the set

            const auto current_iterator = node_records.find(current_entry.key);                             // Find it in the node records

            if(current_iterator == node_records.end()){                                                     // If you cant find it in records then skip it
                continue;
            }

            const AStarNode& current_node = current_iterator->second;                                       // Get the AStarNode of this key

            if(current_entry.f_cost > current_node.f_cost + 1e-9){                                          // Some shit idk why
                continue;
            }

            if(current_node.key == goal_key){                                                               // If this the goal then create the path
                path = reconstructPath(tree, node_records, start_key, goal_key);
                return !path.empty();                                                                       
            }

            closed_set.insert(current_node.key);                                                            // Since this is not the goal then mark it as processed

            const std::vector<octomap::OcTreeKey> neighbours = getNeighbours(current_node.key);             // Get the neighbours of this key

            for(const auto& neighbour_key : neighbours){                                                    // For every neighbour

                if(!isWithinSearchDistance(start_key, neighbour_key, tree))                                 // Do not search outside range
                    continue;

                const CellInfo& neighbour_info = evaluateCell(neighbour_key, tree, context, cell_cache);   // Judge the voxel (full circle clearance, unknown counts as blocked)

                if(!neighbour_info.traversable)                                                             // Check if the voxel is free
                    continue;

                if(closed_set.find(neighbour_key) != closed_set.end())                                      // Skip if the node is already processed
                    continue;

                double proximity = 0.0;                                                                     // Voxels close to a wall are made expensive so the path stays in the middle of corridors
                if(neighbour_info.clearance < constants::clearance_comfort_radius)
                    proximity = (constants::clearance_comfort_radius - neighbour_info.clearance) / constants::clearance_comfort_radius;

                const double step_cost = distanceBetweenKeys(current_node.key, neighbour_key, tree)         // Calculate the distance between the two voxels
                                         * (1.0 + constants::clearance_proximity_weight * proximity);

                const double tentative_g_cost = current_node.g_cost + step_cost;                            // The current total cost to go here

                auto neighbour_iterator = node_records.find(neighbour_key);                                 // Check if this neighbour is already there in the list
                bool better_path_found = false;                                                             // If it is there meaning we didnt find a better path

                if(neighbour_iterator == node_records.end()){                                               // If it is not there then add it as a new node

                    AStarNode new_node;
                    new_node.key = neighbour_key;
                    new_node.g_cost = tentative_g_cost;
                    new_node.h_cost = heuristic(neighbour_key,goal_key,tree);
                    new_node.f_cost = new_node.g_cost + new_node.h_cost;
                    new_node.parent_key = current_node.key;
                    new_node.has_parent = true;
                    node_records[neighbour_key] = new_node;
                    better_path_found = true;
                }
                else{                                                                                       // If it is already there 

                    AStarNode& neighbour_node = neighbour_iterator->second;                                 // Get the exsisting node

                    if(tentative_g_cost < neighbour_node.g_cost){                                           // Is this route cheaper than the previous route

                        neighbour_node.g_cost = tentative_g_cost;                                           // Update costs 
                        neighbour_node.f_cost = neighbour_node.g_cost + neighbour_node.h_cost;
                        neighbour_node.parent_key = current_node.key;
                        neighbour_node.has_parent = true;
                        better_path_found = true;
                    }
                }

                if(better_path_found){                                                                      // Some shit
                    const AStarNode& updated_node = node_records.at(neighbour_key);
                    open_set.push({neighbour_key,updated_node.f_cost});
                }
            }
        }

        return false;
    }

}