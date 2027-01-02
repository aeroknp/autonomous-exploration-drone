#pragma once
#include <cstddef>
namespace constants{

    // Map Properties

    constexpr double map_resolution = 0.1;                                  // Update this in octomap_server.yaml file too
    constexpr double px_origin_x_enu = 0.5;
    constexpr double px_origin_y_enu = -0.75;
    constexpr double px_origin_z_enu = 0.0;
    constexpr double geofence_arming_distance = 0.5;

    // Mapping Properties 

    constexpr double mapping_max_range = 5.0;                               // Max mapping range of the octomap, beyond this value, no voxels are mapped in the octomap
                                                                            // Update this in octomap_server.yaml file too

    // 3D-to-2D Projection Properties

    // Full vertical extent used for the top-down maze projection.
    // Adjust these to match the actual arena geometry.
    constexpr double projection_z_min = 0.0;
    constexpr double projection_z_max = 2.5;

    constexpr double projection_occupied_threshold = 0.30;
    constexpr double projection_free_threshold = 0.50;

    // Frontiers 

    constexpr double frontier_threshold_ratio = 0.5;                       
    constexpr double minimum_representative_distance = 0.4;                  
    constexpr double maximum_frontier_representatives = 10;                 
    constexpr std::size_t minimum_frontier_cluster_size = 20;                 

    constexpr double minimum_viewpoint_generation_radius = 0.2;             
    constexpr double maximum_viewpoint_generation_radius = 1.2;             
    constexpr double viewpoint_radius_increment = 0.1;             
    constexpr double viewpoint_angle_increment_degrees = 12.0; 
    constexpr double viewpoint_minimum_distance_from_frontier = 0.3;
    constexpr double viewpoint_minimum_distance_from_vehicle = 0.7;
    constexpr double viewpoint_minimum_distance_from_obstacle = 0.4;


    // Camera Properties

    constexpr double horizontal_fov_degrees = 87.0;
    constexpr double vertical_fov_degrees = 58.0;
    constexpr double maximum_ray_range = mapping_max_range;
    constexpr std::size_t horizontal_rays = 64;
    constexpr std::size_t vertical_rays = 48;
    constexpr double camera_offset_flu_x = 0.069;
    constexpr double camera_offset_flu_y = -0.015747;
    constexpr double camera_offset_flu_z = 0.133756;

    // Drone Dimensions (EDIT ONLY THESE FOUR - every clearance value below is derived from them)

    constexpr double drone_frame_size = 0.23;                               // Width of the drone frame (m)
    constexpr double drone_guard_extra = 0.07;                              // Extra radius added by props / prop guards beyond the frame (m), 0 if none
    constexpr double drone_height = 0.25;                                   // Total height of the drone body including props (m)
    constexpr double safety_margin = 0.10;                                  // Free gap kept between the drone edge and a wall (tracking / localisation error buffer) (m)

    constexpr double drone_radius = drone_frame_size / 2.0 + drone_guard_extra;     // Radius of the circle around the drone that must stay free (m)

    // Path Planning

    constexpr double maxmimum_search_distance_astar = 50.0;

    // Clearances are measured from the drone centre to the CENTRE of the nearest blocked voxel, so half a voxel is added to reach the wall surface
    constexpr double required_clearance = drone_radius + safety_margin + map_resolution / 2.0;      // Smallest clearance a planned path is allowed to have (m)

    struct ClearanceLevel{                                                  // One attempt of the planner
        double occupied;                                                    // No occupied voxel centre may be closer than this (m)
        double unknown;                                                     // No unknown voxel centre may be closer than this (m)
    };

    constexpr ClearanceLevel clearance_levels[] = {                         // Planner tries them from the safest to the tightest, and only moves on if the previous one failed
        {required_clearance + 0.10, 1.5 * map_resolution},
        {required_clearance + 0.05, 1.5 * map_resolution},
        {required_clearance,        1.5 * map_resolution},
        {required_clearance,        1.0 * map_resolution},
        {required_clearance,        0.0}                                    // Last resort: unknown space is ignored (only known free voxels are used), exactly like before. Needed because a depth camera leaves unknown pockets in the middle of long corridors
    };
    constexpr std::size_t clearance_level_count = 5;

    constexpr double clearance_comfort_radius = clearance_levels[0].occupied + map_resolution;      // Cells farther than this from every wall get no centering penalty (m)
    constexpr double clearance_proximity_weight = 4.0;                      // How strongly A* avoids cells close to walls (bigger = stays more in the middle)

    constexpr double escape_radius = 0.8;                                   // If the drone starts closer to a wall than required, cells within this radius only need to be no closer than the start (m)
    constexpr double escape_min_clearance = 1.5 * map_resolution;           // ...but never closer than this to an occupied voxel centre (m)

    constexpr double centering_probe_distance = 0.8;                        // How far the safe corridor looks sideways to find the middle of a corridor (m)
    constexpr double centering_max_shift = map_resolution;                  // Largest sideways move allowed for one waypoint (m)

    constexpr std::size_t shortcut_lookahead = 20;                          // How many waypoints ahead the smoother tries to shortcut
    constexpr double shortcut_clearance_tolerance = 0.02;                   // A shortcut may be this much closer to a wall than the path it replaces (m)
    constexpr double path_waypoint_spacing = map_resolution;                // Distance between published waypoints (m)

    constexpr double monitor_clearance = drone_radius + safety_margin / 2.0 + map_resolution / 2.0;  // Clearance below which the flown path is declared unsafe (m)
    constexpr double monitor_unknown_clearance = 0.0;                       // Unknown space is not treated as an obstacle by the monitor (m)

    // View point properties

    constexpr double min_viewpoint_distance = 0.5;
    constexpr double viewpoint_change_threshold = 0.75;
    constexpr double failed_viewpoint_radius = 1.0;
    constexpr double failed_viewpoint_ttl = 30.0;


    // Navigation Properties

    constexpr double target_z = 1.2;
    constexpr double max_horizontal_velocity = 0.20;
    constexpr double max_yaw_rate = 0.3;
    constexpr double waypoint_acceptance_radius = 0.12;
    constexpr double target_arrival_tolerance = 0.4;
    constexpr double target_yaw_arrival_tolerance = 0.2;
    constexpr double exploration_complete_timeout = 10;
    constexpr double yaw_gate_full_stop_angle = 0.52;                       // Drone stops translating when its yaw error reaches this angle (rad, ~30 deg)
    constexpr double carrot_lead_limit = 0.5;                               // The carrot setpoint is never allowed to get farther than this ahead of the drone (m)
    constexpr double forward_motion = geofence_arming_distance + 0.5;

}