#include "exploration/information_gain.hpp"
#include <octomap/OcTreeKey.h>
#include <cmath>
#include <limits>

#ifdef _OPENMP
#include <omp.h>
#endif

// Build recommendations for this translation unit (set in CMakeLists.txt, not here):
//   -O3 -march=native -flto      (aggressive scalar optimization + cross-TU inlining)
//   find_package(OpenMP REQUIRED); target_link_libraries(<target> PRIVATE OpenMP::OpenMP_CXX)
// Avoid -ffast-math: entropy()'s clamping relies on normal IEEE comparisons near 0/1.

namespace exploration{

    InformationGain::InformationGain(double horizontal_fov_degrees, double vertical_fov_degrees, double maximum_range, std::size_t horizontal_rays,std::size_t vertical_rays)
        : horizontal_fov_radians_(horizontal_fov_degrees * M_PI / 180.0),
          vertical_fov_radians_(vertical_fov_degrees * M_PI / 180.0),
          maximum_range_(maximum_range),
          horizontal_rays_(horizontal_rays),
          vertical_rays_(vertical_rays),
          unknown_voxel_entropy_(entropy(0.5))
    {
        // Precompute every ray's local-frame (forward/left/up) direction ONCE here.
        // These depend only on the fixed FOV/ray-count parameters, never on a
        // candidate's position or yaw. The original code recomputed 4 trig calls
        // per ray for EVERY candidate; now it's 4 trig calls per ray, total.
        ray_directions_.reserve(horizontal_rays_);

            for(std::size_t horizontal_index = 0; horizontal_index < horizontal_rays_; ++horizontal_index){

                const double horizontal_fraction = (static_cast<double>(horizontal_index) + 0.5) / static_cast<double>(horizontal_rays_);
                const double horizontal_angle = -horizontal_fov_radians_ / 2.0 + horizontal_fraction * horizontal_fov_radians_;
                const double cos_horizontal = std::cos(horizontal_angle);
                const double sin_horizontal = std::sin(horizontal_angle);

                RayDirection direction;
                direction.forward = cos_horizontal;
                direction.left    = sin_horizontal;
                direction.up      = 0.0;

                ray_directions_.push_back(direction);
            }
        }

    double InformationGain::entropy(double probability){

        constexpr double epsilon = 1e-12;                                                                       // To ensure that log(0) doesnt occur
        probability = std::max(epsilon, std::min(1.0 - epsilon, probability));

        return -probability * std::log(probability) -(1.0 - probability) * std::log(1.0 - probability);         // Calculating the entropy 
    }

    double InformationGain::calculateInformationGain(const octomap::OcTree& tree, const CandidateViewpoint& candidate) const{

        double information_gain = 0.0;                                                                          // Initially IG as zero

        const octomap::point3d ray_origin = candidate.position;                                                 // Get the origin of the rays

        const double cos_yaw = std::cos(candidate.yaw);                                                         // Only the yaw is per-candidate now: 2 trig calls total per candidate
        const double sin_yaw = std::sin(candidate.yaw);

        const float range = static_cast<float>(maximum_range_);

        for(const auto& direction : ray_directions_){                                                           // Reuse precomputed local ray directions; just rotate by this candidate's yaw

            const double direction_x = direction.forward * cos_yaw - direction.left * sin_yaw;                  // Rotate this ray into global ENU
            const double direction_y = direction.forward * sin_yaw + direction.left * cos_yaw;
            const double direction_z = direction.up;

            const octomap::point3d ray_end(                                                                     // Get the ending point of this ray in the given direction
                ray_origin.x() + range * static_cast<float>(direction_x),
                ray_origin.y() + range * static_cast<float>(direction_y),
                ray_origin.z() + range * static_cast<float>(direction_z));

            // octomap::KeyRay's constructor does ray.resize(100000) internally - a ~600KB
            // allocation + fill. The original code built a brand-new KeyRay on every single
            // ray, for every candidate (hundreds of megabytes of pure heap churn for a
            // typical run). Making it thread_local static means it's allocated ONCE per
            // thread, ever; computeRayKeys() just resets and refills its used portion below.
            thread_local octomap::KeyRay key_ray;

            if(!tree.computeRayKeys(ray_origin, ray_end, key_ray))                                              // If no voxels exist along the ray then skip
                continue;

            for(const auto& key : key_ray){                                                                     // Traverse along each voxel in the path of the ray

                const octomap::OcTreeNode* node = tree.search(key);                                             // Get this voxel

                if(node == nullptr){                                                                            // If the voxel is not found, it is unknown
                    information_gain += unknown_voxel_entropy_;                                                 // Precomputed constant instead of a fresh entropy(0.5) call (2 log()s) per unknown voxel
                    continue;                                                                                   // Move to next voxel
                }

                const double probability = node->getOccupancy();                                                // If the voxel is found the get its probability
                information_gain += entropy(probability);                                                       // Calculate the IG based on that probability

                if(probability > 0.5){                                                                          // If the voxel is occupied terminate this ray
                    break;
                }
            }
        }

        return information_gain;                                                                                // Return the overall IG of this candidate
    }

    std::vector<InformationGainResult> InformationGain::evaluateCandidates(const octomap::OcTree& tree, const std::vector<CandidateViewpoint>& candidates) const{

        std::vector<InformationGainResult> results(candidates.size());                                          // Pre-sized (not just reserved) so the parallel loop can write by index

        const std::size_t candidate_count = candidates.size();

        #ifdef _OPENMP
        #pragma omp parallel for schedule(dynamic)
        #endif
        for(std::size_t i = 0; i < candidate_count; ++i){                                                       // Candidates are fully independent -> embarrassingly parallel.
                                                                                                                   // Per-candidate logging was removed: formatting/flushing a log
                                                                                                                   // line for every candidate dominated runtime at scale and isn't
                                                                                                                   // thread-safe under the parallel loop above.
            results[i].candidate = candidates[i];
            results[i].information_gain = calculateInformationGain(tree, candidates[i]);
        }

        return results;                                                                                         // Return IG of every candidate
    }

    bool InformationGain::selectBestViewpoint(const octomap::OcTree& tree, const std::vector<CandidateViewpoint>& candidates, CandidateViewpoint& best_candidate, double& best_information_gain) const{

        if(candidates.empty()){                                                                                  // If the list is empty then return
            best_information_gain = 0.0;
            return false;
        }

        const std::size_t candidate_count = candidates.size();

        double global_best_gain = -std::numeric_limits<double>::infinity();
        std::size_t global_best_index = 0;
        bool global_found = false;

        // Computed directly (not via evaluateCandidates()): avoids allocating a full
        // InformationGainResult vector, with a CandidateViewpoint copy per entry, when
        // only the single best result is actually needed. Each thread tracks its own
        // local best and the results are merged in a short critical section.
        #ifdef _OPENMP
        #pragma omp parallel
        {
            double local_best_gain = -std::numeric_limits<double>::infinity();
            std::size_t local_best_index = 0;
            bool local_found = false;

            #pragma omp for schedule(dynamic) nowait
            for(std::size_t i = 0; i < candidate_count; ++i){

                const double information_gain = calculateInformationGain(tree, candidates[i]);

                if(!local_found || information_gain > local_best_gain){
                    local_best_gain = information_gain;
                    local_best_index = i;
                    local_found = true;
                }
            }

            #pragma omp critical
            {
                if(local_found && (!global_found || local_best_gain > global_best_gain)){
                    global_best_gain = local_best_gain;
                    global_best_index = local_best_index;
                    global_found = true;
                }
            }
        }
        #else
        for(std::size_t i = 0; i < candidate_count; ++i){

            const double information_gain = calculateInformationGain(tree, candidates[i]);

            if(!global_found || information_gain > global_best_gain){
                global_best_gain = information_gain;
                global_best_index = i;
                global_found = true;
            }
        }
        #endif

        if(global_found){
            best_candidate = candidates[global_best_index];
            best_information_gain = global_best_gain;
        }

        return global_found;                                                                                    // Return whether it found best candidate or not
    }

}