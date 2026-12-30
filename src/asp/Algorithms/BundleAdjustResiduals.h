// __BEGIN_LICENSE__
//  Copyright (c) 2009-2026, United States Government as represented by the
//  Administrator of the National Aeronautics and Space Administration. All
//  rights reserved.
//
//  The NGT platform is licensed under the Apache License, Version 2.0 (the
//  "License"); you may not use this file except in compliance with the
//  License. You may obtain a copy of the License at
//  http://www.apache.org/licenses/LICENSE-2.0
//
//  Unless required by applicable law or agreed to in writing, software
//  distributed under the License is distributed on an "AS IS" BASIS,
//  WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
//  See the License for the specific language governing permissions and
//  limitations under the License.
// __END_LICENSE__

/// \file BundleAdjustResiduals.h
///
// Logic for computing residuals for bundle adjustment. 

#ifndef __BUNDLE_ADJUST_RESIDUALS_H__
#define __BUNDLE_ADJUST_RESIDUALS_H__

#include <asp/Algorithms/BundleAdjustCamera.h>
#include <asp/Algorithms/JitterSolveUtils.h>

#include <ceres/ceres.h>
#include <ceres/loss_function.h>

#include <map>
#include <set>
#include <string>
#include <vector>

namespace asp {

// Compute the bundle_adjust residuals
void compute_residuals(asp::BaBaseOptions const& opt,
                       asp::CRN const& crn,
                       asp::BaState const& ba_state,
                       std::vector<size_t> const& cam_residual_counts,
                       std::vector<std::map<int, vw::Vector2>> const& pixel_sigmas,
                       size_t num_gcp_or_dem_residuals,
                       size_t num_uncertainty_residuals,
                       size_t num_tri_residuals,
                       size_t num_cam_position_residuals,
                       std::vector<vw::Vector3> const& reference_vec,
                       ceres::Problem & problem,
                       // Output
                       std::vector<double> & residuals);

/// Compute residual map by averaging all the reprojection error at a given point
void compute_mean_residuals_at_xyz(asp::CRN const& crn,
                                  std::vector<double> const& residuals,
                                  asp::BaState const& ba_state,
                                  // outputs
                                  std::vector<double> & mean_residuals,
                                  std::vector<int>  & num_point_observations);

/// Write out a .csv file recording the residual error at each location on the ground
void write_residual_map(std::string const& output_prefix,
                        // Mean residual of each point
                        std::vector<double> const& mean_residuals,
                        // Num non-outlier pixels per point
                        std::vector<int> const& num_point_observations, 
                        asp::BaState const& ba_state,
                        vw::ControlNetwork const& cnet,
                        asp::BaBaseOptions const& opt);

/// Write log files describing all residual errors. The order of data stored
/// in residuals must mirror perfectly the way residuals were created. 
void write_residual_logs(std::string const& residual_prefix,
                         asp::BaBaseOptions const& opt,
                         asp::BaState const& ba_state,
                         std::vector<size_t> const& cam_residual_counts,
                         std::vector<std::map<int, vw::Vector2>> const& pixel_sigmas,
                         size_t num_gcp_or_dem_residuals,
                         size_t num_uncertainty_residuals,
                         size_t num_tri_residuals,
                         size_t num_cam_position_residuals,
                         std::vector<vw::Vector3> const& reference_vec,
                         vw::ControlNetwork const& cnet, 
                         asp::CRN const& crn, 
                         ceres::Problem &problem);

// Find and save the offsets between initial and final triangulated points
void saveTriOffsetsPerCamera(std::vector<std::string> const& image_files,
                             asp::BaState const& orig_params,
                             asp::BaState const& ba_state,
                             asp::CRN const& crn,
                             std::string const& tri_offsets_file);

// Analogous version to the above, but keep the original and current triangulated points
// in std<vector>, for use in jitter_solve.
void saveTriOffsetsPerCamera(std::vector<std::string> const& image_files,
                             std::set<int>            const& outliers,
                             std::vector<double> const& orig_tri_points_vec,
                             std::vector<double> const& tri_points_vec, 
                             asp::CRN const& crn,
                             std::string const& tri_offsets_file);

// Write the offsets between initial and final triangulated points
void writeTriOffsetsPerCamera(int num_cams,
                              std::vector<std::string> const& image_files,
                              std::vector<std::vector<double>> & tri_offsets,
                              std::string const& tri_offsets_file);

// Save, for each optical bar camera, the speed (norm of the velocity, in meters per
// scan), the angle from the velocity to the block track (the main direction of the
// camera centers), the motion compensation factor, and the rotation from the initial
// to the final pose, as a rotation vector in camera coordinates, in degrees.
void saveOpticalBarMotionReport(std::vector<std::string> const& image_files,
                                std::vector<vw::CamPtr>  const& cams,
                                std::string              const& report_file);

// Compute the horizontal and vertical change in camera positions
void saveCameraOffsets(vw::Datum   const& datum,
                       std::vector<std::string> const& image_files,
                       std::vector<vw::Vector3>  const& orig_cam_positions,
                       std::vector<vw::Vector3>  const& opt_cam_positions,
                       std::string              const& camera_offset_file);

// Compute the horizontal and vertical change in camera positions. If more than 
// one camera position, such as for linescan, find the biggest.
void saveCameraOffsets(vw::Datum                const& datum,
                       std::vector<std::string>              const& image_files,
                       std::vector<std::vector<vw::Vector3>> const& orig_cam_positions,
                       std::vector<std::vector<vw::Vector3>> const& opt_cam_positions,
                       std::string                           const& camera_offset_file);

// Write a report with, for each ground control point, the offset of its
// optimized position from its input (surveyed) position (ground-plane and
// signed height, meters) and the pixel reprojection error against both the
// optimized (moved) control and the input control as written. Used by both
// bundle_adjust and jitter_solve. Pass the optimized cameras and the camera
// relation network to get the reprojection columns; otherwise those are NaN.
void saveGcpReport(std::string            const& out_prefix,
                   vw::ControlNetwork const& cnet,
                   std::vector<double>    const& tri_points_vec,
                   std::set<int>          const& outliers,
                   vw::Datum const& datum,
                   std::vector<vw::CamPtr> const& opt_cams,
                   asp::CRN const& crn);

// This is used in jitter_solve
void saveJitterResiduals(ceres::Problem                             & problem,
                         std::string                           const& residual_prefix,
                         asp::BaBaseOptions                    const& opt,
                         vw::ControlNetwork                const& cnet,
                         asp::CRN                             const& crn,
                         vw::Datum                const& datum,
                         std::vector<double>                   const& tri_points_vec,
                         std::set<int>                         const& outliers,
                         std::vector<double>                   const& weight_per_residual,
                         std::vector<asp::JitterResidualMeta>  const& residual_meta,
                         std::vector<vw::Vector3>              const& reference_vec,
                         std::vector<std::vector<int>>         const& ref_indices,
                         // Output
                         std::vector<double>                        & mean_pixel_residuals);

// This is used in jitter_solve
void compute_residuals(asp::BaBaseOptions const& opt,
                       ceres::Problem & problem,
                       // Output
                       std::vector<double> & residuals);

// A named range [begin, end) of residual blocks, in the order they were added
// to the problem. Used to report the cost of each constraint type.
struct CostTerm {
  std::string name;
  int begin, end;
  CostTerm(std::string const& name_in, int begin_in, int end_in):
    name(name_in), begin(begin_in), end(end_in) {}
};

// Record under the given name the residual blocks added after the last term,
// up to the given end. Nothing is recorded if no blocks were added.
void recordCostTerm(std::string const& name, int end,
                    std::vector<asp::CostTerm> & terms);

// Print the cost of each constraint type and its percent of the total cost.
// The robust loss is applied, so this is the effective weight of each type.
// Return the cost per term.
std::vector<double> reportCostPerTerm(ceres::Problem & problem,
                                      std::vector<asp::CostTerm> const& terms,
                                      std::string const& when, int num_threads);

} // end namespace asp

#endif // __BUNDLE_ADJUST_RESIDUALS_H__
