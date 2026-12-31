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

/// \file JitterSolveCostFuns.h

// Cost functions used in solving for jitter. These need access to the camera
// models, so they are stored in the Camera folder. The bigger functions defined
// here are implemented in the .cc file.

#ifndef __ASP_ALGORITHMS_JITTER_SOLVE_COST_FUNS_H__
#define __ASP_ALGORITHMS_JITTER_SOLVE_COST_FUNS_H__

#include <asp/Camera/CsmModel.h>
#include <asp/Algorithms/JitterSolveUtils.h>
#include <asp/Algorithms/JitterSolveRigUtils.h>
#include <asp/Camera/CsmUtils.h>
#include <asp/Core/BundleAdjustUtils.h>

#include <vw/Cartography/GeoReference.h>
#include <vw/FileIO/DiskImageView.h>
#include <vw/Math/Transform.h>
#include <vw/Image/ImageViewRef.h>
#include <vw/Image/PixelMask.h>

#include <usgscsm/UsgsAstroLsSensorModel.h>
#include <usgscsm/UsgsAstroFrameSensorModel.h>
#include <usgscsm/Utilities.h>

#include <ceres/ceres.h>
#include <ceres/loss_function.h>

#include <map>
#include <set>
#include <string>
#include <vector>

namespace asp {

const double g_big_pixel_value = 1000.0;  // don't make this too big

struct BaBaseOptions;

// Calc the range of indices in the samples needed to interpolate between time1 and time2.
// Based on lagrangeInterp() in usgscsm.
void calcIndexBounds(double time1, double time2, double t0, double dt, int numVals,
                     // Outputs
                     int & begIndex, int & endIndex);

// Find the positions and orientations in the current linescan model
// that can affect the given pixel.
void calcPosQuatIndexBounds(double line_extra,
                            UsgsAstroLsSensorModel * ls_model,
                            vw::Vector2 const& observation,
                            // Outputs
                            int & begPosIndex,  int & endPosIndex,
                            int & begQuatIndex, int & endQuatIndex);

// Update the linescan model with the latest optimized values of the position
// and quaternion parameters. Also update the triangulated point.
void updateLsModelTriPt(double const * const * parameters,
                        int begQuatIndex, int endQuatIndex,
                        int begPosIndex, int endPosIndex,
                        int & param_shift,
                        UsgsAstroLsSensorModel & cam,
                        csm::EcefCoord & P);

// Calculate a set of anchor points uniformly distributed over the image, where
// rays through anchor pixels meet the anchor DEM. Append them to obs_vec, which
// already holds the reprojection observations for the match points.
void calcAnchorPoints(asp::BaBaseOptions              const & opt,
                      int                                     num_anchor_points_per_image,
                      int                                     num_anchor_points_per_tile,
                      int                                     num_anchor_points_extra_lines,
                      int                                     max_anchor_points_total,
                      std::set<int>                   const & fixed_cameras_indices,
                      double                                  anchor_dem_uncertainty,
                      double                                  anchor_weight,
                      std::string                     const & anchor_weight_image_file,
                      vw::ImageViewRef<vw::PixelMask<double>> interp_anchor_dem,
                      vw::GeoReference   const & anchor_georef,
                      std::vector<asp::CsmModel*>     const & csm_models,
                      // Append to these, they already have entries
                      std::vector<std::vector<asp::JitterObs>> & obs_vec,
                      std::vector<double> & orig_tri_points_vec,
                      std::vector<double> & tri_points_vec);

// Add reprojection errors. Collect data that will be used to add camera
// constraints that scale with the number of reprojection errors and GSD.
void addReprojCamErrs(asp::BaBaseOptions                    const & opt,
                      asp::CRN                             const & crn,
                      std::vector<std::vector<asp::JitterObs>> const & obs_vec,
                      std::vector<asp::CsmModel*>           const & csm_models,
                      bool                                          have_rig,
                      rig::RigSet                           const & rig,
                      std::vector<RigCamInfo>               const & rig_cam_info,
                      std::map<int, int>                    const & cam2group,
                      TimestampMap                          const & timestamp_map,
                      bool                                          fix_rig_translations,
                      bool                                          fix_rig_rotations,
                      // Outputs
                      std::vector<double>                     & tri_points_vec,
                      std::vector<double>                     & frame_params,
                      std::vector<double>                     & weight_per_residual,
                      std::vector<asp::JitterResidualMeta>    & residual_meta,
                      std::vector<std::vector<double>>        & weight_per_cam,
                      std::vector<std::vector<double>>        & count_per_cam,
                      std::vector<double>                     & ref_to_curr_sensor_vec,
                      ceres::Problem                          & problem);

// Add the constraint based on DEM
void addDemConstraint(asp::BaBaseOptions       const& opt,
                      std::vector<vw::Vector3> const& dem_xyz_vec,
                      std::set<int>            const& outliers,
                      vw::ControlNetwork   const& cnet,
                      // Outputs
                      std::vector<double>           & tri_points_vec,
                      std::vector<double>           & weight_per_residual, // append
                      ceres::Problem                & problem);

// Add the constraint to keep triangulated points close to initial values
// This does not need a DEM or alignment
void addTriConstraint(asp::BaBaseOptions     const& opt,
                      std::set<int>          const& outliers,
                      vw::ControlNetwork const& cnet,
                      asp::CRN              const& crn,
                      // Outputs
                      std::vector<double>    & tri_points_vec,
                      std::vector<double>    & weight_per_residual, // append
                      ceres::Problem         & problem);

// Add the GCP constraint
void addGcpConstraint(asp::BaBaseOptions     const& opt,
                      std::set<int>          const& outliers,
                      bool                          use_llh_error,
                      bool                          use_neu_error,
                      bool                          fix_gcp_xyz,
                      // Outputs
                      vw::ControlNetwork      & cnet,
                      std::vector<double>         & tri_points_vec,
                      std::vector<double>         & weight_per_residual, // append
                      ceres::Problem              & problem);

// Add hard camera constraints. Be generous with the uncertainty. 
void addHardCamPositionConstraint(asp::BaBaseOptions               const& opt,
                                  std::set<int>                    const& outliers,
                                  asp::CRN                        const& crn,
                                  std::vector<asp::CsmModel*>      const& csm_models,
                                  std::vector<std::vector<double>> const& count_per_cam,
                                  bool                                    have_rig,
                                  rig::RigSet                      const& rig,
                                  std::vector<asp::RigCamInfo>     const& rig_cam_info,
                                  // Outputs
                                  std::vector<double>                & frame_params,
                                  std::vector<double>                & weight_per_residual,
                                  ceres::Problem                     & problem);

// Add soft camera constraints that are proportional to the number of reprojection errors.
// This requires going through some of the same motions as in addReprojCamErrs().
// This was not fully understood. Use instead addHardCamPositionConstraint().
void addSoftCamPositionConstraint(asp::BaBaseOptions           const& opt,
                              std::set<int>                    const& outliers,
                              asp::CRN                        const& crn,
                              std::vector<asp::CsmModel*>      const& csm_models,
                              std::vector<std::vector<double>> const& weight_per_cam,
                              std::vector<std::vector<double>> const& count_per_cam,
                              bool                                    have_rig,
                              rig::RigSet                      const& rig,
                              std::vector<asp::RigCamInfo>     const& rig_cam_info,
                              // Outputs
                              std::vector<double>                & frame_params,
                              std::vector<double>                & weight_per_residual,
                              ceres::Problem                     & problem);

void addQuatNormRotationConstraints(
                        asp::BaBaseOptions          const& opt,
                        std::set<int>               const& outliers,
                        asp::CRN                   const& crn,
                        std::vector<asp::CsmModel*> const& csm_models,
                        bool                               have_rig,
                        rig::RigSet                 const& rig,
                        std::vector<RigCamInfo>     const& rig_cam_info,
                        double                             quat_norm_weight,
                        // Outputs
                        std::vector<double>              & frame_params,
                        std::vector<double>              & weight_per_residual,
                        ceres::Problem                   & problem);

// Option --reference-terrain 
typedef boost::shared_ptr<vw::DiskImageView<vw::PixelMask<vw::Vector2f>>> DispPtr;
void addRefTerrainCostFun(asp::BaBaseOptions            const& opt,
                                     std::vector<asp::CsmModel*>   const& csm_models,
                                     std::vector<int>              const& left_indices,
                                     std::vector<int>              const& right_indices,
                                     std::vector<vw::TransformPtr> const& left_trans,
                                     std::vector<vw::TransformPtr> const& right_trans,
                                     std::vector<std::string>      const& disp_files,
                                     // Outputs
                                     ceres::Problem                 & problem,
                                     std::vector<DispPtr>           & disp_vec,
                                     vw::ImageView<float>           & mapproj_dem,
                                     std::vector<double>            & weight_per_residual,
                                     std::vector<vw::Vector3>       & reference_vec,
                                     std::vector<std::vector<int>>  & ref_indices);

// Add roll / yaw constraints. For linescan, use the whole set of samples for given
// camera model. For frame cameras, use the trajectory of all cameras in the same orbital
// group as the current camera.
void addRollYawConstraint(asp::BaBaseOptions              const& opt,
                          asp::CRN                       const& crn,
                          std::vector<asp::CsmModel*>     const& csm_models,
                          vw::GeoReference   const& georef,
                          std::map<int, int>              const& cam2group,
                          bool initial_camera_constraint,
                          double roll_weight, double yaw_weight,
                          // Outputs (append to residual)
                          std::vector<double>                  & frame_params,
                          std::vector<double>                  & weight_per_residual,
                          ceres::Problem                       & problem);

// Add a constraint that the curvature of the sequence of poses does not become
// a lot more than the initial one.
void addSmoothnessConstraint(asp::BaBaseOptions               const& opt,
                             std::vector<asp::CsmModel*>      const& csm_models,
                             double                                  smoothness_weight,
                             bool                                    have_rig,
                             rig::RigSet                      const& rig,
                             std::vector<asp::RigCamInfo>     const& rig_cam_info,
                             // Outputs
                             std::vector<double>                & weight_per_residual,
                             std::vector<std::vector<double>>   & orig_curvatures,
                             ceres::Problem                     & problem);

// Add a per-pose orientation-uncertainty constraint (unary metric "faux anchor"
// on each orientation knot). See the .cc file for details. sigma is in meters.
void addOrientationUncertaintyConstraint(asp::BaBaseOptions          const& opt,
                                         std::vector<asp::CsmModel*> const& csm_models,
                                         double                             sigma,
                                         double                             mean_radius,
                                         // Outputs
                                         std::vector<double>              & weight_per_residual,
                                         ceres::Problem                   & problem);

// Hold constant the position and orientation blocks of the given cameras, for
// those blocks that are in the problem.
void setFixedCameras(std::set<int>               const& fixed_cameras_indices,
                     std::vector<asp::CsmModel*> const& csm_models,
                     std::vector<double>              & frame_params,
                     ceres::Problem                   & problem);

// Look rays of one orientation sample, captured from the initial pose for the
// orientation-offset report. The same rays the constraint (GroundRotationError)
// uses, so the two speak the same meters.
struct OrientationSampleRays {
  int quat_index;                      // index of this orientation sample
  std::vector<vw::Vector3> look_rays;  // the 3 look rays at the initial pose
  std::vector<double> init_quat;       // initial quaternion [x, y, z, w]
};

// Snapshot the initial look rays (before optimization) for the
// orientation-offset report. Indexed by camera, then by orientation sample.
// Linescan cameras only; other cameras get an empty entry. See the .cc file.
void collectOrientationRays(asp::BaBaseOptions          const& opt,
                            std::vector<asp::CsmModel*> const& csm_models,
                            double                             mean_radius,
                            // Output
                            std::vector<std::vector<asp::OrientationSampleRays>> & rays);

// Write a per-camera report of how far each orientation sample's rotation drift
// (initial vs optimized) moves a look ray's ground point on the mean-terrain
// sphere, in meters, with the camera center held fixed. Aggregated per camera
// as mean, median, min, max, count over that camera's orientation samples.
void saveOrientationOffsets(asp::BaBaseOptions          const& opt,
                            std::vector<asp::CsmModel*> const& csm_models,
                            std::vector<std::vector<asp::OrientationSampleRays>> const& rays,
                            double                             sigma,
                            std::string                 const& orientation_offsets_file);

} // end namespace asp

#endif //__ASP_ALGORITHMS_JITTER_SOLVE_COST_FUNS_H__
