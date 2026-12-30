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

#ifndef __ASP_ALGORITHMS_BUNDLE_ADJUST_COST_FUNCTIONS_H__
#define __ASP_ALGORITHMS_BUNDLE_ADJUST_COST_FUNCTIONS_H__

// Ceres cost functions used by bundle_adjust.

#include <asp/Camera/CsmModel.h>
#include <asp/Algorithms/BundleAdjustCamera.h>
#include <asp/Algorithms/BundleAdjustOrbital.h>
#include <asp/Core/BundleAdjustUtils.h>

// Turn off warnings from eigen
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wunused-local-typedefs"
#include <ceres/ceres.h>
#include <ceres/loss_function.h>
#include <ceres/manifold.h>
#pragma GCC diagnostic pop

typedef vw::PixelMask<vw::Vector<float, 2>> DispPixelT;

// Forward declaration
namespace vw {
    class OpticalBarModel;
}
namespace asp {
  struct BaOptions;
  struct BaState;
}

namespace asp {

/// Simple base class for unpacking Ceres parameter blocks into
///  a camera model which can do point projections.
class BaCamBase {
public:

  // These are the same for every camera.
  int num_point_params() const { return 3; }
  int num_pose_params () const { return 6; }

  /// This is for all camera parameters other than the pose parameters.
  /// - These can be spread out across multiple parameter blocks.
  virtual int num_intrinsic_params() const = 0;

  int num_params() const {
    return num_point_params() + num_pose_params() + num_intrinsic_params();
  }

  /// Return the number of Ceres input parameter blocks.
  virtual int num_parameter_blocks() const = 0;

  /// Return the size of each parameter block.
  /// - These should sum up to equal num_params.
  /// - The first block is always the point block (3) and
  ///   the second block is always the pose block (6).
  virtual std::vector<int> get_block_sizes() const;

  /// Read in all of the parameters and generate an output pixel observation.
  /// - Throws if the point does not project in to the camera.
  virtual vw::Vector2 evaluate(std::vector<double const*> const param_blocks) const = 0;

}; // End class BaCamBase

/// Simple wrapper for the vw::AdjustedCameraModel class with a 
/// preconfigured underlying camera.  Only uses translation and rotation.
/// - Just vary the six camera adjustment parameters which are all in 
///   a single parameter block.
class BaAdjCam: public BaCamBase {
public:

  BaAdjCam(boost::shared_ptr<vw::CameraModel> cam,
           vw::BathyData const& bathy_data,
           int camera_index):
    m_underlying_camera(cam), m_bathy_data(bathy_data), m_camera_index(camera_index) {}

  virtual int num_intrinsic_params() const {return 0;}

  /// Return the number of Ceres input parameter blocks.
  /// - (camera), (point)
  virtual int num_parameter_blocks() const {return 2;}

  /// Read in all of the parameters and compute the residuals.
  virtual vw::Vector2 evaluate(std::vector<double const*> const param_blocks) const;

private:

  /// This camera will be adjusted by the input parameters.
  boost::shared_ptr<vw::CameraModel> m_underlying_camera;
  vw::BathyData const& m_bathy_data;
  int m_camera_index;

}; // End class BaAdjCam

/// "Full service" pinhole model which solves for all desired camera parameters.
/// - If the current run does not want to solve for everything, those parameter
///   blocks should be set as constant so that Ceres does not change them.
class BaPinholeCam: public BaCamBase {
public:

  BaPinholeCam(boost::shared_ptr<vw::PinholeModel> cam,
               vw::BathyData const& bathy_data,
               int camera_index);

  /// The number of lens distortion parameters.
  int num_dist_params() const;

 // Center, focus, and lens distortion
  virtual int num_intrinsic_params() const {
    return asp::NUM_CENTER_PARAMS + asp::NUM_FOCUS_PARAMS + num_dist_params();
  }

  /// Return the number of Ceres input parameter blocks.
  /// - (camera), (point), (center), (focus), (lens distortion)
  virtual int num_parameter_blocks() const { return 5; }

  virtual std::vector<int> get_block_sizes() const;

  /// Read in all of the parameters and compute the residuals.
  virtual vw::Vector2 evaluate(std::vector<double const*> const param_blocks) const;

private:

  // TODO: Cache the constructed camera to save time when just the point changes!

  // TODO: Make const
  /// This camera is used for all of the intrinsic values.
  boost::shared_ptr<vw::PinholeModel> m_underlying_camera;
  vw::BathyData const& m_bathy_data;
  int m_camera_index;

}; // End class BaPinholeCam

/// "Full service" optical bar model which solves for all desired camera parameters.
/// - If the current run does not want to solve for everything, those parameter
///   blocks should be set as constant so that Ceres does not change them.
class BaOpticalBarCam: public BaCamBase {
public:

  BaOpticalBarCam(boost::shared_ptr<vw::OpticalBarModel> cam,
                  vw::BathyData const& bathy_data,
                  int camera_index);

  // Center, focus, and extra optical bar parameters
  virtual int num_intrinsic_params() const;

  /// Return the number of Ceres input parameter blocks.
  /// - (camera), (point), (center), (focus), (other intrinsic parameters), and,
  ///   when the velocity is shared, one more block: the shared velocity.
  virtual int num_parameter_blocks() const {return m_shared_velocity ? 6 : 5;}

  virtual std::vector<int> get_block_sizes() const;

  /// Read in all of the parameters and compute the residuals.
  virtual vw::Vector2 evaluate(std::vector<double const*> const param_blocks) const;

  /// Mark this camera as reading its velocity from a shared block (an extra
  /// parameter block) rather than its own distortion slots. The per-camera
  /// velocity slots are then frozen by the caller.
  void set_shared_velocity() { m_shared_velocity = true; }

private:

  // TODO: Cache the constructed camera to save time when just the point changes!

  // TODO: Make const
  /// This camera is used for all of the intrinsic values.
  boost::shared_ptr<vw::OpticalBarModel> m_underlying_camera;
  vw::BathyData const& m_bathy_data;
  int m_camera_index;
  bool m_shared_velocity;

}; // End class BaOpticalBarCam

/// "Full service" CSM model which solves for all desired camera parameters.
/// - If the current run does not want to solve for everything, those parameter
///   blocks should be set as constant so that Ceres does not change them.
class BaCsmCam: public BaCamBase {
public:

  BaCsmCam(boost::shared_ptr<asp::CsmModel> cam,
           vw::BathyData const& bathy_data,
           int camera_index):
   m_underlying_camera(cam), m_bathy_data(bathy_data), m_camera_index(camera_index),
   m_grouped(false) {}

  /// The number of lens distortion parameters.
  int num_dist_params() const {
    return m_underlying_camera->distortion().size();
  }

  virtual int num_intrinsic_params() const {
     // Center, focus, and lens distortion
    return asp::NUM_CENTER_PARAMS + asp::NUM_FOCUS_PARAMS + num_dist_params();
  }

  /// Return the number of Ceres input parameter blocks.
  /// - (camera), (point), (center), (focus), (lens distortion), and, when the
  ///   camera is in an orbital group, one more block: the shared group pose.
  virtual int num_parameter_blocks() const {return m_grouped ? 6 : 5;}

  virtual std::vector<int> get_block_sizes() const;

  /// Read in all of the parameters and compute the residuals.
  virtual vw::Vector2 evaluate(std::vector<double const*> const param_blocks) const;

  /// Mark this camera as belonging to an orbital group. Its position will then be
  /// derived from the shared group pose (passed as an extra parameter block) applied
  /// to its original position init_pos, with rotation about the group centroid. Its
  /// orientation stays the per-camera free block, unchanged.
  void set_group(vw::Vector3 const& init_pos, vw::Vector3 const& centroid) {
    m_grouped  = true;
    m_init_pos = init_pos;
    m_centroid = centroid;
  }

private:

  // TODO: Cache the constructed camera to save time when just the point changes!

  // TODO: Make const
  /// This camera is used for all of the intrinsic values.
  boost::shared_ptr<asp::CsmModel> m_underlying_camera;
  vw::BathyData const& m_bathy_data;
  int m_camera_index;

  // Orbital grouping. When m_grouped, the camera position is derived from a shared
  // group pose (an extra parameter block) applied to m_init_pos about m_centroid.
  bool m_grouped;
  vw::Vector3 m_init_pos, m_centroid;

}; // End class BaCsmCam

//=========================================================================
// Cost functions for Ceres

/// A Ceres cost function. We pass in the observation and the model.
///  The result is the residual, the difference in the observation 
///  and the projection of the point into the camera, normalized by pixel_sigma.
struct BaReprojErr {
  BaReprojErr(vw::Vector2 const& observation, vw::Vector2 const& pixel_sigma,
                      boost::shared_ptr<BaCamBase> ba_cam):
    m_observation(observation),
    m_pixel_sigma(pixel_sigma),
    m_num_param_blocks(ba_cam->num_parameter_blocks()),
    m_ba_cam(ba_cam) {}

  // Call to work with ceres::DynamicCostFunctions.
  // - Takes array of arrays.
  bool operator()(double const * const * parameters, double * residuals) const;

  // Factory to hide the construction of the CostFunction object from the client code.
  static ceres::CostFunction* Create(vw::Vector2 const& observation,
                                     vw::Vector2 const& pixel_sigma,
                                     boost::shared_ptr<BaCamBase> ba_cam);

private:
  vw::Vector2 m_observation; ///< The pixel observation for this camera/point pair.
  vw::Vector2 m_pixel_sigma;
  size_t  m_num_param_blocks;
  boost::shared_ptr<BaCamBase> m_ba_cam; ///< Pointer to the camera model object.

}; // End class BaReprojErr

/// A ceres cost function. Here we float two pinhole camera's
/// intrinsic and extrinsic parameters. We take as input a reference
/// xyz point and a disparity from left to right image. The
/// error metric is the following: The reference xyz point is projected in the
/// left image. It is mapped via the disparity to the right
/// image. There, the residual error is the difference between that
/// pixel and the pixel obtained by projecting the xyz point
/// straight into the right image.
struct BaDispXyzErr {
  BaDispXyzErr(double max_disp_error,
                 double reference_terrain_weight,
                 vw::Vector3 const& reference_xyz,
                 vw::ImageViewRef<DispPixelT> const& interp_disp,
                 boost::shared_ptr<BaCamBase> left_ba_cam,
                 boost::shared_ptr<BaCamBase> right_ba_cam,
                 bool solve_intrinsics, // Would like to remove these!
                 asp::IntrinsicOptions intrinsics_opt):
  m_max_disp_error(max_disp_error),
  m_reference_terrain_weight(reference_terrain_weight),
  m_reference_xyz(reference_xyz),
  m_interp_disp (interp_disp),
  m_num_left_param_blocks (left_ba_cam->num_parameter_blocks ()),
  m_num_right_param_blocks(right_ba_cam->num_parameter_blocks()),
  m_left_ba_cam(left_ba_cam),
  m_right_ba_cam(right_ba_cam),
  m_solve_intrinsics(solve_intrinsics),
  m_intrinsics_opt(intrinsics_opt) {}

  // Adaptor to work with ceres::DynamicCostFunctions.
  bool operator()(double const* const* parameters, double* residuals) const;

  // TODO: Should this logic live somewhere else?
  /// Create the list of residual pointers when solving for intrinsics.
  /// - Extra logic is needed to avoid duplicate pointers.
  static void get_residual_pointers(asp::BaState &ba_state,
                                    int left_cam_index, int right_cam_index,
                                    bool solve_intrinsics,
                                    asp::IntrinsicOptions const& intrinsics_opt,
                                    std::vector<double*> &residual_ptrs);

  void unpack_residual_pointers(double const* const* parameters,
                                std::vector<double const*> & left_param_blocks,
                                std::vector<double const*> & right_param_blocks) const;

  // Factory to hide the construction of the CostFunction object from
  // the client code.
  static ceres::CostFunction* Create(
      double max_disp_error, double reference_terrain_weight,
      vw::Vector3 const& reference_xyz, vw::ImageViewRef<DispPixelT> const& interp_disp,
      boost::shared_ptr<BaCamBase> left_ba_cam,
      boost::shared_ptr<BaCamBase> right_ba_cam,
      bool solve_intrinsics, asp::IntrinsicOptions intrinsics_opt);

  double m_max_disp_error, m_reference_terrain_weight;
  vw::Vector3 m_reference_xyz;
  vw::ImageViewRef<DispPixelT> const& m_interp_disp;
  size_t m_num_left_param_blocks, m_num_right_param_blocks;
  // TODO: Make constant!
  boost::shared_ptr<BaCamBase> m_left_ba_cam;
  boost::shared_ptr<BaCamBase> m_right_ba_cam;

  // Would like to not have these two!
  bool m_solve_intrinsics;
  asp::IntrinsicOptions m_intrinsics_opt;
};

/// A ceres cost function. The residual is the difference between the
/// original camera center and the current (floating) camera center.
/// This cost function prevents the cameras from straying too far from
/// their starting point.
struct CamError {

  CamError(double const* orig_cam, double weight):
    m_orig_cam(DATA_SIZE), m_weight(weight) {
      for (int i = 0; i < DATA_SIZE; i++)
        m_orig_cam[i] = orig_cam[i];
    }

  template <typename T>
  bool operator()(const T* cam_vec, T* residuals) const {

    // Position units are meters. Don't lock the camera down too tightly.
    const double POSITION_WEIGHT = 1e-2;
    // Rotation units are in radians. 
    const double ROTATION_WEIGHT = 5e1;

    for (size_t p = 0; p < DATA_SIZE/2; p++) {
      residuals[p] = POSITION_WEIGHT*m_weight*(cam_vec[p] - m_orig_cam[p]);
    }
    for (size_t p = DATA_SIZE/2; p < DATA_SIZE; p++) {
      residuals[p] = ROTATION_WEIGHT*m_weight*(cam_vec[p] - m_orig_cam[p]);
    }

    return true;
  }

  // Factory to hide the construction of the CostFunction object from the client code.
  static ceres::CostFunction* Create(const double *const orig_cam, double weight) {
    return (new ceres::AutoDiffCostFunction<CamError, DATA_SIZE, DATA_SIZE>
            (new CamError(orig_cam, weight)));
  }

private:

  // The camera must be represented by a six element array.
  static const int DATA_SIZE = 6;

  std::vector<double> m_orig_cam;
  double m_weight;
};

/// A ceres cost function. The residual is the rotation + translation
/// vector difference, each multiplied by a weight. Hence, a larger
/// rotation weight will result in less rotation change in the final
/// result, etc. This is somewhat different than CamError as there is no
/// penalty here for this cost function going very large, the scaling is
/// different, and there is finer-grained control. 
struct RotTransError {

  RotTransError(double const* orig_cam, double rotation_weight, double translation_weight):
    m_orig_cam(DATA_SIZE), m_rotation_weight(rotation_weight),
    m_translation_weight(translation_weight) {
    for (int i = 0; i < DATA_SIZE; i++)
        m_orig_cam[i] = orig_cam[i];
    }

  template <typename T>
  bool operator()(const T* cam_vec, T* residuals) const {

    for (size_t p = 0; p < DATA_SIZE/2; p++) {
      residuals[p] = m_translation_weight*(cam_vec[p] - m_orig_cam[p]);
    }

    for (size_t p = DATA_SIZE/2; p < DATA_SIZE; p++) {
      residuals[p] = m_rotation_weight*(cam_vec[p] - m_orig_cam[p]);
    }

    return true;
  }

  // Factory to hide the construction of the CostFunction object from
  // the client code.
  static ceres::CostFunction* Create(const double *const orig_cam,
                                     double rotation_weight, double translation_weight) {
    return (new ceres::AutoDiffCostFunction<RotTransError, DATA_SIZE, DATA_SIZE>
            (new RotTransError(orig_cam, rotation_weight, translation_weight)));

  }

private:

  // The camera must be represented by a six element array.
  static const int DATA_SIZE = 6;

  std::vector<double> m_orig_cam;
  double m_rotation_weight, m_translation_weight;
};

/// From the input options select the correct Ceres loss function.
ceres::LossFunction* get_loss_function(std::string const& cost_function, double th);

// Pixel reprojection error. Note: cam_residual_counts and num_pixels_per_cam
// serve different purposes. 
void addPixelReprojCostFun(asp::BaOptions                         const& opt,
                           asp::CRN                              const& crn,
                           std::vector<int>                       const& count_map,
                           vw::ImageViewRef<vw::PixelMask<float>> const& weight_image,
                           vw::GeoReference          const& weight_image_georef,
                           std::vector<vw::Vector3>               const& dem_xyz_vec,
                           bool have_weight_image,
                           bool have_dem,
                           asp::OrbitalGroups                      & orbital_groups,
                           // Outputs
                           vw::ControlNetwork                  & cnet,
                           asp::BaState                            & ba_state,
                           ceres::SubsetManifold                   * dist_opts,
                           ceres::Problem                          & problem,
                           std::vector<size_t>                     & cam_residual_counts,
                           std::vector<size_t>                     & num_pixels_per_cam,
                           std::vector<std::vector<vw::Vector2>>   & pixels_per_cam,
                           std::vector<std::vector<vw::Vector3>>   & tri_points_per_cam,
                           std::vector<std::map<int, vw::Vector2>> & pixel_sigmas);

// Add a soft constraint that ties triangulated points close to their initial positions.
// This is adjusted for GSD.
void addTriConstraint(asp::BaOptions           const& opt,
                      vw::ControlNetwork   const& cnet,
                      asp::CRN                const& crn,
                      std::vector<std::string> const& image_files,
                      std::vector<vw::CamPtr>  const& orig_cams,
                      double tri_weight,
                      std::string cost_function_str,
                      double tri_robust_threshold,
                      // Outputs
                      asp::BaState   & ba_state,
                      ceres::Problem & problem,
                      int            & num_tri_residuals);

// Add a ground constraint (GCP or height from DEM)
void addGcpOrDemConstraint(asp::BaBaseOptions const& opt,
                           std::string       const& cost_function_str,
                           bool                     use_llh_error,
                           bool                     use_neu_error,
                           bool                     fix_gcp_xyz,
                           // Outputs
                           vw::ControlNetwork & cnet,
                           int                    & num_gcp,
                           int                    & num_gcp_or_dem_residuals,
                           asp::BaState           & ba_state,
                           ceres::Problem         & problem);

// Add a cost function meant to tie up to known disparity form left to right
// image and known ground truth reference terrain (option --reference-terrain).
// This was only tested for pinhole cameras. Disparity must be created with
// stereo with the option --unalign-disparity. If there are n images, there must
// be n-1 disparities, from each image to the next.
void addRefTerrainCostFun(asp::BaOptions                            & opt,
                          asp::BaState                              & ba_state,
                          ceres::Problem                            & problem,
                          std::vector<vw::Vector3>                  & reference_vec,
                          std::vector<vw::ImageViewRef<DispPixelT>> & interp_disp);

// Add a soft constraint to keep the cameras near the original position. 
// Add a combined constraint for all reprojection errors in given camera.
void addCamPosCostFun(asp::BaOptions                          const& opt,
                      asp::BaState                            const& orig_ba_state,
                      std::vector<std::vector<vw::Vector2>>   const& pixels_per_cam,
                      std::vector<std::vector<vw::Vector3>>   const& tri_points_per_cam,
                      std::vector<std::map<int, vw::Vector2>> const& pixel_sigmas,
                      std::vector<vw::CamPtr>                 const& orig_cams,
                      // Outputs
                      asp::BaState                               & ba_state,
                      ceres::Problem                             & problem,
                      int                                        & num_cam_pos_residuals);

// Add a soft constraint keeping each camera position near its original value, per
// --camera-position-uncertainty. Loops over cameras and adds one residual each,
// via the grouped or ungrouped helper below.
void addCamPositionUncertaintyCostFun(asp::BaOptions           const& opt,
                                      std::vector<vw::CamPtr>   const& orig_cams,
                                      asp::BaState              const& orig_ba_state,
                                      asp::OrbitalGroups             & orbital_groups,
                                      // Outputs
                                      asp::BaState                   & ba_state,
                                      ceres::Problem                 & problem,
                                      int                            & num_uncertainty_residuals);

// Add the position-uncertainty residual for one camera not in an orbital group,
// on its per-camera block.
void addCamUncertaintyResidual(int icam,
                               asp::BaOptions          const& opt,
                               std::vector<vw::CamPtr> const& orig_cams,
                               asp::BaState            const& orig_ba_state,
                               // Outputs
                               asp::BaState                 & ba_state,
                               ceres::Problem               & problem);

// Add the position-uncertainty residual for one camera in an orbital group, on the
// shared group pose block (its position is derived from that pose).
void addGroupCamUncertaintyResidual(int icam,
                                    asp::BaOptions     const& opt,
                                    asp::OrbitalGroups      & orbital_groups,
                                    // Outputs
                                    ceres::Problem          & problem);

} // end namespace asp

#endif // __ASP_ALGORITHMS_BUNDLE_ADJUST_COST_FUNCTIONS_H__
