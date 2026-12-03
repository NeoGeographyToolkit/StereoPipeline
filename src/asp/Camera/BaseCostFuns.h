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

/// \file BaseCostFuns.h

// Cost functions shared by bundle adjustment and camera jitter estimation.

#ifndef __ASP_CAMERA_BASE_COST_FUNS_H__
#define __ASP_CAMERA_BASE_COST_FUNS_H__

#include <asp/Core/BundleAdjustUtils.h>
#include <asp/Core/BaBaseOptions.h>

#include <ceres/ceres.h>
#include <ceres/loss_function.h>

#include <string>
#include <vector>

namespace asp {

// Sanitize a per-interest-point pixel sigma. A NaN sigma is treated as a
// sigma of 1.0 (component reset in place). A non-positive sigma is skipped
// (return false so the caller can mark the point as an outlier). Otherwise
// return true with sigma unchanged. Shared by bundle_adjust and jitter_solve.
bool sanitizePixelSigma(vw::Vector2 & pixel_sigma);

// Residual for a normalized motion x, used by the position uncertainty
// constraints, and its derivative. For power 2 these are x and 1.
double posUncResidual(double x, double power);
double posUncDerivative(double x, double power);

/// A ceres cost function. The residual is the difference between the
/// observed 3D point and the current (floating) 3D point, normalized by
/// xyz_sigma. 
struct XYZError {
  XYZError(vw::Vector3 const& observation, vw::Vector3 const& xyz_sigma):
    m_observation(observation), m_xyz_sigma(xyz_sigma) {
      bool is_good = (xyz_sigma[0] > 0 && xyz_sigma[1] > 0 && xyz_sigma[2] > 0);
      if (!is_good) {
        // This will also cover NaNs
        vw::vw_throw(vw::ArgumentErr() << "XYZError: Invalid xyz_sigma: "
                 << xyz_sigma << ". All values must be positive.\n");
      }
    }

  template <typename T>
  bool operator()(const T* point, T* residuals) const {
    for (size_t p = 0; p < m_observation.size(); p++)
      residuals[p] = (point[p] - m_observation[p])/m_xyz_sigma[p]; // Units are meters

    return true;
  }

  // Factory to hide the construction of the CostFunction object from
  // the client code.
  static ceres::CostFunction* Create(vw::Vector3 const& observation,
                                     vw::Vector3 const& xyz_sigma) {
    return (new ceres::AutoDiffCostFunction<XYZError, 3, 3>
            (new XYZError(observation, xyz_sigma)));
  }

  vw::Vector3 m_observation;
  vw::Vector3 m_xyz_sigma;
};

/// A ceres cost function. The residual is the difference between the
/// observed 3D point lon-lat-height, and the current (floating) 3D
/// point lon-lat-height, normalized by sigma. Used only for
/// ground control points. This has the advantage, unlike
/// XYZError, that when the height is not known reliably,
/// but lon-lat is, we can, in the GCP file, assign a bigger
/// sigma to the latter.
struct LLHError {
  LLHError(vw::Vector3 const& observation_xyz, vw::Vector3 const& sigma, 
           vw::Datum const& datum):
    m_observation_xyz(observation_xyz), m_sigma(sigma), m_datum(datum) {}

  bool operator()(const double* point, double* residuals) const;
  
  // Factory to hide the construction of the CostFunction object from
  // the client code.
  static ceres::CostFunction* Create(vw::Vector3                const& observation_xyz,
                                     vw::Vector3                const& sigma,
                                     vw::Datum const& datum);

  vw::Vector3 m_observation_xyz;
  vw::Vector3 m_sigma;
  vw::Datum m_datum;
};

/// A ceres cost function. The residual is the difference between the
/// current (floating) 3D point and the observed 3D point, rotated into the
/// local North-East-Up (NEU) frame at the observed point and normalized by
/// neu_sigma (in meters). Used for ground control points.
struct NEUError {
  NEUError(vw::Vector3 const& observation_xyz, vw::Vector3 const& neu_sigma,
           vw::Datum const& datum);

  template <typename T>
  bool operator()(const T* point, T* residuals) const {
    T diff[3];
    for (size_t p = 0; p < 3; p++)
      diff[p] = point[p] - T(m_observation_xyz[p]);

    for (size_t r = 0; r < 3; r++) {
      T val = T(0.0);
      for (size_t c = 0; c < 3; c++)
        val += T(m_EcefToNeu(r, c)) * diff[c];
      residuals[r] = val / T(m_neu_sigma[r]);
    }
    return true;
  }

  // Factory to hide the construction of the CostFunction object from
  // the client code.
  static ceres::CostFunction* Create(vw::Vector3 const& observation_xyz,
                                     vw::Vector3 const& neu_sigma,
                                     vw::Datum const& datum) {
    return (new ceres::AutoDiffCostFunction<NEUError, 3, 3>
            (new NEUError(observation_xyz, neu_sigma, datum)));
  }

  vw::Vector3 m_observation_xyz;
  vw::Vector3 m_neu_sigma;
  vw::Matrix3x3 m_EcefToNeu;
};

/// This cost function imposes a rather hard constraint on camera center
/// horizontal and vertical motion. It does so by knowing how many reprojection
/// errors exist for this camera and making this cost function big enough to
/// overcome then when the motion is going out of bounds. The squared residual
/// is the average of the squared normalized motion and the normalized motion
/// raised to camera_position_uncertainty_power. Three residuals
/// are computed, two for horizontal and one for vertical motion. The Jacobian is
/// analytic, as numerical differences on large ECEF coordinates are inaccurate.
class CamUncertaintyError: public ceres::CostFunction {
public:

  CamUncertaintyError(vw::Vector3 const& orig_ctr, double const* orig_adj,
                      int param_len, vw::Vector2 const& uncertainty, double weight,
                      vw::Datum const& datum,
                      double camera_position_uncertainty_power);

  bool Evaluate(double const* const* parameters, double* residuals,
                double** jacobians) const override;

  // Factory to hide the construction of the CostFunction object from
  // the client code. The parameter block has 3 translation variables. For
  // bundle_adjust it also has the rotation variables, as otherwise Ceres says
  // some params have inconsistent sizes.
  static ceres::CostFunction*
    Create(vw::Vector3 const& orig_ctr, double const* orig_adj, int param_len,
           vw::Vector2 const& uncertainty, double weight,
           vw::Datum const& datum,
           double camera_position_uncertainty_power) {
    if (param_len != 3 && param_len != 6)
      vw::vw_throw(vw::ArgumentErr() << "CamUncertaintyError: Invalid param_len: "
               << param_len << ". Must be 3 or 6.\n");
    return new CamUncertaintyError(orig_ctr, orig_adj, param_len, uncertainty, weight,
                                   datum, camera_position_uncertainty_power);
  }

  // orig_ctr is the original camera center, orig_cam_ptr is the original
  // adjustment (resulting in the original center). The uncertainty is
  // in meters.
  vw::Vector3 m_orig_ctr;
  vw::Vector3 m_orig_adj;
  int m_param_len;
  vw::Vector2 m_uncertainty;
  double m_weight;
  vw::Matrix3x3 m_EcefToNed;
  double m_camera_position_uncertainty_power;
};

/// Like CamUncertaintyError, but for a camera in an orbital group. The current camera
/// position is derived from the shared group pose (6 values, [axis_angle, translation])
/// applied to the original position init_pos, with rotation about the group centroid.
struct GroupCamUncertaintyError {

  GroupCamUncertaintyError(vw::Vector3 const& init_pos, vw::Vector3 const& centroid,
                           vw::Vector2 const& uncertainty, double weight,
                           vw::Datum const& datum,
                           double camera_position_uncertainty_power);

  bool operator()(const double* group_pose, double* residuals) const;

  // Factory to hide the construction of the CostFunction object. 3 residuals,
  // 6 parameters (the shared group pose block).
  static ceres::CostFunction*
    Create(vw::Vector3 const& init_pos, vw::Vector3 const& centroid,
           vw::Vector2 const& uncertainty, double weight,
           vw::Datum const& datum,
           double camera_position_uncertainty_power) {
    return (new ceres::NumericDiffCostFunction<GroupCamUncertaintyError, ceres::CENTRAL, 3, 6>
           (new GroupCamUncertaintyError(init_pos, centroid, uncertainty, weight,
                                         datum, camera_position_uncertainty_power)));
  }

  vw::Vector3 m_init_pos, m_centroid;
  vw::Vector2 m_uncertainty;
  double m_weight;
  vw::Matrix3x3 m_EcefToNed;
  double m_camera_position_uncertainty_power;
};

} // end namespace asp

#endif //__ASP_CAMERA_BASE_COST_FUNS_H__
