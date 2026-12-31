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

#include <algorithm>

#include <vw/Core/Log.h>
#include <vw/Math/Functors.h>
#include <vw/Math/Matrix.h>
#include <vw/Math/LevenbergMarquardt.h>
#include <vw/Math/Vector.h>
#include <vw/Camera/CameraModel.h>
#include <vw/Cartography/Datum.h>

#include <asp/Camera/RPCModel.h>
#include <asp/Camera/RPCStereoModel.h>

using namespace vw;
namespace asp {

  // A model used with the Levenberg-Marquardt solver to find the height
  // values that yield the nearest image_to_ground results. This functor returns
  // the vector between the two resulting points which the solver will try to zero out.
  class RPCTriangulateLMA: public vw::LeastSquaresModelBase<RPCTriangulateLMA> {
    RPCModel const& m_rpc1;
    RPCModel const& m_rpc2;
    Vector2 m_pix1, m_pix2;
    double  m_min_height1, m_max_height1; // valid height band for rpc1
    double  m_min_height2, m_max_height2; // valid height band for rpc2

    // Cache the lonlat solutions found at the previous height so that the
    // Newton's method solver inside image_to_ground() can be warm-started.
    // This results in fewer Newton iterations as the height estimate converges.
    mutable Vector2 m_lonlat_guess1, m_lonlat_guess2;

  public:
    typedef Vector<double, 2> domain_type; // The two heights, one per camera
    typedef Vector<double, 3> result_type; // Point difference
    typedef Matrix<double>    jacobian_type; // Computed numerically by the base class

    RPCTriangulateLMA(RPCModel const& rpc1, RPCModel const& rpc2,
                      Vector2 const& pix1, Vector2 const& pix2):
      m_rpc1(rpc1), m_rpc2(rpc2), m_pix1(pix1), m_pix2(pix2) {
      m_min_height1 = rpc1.lonlatheight_offset()[2] - rpc1.lonlatheight_scale()[2];
      m_max_height1 = rpc1.lonlatheight_offset()[2] + rpc1.lonlatheight_scale()[2];
      m_min_height2 = rpc2.lonlatheight_offset()[2] - rpc2.lonlatheight_scale()[2];
      m_max_height2 = rpc2.lonlatheight_offset()[2] + rpc2.lonlatheight_scale()[2];
    }

    // Functions to restrict the height values to the RPC-valid range.
    inline double clampHeight1(double height) const {
      return std::min(std::max(height, m_min_height1), m_max_height1);
    }
    inline double clampHeight2(double height) const {
      return std::min(std::max(height, m_min_height2), m_max_height2);
    }

    // True if height is at or within marginFrac of either end of the valid
    // height band for the given camera. Results here are usually incorrect.
    inline bool nearBoundary1(double height, double marginFrac = 0.01) const {
      double margin = marginFrac * (m_max_height1 - m_min_height1);
      return (height <= m_min_height1 + margin) || (height >= m_max_height1 - margin);
    }
    inline bool nearBoundary2(double height, double marginFrac = 0.01) const {
      double margin = marginFrac * (m_max_height2 - m_min_height2);
      return (height <= m_min_height2 + margin) || (height >= m_max_height2 - margin);
    }

    inline result_type operator()(domain_type const& H) const {

      double height1 = clampHeight1(H[0]);
      double height2 = clampHeight2(H[1]);

      Vector2 lonlat1 = m_rpc1.image_to_ground(m_pix1, height1, m_lonlat_guess1);
      Vector2 lonlat2 = m_rpc2.image_to_ground(m_pix2, height2, m_lonlat_guess2);

      // Update the guesses for the next call.
      m_lonlat_guess1 = lonlat1;
      m_lonlat_guess2 = lonlat2;

      Vector3 xyz1 = m_rpc1.datum().geodetic_to_cartesian
        (Vector3(lonlat1[0], lonlat1[1], height1));
      Vector3 xyz2 = m_rpc2.datum().geodetic_to_cartesian
        (Vector3(lonlat2[0], lonlat2[1], height2));

      return xyz1 - xyz2;
    }
  };

  Vector3 RPCStereoModel::operator()(std::vector<Vector2> const& pixVec,
                                     Vector3& errorVec) const {

    // Note: This is a re-implementation of StereoModel::operator().

    int num_cams = m_cameras.size();
    VW_ASSERT((int)pixVec.size() == num_cams,
              vw::ArgumentErr() << "the number of rays must match "
                                << "the number of cameras.\n");
    errorVec = Vector3();

    if (num_cams == 2) {
      const RPCModel *rpc_cam = dynamic_cast<const RPCModel*>(vw::unadjusted_model(m_cameras[0]));
      double heightEstimate = rpc_cam->lonlatheight_offset()[2];
      return triangulate_pair(pixVec[0], pixVec[1], heightEstimate, errorVec);
    }

    try {
      std::vector<Vector3> camDirs(num_cams), camCtrs(num_cams);
      std::vector<const RPCModel*> rpc_cams(num_cams);
      camDirs.clear(); 
      camCtrs.clear(); 
      rpc_cams.clear();

      // Pick the valid rays
      for (int p = 0; p < num_cams; p++){

        // Get the RPC pointer so we can call RPC specific functions on it
        const RPCModel *rpc_cam = dynamic_cast<const RPCModel*>(vw::unadjusted_model(m_cameras[p]));
        VW_ASSERT(rpc_cam != NULL,
                  vw::ArgumentErr() << "Camera models are not RPC.\n");
        rpc_cams.push_back(rpc_cam);

        Vector2 pix = pixVec[p];
        if (pix != pix || // i.e., NaN
            pix == vw::CameraModel::invalid_pixel())
          continue;

        // The base class function would call point_and_dir twice, but we only need to call it once!
        Vector3 ctr, dir;
        rpc_cam->point_and_dir(pix, ctr, dir);
        camDirs.push_back(dir);
        camCtrs.push_back(ctr);
      }

      // Not enough valid rays
      if (camDirs.size() < 2) 
          return Vector3();

      if (are_nearly_parallel(m_angle_tol, camDirs)) 
          return Vector3();

      // Determine range by triangulation
      Vector3 result = triangulate_point(camDirs, camCtrs, errorVec);

      // Reflect points that fall behind one of the two cameras
      bool reflect = false;
      for (int p = 0; p < (int)camCtrs.size(); p++)
        if (dot_prod(result - camCtrs[p], camDirs[p]) < 0) reflect = true;
      if (reflect)
        result = -result + 2*camCtrs[0];

      return result;

    } catch (const vw::PixelToRayErr& /*e*/) {}
    return Vector3();
  }

  Vector3 RPCStereoModel::operator()(vw::Vector2 const& pix1,
                                     vw::Vector2 const& pix2,
                                     double& error) const {
    return StereoModel::operator()(pix1, pix2, error);
  }

  Vector3 RPCStereoModel::triangulate_pair(Vector2 const& pix1, Vector2 const& pix2,
                                           double height_estimate, Vector3& errorVec) const {
    errorVec = Vector3();
std::cout << "NEW SOLVER\n";
    const RPCModel *rpc_cam1
      = dynamic_cast<const RPCModel*>(vw::unadjusted_model(m_cameras[0]));
    const RPCModel *rpc_cam2
      = dynamic_cast<const RPCModel*>(vw::unadjusted_model(m_cameras[1]));
    VW_ASSERT(rpc_cam1 != NULL && rpc_cam2 != NULL,
              vw::ArgumentErr() << "Camera models are not RPC.\n");

    // Set up and run the solver
    RPCTriangulateLMA model(*rpc_cam1, *rpc_cam2, pix1, pix2);
    Vector<double, 2> seed;
    seed[0] = model.clampHeight1(height_estimate);
    seed[1] = model.clampHeight2(height_estimate);

    Vector<double, 3> observation(0, 0, 0);
    int status = 0;
    Vector<double, 2> height_solution
      = vw::levenberg_marquardt(model, seed, observation, status);

    // Check for failures
    if (status < 1) {
      errorVec = Vector3();
      return Vector3();
    }

    // Clamp the solved-for heights into the valid RPC range
    double height1 = model.clampHeight1(height_solution[0]);
    double height2 = model.clampHeight2(height_solution[1]);

    // Detect heights near the valid RPC range which are also suspect
    if (model.nearBoundary1(height1) || model.nearBoundary2(height2)) {
      errorVec = Vector3();
      return Vector3();
    }

    // Compute the final ground points, error vector, and midpoint
    Vector2 lonlat1 = rpc_cam1->image_to_ground(pix1, height1);
    Vector2 lonlat2 = rpc_cam2->image_to_ground(pix2, height2);

    Vector3 xyz1 = rpc_cam1->datum().geodetic_to_cartesian
      (Vector3(lonlat1[0], lonlat1[1], height1));
    Vector3 xyz2 = rpc_cam2->datum().geodetic_to_cartesian
      (Vector3(lonlat2[0], lonlat2[1], height2));

    errorVec = xyz1 - xyz2;
    return 0.5 * (xyz1 + xyz2);
  }

} // namespace asp
