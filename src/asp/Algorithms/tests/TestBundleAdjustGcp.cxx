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

// The GCP-based camera initializations work only for pinhole cameras, without
// a camera position file. Otherwise they must fail, rather than be silently
// skipped.

#include <asp/Camera/BaseCostFuns.h>
#include <asp/Algorithms/BundleAdjustGcp.h>

#include <vw/Cartography/Datum.h>
#include <vw/Core/Exception.h>

#include <test/Helpers.h>

#include <ceres/ceres.h>

#include <cmath>
#include <limits>
#include <vector>

namespace asp {

TEST(BundleAdjustGcp, GcpInitCameraType) {

  std::vector<asp::BACameraType> non_pinhole = {asp::BaCameraType_OpticalBar,
                                                asp::BaCameraType_CSM,
                                                asp::BaCameraType_Other};
  asp::BACameraType pinhole = asp::BaCameraType_Pinhole;
  bool no_pos_file = false;
  bool pos_file = true;

  // Pinhole accepts each option
  EXPECT_NO_THROW(checkGcpInitCameraType(pinhole, no_pos_file, true, false, false));
  EXPECT_NO_THROW(checkGcpInitCameraType(pinhole, no_pos_file, false, true, false));
  EXPECT_NO_THROW(checkGcpInitCameraType(pinhole, no_pos_file, false, false, true));

  // With a camera position file, the options would have no effect, so must fail
  EXPECT_NO_THROW(checkGcpInitCameraType(pinhole, pos_file, false, false, false));
  EXPECT_THROW(checkGcpInitCameraType(pinhole, pos_file, true, false, false),
               vw::ArgumentErr);
  EXPECT_THROW(checkGcpInitCameraType(pinhole, pos_file, false, true, false),
               vw::ArgumentErr);
  EXPECT_THROW(checkGcpInitCameraType(pinhole, pos_file, false, false, true),
               vw::ArgumentErr);

  for (auto camera_type: non_pinhole) {
    // No GCP-based initialization requested, so no failure
    EXPECT_NO_THROW(checkGcpInitCameraType(camera_type, no_pos_file,
                                           false, false, false));

    // Each option must fail
    EXPECT_THROW(checkGcpInitCameraType(camera_type, no_pos_file, true, false, false),
                 vw::ArgumentErr);
    EXPECT_THROW(checkGcpInitCameraType(camera_type, no_pos_file, false, true, false),
                 vw::ArgumentErr);
    EXPECT_THROW(checkGcpInitCameraType(camera_type, no_pos_file, false, false, true),
                 vw::ArgumentErr);
  }
}

TEST(BundleAdjustGcp, NeuErrorResidualsAndCost) {
  vw::Datum datum("WGS84");
  vw::Vector3 llh(-120.5, 47.2, 1500.0);
  vw::Vector3 obs_xyz = datum.geodetic_to_cartesian(llh);
  vw::Matrix3x3 ned_to_ecef = datum.lonlat_to_ned_matrix(llh);

  // Unit vectors for North, East, and Up in ECEF
  vw::Vector3 north(ned_to_ecef(0, 0), ned_to_ecef(1, 0), ned_to_ecef(2, 0));
  vw::Vector3 east (ned_to_ecef(0, 1), ned_to_ecef(1, 1), ned_to_ecef(2, 1));
  vw::Vector3 up  (-ned_to_ecef(0, 2), -ned_to_ecef(1, 2), -ned_to_ecef(2, 2));

  // Displace along N, E, U with distinct sigmas and check residuals
  vw::Vector3 sigma(2.0, 5.0, 10.0);
  vw::Vector3 pt = obs_xyz + 4.0 * north - 15.0 * east + 30.0 * up;
  asp::NEUError err(obs_xyz, sigma, datum);
  double res[3] = {0.0, 0.0, 0.0};
  EXPECT_TRUE(err(&pt[0], res));
  EXPECT_NEAR(res[0],  2.0, 1e-7);
  EXPECT_NEAR(res[1], -3.0, 1e-7);
  EXPECT_NEAR(res[2],  3.0, 1e-7);

  // Equal sigmas must yield the same squared cost as XYZError
  vw::Vector3 iso_sigma(3.5, 3.5, 3.5);
  vw::Vector3 arb_pt = obs_xyz + vw::Vector3(12.3, -45.6, 78.9);
  asp::NEUError neu_iso(obs_xyz, iso_sigma, datum);
  asp::XYZError xyz_iso(obs_xyz, iso_sigma);
  double neu_res[3] = {0.0, 0.0, 0.0};
  double xyz_res[3] = {0.0, 0.0, 0.0};
  neu_iso(&arb_pt[0], neu_res);
  xyz_iso(&arb_pt[0], xyz_res);
  double neu_cost = neu_res[0]*neu_res[0] + neu_res[1]*neu_res[1] + neu_res[2]*neu_res[2];
  double xyz_cost = xyz_res[0]*xyz_res[0] + xyz_res[1]*xyz_res[1] + xyz_res[2]*xyz_res[2];
  EXPECT_NEAR(neu_cost, xyz_cost, 1e-7);

  // Anisotropic sigmas: tight horizontal (0.01 m) vs loose vertical (100 m)
  // Pull toward a target shifted horizontally and vertically; the solved point
  // should stay close horizontally to obs_xyz and move vertically toward target.
  vw::Vector3 target = obs_xyz + 10.0 * north + 10.0 * east + 100.0 * up;
  double solved[3] = {target[0], target[1], target[2]};
  ceres::Problem problem;
  problem.AddResidualBlock(
    asp::NEUError::Create(obs_xyz, vw::Vector3(0.01, 0.01, 100.0), datum),
    NULL, solved);
  problem.AddResidualBlock(
    asp::XYZError::Create(target, vw::Vector3(1.0, 1.0, 1.0)),
    NULL, solved);
  ceres::Solver::Options solver_opts;
  solver_opts.linear_solver_type = ceres::DENSE_QR;
  ceres::Solver::Summary summary;
  ceres::Solve(solver_opts, &problem, &summary);

  vw::Vector3 diff(solved[0] - obs_xyz[0], solved[1] - obs_xyz[1], solved[2] - obs_xyz[2]);
  EXPECT_LT(std::abs(vw::dot_prod(diff, north)), 0.01);
  EXPECT_LT(std::abs(vw::dot_prod(diff, east)),  0.01);
  EXPECT_NEAR(vw::dot_prod(diff, up), 100.0, 0.05);

  // Non-positive and NaN sigmas must throw
  double nan_val = std::numeric_limits<double>::quiet_NaN();
  EXPECT_THROW(asp::NEUError(obs_xyz, vw::Vector3(0.0, 1.0, 1.0), datum), vw::ArgumentErr);
  EXPECT_THROW(asp::NEUError(obs_xyz, vw::Vector3(1.0, -1.0, 1.0), datum), vw::ArgumentErr);
  EXPECT_THROW(asp::NEUError(obs_xyz, vw::Vector3(1.0, 1.0, nan_val), datum), vw::ArgumentErr);
}

} // end namespace asp
