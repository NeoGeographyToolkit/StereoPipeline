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

// Orbit constraint for jitter_solve. The position samples of all linescan cameras
// in an orbital group are pulled toward one smooth curve, modeled in ECEF as a
// polynomial of the along-track coordinate, giving the across-track and vertical
// offsets.

#ifndef __ASP_ALGORITHMS_JITTER_SOLVE_ORBIT_H__
#define __ASP_ALGORITHMS_JITTER_SOLVE_ORBIT_H__

#include <vw/Math/Vector.h>

#include <string>
#include <vector>

namespace ceres {
  class Problem;
  class CostFunction;
}

namespace asp {

class CsmModel;

// One orbital group. The frame has fixed ECEF axes: along-track, across-track,
// and up, with the origin at the mean of the position samples. Units are meters.
struct OrbitGroup {
  std::vector<int> cams;          // camera indices in this group
  vw::Vector3 origin;             // mean of the samples, ECEF
  vw::Vector3 along, across, up;  // unit vectors, ECEF
  double half_len = 0.0;          // max abs along-track coordinate, for scaling
  int degree = 1;                 // polynomial degree in the along-track coordinate
  // Polynomial coefficients, first degree+1 for the across-track offset, then
  // degree+1 for the height. These are optimized.
  std::vector<double> coeffs;
  // Along-track term, if enabled. One offset per camera in cams (meters), one
  // stretch rate for the group (parts per million), both optimized, and the
  // along-track coordinate of each sample of each camera at the start of the solve.
  std::vector<double> along_offsets;
  double along_rate = 0.0;
  std::vector<std::vector<double>> init_along;
};

// Map an ECEF point to the local orbit frame (along, across, height).
vw::Vector3 orbitFrameCoords(OrbitGroup const& group, vw::Vector3 const& ecef);

// Evaluate the across-track offset and height of the orbit curve at the given
// along-track coordinate.
vw::Vector2 orbitCurve(OrbitGroup const& group, double along);

// Build the orbital groups from --orbital-group-list (comma-separated files, each
// listing the images of one group), and fit the initial curve to the current
// position samples. If frame_groups is not NULL, use their orbit frames. The
// cameras with skip_cam set, such as those whose poses follow a rig, are left out.
void buildOrbitGroups(std::string const& orbital_group_list,
                      int degree,
                      std::vector<std::string> const& image_files,
                      std::vector<asp::CsmModel*> const& csm_models,
                      std::vector<OrbitGroup> const* frame_groups,
                      std::vector<bool> const& skip_cam,
                      // Outputs
                      std::vector<OrbitGroup> & groups);

// The cost function pulling one position sample to the orbit curve. Its
// parameter blocks are the sample position (ECEF) and the curve coefficients.
ceres::CostFunction * createOrbitDevError(OrbitGroup const& group,
                                          vw::Vector3 const& init_ecef,
                                          vw::Vector2 const& uncertainty,
                                          double power);

// Add a residual per position sample that pulls it to its group's curve. The
// horizontal and vertical uncertainties are in meters (1 sigma).
void addOrbitConstraint(std::vector<asp::CsmModel*> const& csm_models,
                        vw::Vector2 const& uncertainty, double power,
                        // Outputs
                        std::vector<OrbitGroup> & groups,
                        std::vector<double> & weight_per_residual,
                        ceres::Problem & problem);

// The cost function keeping the along-track coordinate of one position sample at
// its initial value, up to a per-camera offset and a per-group stretch rate. Its
// parameter blocks are the sample position (ECEF), the camera offset, and the rate.
ceres::CostFunction * createOrbitAlongError(OrbitGroup const& group,
                                            vw::Vector3 const& init_ecef,
                                            double uncertainty, double power);

// Add the along-track term to each orbital group: a residual per position sample
// with uncertainty along_uncertainty[0], and a prior on each camera offset with
// uncertainty along_uncertainty[1], both in meters (1 sigma).
void addOrbitAlongConstraint(std::vector<asp::CsmModel*> const& csm_models,
                             vw::Vector2 const& along_uncertainty, double power,
                             // Outputs
                             std::vector<OrbitGroup> & groups,
                             std::vector<double> & weight_per_residual,
                             ceres::Problem & problem);

// The cost function keeping a group's orbit curve near its initial shape. Its one
// parameter block is the curve coefficients.
ceres::CostFunction * createOrbitCurvePrior(std::vector<double> const& init_coeffs,
                                            int degree,
                                            vw::Vector2 const& uncertainty);

// Keep the curve of each group near the curve of the matching initial group, at the
// ends and the middle of the group. The uncertainties are across-track and vertical,
// in meters (1 sigma). The groups must use the frames of the initial groups.
void addOrbitCurvePrior(std::vector<OrbitGroup> const& init_groups,
                        vw::Vector2 const& uncertainty,
                        // Outputs
                        std::vector<OrbitGroup> & groups,
                        std::vector<double> & weight_per_residual,
                        ceres::Problem & problem);

// Keep consecutive cameras of each orbital group in agreement where their pose times
// overlap. At a few times in each overlap, penalize the difference of the
// interpolated positions, and of the orientations, the latter as a ground
// displacement at the mean terrain radius. The uncertainty is in meters (1 sigma).
void addOrbitContinuityConstraint(std::vector<asp::CsmModel*> const& csm_models,
                                  std::vector<OrbitGroup> const& groups,
                                  double uncertainty, double mean_radius,
                                  // Outputs
                                  std::vector<double> & weight_per_residual,
                                  ceres::Problem & problem);

// Print, for consecutive cameras of each orbital group, the position difference
// (along-track, across-track, vertical) and the orientation difference as a ground
// displacement, at the time halfway between the image centers.
void printOrbitContinuity(std::string const& tag,
                          std::vector<OrbitGroup> const& groups,
                          std::vector<asp::CsmModel*> const& csm_models,
                          std::vector<std::string> const& image_files,
                          double mean_radius);

// Print how much the curve of each group moved from the initial one
void printOrbitCurveChange(std::vector<OrbitGroup> const& init_groups,
                           std::vector<OrbitGroup> const& groups);

// Per position sample, the across-track and vertical deviation from the curve.
// With the along-track term, also the along-track shift from the initial value and
// the deviation from the shift modeled by the camera offset and group rate.
struct OrbitSampleDev {
  int cam = -1, sample = -1;
  double along = 0.0, across_dev = 0.0, vert_dev = 0.0;
  double along_shift = 0.0, along_dev = 0.0;
};

// Compute the deviations of the current position samples from the current curve
void orbitDeviations(std::vector<OrbitGroup> const& groups,
                     std::vector<asp::CsmModel*> const& csm_models,
                     // Outputs
                     std::vector<std::vector<OrbitSampleDev>> & devs);

// Print a summary of the deviations, per group
void printOrbitDeviations(std::string const& tag,
                          std::vector<std::vector<OrbitSampleDev>> const& devs);

// Print, per group with the along-track term, the rate, the camera offsets, and the
// along-track shifts and deviations of the samples
void printOrbitAlongTrack(std::vector<OrbitGroup> const& groups,
                          std::vector<std::vector<OrbitSampleDev>> const& devs);

// Write the deviations before and after the solve, per sample and per camera
void saveOrbitDeviations(std::string const& out_prefix,
                         std::vector<std::string> const& image_files,
                         std::vector<OrbitGroup> const& groups,
                         std::vector<std::vector<OrbitSampleDev>> const& init_devs,
                         std::vector<std::vector<OrbitSampleDev>> const& final_devs);

} // end namespace asp

#endif // __ASP_ALGORITHMS_JITTER_SOLVE_ORBIT_H__
