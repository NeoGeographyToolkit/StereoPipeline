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

/// \file CsmUtils.h

// Functions used for handling CSM camera models.

#ifndef __ASP_CAMERA_CSM_UTILS_H__
#define __ASP_CAMERA_CSM_UTILS_H__

#include <vw/Camera/CameraModel.h>
#include <vw/Math/Matrix.h>
#include <vw/Math/Quaternion.h>

#include <string>
#include <iostream>
#include <map>
#include <vector>

class UsgsAstroFrameSensorModel;
class UsgsAstroLsSensorModel;

namespace vw {
    class Datum;
    class GeoReference;
}

namespace asp {

class CsmModel;

// Normalize quaternions in UsgsAstroLsSensorModel.
void normalizeQuaternions(UsgsAstroLsSensorModel * ls_model);

// Normalize quaternions in UsgsAstroFrameSensorModel.
void normalizeQuaternions(UsgsAstroFrameSensorModel * frame_model);

// Get quaternions. This duplicates the UsgsAstroLsSensorModel function as that one is private
void interpQuaternions(UsgsAstroLsSensorModel const* ls_model, double time,
                       double q[4]);

// Get positions. Based on the UsgsAstroLsSensorModel code.
void interpPositions(UsgsAstroLsSensorModel const* ls_model, double time,
                     double pos[3]);

// Get positions from the given samples, with the interpolation of the
// UsgsAstroLsSensorModel code
void interpPositions(std::vector<double> const& positions,
                     double t0Ephem, double dtEphem, int platformFlag,
                     double time, double pos[3]);

// Get velocities. Based on the UsgsAstroLsSensorModel code.
void interpVelocities(UsgsAstroLsSensorModel const* ls_model, double time,
                      double vel[3]);

// Nearest neighbor interpolation into a sequence of vectors of length
// vectorLength, stored one after another in valueArray. The result
// goes in valueVector. Analogous to lagrangeInterp() in CSM.
void nearestNeibInterp(const int &numTimes, const double *valueArray,
                       const double &startTime, const double &delTime,
                       const double &time, const int &vectorLength,
                       double *valueVector);

// Find interpolated/extrapolated positions at all camera pose times.
// See the implementation for more details.
void orbitInterpExtrap(UsgsAstroLsSensorModel const * ls_model,
                       vw::GeoReference const& geo,
                       std::vector<double> & positions_out);

// Populate the CSM model with the given camera positions and orientations.
// TODO(oalexan1): Use this in LinescanDGModel.cc.
void populateCsmLinescan(double first_line_time, double dt_line, 
                         double t0_ephem, double dt_ephem,
                         double t0_quat, double dt_quat, 
                         double focal_length,
                         vw::Vector2                const & optical_center,
                         vw::Vector2i               const & image_size,
                         vw::Datum     const & datum, 
                         std::string                const & sensor_id, 
                         std::vector<vw::Vector3>   const & positions,
                         std::vector<vw::Vector3>   const & velocities,
                         std::vector<vw::Matrix3x3> const & cam2world,
                         // Outputs
                         asp::CsmModel                    & model);
 
  // Apply the given adjustment to the given CSM camera.
  // The camera is passed twice, once as a CSM model, and once as a
  // CamPtr, as the latter may have the CSM model as a member or 
  // as a base class, depending on the implementation.
  // TODO(oalexan1): This needs to be made uniform.
 void applyAdjustmentToCsmCamera(std::string const& image_file,
                                 std::string const& camera_file,
                                 std::string const& adjust_prefix,
                                 vw::CamPtr  const& cam,
                                 asp::CsmModel    * csm_cam); 

// Resample Vector3 data (positions or velocities) to a denser uniform grid
// using Lagrange interpolation. Order = number of interpolation points
// (e.g., 4 for cubic, 8 for degree 7). Factor = output density multiplier:
// output has (n_in - 1) * factor + 1 points.
void resampleVec3Lagrange(std::vector<double> const& in_times,
                          std::vector<vw::Vector3> const& in_vals,
                          int order, int factor,
                          std::vector<double>& out_times,
                          std::vector<vw::Vector3>& out_vals);

// Resample quaternion data to a denser uniform grid using Lagrange
// interpolation on the quaternion components. Order and factor are as above.
void resampleQuatLagrange(std::vector<double> const& in_times,
                          std::vector<vw::Quaternion<double>> const& in_vals,
                          int order, int factor,
                          std::vector<double>& out_times,
                          std::vector<vw::Quaternion<double>>& out_vals);

// Resample quaternion data to a denser uniform grid using SLERP
// (spherical linear interpolation between adjacent samples).
// Factor = output density multiplier.
void resampleQuatSlerp(std::vector<double> const& in_times,
                       std::vector<vw::Quaternion<double>> const& in_vals,
                       int factor,
                       std::vector<double>& out_times,
                       std::vector<vw::Quaternion<double>>& out_vals);

// Resample a model using Lagrange interpolation.
void resampleModel(int num_lines_per_position, int num_lines_per_orientation,
                   UsgsAstroLsSensorModel * ls_model); 

// Crop a linescan model to lines [start_line, start_line + num_lines). Keep the
// position and orientation samples needed to interpolate the poses from
// margin_lines before the first line to margin_lines after the last line.
// Remove the rest. No resampling.
void cropLinescan(int start_line, int num_lines, int margin_lines,
                  UsgsAstroLsSensorModel * ls_model);

// Replace the intrinsics of a linescan camera with those of a reference camera of
// the same sensor, and rotate all its orientations by the one camera-frame rotation
// that best keeps the ray of each pixel. Positions and times are kept. Return the
// largest change in a ray, in pixels.
double transplantLinescanIntrinsics(UsgsAstroLsSensorModel const& ref,
                                    UsgsAstroLsSensorModel & ls);

// Get the time at a given line. 
double get_time_at_line(double line, UsgsAstroLsSensorModel const* ls_model);

// Get the line number at a given time. This assumes a linear relationship
// between them (rather than piecewise linear).
double get_line_at_time(double time, UsgsAstroLsSensorModel const* ls_model);

// Get camera center at a given time
vw::Vector3 get_camera_center_at_time(double time, UsgsAstroLsSensorModel const* ls_model);

// Get camera velocity at a given time
vw::Vector3 get_camera_velocity_at_time(double time, UsgsAstroLsSensorModel const* ls_model);

// Adjust the linescan model to correct for velocity aberration and/or
// atmospheric refraction.
void orbitalCorrections(asp::CsmModel * csm_model, 
                        bool correct_velocity_aberration,
                        bool correct_atmospheric_refraction,
                        double local_earth_radius, 
                        double mean_ground_elevation);

} // end namespace asp

#endif//__ASP_CAMERA_CSM_UTILS_H__
