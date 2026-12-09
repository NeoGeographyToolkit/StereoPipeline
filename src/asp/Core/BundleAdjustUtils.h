// __BEGIN_LICENSE__
//  Copyright (c) 2009-2013, United States Government as represented by the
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

/// \file BundleAdjustUtils.h
///

#ifndef __BUNDLE_ADJUST_UTILS_H__
#define __BUNDLE_ADJUST_UTILS_H__

#include <vw/Math/Vector.h>
#include <vw/Math/Quaternion.h>
#include <vw/Math/BBox.h>
#include <vw/Camera/CameraModel.h>
#include <vw/BundleAdjustment/CameraRelation.h>

#include <atomic>
#include <exception>
#include <map>
#include <set>
#include <string>
#include <vector>

#include <boost/smart_ptr/shared_ptr.hpp>

// Forward declarations
namespace vw {

    class Datum;
    class GeoReference;

    class dPoly;
  
  template<typename PixelT>
  class ImageViewRef;

  template<typename PixelT>
  class PixelMask;
}

namespace asp {

class BaState;

const int NUM_XYZ_PARAMS  = 3;
const int NUM_QUAT_PARAMS = 4;
const int PIXEL_SIZE      = 2;

typedef vw::CameraRelationNetwork<vw::JFeature> CRN;
  
// Compute the camera footprint polygon shape and its bounding box. Used a
// cached result if available. Cache the current result if computed.
void camera_footprint(std::string const& dem_file,
                      std::string const& image_file,
                      vw::CamPtr  const& camera_model,
                      std::string const& out_prefix,
                      // Outputs
                      vw::dPoly & footprint,
                      vw::BBox2 & footprint_bbox);

// Determine which camera images overlap by finding the lon-lat
// bounding boxes of their footprints given the specified DEM, expand
// them by a given percentage, and see if those intersect. A higher
// percentage should be used when there is more uncertainty in input
// camera poses. Specify as: 'dem.tif 15'.
void buildOverlapList(std::string const& out_prefix,
                      std::string const& dem_file,
                      double pct_for_overlap,
                      int overlap_limit,
                      bool match_first_to_last,
                      std::vector<std::string> const& image_files,
                      std::vector<vw::CamPtr> const& camera_models,
                      std::set<std::pair<std::string, std::string>> & overlap_list);

/// Ensure that no images, camera files, or adjustment names are duplicate.
/// That will cause the output files to overwrite each other!
void check_for_duplicates(std::vector<std::string> const& image_files,
                          std::vector<std::string> const& camera_files,
                          std::string const& out_prefix);

// Run the body of an OpenMP loop iteration. An exception that leaves an OpenMP
// loop terminates the program, so record the first one, skip the remaining
// iterations, and rethrow it with rethrowIfError() after the loop.
class OmpExceptionCatcher {
public:
  OmpExceptionCatcher(): m_has_error(false) {}

  template <class Func>
  void run(Func const& func) {
    if (m_has_error)
      return;
    try {
      func();
    } catch (...) {
      #pragma omp critical(OmpExceptionCatcher)
      {
        if (!m_error)
          m_error = std::current_exception();
      }
      m_has_error = true;
    }
  }

  void rethrowIfError() {
    if (m_error)
      std::rethrow_exception(m_error);
  }

private:
  std::exception_ptr m_error;
  std::atomic<bool> m_has_error;
};

// Intersect rays with a DEM, average the intersections, and project the average
// vertically onto the DEM. Return the zero vector if no ray hits the DEM.
vw::Vector3 demXyzFromRays(std::vector<vw::Vector3> const& cam_ctrs,
                           std::vector<vw::Vector3> const& cam_dirs,
                           vw::Vector3 const& xyz_guess, double height_guess,
                           vw::ImageViewRef<vw::PixelMask<float>> const& dem_image,
                           vw::ImageViewRef<vw::PixelMask<double>> const& interp_dem,
                           vw::GeoReference const& dem_georef);

// Shoot rays from all matching interest points. Intersect those with a DEM. Find
// their average. Project it vertically onto the DEM. Invalid or uncomputable
// xyz are set to the zero vector.
// num_threads > 1 parallelizes the per-point loop. Use it only when the camera
// models are thread-safe (e.g. pinhole, CSM), never for ISIS. DEM reads go
// through the VW block cache, whose global lock serializes them, so the speedup
// is limited. Default 1 keeps the serial behavior.
void updateTriPtsFromDem(vw::ControlNetwork const& cnet,
                         std::set<int> const& outliers,
                         std::vector<vw::CamPtr> const& camera_models,
                         vw::GeoReference const& dem_georef,
                         vw::ImageViewRef<vw::PixelMask<double>> const& masked_dem,
                         // Output
                         std::vector<vw::Vector3> & dem_xyz_vec,
                         int num_threads = 1);

// Update triangulated points using one or more DEMs. These come from
// --heights-from-dem and --heights-from-dem-list. num_threads is forwarded to
// updateTriPtsFromDem; pass it only when the cameras are thread-safe (pinhole,
// CSM), never for ISIS. Default 1 keeps the serial behavior.
void updateTriPtsFromDemList(vw::ControlNetwork const& cnet,
                             std::set<int> const& outliers,
                             std::vector<vw::CamPtr> const& camera_models,
                             std::string const& heights_from_dem,
                             std::string const& heights_from_dem_list,
                             vw::Datum const* datum,
                             // Outputs
                             std::vector<vw::Vector3> & dem_xyz_vec,
                             vw::GeoReference & dem_georef,
                             int num_threads = 1);

// Given an xyz point in ECEF coordinates, update its height above datum by
// interpolating into a DEM. The input must already be prepared for
// interpolation. The user must check the return status.
bool updatePointHeightFromDem(vw::GeoReference const& dem_georef,
                              vw::ImageViewRef<vw::PixelMask<double>> const& interp_dem,
                              // Output
                              vw::Vector3 & xyz);

// Flag outliers by reprojection error with input cameras. This assumes that
// the input cameras are pretty accurate.
void flag_initial_outliers(vw::ControlNetwork const& cnet,
                            asp::CRN const& crn,
                            std::vector<vw::CamPtr> const& camera_models,
                            double max_init_reproj_error,
                            // Output
                            std::set<int> & outliers);

// Manufacture a CSM state file from an adjust file
std::string csmStateFile(std::string const& adjustFile);

// Manufacture an RPC state file from an adjust file
std::string rpcAdjustedFile(std::string const& adjustFile);

// Put the triangulated points in a vector. Update the cnet from the DEM,
// if we have one. Set the sigma for DEM-constrained points.
void formTriVec(std::vector<vw::Vector3> const& dem_xyz_vec,
                bool have_dem,
                double heights_from_dem_uncertainty,
                // Outputs
                vw::ControlNetwork & cnet,
                std::vector<double>    & orig_tri_points_vec,
                std::vector<double>    & tri_points_vec);

// Average all y pixel residuals per row then fill in from neighbors 
void residualsPerRow(vw::ControlNetwork const& cnet,
                     asp::CRN const& crn,
                     std::set<int> const& outliers,
                     std::vector<std::string> const& image_files,
                     std::vector<vw::CamPtr> const& camera_models,
                     // Output
                     std::vector<std::vector<double>> & residuals);


// Save the control network in GCP format using optimized positions from
// ba_state, filtering outliers. Includes GCP. For bundle_adjust.
void saveCnetAsGcp(vw::ControlNetwork const& cnet,
                   asp::BaState const& ba_state,
                   vw::Datum const& datum,
                   std::vector<std::string> const& image_files,
                   std::string const& sigma_frame,
                   std::string const& filename);

// Save the control network in GCP format using optimized positions from
// tri_points_vec, filtering outliers. Includes GCP. For jitter_solve.
void saveCnetAsGcp(vw::ControlNetwork const& cnet,
                   std::vector<double> const& tri_points_vec,
                   std::set<int> const& outliers,
                   vw::Datum const& datum,
                   std::vector<std::string> const& image_files,
                   std::string const& sigma_frame,
                   std::string const& filename);

} // end namespace asp

#endif // __BUNDLE_ADJUST_UTILS_H__
