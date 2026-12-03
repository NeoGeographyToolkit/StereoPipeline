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

/// \file BaBaseOptions.h
///
/// Base options shared by bundle_adjust and jitter_solve.

#ifndef __ASP_CORE_BA_BASE_OPTIONS_H__
#define __ASP_CORE_BA_BASE_OPTIONS_H__

#include <asp/Core/OptimizerOptions.h>
#include <vw/Cartography/BathyData.h>
#include <vw/Math/Vector.h>
#include <vw/Math/BBox.h>
#include <vw/Camera/CameraModel.h>
#include <vw/Cartography/Datum.h>

#include <string>
#include <vector>
#include <set>
#include <map>

namespace asp {

// This must be const or else there's a crash
const std::string UNSPECIFIED_DATUM = "unspecified_datum";

// A triangulated point with this sigma will be declared fixed. This should be
// positive and somewhat reasonable, as it will show up in the cost function,
// though, in theory, it should not matter as it shows up as a term like
// (x-x0)^2/sigma^2, with x starting as x0 and kept fixed.
const double FIXED_GCP_SIGMA = 1e-10;

/// These are the different camera modes that bundle_adjust supports.
enum BACameraType {BaCameraType_Pinhole    = 0,
                   BaCameraType_OpticalBar = 1,
                   BaCameraType_CSM        = 2,
                   BaCameraType_Other      = 3};

// Options shared by bundle_adjust and jitter_solve
struct BaBaseOptions: public asp::OptimizerOptions {
  std::string stereo_session, input_prefix, match_files_prefix,
    clean_match_files_prefix, reference_terrain, mapproj_dem, weight_image,
    isis_cnet, nvm_no_shift, output_cnet_type,
    image_list, camera_list, mapprojected_data_list, orbital_group_list;
  int overlap_limit, min_matches, max_pairwise_matches,
    ip_edge_buffer_percent, max_num_reference_points;
  std::set<std::pair<std::string, std::string>> overlap_list;
  std::string overlap_list_file, auto_overlap_params, datum_str, proj_str,
    csv_format_str, csv_srs, csv_proj4_str, disparity_list, stereo_prefix_list;
  bool have_overlap_list, propagate_errors, match_first_to_last, single_threaded_cameras,
    update_isis_cubes_with_csm_state, save_adjusted_rpc, fix_gcp_xyz, use_llh_error,
    use_neu_error, save_cnet_as_gcp;
  double forced_triangulation_distance, max_triangulation_angle,
    max_init_reproj_error, reference_terrain_weight,
    reference_terrain_uncertainty, reference_terrain_robust_threshold,
    camera_weight, rotation_weight,
    camera_position_weight, camera_position_robust_threshold,
    camera_position_uncertainty_power,
    max_disp_error, max_gcp_reproj_err, max_gcp_to_tri_points_ratio;
  vw::Vector<double, 4> remove_outliers_params;
  BACameraType camera_type;
  std::vector<std::string> image_files, camera_files, gcp_files;
  std::vector<vw::CamPtr> camera_models;
  std::map<std::pair<int, int>, std::string> match_files;
  vw::Datum datum;
  vw::BBox2 proj_win; // Limit input triangulated points to this projwin
  double horizontal_stddev;
  vw::Vector<double> horizontal_stddev_vec; // may come from cameras or user
  vw::BathyData bathy_data;

  BaBaseOptions(): asp::OptimizerOptions(),
   forced_triangulation_distance(-1),
   camera_position_weight(0.0),
   camera_position_robust_threshold(0.0), camera_weight(-1.0),
   rotation_weight(0.0),
   min_matches(0),
   overlap_limit(0), have_overlap_list(false), propagate_errors(false),
   match_first_to_last(false), single_threaded_cameras(false),
   update_isis_cubes_with_csm_state(false),
   fix_gcp_xyz(false), use_llh_error(false), use_neu_error(false),
   save_cnet_as_gcp(false),
   max_gcp_reproj_err(-1.0), max_gcp_to_tri_points_ratio(-1.0),
   camera_type(BaCameraType_Other), max_num_reference_points(-1),
   datum(vw::Datum(asp::UNSPECIFIED_DATUM,
                   "User Specified Spheroid",
                   "Reference Meridian", 1, 1, 0)) {}
};

} // namespace asp

#endif // __ASP_CORE_BA_BASE_OPTIONS_H__
