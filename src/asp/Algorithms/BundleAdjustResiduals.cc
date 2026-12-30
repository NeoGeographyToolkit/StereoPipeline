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

/// \file BundleAdjustResiduals.cc
///

// Logic for computing residuals for bundle adjustment. 

#include <asp/Algorithms/BundleAdjustResiduals.h>

#include <vw/BundleAdjustment/ControlNetwork.h>
#include <vw/BundleAdjustment/ControlNetworkLoader.h>
#include <vw/Camera/OpticalBarModel.h>
#include <vw/Cartography/BathyData.h>
#include <vw/Core/Exception.h>
#include <vw/Core/Log.h>
#include <vw/Math/Functors.h>
#include <vw/Math/Statistics.h>

#include <Eigen/Dense>

#include <cmath>
#include <fstream>
#include <iomanip>
#include <limits>
#include <sstream>
#include <string>

using namespace vw;

namespace  asp {

// Compute the bundle_adjust residuals. Multiply the pixel residuals
// by their sigmas, to get back the pixel reprojection errors.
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
                       std::vector<double> & residuals) {

  double cost = 0.0;
  ceres::Problem::EvaluateOptions eval_options;
  bool apply_loss_function = false; // must compute the actual residuals
  eval_options.apply_loss_function = apply_loss_function;
  if (opt.single_threaded_cameras)
    eval_options.num_threads = 1; // ISIS must be single threaded!
  else
    eval_options.num_threads = opt.num_threads;

  problem.Evaluate(eval_options, &cost, &residuals, 0, 0);
  const size_t num_residuals = residuals.size();
  
  // Verify our book-keeping is correct
  size_t num_expected_residuals
    = (num_gcp_or_dem_residuals + num_tri_residuals) * ba_state.params_per_point();

  size_t total_num_cam_params = ba_state.num_cameras()*ba_state.params_per_camera();

  for (size_t i = 0; i < ba_state.num_cameras(); i++)
    num_expected_residuals += cam_residual_counts[i]*PIXEL_SIZE;
  if (opt.camera_weight > 0)
    num_expected_residuals += total_num_cam_params;
  if (opt.rotation_weight > 0)
    num_expected_residuals += total_num_cam_params;
  num_expected_residuals += num_uncertainty_residuals * asp::NUM_XYZ_PARAMS;
  num_expected_residuals += reference_vec.size() * PIXEL_SIZE;
  num_expected_residuals += num_cam_position_residuals * ba_state.params_per_camera();
  
  if (num_expected_residuals != num_residuals)
    vw_throw(LogicErr() << "Expected " << num_expected_residuals
                        << " residuals but instead got " << num_residuals);
    
  // Undo the division by pixel_sigma when computing the residuals, to get
  // the pixel reprojection errors.
  size_t residual_index = 0;
  for (size_t icam = 0; icam < ba_state.num_cameras(); icam++) {
    for (auto fiter = crn[icam].begin(); fiter != crn[icam].end(); fiter++) {

      // The index of the 3D point
      int ipt = (**fiter).m_point_id;

      if (ba_state.get_point_outlier(ipt))
        continue; // skip outliers
      if (ba_state.get_obs_outlier(icam, ipt))
        continue; // skip outlier observations (must match the problem construction)

      // Look up the sigma for this point
      auto sigma_it = pixel_sigmas[icam].find(ipt);
      // Must have a sigma for each residual added
      if (sigma_it == pixel_sigmas[icam].end())
        vw_throw(LogicErr() << "Could not find sigma for point " 
                 << ipt << " in camera " << icam);
      vw::Vector2 sigma = sigma_it->second;
      residuals[residual_index+0] *= sigma[0];
      residuals[residual_index+1] *= sigma[1];
      residual_index += PIXEL_SIZE;
    }
  }
    
}

/// Compute residual map by averaging all the reprojection error at a given point
void compute_mean_residuals_at_xyz(asp::CRN const& crn,
                                  std::vector<double> const& residuals,
                                  asp::BaState const& ba_state,
                                  // outputs
                                  std::vector<double> & mean_residuals,
                                  std::vector<int>  & num_point_observations) {

  mean_residuals.resize(ba_state.num_points());
  num_point_observations.resize(ba_state.num_points());
  
  // Observation residuals are stored at the beginning of the residual vector in the 
  // same order they were originally added to Ceres.
  
  size_t residual_index = 0;
  // Double loop through cameras and crn entries will give us the correct order
  for (size_t icam = 0; icam < ba_state.num_cameras(); icam++) {
    for (auto fiter = crn[icam].begin(); fiter != crn[icam].end(); fiter++) {

      // The index of the 3D point
      int ipt = (**fiter).m_point_id;

      if (ba_state.get_point_outlier(ipt))
        continue; // skip outliers
      if (ba_state.get_obs_outlier(icam, ipt))
        continue; // skip outlier observations (must match the problem construction)

      // Get the residual norm for this observation
      double errorX         = residuals[residual_index];
      double errorY         = residuals[residual_index+1];
      double residual_error = norm_2(vw::Vector2(errorX, errorY));
      residual_index += PIXEL_SIZE;

      // Update information for this point
      num_point_observations[ipt] += 1;
      mean_residuals        [ipt] += residual_error;
    }
  } // End double loop through all the observations

  // Do the averaging
  for (size_t i = 0; i < ba_state.num_points(); i++) {
    if (ba_state.get_point_outlier(i)) {
      // Skip outliers. But initialize to something.
      mean_residuals        [i] = std::numeric_limits<double>::quiet_NaN();
      num_point_observations[i] = std::numeric_limits<int>::quiet_NaN();
      continue;
    }
    mean_residuals[i] /= static_cast<double>(num_point_observations[i]);
  }
  
} // End function compute_mean_residuals_at_xyz
  
// Classify each control-network point as land or water for bathymetry. A point
// is water if, for at least one pair of its observations (using the same pairing
// window as triangulation), both pixels fall in the water region of their
// per-image bathy masks. This mirrors the do_bathy decision made in
// vw::triangulate_control_point(), so the tag reflects whether the point's
// rays were bent by refraction. The classification keys off the fixed pixel
// observations and the masks, not the triangulated ground point, so it does not
// change as the cameras are optimized (the initial and final pointmap.csv get
// the same land/water tags). If bathymetry is not active, all points stay land
// (unclassified) and the caller adds no land/water tag.
static void classifyWaterPoints(vw::ControlNetwork const& cnet,
                                vw::BathyData const& bathy_data,
                                std::vector<char> & is_water) {

  is_water.assign(cnet.size(), 0);

  // Bathymetry must be active, same condition as in triangulate_control_point().
  if (bathy_data.refraction_index <= 1.0 || bathy_data.bathy_masks.empty())
    return;

  for (size_t ipt = 0; ipt < cnet.size(); ipt++) {
    vw::ControlPoint const& cp = cnet[ipt];
    bool water = false;
    for (size_t j = 0; j < cp.size() && !water; j++) {
      for (size_t k = j + 1; k < std::min(j + 11, cp.size()); k++) {
        size_t j_cam_id = cp[j].image_id();
        size_t k_cam_id = cp[k].image_id();
        if (j_cam_id >= bathy_data.bathy_masks.size() ||
            k_cam_id >= bathy_data.bathy_masks.size())
          continue;
        if (vw::areMasked(bathy_data.bathy_masks[j_cam_id],
                          bathy_data.bathy_masks[k_cam_id],
                          cp[j].position(), cp[k].position())) {
          water = true;
          break;
        }
      }
    }
    is_water[ipt] = water ? 1 : 0;
  }
}

// Write out a .csv file recording the residual error at each location on the ground
// TODO(oalexan1): Integrate with write_per_xyz_residuals().
void write_residual_map(std::string const& output_prefix,
                        // Mean residual of each point
                        std::vector<double> const& mean_residuals,
                        // Num non-outlier pixels per point
                        std::vector<int> const& num_point_observations, 
                        asp::BaState const& ba_state,
                        vw::ControlNetwork const& cnet,
                        asp::BaBaseOptions const& opt) {

  std::string output_path = output_prefix + ".csv";

  if (opt.datum.name() == asp::UNSPECIFIED_DATUM) {
    vw_out(WarningMessage) 
      << "No datum specified, cannot write file: " << output_path << ". "
      << "Specify: '--datum <planet name>'.\n";
    return;
  }
  if (mean_residuals.size() != ba_state.num_points())
    vw_throw(LogicErr() << "Point count mismatch in write_residual_map().\n");

  if (cnet.size() != ba_state.num_points()) 
    vw_throw(LogicErr()
              << "The number of stored points "
              << "does not agree with number of points in cnet.\n");
  
  // Open the output file and write the header
  vw_out() << "Writing: " << output_path << std::endl;
  std::ofstream file;
  file.open(output_path.c_str());
  file.precision(17);
  file << "# lon, lat, height_above_datum, mean_residual, num_observations\n";

  // stereo_gui counts on being able to parse the datum from this file, so
  // do not modify the line below.
  file << "# " << opt.datum << std::endl;

  // When bathymetry is active, classify each point as land or water, so the
  // land/water tag can be written below. GCP keep their own tag and are not
  // classified. Both the land and water tags take precedence over the from-DEM tag.
  std::vector<char> is_water;
  classifyWaterPoints(cnet, opt.bathy_data, is_water);
  bool bathy_active = (opt.bathy_data.refraction_index > 1.0 &&
                       !opt.bathy_data.bathy_masks.empty());

  // Now write all the points to the file
  for (size_t i = 0; i < ba_state.num_points(); i++) {

    if (ba_state.get_point_outlier(i))
      continue; // skip outliers

      // The final GCC coordinate of this point
      const double * point = ba_state.get_point_ptr(i);
      Vector3 xyz(point[0], point[1], point[2]);

      Vector3 llh = opt.datum.cartesian_to_geodetic(xyz);

      // When bathymetry is active, every non-GCP point is flagged land or water.
      // Both take precedence over the from-DEM flag, but not over GCP. When bathy
      // is not active, the from-DEM flag is used as before.
      std::string comment = "";
      if (cnet[i].type() == ControlPoint::GroundControlPoint)
        comment = " # GCP";
      else if (is_water[i])
        comment = " # water";
      else if (bathy_active)
        comment = " # land";
      else if (cnet[i].type() == ControlPoint::PointFromDem)
        comment = " # from DEM";

      file << llh[0] <<", "<< llh[1] <<", "<< llh[2] <<", "<< mean_residuals[i] <<", "
           << num_point_observations[i] << comment << std::endl;
  }
  file.close();

} // End function write_residual_map

// This is used in jitter_solve. There can be more tri points than in cnet,
// because we add anchor points. Those do not get processed here.
// TODO(oalexan1): Integrate with write_residual_map().
void write_per_xyz_pixel_residuals(vw::ControlNetwork const& cnet,
                                   std::string            const& residual_prefix,
                                   vw::Datum const& datum,
                                   std::set<int>          const& outliers,
                                   std::vector<double>    const& tri_points_vec,
                                   std::vector<double>    const& mean_pixel_residual_norm,
                                   std::vector<int>       const& pixel_residual_count) {
    
  std::string map_prefix = residual_prefix + "_pointmap";
  std::string output_path = map_prefix + ".csv";

  int num_tri_points = cnet.size();
  
  // Open the output file and write the header. TODO(oalexan1): See
  // if it is possible to integrate this with the analogous
  // bundle_adjust function.
  vw_out() << "Writing: " << output_path << std::endl;

  std::ofstream file;
  file.open(output_path.c_str());
  file.precision(17);
  file << "# lon, lat, height_above_datum, mean_residual, num_observations\n";
  file << "# " << datum << std::endl;

  // Write all the points to the file
  for (int ipt = 0; ipt < num_tri_points; ipt++) {

    if (outliers.find(ipt) != outliers.end() || pixel_residual_count[ipt] <= 0)
      continue; // Skip outliers
    
    // The final GCC coordinate of this point
    const double * tri_point = &tri_points_vec[0] + ipt * NUM_XYZ_PARAMS;
    Vector3 xyz(tri_point[0], tri_point[1], tri_point[2]);
    Vector3 llh = datum.cartesian_to_geodetic(xyz);
    
    std::string comment = "";
    if (cnet[ipt].type() == vw::ControlPoint::GroundControlPoint)
      comment = " # GCP";
    else if (cnet[ipt].type() == vw::ControlPoint::PointFromDem)
      comment = " # from DEM";
      
    file << llh[0] << ", " << llh[1] <<", " << llh[2] << ", "
         << mean_pixel_residual_norm[ipt] << ", "
         << pixel_residual_count[ipt] << comment << std::endl;
  }
  file.close();
}

// This is used in jitter_solve
void write_anchor_residuals(std::string              const& residual_prefix,
                            vw::Datum   const& datum,
                            std::vector<vw::Vector3> const& anchor_xyz,
                            std::vector<double>      const& anchor_residual_norm) {
  
  std::string map_prefix = residual_prefix + "_anchor_points";
  std::string output_path = map_prefix + ".csv";
  vw_out() << "Writing: " << output_path << std::endl;
  std::ofstream file;
  file.open(output_path.c_str());
  file.precision(17);
  file << "# lon, lat, height_above_datum, anchor_residual_pixel_norm\n";
  file << "# " << datum << std::endl;

  for (size_t anchor_it = 0; anchor_it < anchor_xyz.size(); anchor_it++) {
    Vector3 llh = datum.cartesian_to_geodetic(anchor_xyz[anchor_it]);
    file << llh[0] <<", "<< llh[1] << ", " << llh[2] << ", "
         << anchor_residual_norm[anchor_it] << std::endl;
  }
  
  file.close();
}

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
                         ceres::Problem &problem) {

  std::vector<double> residuals;
  asp::compute_residuals(opt, crn, ba_state,
                    cam_residual_counts, pixel_sigmas,
                    num_gcp_or_dem_residuals, 
                    num_uncertainty_residuals,
                    num_tri_residuals, num_cam_position_residuals,
                    reference_vec, problem,
                    // Output
                    residuals);
    
  const size_t num_residuals = residuals.size();

  const std::string residual_path               = residual_prefix + "_stats.txt";
  const std::string residual_raw_pixels_path    = residual_prefix + "_raw_pixels.txt";
  const std::string residual_reference_xyz_path = residual_prefix + "_reference_terrain.txt";

  // Write a report on residual errors
  std::ofstream residual_file, residual_file_raw_pixels, residual_file_reference_xyz;
  vw_out() << "Writing: " << residual_path << std::endl;
  vw_out() << "Writing: " << residual_raw_pixels_path << std::endl;
  
  residual_file.open(residual_path.c_str());
  residual_file.precision(17);
  residual_file_raw_pixels.open(residual_raw_pixels_path.c_str());
  residual_file_raw_pixels.precision(17);

  if (reference_vec.size() > 0) {
    vw_out() << "Writing: " << residual_reference_xyz_path << std::endl;
    residual_file_reference_xyz.open(residual_reference_xyz_path.c_str());
    residual_file_reference_xyz.precision(17);
  }
  
  size_t index = 0;
  // For each camera, average together all the point observation residuals
  residual_file << "# Pixel reprojection error per camera\n";
  residual_file << "# Image, mean, median, count\n";
  for (size_t c = 0; c < ba_state.num_cameras(); c++) {
    size_t num_this_cam_residuals = cam_residual_counts[c];
    
    // Write header for the raw file
    std::string name = opt.image_files[c];
    residual_file_raw_pixels << name << ", " << num_this_cam_residuals << std::endl;

    // All residuals are for inliers, as we do not even add a residual
    // for an outlier
    
    double mean_residual = 0; // Take average of all pixel coord errors
    std::vector<double> residual_norms;
    for (size_t i = 0; i < num_this_cam_residuals; i++) {
      double ex = residuals[index]; index++;
      double ey = residuals[index]; index++;
      double residual_norm = std::sqrt(ex * ex + ey * ey);
      mean_residual += residual_norm;
      residual_norms.push_back(residual_norm);
      residual_file_raw_pixels << ex << ", " << ey << std::endl;
    }
    // Write line for the summary file
    mean_residual /= static_cast<double>(num_this_cam_residuals);
    double median_residual = std::numeric_limits<double>::quiet_NaN();
    if (residual_norms.size() > 0) {
      std::sort(residual_norms.begin(), residual_norms.end());
      median_residual = residual_norms[residual_norms.size()/2];
    }
    
    residual_file << name                   << ", "
                  << mean_residual          << ", "
                  << median_residual        << ", "
                  << num_this_cam_residuals << std::endl;
  }
  
  residual_file_raw_pixels.close();
  residual_file.close();
  
  // Go through the GCP residuals
  if (num_gcp_or_dem_residuals > 0) {
    for (size_t i = 0; i < num_gcp_or_dem_residuals; i++) {
      double mean_residual = 0; // Take average of XYZ error for each point
      for (size_t j = 0; j < ba_state.params_per_point(); j++) {
        mean_residual += fabs(residuals[index]);
        index++;
      }
      mean_residual /= static_cast<double>(ba_state.params_per_point());
    }
  }
  
  // List the camera weight residuals
  int num_passes = int(opt.camera_weight > 0) +
    int(opt.rotation_weight > 0);
  for (int pass = 0; pass < num_passes; pass++) {
    const size_t part_size = ba_state.params_per_camera()/2;
    for (size_t c = 0; c < ba_state.num_cameras(); c++) {
      // Separately compute the mean position and rotation error
      double mean_residual_pos = 0, mean_residual_rot = 0;
      for (size_t j = 0; j < part_size; j++) {
        mean_residual_pos += fabs(residuals[index]);
        index++;
      }
      for (size_t j = 0; j < part_size; j++) {
        mean_residual_rot += fabs(residuals[index]);
        index++;
      }
      mean_residual_pos /= static_cast<double>(part_size);
      mean_residual_rot /= static_cast<double>(part_size);
    }
  }

  // Keep track of number of camera uncertainty residuals but don't save those
  index += num_uncertainty_residuals * asp::NUM_XYZ_PARAMS;

  // List residuals for matching input terrain (lidar)
  if (reference_vec.size() > 0) {
    residual_file << "reference terrain residual errors:\n";
    residual_file_reference_xyz << "# lon, lat, height_above_datum, pixel_error_norm\n";
    for (size_t i = 0; i < reference_vec.size(); i++) {

      Vector3 llh = opt.datum.cartesian_to_geodetic(reference_vec[i]);
      double err = norm_2(Vector2(residuals[index], residuals[index + 1]));

      // Divide back the residual by the multiplier weight
      if (opt.reference_terrain_weight > 0) 
        err /= opt.reference_terrain_weight;
      
      index += PIXEL_SIZE;
      residual_file_reference_xyz << llh[0] << ", " << llh[1] << ", " << llh[2] << ", "
                                  << err << "\n";
      residual_file << i << ", " << err << "\n";
      
    }
    residual_file_reference_xyz.close();
  }

  // Keep track of number of triangulation constraint residuals but don't save those
  index += asp::PARAMS_PER_POINT * num_tri_residuals;
  index +=  ba_state.params_per_camera() * num_cam_position_residuals;
  
  if (index != num_residuals)
    vw_throw(LogicErr() << "Have " << num_residuals << " residuals, but iterated through "
             << index);

  // Generate the location based file
  std::string map_prefix = residual_prefix + "_pointmap";
  std::vector<double> mean_residuals;
  std::vector<int> num_point_observations;
  compute_mean_residuals_at_xyz(crn, residuals, ba_state,
                                mean_residuals, num_point_observations);

  write_residual_map(map_prefix, mean_residuals, num_point_observations,
                     ba_state, cnet, opt);

} // End function write_residual_logs

// Find the offsets between initial and final triangulated points
// TODO(oalexan1): Copy the data from param storage, then
// use the 2nd function called saveTriOffsetsPerCamera instead
// to reduce code duplication.
void saveTriOffsetsPerCamera(std::vector<std::string> const& image_files,
                             asp::BaState const& orig_params,
                             asp::BaState const& ba_state,
                             asp::CRN const& crn,
                             std::string const& tri_offsets_file) {

  // Number of cameras and points
  int num_cams = ba_state.num_cameras();
  int num_points = ba_state.num_points();
  
  // Need to have a vector of vectors, one for each camera
  std::vector<std::vector<double>> tri_offsets(num_cams);
  
  for (int icam = 0; icam < num_cams; icam++) {
    
    for (auto fiter = crn[icam].begin(); fiter != crn[icam].end(); fiter++) {

      // The index of the 3D point
      int ipt = (**fiter).m_point_id;
  
      // Sanity check
      if (ipt < 0 || ipt >= num_points)
        vw_throw(LogicErr() << "Invalid point index " << ipt 
                 << " in saveTriOffsetsPerCamera().\n");
        
      if (ba_state.get_point_outlier(ipt))
        continue; // skip outliers
      
      // Initial ECEF triangulated point
      double const* orig_point = orig_params.get_point_ptr(ipt);
      vw::Vector3 initial_xyz(orig_point[0], orig_point[1], orig_point[2]);
      
      // Optimized ECEF triangulated point
      double const* point = ba_state.get_point_ptr(ipt);
      vw::Vector3 final_xyz(point[0], point[1], point[2]);
     
      // Append the norm of offset
      tri_offsets[icam].push_back(norm_2(final_xyz - initial_xyz));   
    }
  }
  
  asp::writeTriOffsetsPerCamera(num_cams, image_files, tri_offsets, tri_offsets_file);
}

// Analogous version to the above, but keep the original and current triangulated points
// in std<vector>, for use in jitter_solve. Note that tri_points_vec may have
// anchor points later on, but we don't get to them.
void saveTriOffsetsPerCamera(std::vector<std::string> const& image_files,
                             std::set<int>            const& outliers,
                             std::vector<double>      const& orig_tri_points_vec,
                             std::vector<double>      const& tri_points_vec, 
                             asp::CRN                const& crn,
                             std::string const& tri_offsets_file) {

  if (orig_tri_points_vec.size() != tri_points_vec.size())
    vw_throw(ArgumentErr() << "Expecting the same number of original and current 3D "
                           << "points.\n");

  // Number of cameras and points
  int num_cams = image_files.size();
  int num_points = orig_tri_points_vec.size()/3;
  
  // Need to have a vector of vectors, one for each camera
  std::vector<std::vector<double>> tri_offsets(num_cams);

  for (int icam = 0; icam < num_cams; icam++) {
    
    for (auto fiter = crn[icam].begin(); fiter != crn[icam].end(); fiter++) {

      // The index of the 3D point
      int ipt = (**fiter).m_point_id;
  
      // Sanity check
      if (ipt < 0 || ipt >= num_points)
        vw::vw_throw(vw::LogicErr() << "Invalid point index " << ipt 
                 << " in saveTriOffsetsPerCamera().\n");
        
      if (outliers.find(ipt) != outliers.end())
        continue; // Skip outliers
      
      // Initial and optimized ECEF triangulated points
      double const* orig_point = &orig_tri_points_vec[3*ipt];
      double const* point      = &tri_points_vec[3*ipt];

      vw::Vector3 initial_xyz(orig_point[0], orig_point[1], orig_point[2]);      
      vw::Vector3 final_xyz(point[0], point[1], point[2]);
     
      // Append the norm of offset
      tri_offsets[icam].push_back(norm_2(final_xyz - initial_xyz));   
    }
  }
  
  asp::writeTriOffsetsPerCamera(num_cams, image_files, tri_offsets, tri_offsets_file);
}

// Write the offsets between initial and final triangulated points
void writeTriOffsetsPerCamera(int num_cams,
                              std::vector<std::string> const& image_files,
                              std::vector<std::vector<double>> & tri_offsets,
                              std::string const& tri_offsets_file) {
  
  // Write to disk with 8 digits of precision
  vw::vw_out() << "Writing: " << tri_offsets_file << std::endl;
  std::ofstream ofs(tri_offsets_file.c_str());
  ofs.precision(8);
  ofs << "# Per-image offsets between initial and final triangulated points (meters)\n";
  ofs << "# Image mean median count\n";
  
  // Iterate through the cameras
  double nan = std::numeric_limits<double>::quiet_NaN();
  for (int icam = 0; icam < num_cams; icam++) {
    auto & offsets = tri_offsets[icam];
    double mean = nan, median = nan, count = 0;
    if (!offsets.empty()) {
      mean = vw::mean(offsets);
      median = vw::median_in_place<double>(offsets);
      count = offsets.size();
    }
    ofs << image_files[icam] << " " << mean << " " << median << " " << count << "\n";  
  }
  ofs.close();
}

// Compute the horizontal and vertical change in camera positions
void saveCameraOffsets(vw::Datum   const& datum,
                       std::vector<std::string> const& image_files,
                       std::vector<vw::Vector3> const& orig_cam_positions,
                       std::vector<vw::Vector3> const& opt_cam_positions,
                       std::string              const& camera_offset_file) {
  
  // Sanity check for the sizes
  if (orig_cam_positions.size() != opt_cam_positions.size())
    vw_throw(ArgumentErr() 
      << "Expecting the same number of original and optimized camera positions.\n");

  vw::vw_out() << "Writing: " << camera_offset_file << std::endl;
  std::ofstream ofs(camera_offset_file.c_str());
  ofs.precision(8);
  ofs << "# Per-image absolute horizontal and vertical change in camera center (meters)\n";
  
  // Loop through the cameras and find the change in their centers
  for (size_t icam = 0; icam < orig_cam_positions.size(); icam++) {
    vw::Vector3 orig_ctr = orig_cam_positions[icam];
    vw::Vector3 opt_ctr  = opt_cam_positions [icam];
    
    vw::Vector3 llh = datum.cartesian_to_geodetic(orig_ctr);
    vw::Matrix3x3 NedToEcef = datum.lonlat_to_ned_matrix(llh);
    vw::Matrix3x3 EcefToNed = vw::inverse(NedToEcef);
    vw::Vector3 NedDir = EcefToNed * (opt_ctr - orig_ctr);
    
    // Find horizontal and vertical change
    double horiz_change = norm_2(subvector(NedDir, 0, 2));
    double vert_change  = std::abs(NedDir[2]);
    
    ofs << image_files[icam] << " " << horiz_change << " " << vert_change << "\n";
  }
  ofs.close();

  return;
}

// Compute the horizontal and vertical change in camera positions. If more than 
// one camera position, such as for linescan, find the biggest.
void saveCameraOffsets(vw::Datum                const& datum,
                       std::vector<std::string>              const& image_files,
                       std::vector<std::vector<vw::Vector3>> const& orig_cam_positions,
                       std::vector<std::vector<vw::Vector3>> const& opt_cam_positions,
                       std::string                           const& camera_offset_file) {

  vw::vw_out() << "Writing: " << camera_offset_file << "\n";
  std::ofstream ofs(camera_offset_file.c_str());
  ofs.precision(8);
  ofs << "# Per-image absolute horizontal and vertical change in camera center (meters)\n";
  
  // Sanity check that the sizes are the same
  if (orig_cam_positions.size() != opt_cam_positions.size())
    vw::vw_throw(vw::ArgumentErr() 
      << "Expecting the same number of original and optimized camera positions.\n");

  // Loop through the cameras and find the change in their centers
  for (size_t icam = 0; icam < orig_cam_positions.size(); icam++) {

    auto const& orig_ctrs = orig_cam_positions[icam];
    auto const& opt_ctrs  = opt_cam_positions[icam];
    
    if (orig_ctrs.size() != opt_ctrs.size())
      vw::vw_throw(vw::ArgumentErr() 
        << "Expecting the same number of original and optimized camera centers.\n");

    // Iterate over the camera centers
    double horiz_change = 0.0, vert_change = 0.0;
    for (size_t i = 0; i < orig_ctrs.size(); i++) {
      vw::Vector3 orig_ctr = orig_ctrs[i];
      vw::Vector3 opt_ctr  = opt_ctrs[i];
      
      // Convert to geodetic
      vw::Vector3 llh = datum.cartesian_to_geodetic(orig_ctr);
      vw::Matrix3x3 NedToEcef = datum.lonlat_to_ned_matrix(llh);
      vw::Matrix3x3 EcefToNed = vw::inverse(NedToEcef);
      vw::Vector3 NedDir = EcefToNed * (opt_ctr - orig_ctr);
    
      // Find horizontal and vertical change
      horiz_change = std::max(horiz_change, norm_2(subvector(NedDir, 0, 2)));
      vert_change  = std::max(vert_change,  std::abs(NedDir[2]));
    }

    ofs << image_files[icam] << " " << horiz_change << " " << vert_change << "\n";
  }

  ofs.close();

  return;
}

// Pixel reprojection error of a ground point into a camera: the norm of
// (observed pixel - projected pixel). Returns false if the projection fails, so
// the caller can skip that observation.
static bool gcpReprojError(vw::CamPtr const& cam,
                           vw::Vector2 const& observation,
                           vw::Vector3 const& xyz,
                           double & err) {
  try {
    vw::Vector2 proj = cam->point_to_pixel(xyz);
    err = norm_2(observation - proj);
  } catch (...) {
    return false;
  }
  return true;
}

// Median of a vector, using the same middle-element convention as the other
// residual stats in this file. Returns NaN for an empty vector.
static double vectorMedian(std::vector<double> v) {
  if (v.empty())
    return std::numeric_limits<double>::quiet_NaN();
  std::sort(v.begin(), v.end());
  return v[v.size()/2];
}

// Write a report with, for each ground control point, the offset of its
// optimized position from its input (surveyed) position, split into a
// ground-plane component and a signed height component (meters), and the pixel
// reprojection error of that point against both the optimized (moved) control
// and the input control as written. The reprojection against the input control
// is the honest fit of the cameras to the control, as the solver is free to
// move the GCP (unless --fix-gcp-xyz). Reprojection is written only when the
// optimized cameras are passed in; otherwise those columns are NaN.
void saveGcpReport(std::string            const& out_prefix,
                   vw::ControlNetwork const& cnet,
                   std::vector<double>    const& tri_points_vec,
                   std::set<int>          const& outliers,
                   vw::Datum const& datum,
                   std::vector<vw::CamPtr> const& opt_cams,
                   asp::CRN const& crn) {

  int num_points = cnet.size();

  // Do not write anything if there are no ground control points
  int num_gcp = 0;
  for (int ipt = 0; ipt < num_points; ipt++) {
    if (cnet[ipt].type() == vw::ControlPoint::GroundControlPoint)
      num_gcp++;
  }
  if (num_gcp == 0)
    return;

  // Accumulate the per-point reprojection error, as a mean over the cameras
  // that observe each point, against the optimized and the input position.
  // Also collect every GCP observation for the global medians in the header.
  bool have_reproj = !opt_cams.empty();
  std::vector<double> sum_reproj_opt(num_points, 0.0), sum_reproj_input(num_points, 0.0);
  std::vector<int>    reproj_count(num_points, 0);
  std::vector<double> all_reproj_opt, all_reproj_input;
  if (have_reproj) {
    for (size_t icam = 0; icam < opt_cams.size(); icam++) {
      for (auto fiter = crn[icam].begin(); fiter != crn[icam].end(); fiter++) {
        int ipt = (**fiter).m_point_id;
        if (cnet[ipt].type() != vw::ControlPoint::GroundControlPoint)
          continue;
        if (outliers.find(ipt) != outliers.end())
          continue;
        Vector2 observation = (**fiter).m_location;
        Vector3 input_xyz = cnet[ipt].position();
        const double * tri_point = &tri_points_vec[0] + ipt * NUM_XYZ_PARAMS;
        Vector3 opt_xyz(tri_point[0], tri_point[1], tri_point[2]);
        double e_opt = 0.0, e_input = 0.0;
        bool ok_opt   = gcpReprojError(opt_cams[icam], observation, opt_xyz,   e_opt);
        bool ok_input = gcpReprojError(opt_cams[icam], observation, input_xyz, e_input);
        if (!ok_opt || !ok_input)
          continue; // projection failed, skip this observation
        sum_reproj_opt[ipt]   += e_opt;
        sum_reproj_input[ipt] += e_input;
        reproj_count[ipt]     += 1;
        all_reproj_opt.push_back(e_opt);
        all_reproj_input.push_back(e_input);
      }
    }
  }

  std::string output_path = out_prefix + "-gcp-report.csv";
  vw_out() << "Writing: " << output_path << std::endl;

  std::ofstream ofs(output_path.c_str());
  ofs.precision(8);
  ofs << "# GCP offset from input (as-written) to optimized position (meters) "
      << "and GCP reprojection error (pixels)\n";
  ofs << "# height_offset_signed_m is positive when the point moved up. "
      << "reproj_opt_px is the reprojection against the optimized (moved) "
      << "control; reproj_input_px against the input control as written, which "
      << "is the honest fit of the cameras to the control.\n";
  if (have_reproj) {
    double med_opt = vectorMedian(all_reproj_opt);
    double med_input = vectorMedian(all_reproj_input);
    ofs << "# median GCP reprojection (px): vs optimized control " << med_opt
        << ", vs input control " << med_input << " (" << all_reproj_opt.size()
        << " observations)\n";
    vw_out() << "GCP reprojection error median (px): vs optimized control "
             << med_opt << ", vs input control as written " << med_input
             << " (" << all_reproj_opt.size() << " GCP observations)\n";
  }
  ofs << "# lon, lat, ground_offset_m, height_offset_m, height_offset_signed_m, "
      << "reproj_opt_px, reproj_input_px\n";
  ofs << "# " << datum << std::endl;

  for (int ipt = 0; ipt < num_points; ipt++) {

    if (cnet[ipt].type() != vw::ControlPoint::GroundControlPoint)
      continue; // only ground control points

    if (outliers.find(ipt) != outliers.end())
      continue; // skip outliers

    // Input (surveyed) and optimized positions, in ECEF
    Vector3 input_xyz = cnet[ipt].position();
    const double * tri_point = &tri_points_vec[0] + ipt * NUM_XYZ_PARAMS;
    Vector3 opt_xyz(tri_point[0], tri_point[1], tri_point[2]);

    // Decompose the offset into a ground-plane and a height component, in the
    // local tangent frame, as is done for the camera offsets. NedDir[2] is the
    // down component, so the signed height (up positive) is its negative.
    Vector3 llh = datum.cartesian_to_geodetic(opt_xyz);
    Matrix3x3 NedToEcef = datum.lonlat_to_ned_matrix(llh);
    Matrix3x3 EcefToNed = vw::inverse(NedToEcef);
    Vector3 NedDir = EcefToNed * (opt_xyz - input_xyz);
    double ground_offset = norm_2(subvector(NedDir, 0, 2));
    double height_offset_signed = -NedDir[2];
    double height_offset = std::abs(height_offset_signed);

    double rp_opt = std::numeric_limits<double>::quiet_NaN();
    double rp_input = std::numeric_limits<double>::quiet_NaN();
    if (have_reproj && reproj_count[ipt] > 0) {
      rp_opt   = sum_reproj_opt[ipt]   / reproj_count[ipt];
      rp_input = sum_reproj_input[ipt] / reproj_count[ipt];
    }

    ofs << llh[0] << ", " << llh[1] << ", "
        << ground_offset << ", " << height_offset << ", "
        << height_offset_signed << ", "
        << rp_opt << ", " << rp_input << std::endl;
  }

  ofs.close();
}

// This is used in jitter_solve
void compute_residuals(asp::BaBaseOptions const& opt,
                       ceres::Problem & problem,
                       // Output
                       std::vector<double> & residuals) {

  double cost = 0.0;
  ceres::Problem::EvaluateOptions eval_options;
  eval_options.apply_loss_function = false;
  if (opt.single_threaded_cameras)
    eval_options.num_threads = 1; // ISIS must be single threaded!
  else
    eval_options.num_threads = opt.num_threads;
  
  problem.Evaluate(eval_options, &cost, &residuals, 0, 0);
}

// Residuals for option --reference-terrain
void writeRefTerrainResiduals(std::string                   const& residual_prefix,
                              vw::Datum        const& datum,
                              std::vector<double>           const&  residuals,
                              std::vector<double>           const& weight_per_residual,
                              std::vector<vw::Vector3>      const& reference_vec,
                              std::vector<std::vector<int>> const& ref_indices) {

  // Sanity checks
  if (residuals.size() != weight_per_residual.size()) 
    vw_throw(ArgumentErr() << "There must be as many residuals as weights for them.\n");
  if (ref_indices.size() != reference_vec.size())
    vw_throw(ArgumentErr() << "Expecting as many indices as reference points.\n");
    
  std::string map_prefix = residual_prefix + "_ref_terrain";
  std::string output_path = map_prefix + ".csv";

  // Open the output file and write the header. TODO(oalexan1): See
  // if it is possible to integrate this with the analogous
  // bundle_adjust function.
  vw_out() << "Writing: " << output_path << std::endl;

  std::ofstream file;
  file.open(output_path.c_str());
  file.precision(17);
  file << "# lon, lat, height_above_datum, mean_residual, num_observations\n";
  file << "# " << datum << std::endl;

  int num_ref_points = reference_vec.size();
  
  // Write all the points to the file
  for (int ipt = 0; ipt < num_ref_points; ipt++) {

    // Skip if no indices
    if (ref_indices[ipt].empty())
      continue;
    
    double res = 0.0, count = 0.0;      
    
    // Iterate over the indices
    for (int i = 0; i < (int)ref_indices[ipt].size(); i++) {
      int ires = ref_indices[ipt][i];
      
      // ires + 1 must be less than residuals.size()
      if (ires + 1 >= (int)residuals.size())
        vw_throw(ArgumentErr() << "Invalid residual index.\n");
      
      // There are two residuals per point, as this is a pixel residual. Each
      // residual must be divided by its weight which was added when the
      // residual was created.   
      double norm = norm_2(Vector2(residuals[ires + 0] / weight_per_residual[ires + 0],
                                   residuals[ires + 1] / weight_per_residual[ires + 1]));
      res += norm;
      count += 1.0;
    }
    
    // Skip if no residuals
    if (count == 0.0)
      continue;
      
    // Average the residuals
    res /= count;
    
    // Save lon, lat, height, mean residual, count
    Vector3 llh = datum.cartesian_to_geodetic(reference_vec[ipt]);
    file << llh[0] << ", " << llh[1] <<", " << llh[2] << ", "
         << res << ", " << count << "\n";

  }
  file.close();

  return;
} // End function writeRefTerrainResiduals()

// Save the pixel reprojection error and anchor point residuals for the jitter solver.
// Here we count on the fact that they are at the beginning of the residuals vector,
// and we go through them in the same order as they were added.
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
                         std::vector<double>                        & mean_pixel_residuals) {

  // Compute the residuals at the current solution
  std::vector<double> residuals;
  compute_residuals(opt, problem, residuals);
  if (residuals.size() != weight_per_residual.size()) 
    vw_throw(ArgumentErr() << "There must be as many residuals as weights for them.\n");

  //  Find the mean of all residuals corresponding to the same xyz point
  int num_tri_points = cnet.size();
  std::vector<double> mean_pixel_residual_norm(num_tri_points, 0.0);
  std::vector<int>    pixel_residual_count(num_tri_points, 0);
  std::vector<double> xyz_residual_norm; // This is unfinished logic
  
  int ires = 0;
  int num_cams = crn.size();
  std::vector<std::vector<double>> residuals_per_cam(num_cams);

  // Anchor-point residuals, collected in the same pass.
  std::vector<Vector3> anchor_xyz;
  std::vector<double> anchor_residual_norm;

  // Walk the reprojection residuals in the exact order addReprojCamErrs added
  // them (recorded in residual_meta). This avoids re-deriving the add-time
  // traversal, which could desync if a residual was skipped at add time.
  for (size_t i = 0; i < residual_meta.size(); i++) {

    asp::JitterResidualMeta const& m = residual_meta[i];

    // Norm of pixel residual
    double norm = norm_2(Vector2(residuals[ires + 0] / weight_per_residual[ires + 0],
                                 residuals[ires + 1] / weight_per_residual[ires + 1]));

    if (!m.is_anchor) {
      mean_pixel_residual_norm[m.xyz_index] += norm;
      pixel_residual_count[m.xyz_index]++;
      residuals_per_cam[m.icam].push_back(norm);
    } else {
      // norm is already the raw pixel error (as for tie points); no extra divide
      double const* tri_point = &tri_points_vec[3 * m.xyz_index];
      anchor_xyz.push_back(Vector3(tri_point[0], tri_point[1], tri_point[2]));
      anchor_residual_norm.push_back(norm);
    }

    ires += PIXEL_SIZE; // Update for the next iteration
  }

  // Average all pixel residuals for a given xyz
  for (int ipt = 0; ipt < num_tri_points; ipt++) {
    if (outliers.find(ipt) != outliers.end() || pixel_residual_count[ipt] <= 0)
      continue; // Skip outliers
    mean_pixel_residual_norm[ipt] /= pixel_residual_count[ipt];
  }
  
  // Find the mean and median residual for each camera. This a very important
  // metric.
  std::string residual_path = residual_prefix + "_stats.txt";
  vw::vw_out() << "Writing: " << residual_path << std::endl;
  std::ofstream residual_file(residual_path.c_str());
  residual_file.precision(17);
  residual_file << "# Pixel reprojection error per camera\n";
  residual_file << "# Image, mean, median, count\n";
  for (int icam = 0; icam < num_cams; icam++) {
    std::string name = opt.image_files[icam];
    double nan = std::numeric_limits<double>::quiet_NaN();
    double mean = nan, median = nan, count = nan;
    if (!residuals_per_cam[icam].empty()) {
      mean   = vw::mean(residuals_per_cam[icam]);
      median = vw::median_in_place(residuals_per_cam[icam]);
      count  = residuals_per_cam[icam].size();
    }
    residual_file << name   << ", " << mean   << ", " << median << ", " << count  << "\n";
  }
  residual_file.close();

  // Save the residuals per xyz point
  write_per_xyz_pixel_residuals(cnet, residual_prefix, datum, outliers,  
                                tri_points_vec, mean_pixel_residual_norm,  
                                pixel_residual_count);

  write_anchor_residuals(residual_prefix, datum, anchor_xyz, anchor_residual_norm);
  
  // Ensure we did not process more residuals than what we have.
  // Likely there are more residuals than what we handled now.
  if (ires > (int)residuals.size())
    vw_throw(ArgumentErr() << "More residuals found than expected.\n");

  if (opt.reference_terrain != "")
    writeRefTerrainResiduals(residual_prefix, datum,
                             residuals, weight_per_residual,
                             reference_vec, ref_indices);

  // Return the mean pixel residual per tri point
  mean_pixel_residuals = mean_pixel_residual_norm;
}

// Save, for each optical bar camera, the speed (norm of the velocity, in meters per
// scan), the angle from the velocity to the block track (the main direction of the
// camera centers), the motion compensation factor, and the rotation from the initial
// to the final pose, as a rotation vector in camera coordinates, in degrees.
void saveOpticalBarMotionReport(std::vector<std::string> const& image_files,
                                std::vector<vw::CamPtr>  const& cams,
                                std::string              const& report_file) {

  if (image_files.size() != cams.size())
    vw::vw_throw(vw::ArgumentErr() << "Expecting as many cameras as images.\n");

  int num_cams = cams.size();
  std::vector<vw::OpticalBarModel const*> ob_cams(num_cams, NULL);
  for (int icam = 0; icam < num_cams; icam++) {
    ob_cams[icam] = dynamic_cast<vw::OpticalBarModel const*>(cams[icam].get());
    if (ob_cams[icam] == NULL)
      vw::vw_throw(vw::ArgumentErr() << "Expecting an optical bar camera.\n");
  }

  // The block track is the main direction of the camera centers, pointing along
  // the mean velocity. It needs at least two cameras.
  double nan = std::numeric_limits<double>::quiet_NaN();
  vw::Vector3 track(nan, nan, nan);
  if (num_cams >= 2) {
    vw::Vector3 mean_ctr, sum_vel;
    for (int icam = 0; icam < num_cams; icam++) {
      mean_ctr += ob_cams[icam]->camera_center();
      sum_vel  += ob_cams[icam]->get_velocity();
    }
    mean_ctr /= double(num_cams);
    Eigen::Matrix3d cov = Eigen::Matrix3d::Zero();
    for (int icam = 0; icam < num_cams; icam++) {
      vw::Vector3 d = ob_cams[icam]->camera_center() - mean_ctr;
      Eigen::Vector3d e(d[0], d[1], d[2]);
      cov += e * e.transpose();
    }
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> es(cov);
    Eigen::Vector3d main_dir = es.eigenvectors().col(2); // largest eigenvalue
    track = vw::Vector3(main_dir(0), main_dir(1), main_dir(2));
    if (vw::dot_prod(track, sum_vel) < 0)
      track = -track;
  }

  vw::vw_out() << "Writing: " << report_file << "\n";
  std::ofstream ofs(report_file.c_str());
  ofs << "# image_file, speed (meters per scan), angle from velocity to block "
      << "track (degrees), motion compensation factor, rotation from initial to "
      << "final pose about camera x, y, z (degrees)\n";
  ofs << "# The block track is the main direction of the camera centers.\n";
  for (int icam = 0; icam < num_cams; icam++) {
    vw::OpticalBarModel const* cam = ob_cams[icam];
    vw::Vector3 vel = cam->get_velocity();
    double speed = vw::norm_2(vel);
    double angle = nan;
    if (speed > 0 && num_cams >= 2) {
      double c = vw::dot_prod(vel / speed, track);
      c = std::max(-1.0, std::min(1.0, c));
      angle = acos(c) * 180.0 / M_PI;
    }

    // The pose takes camera coordinates to the world. The rotation from the
    // initial to the final pose, in camera coordinates, is inv(initial) * final.
    vw::Quat q_init = cam->camera_pose();
    vw::Quat q_final = vw::axis_angle_to_quaternion(cam->get_final_pose());
    vw::Vector3 rot = (vw::inverse(q_init) * q_final).axis_angle();
    rot *= 180.0 / M_PI;

    ofs << image_files[icam] << ", " << std::setprecision(10) << speed << ", "
        << std::setprecision(6) << angle << ", " << cam->get_motion_compensation()
        << ", " << rot[0] << ", " << rot[1] << ", " << rot[2] << "\n";
  }
  ofs.close();
}

// Record under the given name the residual blocks added after the last term,
// up to the given end. Nothing is recorded if no blocks were added.
void recordCostTerm(std::string const& name, int end,
                    std::vector<asp::CostTerm> & terms) {

  int begin = 0;
  if (!terms.empty())
    begin = terms.back().end;
  if (end > begin)
    terms.push_back(asp::CostTerm(name, begin, end));
}

// Print the cost of each constraint type and its percent of the total cost.
// The robust loss is applied, so this is the effective weight of each type.
// Return the cost per term.
std::vector<double> reportCostPerTerm(ceres::Problem & problem,
                                      std::vector<asp::CostTerm> const& terms,
                                      std::string const& when, int num_threads) {

  // The blocks are returned in the order they were added
  std::vector<ceres::ResidualBlockId> blocks;
  problem.GetResidualBlocks(&blocks);

  std::vector<double> costs(terms.size(), 0.0);
  double total = 0.0;
  for (size_t it = 0; it < terms.size(); it++) {
    if (terms[it].begin < 0 || terms[it].end > int(blocks.size()))
      vw::vw_throw(vw::ArgumentErr() << "Cost term out of range: "
                   << terms[it].name << ".\n");
    ceres::Problem::EvaluateOptions eval_options;
    eval_options.apply_loss_function = true;
    eval_options.num_threads = num_threads;
    eval_options.residual_blocks.assign(blocks.begin() + terms[it].begin,
                                        blocks.begin() + terms[it].end);
    problem.Evaluate(eval_options, &costs[it], NULL, NULL, NULL);
    total += costs[it];
  }

  std::ostringstream os;
  os << "Cost per constraint type, " << when << ":\n";
  os << "  type, number of residual blocks, cost, percent of total\n";
  for (size_t it = 0; it < terms.size(); it++) {
    double percent = 0.0;
    if (total > 0.0)
      percent = 100.0 * costs[it] / total;
    os << "  " << terms[it].name << ", " << terms[it].end - terms[it].begin << ", "
       << std::setprecision(6) << costs[it] << ", "
       << std::fixed << std::setprecision(2) << percent << std::defaultfloat << "\n";
  }
  os << "  total cost: " << std::setprecision(6) << total << "\n";
  vw::vw_out() << os.str();

  return costs;
}

} // end namespace asp
 
