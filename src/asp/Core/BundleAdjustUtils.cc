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

/// \file BundleAdjustUtils.cc
///

#include <asp/Core/BaseCameraUtils.h>
#include <asp/Core/BundleAdjustUtils.h>
#include <asp/Core/GCP.h>
#include <asp/Core/ImageUtils.h>
#include <asp/Core/FileUtils.h>
#include <asp/Core/BaState.h>

#include <vw/Core/Log.h>
#include <vw/Camera/CameraModel.h>
#include <vw/BundleAdjustment/ControlNetwork.h>
#include <vw/Stereo/StereoModel.h>
#include <vw/Cartography/GeoReference.h>
#include <vw/Cartography/DatumUtils.h>
#include <vw/FileIO/DiskImageView.h>
#include <vw/Cartography/CameraBBox.h>
#include <vw/BundleAdjustment/CameraRelation.h>
#include <vw/InterestPoint/MatcherIO.h>
#include <vw/Core/Stopwatch.h>
#include <vw/Image/Interpolation.h>

#include <atomic>
#include <exception>
#include <omp.h>
#include <vw/Image/ImageChannels.h>
#include <vw/Image/PixelTypeInfo.h>
#include <vw/Cartography/shapeFile.h>

#include <string>

using namespace vw;

namespace fs = boost::filesystem;

namespace asp {

// See the .h file for documentation
void camera_footprint(std::string const& dem_file,
                      std::string const& image_file,
                      vw::CamPtr  const& camera_model,
                      std::string const& out_prefix,
                      // Outputs
                      vw::dPoly & footprint,
                      vw::BBox2 & footprint_bbox) {

  vw_out() << "Computing ground footprint bounding box of: " + image_file << std::endl;

  // Initialize outputs
  footprint = vw::dPoly();
  footprint_bbox = vw::BBox2();

  std::string stem = fs::path(image_file).stem().string();
  std::string box_path = out_prefix + '-' + stem + "-bbox.txt";
  if (fs::exists(box_path)) {
    double min_x, min_y, max_x, max_y;
    std::ifstream ifs(box_path);
    if (ifs >> min_x >> min_y >> max_x >> max_y) {
      footprint_bbox.min() = vw::Vector2(min_x, min_y);
      footprint_bbox.max() = vw::Vector2(max_x, max_y);
      vw_out() << "Read cached ground footprint bbox from: " << box_path << ":\n"
               << footprint_bbox << "\n";
      return;
    }
  }

  // Read the DEM and supporting data
  vw::GeoReference dem_georef;
  DiskImageView<float> dem_disk_image(dem_file);
  ImageViewRef<PixelMask<float>> dem;
  boost::shared_ptr<DiskImageResource> dem_rsrc(DiskImageResourcePtr(dem_file));
  if (dem_rsrc->has_nodata_read())
    dem = create_mask(dem_disk_image, dem_rsrc->nodata_read());
  else
    dem = pixel_cast<PixelMask<float>>(dem_disk_image); // all pixels are valid

  bool has_georef = vw::read_georeference(dem_georef, dem_file);
  if (!has_georef)
    vw_throw(ArgumentErr() << "There is no georeference information in: "
              << dem_file << ".\n");

  try {
    DiskImageView<float> img(image_file);
    bool quick = false;     // Do a thorough job
    float mean_gsd = 0.0;
    int num_samples = 100; // should be enough
    std::vector<Vector3> coords;
    footprint_bbox
      = vw::camera_bbox(dem, dem_georef, dem_georef,
                        camera_model, img.cols(), img.rows(),
                        mean_gsd, quick, &coords, num_samples);

   // Convert the coordinates from ECEF to points in the DEM projection 
   for (size_t i = 0;  i < coords.size(); i++) {
     coords[i] = dem_georef.datum().cartesian_to_geodetic(coords[i]);
     coords[i] = dem_georef.geodetic_to_point(coords[i]);
   }

   // Compute the convex hull of the projected coordinates, for easier
   // intersection operations later
   vw::convexHull(coords, footprint);

  } catch (std::exception const& e) {
    // Skip cameras whose ground footprint cannot be computed. Such an image
    // will not overlap any other image when the overlap list is built.
    vw_out(WarningMessage) << "Could not compute the ground footprint of image: "
      << image_file << " onto DEM: " << dem_file << ". Skipping. Caught error: "
      << e.what() << "\n";
    footprint = vw::dPoly();
    footprint_bbox = vw::BBox2();
    return;
  }

  vw_out() << "Writing: " << box_path << "\n";
  std::ofstream ofs(box_path.c_str());
  ofs.precision(17);
  ofs << footprint_bbox.min().x() << " " <<  footprint_bbox.min().y() << " "
      << footprint_bbox.max().x() << " " <<  footprint_bbox.max().y() << "\n";
  ofs.close();
}

// See the .h file for the documentation.
void buildOverlapList(std::string const& out_prefix,
                      std::string const& dem_file,
                      double pct_for_overlap,
                      int overlap_limit,
                      bool match_first_to_last,
                      std::vector<std::string> const& image_files,
                      std::vector<vw::CamPtr>  const& camera_models,
                      std::set<std::pair<std::string, std::string>> &
                      overlap_list) {

  // Wipe the output
  overlap_list.clear();

  // Sanity check
  if (image_files.size() != camera_models.size())
    vw_throw(ArgumentErr() << "Expecting as many images as cameras.\n");

  int num_images = image_files.size();
  std::vector<vw::BBox2> boxes(num_images);
  std::vector<vw::dPoly> footprints(num_images);
  for (int it = 0; it < num_images; it++) {
    // By this stage the camera bboxes are already computed and cached,
    // they just need to be loaded.
    asp::camera_footprint(dem_file, image_files[it], camera_models[it], out_prefix,
                          footprints[it], boxes[it]);

    // Skip an image whose footprint could not be computed
    if (boxes[it].empty())
      continue;

    // Expand the box by the given factor
    expand_box_by_pct(boxes[it], pct_for_overlap);
  }

  // See which boxes overlap. While this is an O(N^2) computation, likely N is
  // at most a thousand or two, which should be manageable. A 2D tree of box
  // corners could be used, and two boxes would then overlap if corners from one
  // box are contained in a second box. That would be a O(N * log(N)) lookup. If
  // match_first_to_last is true, need to look past num_images, so wrap around
  // and look at earlier images.
  // TODO(oalexan1): Use a tree structure.
  for (int it1 = 0; it1 < num_images; it1++) {
    int num_added = 0;

    int end2 = num_images;
    if (match_first_to_last)
      end2 = num_images + overlap_limit;

    for (int it2 = it1 + 1; it2 < end2; it2++) {

      // Wrap around if needed
      int local_it2 = it2 % num_images;

      BBox2 box = boxes[it1]; // deep copy
      box.crop(boxes[local_it2]);
      if (!box.empty() && num_added < overlap_limit) {
        auto pair1 = std::make_pair(image_files[it1], image_files[local_it2]);
        auto pair2 = std::make_pair(image_files[local_it2], image_files[it1]);

        if (overlap_list.find(pair1) != overlap_list.end() ||
            overlap_list.find(pair2) != overlap_list.end())
          continue; // already added

        // Can't have matches to itself
        if (it1 == local_it2)
          continue;

        // Add the pair with first index less than the second
        std::pair<std::string, std::string> pair;
        if (it1 < local_it2)
          pair = std::make_pair(image_files[it1], image_files[local_it2]);
        else
          pair = std::make_pair(image_files[local_it2], image_files[it1]);
        overlap_list.insert(pair);

        num_added++;
      }

      // Stop when added enough
      if (num_added >= overlap_limit)
        break;
    }
  }

  return;
}

/// Ensure that the basename (without extension) of all images, camera files, or
/// adjustment names are different. Later these will be used for match files,
/// and we want match files corresponding to different images to be different.
void check_for_duplicates(std::vector<std::string> const& image_files,
                               std::vector<std::string> const& camera_files,
                               std::string const& out_prefix) {

  if (image_files.size() != camera_files.size())
    vw_throw(vw::ArgumentErr() << "Expecting as many images as cameras.\n");

  std::set<std::string> img_set, cam_set, adj_set;
  for (size_t i = 0; i < camera_files.size(); i++) {
    std::string img = vw::strip_path("", image_files[i]);
    std::string cam = vw::strip_path("", camera_files[i]);
    std::string ba_name = asp::bundle_adjust_file_name(out_prefix,
                                                       image_files[i], camera_files[i]);
    std::string adj_base = vw::strip_path(out_prefix, ba_name);

    if (img_set.find(img) != img_set.end())
      vw_throw(vw::ArgumentErr() << "Found duplicate image: " << img << "\n");

    if (cam != "" && cam_set.find(cam) != cam_set.end())
      vw_throw(vw::ArgumentErr() << "Found duplicate camera: " << cam << "\n");

    if (adj_set.find(adj_base) != adj_set.end())
      vw_throw(vw::ArgumentErr() << "Found duplicate adjustment name: " << adj_base << "\n");

    img_set.insert(img);
    if (cam != "")
      cam_set.insert(cam); // camera file can be empty
    adj_set.insert(adj_base);

  }
}

// Given an xyz point in ECEF coordinates, update its height above datum by
// interpolating into a DEM. The input must already be prepared for
// interpolation. The user must check the return status.
bool updatePointHeightFromDem(vw::GeoReference const& dem_georef,
                              vw::ImageViewRef<PixelMask<double>> const& interp_dem,
                              // Output
                              vw::Vector3 & xyz) {

  // Points at planet center are outliers
  if (xyz == Vector3(0, 0, 0))
    return false;

  Vector3 llh = dem_georef.datum().cartesian_to_geodetic(xyz);
  Vector2 ll  = subvector(llh, 0, 2);
  Vector2 pix = dem_georef.lonlat_to_pixel(ll);
  if (!interp_dem.pixel_in_bounds(pix)) {
    xyz = Vector3(0, 0, 0);
    return false;
  }

  PixelMask<double> height = interp_dem(pix[0], pix[1]);
  if (!is_valid(height)) {
    xyz = Vector3(0, 0, 0);
    return false;
  }

  llh[2] = height.child();

  // NaN check
  if (llh[2] != llh[2]) {
    xyz = Vector3(0, 0, 0);
    return false;
  }

  // Overwrite the input
  xyz = dem_georef.datum().geodetic_to_cartesian(llh);

  return true;
}

// Shoot rays from all matching interest points. Intersect those with a DEM. Find
// their average. Project it vertically onto the DEM. Invalid or uncomputable
// xyz are set to the zero vector. When the DEM fits in memory it is held there
// so the reads are lock-free, which lets the per-point loop run with num_threads
// threads. There is a function with the same name and logic for rig_calibrator.
void updateTriPtsFromDem(vw::ControlNetwork const& cnet,
                         std::set<int> const& outliers,
                         std::vector<vw::CamPtr> const& camera_models,
                         vw::GeoReference const& dem_georef,
                         vw::ImageViewRef<vw::PixelMask<double>> const& masked_dem,
                         // Output
                         std::vector<vw::Vector3> & dem_xyz_vec,
                         int num_threads) {

  // Put this note as this part can take a long time
  vw::vw_out() << "Updating triangulated points with DEM height.\n";

  int num_tri_points = cnet.size();
  dem_xyz_vec.assign(num_tri_points, vw::Vector3(0, 0, 0));

  // Each point is independent, so the result does not depend on num_threads.
  // Callers must ensure the cameras are thread-safe when num_threads > 1.
  int nthreads = std::max(1, num_threads);

  // Read the DEM lazily through the VW block cache. Each ray intersects the DEM
  // near the camera footprint, so only a small set of tiles is touched.
  vw::ImageViewRef<vw::PixelMask<float>> dem_image
    = vw::pixel_cast<vw::PixelMask<float>>(masked_dem);

  // The height guess scans the whole DEM. Compute it once and pass it to every
  // intersection below, rather than re-estimating it per point (for speed).
  double height_guess = vw::demHeightGuess(dem_image);

  // Project vertically onto the DEM. This needs interpolation into the DEM.
  vw::PixelMask<double> invalid_val;
  vw::ImageViewRef<vw::PixelMask<double>> interp_dem
   = vw::interpolate(masked_dem, vw::BilinearInterpolation(),
                     vw::ValueEdgeExtension<vw::PixelMask<double>>(invalid_val));

  // Progress and elapsed time. In parallel, report from thread 0 only, as the
  // callback is not thread-safe.
  vw::TerminalProgressCallback tpc("asp", "\t--> ");
  std::atomic<int> progress_count(0);
  int report_interval = std::max(num_tri_points / 100, 1);
  tpc.report_progress(0);
  vw::Stopwatch sw;
  sw.start();

  // A GeoReference must not be shared among threads. Its projections go through
  // one GDAL coordinate transformation per direction, which is not thread-safe.
  // When the ray search in one thread evaluates a point outside the projection
  // domain and fails, a valid projection that runs at the same time in another
  // thread can fail too. Give each thread its own copy, which has its own
  // transformations. Make the copies here, before the loop, so that the copying
  // itself is serial.
  std::vector<vw::GeoReference> thread_georef(nthreads, dem_georef);

  // An exception that leaves an OpenMP loop terminates the program. Record the
  // first one, skip the remaining points, and rethrow it after the loop.
  std::exception_ptr first_error;
  std::atomic<bool> has_error(false);

  #pragma omp parallel for num_threads(nthreads) schedule(dynamic, 100)
  for (int ipt = 0; ipt < num_tri_points; ipt++) {

    int count = progress_count.fetch_add(1);
    if (omp_get_thread_num() == 0 && count % report_interval == 0)
      tpc.report_progress(double(count) / std::max(num_tri_points, 1));

    if (has_error)
      continue;

    try {

      vw::GeoReference const& georef = thread_georef[omp_get_thread_num()];

      if (cnet[ipt].type() == vw::ControlPoint::GroundControlPoint)
        continue; // GCP do not get modified

      if (outliers.find(ipt) != outliers.end())
        continue; // Skip outliers

      // The initial triangulated point
      Vector3 xyz_guess = cnet[ipt].position();

      // Points at planet center are outliers. This check is likely redundant,
      // but good to have.
      if (xyz_guess == Vector3(0, 0, 0))
        continue;

      Vector3 accumulated_xyz(0,0,0);
      int num_intersections = 0;

      for (size_t m = 0; m < cnet[ipt].size(); m++) {

        // The observed value for the projection of point with index ipt into
        // the camera with index icam.
        Vector2 observation = cnet[ipt][m].position();

        // Intersect ray with DEM
        bool treat_nodata_as_zero = false;
        bool has_intersection = false;
        double height_error_tol = 0.001; // 1 mm should be enough
        int icam = cnet[ipt][m].image_id();
        Vector3 dem_xyz = vw::camera_pixel_to_dem_xyz
          (camera_models[icam]->camera_center(observation),
           camera_models[icam]->pixel_to_vector(observation),
           dem_image,
           georef, treat_nodata_as_zero, has_intersection,
           height_error_tol, xyz_guess, height_guess);

        if (!has_intersection)
          continue;

        accumulated_xyz += dem_xyz;
        num_intersections++;
      }

      // Average the successful intersections.
      if (num_intersections > 0)
        dem_xyz_vec[ipt] = accumulated_xyz / double(num_intersections);
      else
        dem_xyz_vec[ipt] = Vector3();

      if (dem_xyz_vec[ipt] == Vector3())
        continue; // Skip invalid points

      Vector3 observation = dem_xyz_vec[ipt];
      if (updatePointHeightFromDem(georef, interp_dem, observation))
        dem_xyz_vec[ipt] = observation;

    } catch (...) {
      #pragma omp critical(updateTriPtsFromDemError)
      {
        if (!first_error)
          first_error = std::current_exception();
      }
      has_error = true;
    }

  } // end iterating over points

  tpc.report_finished();

  if (first_error)
    std::rethrow_exception(first_error);

  sw.stop();
  vw::vw_out() << "Elapsed time in updating triangulated points from DEM: "
               << sw.elapsed_seconds() << " seconds.\n";

  return;
}

// Update triangulated points using one or more DEMs. See the declaration in
// the header for the full contract.
void updateTriPtsFromDemList(vw::ControlNetwork const& cnet,
                             std::set<int> const& outliers,
                             std::vector<vw::CamPtr> const& camera_models,
                             std::string const& heights_from_dem,
                             std::string const& heights_from_dem_list,
                             vw::Datum const* datum,
                             // Outputs
                             std::vector<vw::Vector3> & dem_xyz_vec,
                             vw::GeoReference & dem_georef,
                             int num_threads) {

  // Assemble the list of DEM files. At most one of the two options is set,
  // which is enforced at parse time.
  std::vector<std::string> dem_files;
  if (!heights_from_dem_list.empty())
    asp::read_list(heights_from_dem_list, dem_files);
  else if (!heights_from_dem.empty())
    dem_files.push_back(heights_from_dem);

  if (dem_files.empty())
    vw_throw(ArgumentErr() << "No DEM was provided for the height-from-DEM "
             << "constraint.\n");

  int num_tri_points = cnet.size();
  dem_xyz_vec.assign(num_tri_points, Vector3(0, 0, 0));

  // Track points that fall on more than one DEM with disagreeing heights.
  // Overlapping DEMs rarely agree to this tolerance, so any real overlap
  // triggers the warning. The max difference tells the user the scale.
  double conflict_tol = 1e-3; // meters
  long int num_conflicts = 0;
  double max_conflict = 0.0;

  for (size_t idem = 0; idem < dem_files.size(); idem++) {

    if (dem_files.size() > 1)
      vw::vw_out() << "Constraining against DEM " << idem + 1 << " of "
                   << dem_files.size() << ": " << dem_files[idem] << "\n";

    vw::GeoReference georef;
    ImageViewRef<PixelMask<double>> masked_dem;
    asp::create_masked_dem(dem_files[idem], georef, masked_dem);

    if (datum != NULL) {
      bool warn_only = false; // the datum is known well
      vw::checkDatumConsistency(*datum, georef.datum(), warn_only);
    }

    // Keep the first DEM's georef for callers that need a datum or projection
    if (idem == 0)
      dem_georef = georef;

    // Update the tri points from this DEM
    std::vector<Vector3> local_xyz;
    asp::updateTriPtsFromDem(cnet, outliers, camera_models,
                             georef, masked_dem,
                             local_xyz, // output
                             num_threads);

    // Merge into the accumulator. The first DEM to cover a point wins. Note
    // any disagreement where a later DEM also covers the point.
    for (int ipt = 0; ipt < num_tri_points; ipt++) {
      if (local_xyz[ipt] == Vector3(0, 0, 0))
        continue; // this DEM does not cover this point
      if (dem_xyz_vec[ipt] == Vector3(0, 0, 0)) {
        dem_xyz_vec[ipt] = local_xyz[ipt]; // first coverage
      } else {
        double diff = norm_2(dem_xyz_vec[ipt] - local_xyz[ipt]);
        if (diff > conflict_tol) {
          num_conflicts++;
          max_conflict = std::max(max_conflict, diff);
        }
      }
    }
  }

  if (num_conflicts > 0)
    vw::vw_out(vw::WarningMessage)
      << "Warning: Found " << num_conflicts << " triangulated point(s) covered "
      << "by more than one DEM from --heights-from-dem-list, with heights "
      << "differing by up to " << max_conflict << " m. The value from the first "
      << "listed DEM is used. Overlapping DEMs give an ambiguous height "
      << "constraint there.\n";

  return;
}

// Flag outliers by reprojection error with input cameras. This assumes that
// the input cameras are pretty accurate.
void flag_initial_outliers(vw::ControlNetwork const& cnet,
                           asp::CRN const& crn,
                           std::vector<vw::CamPtr> const& camera_models,
                           double max_init_reproj_error,
                           // Output
                           std::set<int> & outliers) {
  // Wipe the output
  outliers.clear();

  int num_cameras = camera_models.size();
  int num_tri_points = cnet.size();

  for (int icam = 0; icam < (int)crn.size(); icam++) {

    for (auto fiter = crn[icam].begin(); fiter != crn[icam].end(); fiter++) {

      // The index of the triangulated point
      int ipt = (**fiter).m_point_id;

      VW_ASSERT(icam < num_cameras, ArgumentErr()
                  << "Out of bounds in the number of cameras.");
      VW_ASSERT(ipt < num_tri_points, ArgumentErr()
                  << "Out of bounds in the number of points.");

      if (outliers.find(ipt) != outliers.end()) {
        // Is an outlier
        continue;
      }

      // The observed value for the projection of point with index ipt into
      // the camera with index icam.
      Vector2 observation = (**fiter).m_location;

      Vector3 const& tri_point = cnet[ipt].position(); // alias

      // Flag outliers produced when building or triangulating the control network
      if (cnet[ipt].ignore()) {
        outliers.insert(ipt);
        continue;
      }

      if (tri_point == Vector3(0, 0, 0)) {
        // Points at planet center are outliers
        outliers.insert(ipt);
        continue;
      }

      vw::Vector2 pix;
      try {
        pix = camera_models[icam]->point_to_pixel(tri_point);
        bool is_good = (norm_2(pix - observation) <= max_init_reproj_error);

        if (cnet[ipt].type() == ControlPoint::GroundControlPoint)
          is_good = true; // GCP are not filtered with max_init_reproj_error

        if (!is_good) { // this checks for NaN too
          outliers.insert(ipt);
          continue;
        }
      } catch (...) {
        outliers.insert(ipt);
        continue;
      }
    }

  } // end iterating over cameras

  return;
}

// Manufacture a CSM state file from an adjust file
std::string csmStateFile(std::string const& adjustFile) {

  std::string csmFile = adjustFile;

  // If the suffix we want to add is already present, remove it first
  std::string suff = ".adjusted_state";
  auto it = csmFile.find(suff);
  if (it != std::string::npos)
    csmFile.replace(it, suff.size(), "");

  csmFile = boost::filesystem::path(csmFile).replace_extension(suff + ".json").string();

  return csmFile;
}

// Manufacture an RPC state file from an adjust file. Use the .xml extension
// for the output file.
std::string rpcAdjustedFile(std::string const& adjustFile) {

  std::string rpcFile = adjustFile;

  // If the suffix we want to add is already present, remove it first
  std::string suff = ".adjusted_rpc";
  auto it = rpcFile.find(suff);
  if (it != std::string::npos)
    rpcFile.replace(it, suff.size(), "");

  rpcFile = boost::filesystem::path(rpcFile).replace_extension(suff + ".xml").string();
  return rpcFile;
}

// Put the triangulated points in a vector. Update the cnet from the DEM,
// if we have one.
void formTriVec(std::vector<vw::Vector3> const& dem_xyz_vec,
                bool have_dem,
                double heights_from_dem_uncertainty,
                // Outputs
                vw::ControlNetwork & cnet,
                std::vector<double>    & orig_tri_points_vec,
                std::vector<double>    & tri_points_vec) {

  int num_tri_points = cnet.size();
  if (num_tri_points == 0)
    vw::vw_throw(ArgumentErr() << "No triangulated ground points were found.\n");

  orig_tri_points_vec.resize(num_tri_points*NUM_XYZ_PARAMS, 0.0);
  tri_points_vec.resize(num_tri_points*NUM_XYZ_PARAMS, 0.0);

  for (int ipt = 0; ipt < num_tri_points; ipt++) {
    // We overwrite the triangulated point when we have an input DEM.
    // It is instructive to examine the pointmap residual file to see
    // what effect that has on residuals.  This point will likely try
    // to move back somewhat to its triangulated position during
    // optimization, depending on the strength of the weight which
    // tries to keep it back in place.
    Vector3 tri_point = cnet[ipt].position();

    // The original triangulated point, before the override or optimization
    for (int q = 0; q < NUM_XYZ_PARAMS; q++)
      orig_tri_points_vec[ipt*NUM_XYZ_PARAMS + q] = tri_point[q];

    bool is_gcp = (cnet[ipt].type() == vw::ControlPoint::GroundControlPoint);

    if (have_dem && dem_xyz_vec.at(ipt) != Vector3(0, 0, 0) && !is_gcp) {
      tri_point = dem_xyz_vec.at(ipt);

      // Update in the cnet too
      cnet[ipt].set_position(Vector3(tri_point[0], tri_point[1], tri_point[2]));

      // Ensure we can track it later
      cnet[ipt].set_type(vw::ControlPoint::PointFromDem);

      // Set the uncertainty to the DEM uncertainty
      double s = heights_from_dem_uncertainty;
      if (s > 0)
        cnet[ipt].set_sigma(Vector3(s, s, s));
    }

    for (int q = 0; q < NUM_XYZ_PARAMS; q++)
      tri_points_vec[ipt*NUM_XYZ_PARAMS + q] = tri_point[q];
  }
  return;
}

// A function to do a moving average. The input vector can have nan where there 
// are no values. Have an option to to do this average only if needed to fill in.
// TODO(oalexan1): If the logic in residualsPerRow() and supporting functionality
// here is not useful, it may need to be wiped.
void movingAverage(std::vector<double> & vec, int window_size, bool fill_only,
                   bool & changed) {

  changed = false;
  int n = vec.size();

  // Window must be odd and positive
  if (window_size <= 0 || window_size % 2 == 0)
    vw::vw_throw(vw::ArgumentErr()
                 << "Expecting a positive odd number for the moving average window size.\n");

  int half_len = window_size / 2;

  // Make a copy of the input
  std::vector<double> vec_copy = vec; // deep copy

  double nan = std::numeric_limits<double>::quiet_NaN();
  for (int i = 0; i < n; i++) {

    if (fill_only && !std::isnan(vec[i]))
      continue; // no need to change this value

    changed = true;

    // Iterate over the window
    double sum = 0.0, count = 0.0;
    for (int win = -half_len; win <= half_len; win++) {
      int ind = i + win;
      if (ind < 0 || ind >= n)
        continue; // out of bounds
      if (std::isnan(vec_copy[ind]))
        continue; // skip nan
      sum += vec_copy[ind];
      count++;
    }
    if (count > 0)
      vec[i] = sum / count;
    else
      vec[i] = nan;
  }

  return;
}

// A function to strip all leading nan from vector. Do it in place.
void stripLeadingNan(std::vector<double> & vec) {

  int n = vec.size();
  int first_good = 0;
  for (int i = 0; i < n; i++) {
    if (!std::isnan(vec[i])) {
      first_good = i;
      break;
    }
  }

  if (first_good > 0) {
    // Shift the vector
    for (int i = first_good; i < n; i++)
      vec[i - first_good] = vec[i];
    // Resize
    vec.resize(n - first_good);
  }

  return;
}

// Strip trailing nan from vector. Do it in place.
void stripTrailingNan(std::vector<double> & vec) {

  int n = vec.size();
  int last_good = n - 1;
  for (int i = n - 1; i >= 0; i--) {
    if (!std::isnan(vec[i])) {
      last_good = i;
      break;
    }
  }

  if (last_good < n - 1) {
    // Resize
    vec.resize(last_good + 1);
  }

  return;
}

// Average all y pixel residuals per row then fill in from neighbors. This is
// useful for producing a jitter residual per image row, from which one may try
// to study its power spectrum and dominant frequencies.
void residualsPerRow(vw::ControlNetwork const& cnet,
                     asp::CRN const& crn,
                     std::set<int> const& outliers,
                     std::vector<std::string> const& image_files,
                     std::vector<vw::CamPtr> const& camera_models,
                     // Output
                     std::vector<std::vector<double>> & residuals) {

  int numImages = image_files.size();

  // Sanity check
  if ((int)camera_models.size() != numImages || (int)crn.size() != numImages)
    vw_throw(ArgumentErr()
            << "Number of imgages, of cameras, and control network sizes do not match.\n");

  // Wipe the output
  residuals.clear();
  residuals.resize(numImages);

  for (int icam = 0; icam < (int)crn.size(); icam++) {

    vw::Vector2 dims = vw::file_image_size(image_files[icam]);
    int numLines = dims[1];
    residuals[icam].resize(numLines, 0.0);

    std::vector<double> count(numLines, 0.0);
    double nan = std::numeric_limits<double>::quiet_NaN();

    for (auto const& feature_ptr: crn[icam]) {

      // The index of the 3D point
      int ipt = feature_ptr->m_point_id;

      if (cnet[ipt].type() == vw::ControlPoint::GroundControlPoint)
        continue; // Skip GCP

      if (outliers.find(ipt) != outliers.end())
        continue; // Skip outliers

      // The observed value for the projection of point with index ipt into
      // the camera with index icam.
      Vector2 observation = feature_ptr->m_location;

      // Ideally this point projects back to the pixel observation, so use the
      // triangulated position as initial guess.
      Vector3 xyz = cnet[ipt].position();

      if (xyz == Vector3(0, 0, 0))
        continue; // Skip outliers

      // Project into the camera
      vw::Vector2 pix = camera_models[icam]->point_to_pixel(xyz);

      // Image row
      int row = round(observation[1]);
      if (row < 0 || row > numLines - 1)
        continue; // out of bounds

      // Accumulate the residual
      residuals[icam][row] += (pix[1] - observation[1]);
      count[row] += 1.0;
    } // end loop over features

    // Average the residuals. Put naN where there is no data
    for (int row = 0; row < numLines; row++) {
      if (count[row] > 0)
        residuals[icam][row] /= count[row];
      else
        residuals[icam][row] = nan;
    }

    // Do a moving average with a length of 11
    bool fill_only = false;
    bool changed = false;
    int window_size = 11;
    movingAverage(residuals[icam], window_size, fill_only, changed);

    // Strip leading and trailing nan. There can be plenty because of
    // lack of features there.
    stripLeadingNan(residuals[icam]);
    stripTrailingNan(residuals[icam]);

    // Now continue doing this only to fill in missing values
    fill_only = true;
    int attempts = 0;
    while (changed) {
      movingAverage(residuals[icam], window_size, fill_only, changed);
      attempts++;
      // Throw an error after 10 attempts
      if (attempts > 10) {
        vw::vw_out() << "No luck after attempts: " << icam << " " << attempts << "\n";
        break;
      }
    }

  } // end loop over cameras

  return;
} // end function residualsPerRow

// Save the control network in GCP format using optimized positions from
// ba_state, filtering outliers. For GCP, use the original position
// from the cnet. For other points, use the optimized position from
// ba_state. Includes GCP. For bundle_adjust.
void saveCnetAsGcp(vw::ControlNetwork const& cnet,
                   asp::BaState const& ba_state,
                   vw::Datum const& datum,
                   std::vector<std::string> const& image_files,
                   std::string const& sigma_frame,
                   std::string const& filename) {

  std::vector<asp::Gcp> gcp_vec;
  for (int ipt = 0; ipt < (int)cnet.size(); ipt++) {
    if (ba_state.get_point_outlier(ipt))
      continue;
    asp::Gcp gcp;
    gcp.cp = cnet[ipt];
    bool is_gcp =
      (cnet[ipt].type() == vw::ControlPoint::GroundControlPoint);
    vw::Vector3 xyz = is_gcp ? cnet[ipt].position()
                             : ba_state.get_point(ipt);
    gcp.llh = datum.cartesian_to_geodetic(xyz);
    gcp.sigma = cnet[ipt].sigma();
    gcp_vec.push_back(gcp);
  }

  vw::GeoReference georef(datum);
  bool ignore_pixel_sigma = false;
  asp::writeGcp(filename, georef, gcp_vec, image_files, ignore_pixel_sigma,
                sigma_frame);
}

// Save the control network in GCP format using optimized positions from
// tri_points_vec, filtering outliers. For GCP, use the original position
// from the cnet. For other points, use the optimized position from
// tri_points_vec. Includes GCP. For jitter_solve.
void saveCnetAsGcp(vw::ControlNetwork const& cnet,
                   std::vector<double> const& tri_points_vec,
                   std::set<int> const& outliers,
                   vw::Datum const& datum,
                   std::vector<std::string> const& image_files,
                   std::string const& sigma_frame,
                   std::string const& filename) {

  int num_points = (int)cnet.size();
  if ((int)tri_points_vec.size() < num_points * NUM_XYZ_PARAMS)
    vw_throw(ArgumentErr()
             << "saveCnetAsGcp: tri_points_vec too small for cnet.\n");

  std::vector<asp::Gcp> gcp_vec;
  for (int ipt = 0; ipt < num_points; ipt++) {
    if (outliers.find(ipt) != outliers.end())
      continue;
    asp::Gcp gcp;
    gcp.cp = cnet[ipt];
    bool is_gcp =
      (cnet[ipt].type() == vw::ControlPoint::GroundControlPoint);
    vw::Vector3 xyz;
    if (is_gcp) {
      xyz = cnet[ipt].position();
    } else {
      for (int k = 0; k < NUM_XYZ_PARAMS; k++)
        xyz[k] = tri_points_vec[ipt * NUM_XYZ_PARAMS + k];
    }
    gcp.llh = datum.cartesian_to_geodetic(xyz);
    gcp.sigma = cnet[ipt].sigma();
    gcp_vec.push_back(gcp);
  }

  vw::GeoReference georef(datum);
  bool ignore_pixel_sigma = false;
  asp::writeGcp(filename, georef, gcp_vec, image_files, ignore_pixel_sigma,
                sigma_frame);
}

} // end namespace asp
