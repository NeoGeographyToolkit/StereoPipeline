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

// \file dem2gcp.cc
// See the documentation on readthedocs.

#include <asp/Core/Macros.h>
#include <asp/Core/AspProgramOptions.h>
#include <asp/Core/AspLog.h>
#include <asp/Core/StereoSettings.h>
#include <asp/Core/ImageUtils.h>
#include <asp/Core/FileUtils.h>
#include <asp/Algorithms/IpMatchingAlgs.h>
#include <asp/Sessions/CameraUtils.h>
#include <asp/Sessions/StereoSession.h>
#include <asp/Sessions/StereoSessionFactory.h>
#include <asp/Core/GCP.h>
#include <asp/Core/BundleAdjustUtils.h>
#include <asp/Core/OmpUtils.h>

#include <vw/Core/Stopwatch.h>
#include <vw/Camera/CameraModel.h>
#include <vw/Camera/PinholeModel.h>
#include <vw/BundleAdjustment/ControlNetworkLoader.h>
#include <vw/Math/RandomSet.h>
#include <vw/Image/Filter.h>
#include <vw/Cartography/GeoReferenceBaseUtils.h>
#include <vw/FileIO/FileUtils.h>

#include <ogr_spatialref.h>
#include <algorithm>
#include <atomic>
#include <omp.h>

namespace po = boost::program_options;
namespace fs = boost::filesystem;

typedef vw::PixelMask<vw::Vector2f> DpixT;

namespace asp {

// Given a pixel (x, y), and a length l, enumerate all the pixels
// on the boundary of the square of side length 2*l centered at (x, y).
void enumerate_boundary_pixels(int x, int y, int l, std::vector<vw::Vector2> & pixels) {
  pixels.clear();
  for (int i = -l; i <= l; i++) {
    pixels.push_back(vw::Vector2(x-l, y+i));
    pixels.push_back(vw::Vector2(x+l, y+i));
    pixels.push_back(vw::Vector2(x+i, y-l));
    pixels.push_back(vw::Vector2(x+i, y+l));
  }
}

// Invalidate disparity whose norm is more than this
class FilterDisp: public vw::ReturnFixedType<DpixT> {
public:

  FilterDisp(double max_disp): m_max_disp(max_disp) {}
  
  DpixT operator()(DpixT const& disp) const {
    if (is_valid(disp) && vw::norm_2(disp.child()) > m_max_disp) {
      // Invalidate the disparity
      DpixT invalid_disp = disp;
      invalid_disp.invalidate();
      return invalid_disp;
    }
    return disp;
  }
  double m_max_disp;
};

// Find the interpolated disparity value at a given pixel. If not valid, look in
// a small neighborhood. That should not be overused. 
DpixT find_disparity(vw::ImageViewRef<DpixT> disparity,
                     vw::ImageViewRef<DpixT> interp_disp,
                     double x, double y, int max_l) {
  if (x < 0 || y < 0 || x >= disparity.cols() || y >= disparity.rows())
    return DpixT();

  // Try to find the interpolated disparity
  DpixT idisp = interp_disp(x, y);
  
  if (is_valid(idisp))
    return idisp;
  
  // Otherwise try without interpolation. This casts x and y to integers.
  if (is_valid(disparity(x, y)))
    return disparity(x, y);  

  // Otherwise search in the neighborhood. The default value of the neighborhood
  // is 0. This is likely a desperate measure when the disparity has very few
  // good values.
  for (int l = 1; l <= max_l; l++) {

    // Will keep the pixel closest to the center
    double max_dist = std::numeric_limits<double>::max();
    vw::Vector2 best_pix;
    bool found = false;

    std::vector<vw::Vector2> pixels;
    enumerate_boundary_pixels(int(x), int(y), l, pixels);
    
    for (int i = 0; i < (int)pixels.size(); i++) {
      int px = pixels[i].x(), py = pixels[i].y();
      if (px < 0 || py < 0 || px >= disparity.cols() || py >= disparity.rows())
        continue;
      if (!is_valid(disparity(px, py)))
        continue;
      double dist = norm_2(vw::Vector2(px-x, py-y));
      if (dist >= max_dist)
        continue;
      max_dist = dist;
      best_pix = vw::Vector2(px, py);
      found = true;
    } // end loop over pixels on the boundary of the square of side length 2*l
    
    if (found)
      return disparity(best_pix.x(), best_pix.y());

  } // end loop over ever-growing squares
  
  // Give up
  return DpixT();
}

// Read-only inputs for making a GCP, shared by all points
struct GcpGenInputs {
  vw::ImageViewRef<DpixT> disparity, interp_disp;
  vw::ImageViewRef<vw::PixelMask<double>> interp_ref_dem;
  vw::ImageViewRef<vw::PixelMask<float>> gcp_sigma_image;
  bool have_gcp_sigma_image;
  double gcp_sigma, gcp_vertical_sigma;
  int search_len;
};

// The GeoReferences for making a GCP. Each thread needs its own copy, as a
// GeoReference is not thread-safe.
struct GcpGeorefs {
  vw::GeoReference ref, warped, sigma;
};

// Make the GCP for one control point. Return false if it cannot be made.
bool genOneGcp(GcpGenInputs const& in, GcpGeorefs const& georefs,
               vw::ControlPoint const& cp, vw::Vector3 const& dem_xyz,
               Gcp & gcp) {

  // Ground position in the warped DEM. Input GCP already have one, so use it.
  // Tie points use the ray-to-DEM intersection (convergence-free), not the
  // triangulated point, so near-parallel same-look observations do not
  // mislocate the point (see updateTriPtsFromDem).
  vw::Vector3 xyz;
  if (cp.type() == vw::ControlPoint::GroundControlPoint)
    xyz = cp.position();
  else
    xyz = dem_xyz;
  if (xyz == vw::Vector3(0, 0, 0))
    return false; // no valid ground position for this point
  vw::Vector3 llh = georefs.warped.datum().cartesian_to_geodetic(xyz);
  vw::Vector2 dem_pix = georefs.warped.lonlat_to_pixel(vw::Vector2(llh.x(), llh.y()));

  // Find the corresponding pixel in the reference DEM
  DpixT disp = find_disparity(in.disparity, in.interp_disp,
                              dem_pix.x(), dem_pix.y(), in.search_len);
  if (!is_valid(disp))
    return false;
  vw::Vector2 ref_pix = dem_pix + disp.child();

  // Find the interpolated masked height at the reference pixel. Skip invalid.
  vw::PixelMask<double> ref_height = in.interp_ref_dem(ref_pix.x(), ref_pix.y());
  if (!vw::is_valid(ref_height))
    return false;

  // Find lon-lat-height at the reference pixel
  vw::Vector2 ref_lonlat = georefs.ref.pixel_to_lonlat(ref_pix);
  vw::Vector3 ref_llh(ref_lonlat.x(), ref_lonlat.y(), ref_height.child());

  // The case when the GCP sigma comes from a file
  double local_gcp_sigma = in.gcp_sigma;
  if (in.have_gcp_sigma_image) {
    vw::PixelMask<float> img_gcp_sigma
      = vw::closestPixelVal(in.gcp_sigma_image, georefs.sigma, xyz);

    // Flag bad gcp_sigmas as outliers
    if (!is_valid(img_gcp_sigma) || std::isnan(img_gcp_sigma.child()) ||
        img_gcp_sigma.child() <= 0.0)
      return false;

    local_gcp_sigma = img_gcp_sigma.child();
  }

  // Set the GCP uncertainty for the ground point (in meters). The pixel sigmas
  // from the input match file will be ignored and replaced with (1, 1) when the
  // GCP file is written.
  double vert_sigma
    = (in.gcp_vertical_sigma > 0.0) ? in.gcp_vertical_sigma : local_gcp_sigma;

  gcp.cp = cp;
  gcp.llh = ref_llh;
  gcp.sigma = vw::Vector3(local_gcp_sigma, local_gcp_sigma, vert_sigma);
  return true;
}

void genWriteGcp(vw::GeoReference const& ref_dem_georef,
                 vw::ControlNetwork const& cnet,
                 std::vector<vw::Vector3> const& dem_xyz_vec,
                 vw::ImageViewRef<DpixT> const& disparity,
                 vw::ImageViewRef<vw::PixelMask<double>> const& interp_ref_dem,
                 vw::GeoReference const& warped_dem_georef,
                 std::vector<std::string> const& image_files,
                 double gcp_sigma, double gcp_vertical_sigma, int search_len,
                 int max_num_gcp, int num_threads,
                 vw::ImageViewRef<vw::PixelMask<float>> const& gcp_sigma_image,
                 vw::GeoReference          const& gcp_sigma_image_georef,
                 std::string const& gcpFile) {

  int num_pts = cnet.size();

  // Inputs for making each GCP, including the interpolated disparity
  DpixT nodata_pix;
  nodata_pix.invalidate();
  GcpGenInputs inputs;
  inputs.disparity = disparity;
  inputs.interp_disp = interpolate(disparity, vw::BilinearInterpolation(),
                                   vw::ValueEdgeExtension<DpixT>(nodata_pix));
  inputs.interp_ref_dem = interp_ref_dem;
  inputs.gcp_sigma_image = gcp_sigma_image;
  inputs.have_gcp_sigma_image = (gcp_sigma_image.cols() > 0 &&
                                 gcp_sigma_image.rows() > 0);
  inputs.gcp_sigma = gcp_sigma;
  inputs.gcp_vertical_sigma = gcp_vertical_sigma;
  inputs.search_len = search_len;

  // Use per-thread local vectors to avoid locking
  int actual_threads = num_threads;
  if (actual_threads <= 0)
    actual_threads = vw::vw_settings().default_num_threads();
  vw::vw_out() << "Producing GCP using " << actual_threads << " threads.\n";

  // Store (original_index, Gcp) pairs per thread for deterministic output
  typedef std::pair<int, Gcp> IndexedGcp;
  std::vector<std::vector<IndexedGcp>> thread_gcp(actual_threads);

  // Atomic counter for progress reporting
  std::atomic<int> progress_count(0);
  int report_interval = std::max(num_pts / 100, 1);

  vw::TerminalProgressCallback tpc("asp", "Producing GCP --> ");
  tpc.report_progress(0);

  // A GeoReference is not thread-safe, as its GDAL coordinate transformations
  // are shared. Give each thread its own copy.
  GcpGeorefs georefs;
  georefs.ref = ref_dem_georef;
  georefs.warped = warped_dem_georef;
  georefs.sigma = gcp_sigma_image_georef;
  std::vector<GcpGeorefs> thread_georefs(actual_threads, georefs);

  asp::OmpExceptionCatcher catcher;
  #pragma omp parallel for num_threads(actual_threads) schedule(dynamic, 1000)
  for (int ipt = 0; ipt < num_pts; ipt++) {

    int tid = omp_get_thread_num();

    // Report progress from thread 0
    int count = progress_count.fetch_add(1);
    if (tid == 0 && count % report_interval == 0)
      tpc.report_progress(double(count) / std::max(num_pts, 1));

    catcher.run([&]() {
      Gcp gcp;
      if (genOneGcp(inputs, thread_georefs[tid], cnet[ipt], dem_xyz_vec[ipt], gcp))
        thread_gcp[tid].push_back(IndexedGcp(ipt, gcp));
    });
  }
  tpc.report_finished();
  catcher.rethrowIfError();

  // Merge per-thread results
  std::vector<IndexedGcp> indexed_gcp;
  for (int t = 0; t < actual_threads; t++) {
    indexed_gcp.insert(indexed_gcp.end(),
                       thread_gcp[t].begin(), thread_gcp[t].end());
    std::vector<IndexedGcp>().swap(thread_gcp[t]);
  }

  // Sort by original cnet index for deterministic output
  std::sort(indexed_gcp.begin(), indexed_gcp.end(),
            [](IndexedGcp const& a, IndexedGcp const& b) {
              return a.first < b.first;
            });

  // Extract the Gcp values
  std::vector<Gcp> gcp_vec(indexed_gcp.size());
  for (size_t i = 0; i < indexed_gcp.size(); i++)
    gcp_vec[i] = indexed_gcp[i].second;
  std::vector<IndexedGcp>().swap(indexed_gcp);

  // See if to reduce the number of GCP
  vw::vw_out() << "Generated " << gcp_vec.size() << " GCP points.\n";
  if (max_num_gcp > 0 && (int)gcp_vec.size() > max_num_gcp) {
    vw::vw_out() << "Reducing the number of GCP to " << max_num_gcp << ".\n";
    std::vector<int> indices;
    vw::pick_random_indices_in_range(gcp_vec.size(), max_num_gcp, indices);
    std::vector<Gcp> local_vec;
    for (size_t i = 0; i < indices.size(); i++)
      local_vec.push_back(gcp_vec[indices[i]]);
    // Swap the two
    gcp_vec.swap(local_vec);
  }
  
  // Use pixel sigma of 1. TODO(oalexan1): Revisit. A separate vertical sigma
  // is meaningful only along North, East, and Up, so record that frame.
  bool ignore_pixel_sigma = true;
  std::string sigma_frame = (gcp_vertical_sigma > 0.0) ? "neu" : "";
  writeGcp(gcpFile, ref_dem_georef, gcp_vec, image_files, ignore_pixel_sigma,
           sigma_frame);
}

// Put the variables below in a struct
struct Options: public vw::GdalWriteOptions {
  std::string warped_dem_file, ref_dem_file, warped_to_ref_disp_file, left_img, right_img,
    left_cam, right_cam,  match_file, out_gcp, gcp_sigma_image, image_list, camera_list,
    match_files_prefix, clean_match_files_prefix, input_gcp_list;
  int search_len, max_num_gcp, max_pairwise_matches;
  double gcp_sigma, gcp_vertical_sigma, max_disp;
};

void handle_arguments(int argc, char *argv[], Options& opt) {

  po::options_description general_options("");
  general_options.add_options()
    ("warped-dem", po::value(&opt.warped_dem_file), 
     "The DEM file produced by stereo, that may have warping due to unmodeled distortion.")
    ("ref-dem", po::value(&opt.ref_dem_file), 
     "The reference DEM file, which is assumed to be accurate.")
    ("warped-to-ref-disparity", po::value(&opt.warped_to_ref_disp_file), 
     "The stereo disparity from the warped DEM to the reference DEM (use the first band "
     "of the hillshaded DEMs as inputs for the disparity).")
    ("left-image", po::value(&opt.left_img), 
     "The left raw image that produced the warped DEM.")
    ("right-image", po::value(&opt.right_img), 
     "The right raw image that produced the warped DEM.")
    ("left-camera", po::value(&opt.left_cam), 
     "The left camera that was used for stereo.")
    ("right-camera", po::value(&opt.right_cam), 
     "The right camera that was used for stereo.")
    ("match-file", 
     po::value(&opt.match_file), 
     "A match file between the left and right raw images with many dense matches.")
    ("gcp-sigma", po::value(&opt.gcp_sigma)->default_value(1.0),
     "The sigma to use for the GCP points. A smaller value will give to GCP more weight. "
     "This should be a fraction of the image ground sample distance. Measured in meters. "
     "See also --gcp-vertical-sigma and --gcp-sigma-image.")
    ("gcp-vertical-sigma", po::value(&opt.gcp_vertical_sigma)->default_value(-1.0),
     "If positive, use this sigma (in meters) for the vertical (third) GCP coordinate "
     "instead of --gcp-sigma or --gcp-sigma-image. Intended for use with "
     "--use-neu-gcp-error in bundle_adjust or jitter_solve.")
    ("max-num-gcp", po::value(&opt.max_num_gcp)->default_value(-1),
     "The maximum number of GCP to write. If negative, all GCP are written. If more than "
     "this number, a random subset will be picked. The same subset will be selected if the "
     "program is called again.")
    ("output-gcp", po::value(&opt.out_gcp), 
     "The produced GCP file with ground coordinates from the reference DEM.")
    ("max-disp", po::value(&opt.max_disp)->default_value(-1), 
     "If positive, flag a disparity whose norm is larger than this as erroneous and do not "
     "use it for creating GCP. Measured in pixels. See also option --max-gcp-reproj-err in "
     "bundle_adjust.")
    ("gcp-sigma-image", po::value(&opt.gcp_sigma_image)->default_value(""),
     "Given a georeferenced image with float values, for each GCP find its location in "
     "this image and closest pixel value. Let the GCP sigma be that value. Skip GCP that "
     "result in values that are are no-data or are not positive. This overrides --gcp-sigma.")
    ("search-len", po::value(&opt.search_len)->default_value(0), 
     "How many DEM pixels to search around a given interest point to find a valid DEM "
     "disparity (pick the closest). This may help with a spotty disparity but should not "
     "be overused.")
    ("image-list", po::value(&opt.image_list)->default_value(""),
     "A file containing the list of images. This can be used with more than two images.")
    ("camera-list", po::value(&opt.camera_list)->default_value(""),
      "A file containing the list of cameras. This can be used with more than two images.")
    ("match-files-prefix",  po::value(&opt.match_files_prefix)->default_value(""),
     "Use the match files with this prefix.")
    ("clean-match-files-prefix",  po::value(&opt.clean_match_files_prefix)->default_value(""),
     "Use as input *-clean.match files with this prefix.")
    ("max-pairwise-matches", po::value(&opt.max_pairwise_matches)->default_value(-1),
     "If positive, reduce the number of matches to load from any given match file to at "
     "most this value.")
    ("input-gcp-list", po::value(&opt.input_gcp_list)->default_value(""),
     "A file containing a list of existing GCP files (one per line), with ground "
     "coordinates measured on the warped DEM. Each triangulated point is mapped via "
     "the disparity to the reference DEM, and the resulting GCP are appended to the "
     "output GCP file. The options --gcp-sigma and --max-num-gcp apply to the "
     "combined set.")
    ("help,h", "Display this help message");

  general_options.add(vw::GdalWriteOptionsDescription(opt));

  po::options_description positional("");
  po::positional_options_description positional_desc;

  std::string usage("[options]");
  bool allow_unregistered = false;
  std::vector<std::string> unregistered;
  po::variables_map vm =
    asp::check_command_line(argc, argv, opt, general_options, general_options,
                            positional, positional_desc, usage,
                            allow_unregistered, unregistered);
    
  // Create the output directory
  vw::create_out_dir(opt.out_gcp);

  //  Only one of --match-file, --match-files-prefix, or
  //  --clean-match-files-prefix can be used. When --max-pairwise-matches
  //  is 0, match files are not read and these options are ignored.
  int num = int(!opt.match_file.empty()) +
            int(!opt.match_files_prefix.empty()) +
            int(!opt.clean_match_files_prefix.empty());
  if (opt.max_pairwise_matches == 0) {
    if (num > 0)
      vw::vw_out() << "Ignoring --match-file, --match-files-prefix, and "
                   << "--clean-match-files-prefix since --max-pairwise-matches "
                   << "is 0.\n";
  } else if (num != 1) {
    vw::vw_throw(vw::ArgumentErr()
                 << "Exactly one of --match-file, --match-files-prefix, or "
                 << "--clean-match-files-prefix must be specified.\n");
  }
  
  //  Can have either left and right image, or image-list
  if ((!opt.left_img.empty() || !opt.right_img.empty()) &&
      !opt.image_list.empty())
    vw::vw_throw(vw::ArgumentErr()
                 << "Either specify both --left-image and --right-image, "
                 << "or --image-list, but not both options.\n");
  // Same for left and right camera
  if ((!opt.left_cam.empty() || !opt.right_cam.empty()) &&
      !opt.camera_list.empty())
    vw::vw_throw(vw::ArgumentErr()
                 << "Either specify both --left-camera and --right-camera, "
                 << "or --camera-list, but not both options.\n");

  if (opt.gcp_sigma_image.empty() && !(opt.gcp_sigma > 0.0))
    vw::vw_throw(vw::ArgumentErr()
                 << "The value of --gcp-sigma must be positive.\n");

  if (!vm["gcp-vertical-sigma"].defaulted() && !(opt.gcp_vertical_sigma > 0.0))
    vw::vw_throw(vw::ArgumentErr()
                 << "The value of --gcp-vertical-sigma must be positive.\n");
    
  // Turn on logging to file
  asp::log_to_file(argc, argv, "", opt.out_gcp);
}

// Check that two georefs have the same projection. Compare PROJ4 strings and
// dynamic datum properties. WKT strings can differ in naming conventions while
// representing the same projection (e.g., "Moon (2015)" vs "D_MOON"), so a
// WKT mismatch alone is only a warning.
void datumCheck(vw::GeoReference const& georef1,
                vw::GeoReference const& georef2) {
  std::string wkt1 = georef1.get_wkt();
  std::string wkt2 = georef2.get_wkt();
  OGRSpatialReference srs1, srs2;
  srs1.SetFromUserInput(wkt1.c_str());
  srs2.SetFromUserInput(wkt2.c_str());
  // Export to PROJ4 for a parameter-level comparison
  char *proj4_1 = nullptr, *proj4_2 = nullptr;
  srs1.exportToProj4(&proj4_1);
  srs2.exportToProj4(&proj4_2);
  std::string p1 = (proj4_1 ? proj4_1 : "");
  std::string p2 = (proj4_2 ? proj4_2 : "");
  CPLFree(proj4_1);
  CPLFree(proj4_2);
  // Check if either uses a dynamic datum (epoch-based CRS)
  bool dynamic_mismatch = (srs1.IsDynamic() != srs2.IsDynamic());
  if (p1 != p2 || dynamic_mismatch)
    vw::vw_throw(vw::ArgumentErr()
                << "The warped DEM and reference DEM have different projections. "
                << "Use gdalwarp -t_srs to convert them to the same projection.\n"
                << "Warped DEM PROJ4: " << p1 << "\n"
                << "Ref DEM PROJ4:    " << p2 << "\n"
                << "Warped DEM WKT: " << wkt1 << "\n"
                << "Ref DEM WKT:    " << wkt2 << "\n");
  // Warn if PROJ4 and dynamic datum agree but WKT strings differ
  if (wkt1 != wkt2)
    vw::vw_out(vw::WarningMessage)
      << "Found projections with same PROJ4 string and dynamic datum "
      << "properties but different WKT. Continuing.\n"
      << "PROJ4: " << p1 << "\n"
      << "First WKT:  " << wkt1 << "\n"
      << "Second WKT: " << wkt2 << "\n";
}

int run_dem2gcp(int argc, char * argv[]) {
  
  Options opt;
  
  // Parse and validate the input options  
  handle_arguments(argc, argv, opt);
  
  // Prepare the images  
  std::vector<std::string> image_files;
  // See if to read from image list
  if (!opt.image_list.empty()) {
    asp::read_list(opt.image_list, image_files);
  } else {
    image_files.push_back(opt.left_img);
    image_files.push_back(opt.right_img);
  }
  // Prepare camera lists
  std::vector<std::string> camera_files;
  // See if to read from camera list
  if (!opt.camera_list.empty()) {
    asp::read_list(opt.camera_list, camera_files);
  } else {
    camera_files.push_back(opt.left_cam);
    camera_files.push_back(opt.right_cam);
  }

  // Load the cameras  
  std::string stereo_session, out_prefix;
  std::vector<vw::CamPtr> camera_models;
  bool approximate_pinhole_intrinsics = false, single_threaded_cameras = false;
  asp::load_cameras(image_files, camera_files, out_prefix, opt,
                      approximate_pinhole_intrinsics,
                      // Outputs
                      stereo_session, single_threaded_cameras, camera_models);
    
  // Load the warped DEM (masked) and its georef. Reused for the ray-to-DEM
  // intersection below.
  vw::GeoReference warped_dem_georef;
  vw::ImageViewRef<vw::PixelMask<double>> masked_warped_dem;
  asp::create_masked_dem(opt.warped_dem_file, warped_dem_georef, masked_warped_dem);

  // Load the reference DEM
  vw::GeoReference ref_dem_georef;
  vw::ImageViewRef<vw::PixelMask<double>> interp_ref_dem;
  asp::create_interp_dem(opt.ref_dem_file, ref_dem_georef, interp_ref_dem);
  
  // Must ensure these have the same projection
  datumCheck(warped_dem_georef, ref_dem_georef);

  // Must have the same grid size, which is based on the transform
  auto warped_trans = warped_dem_georef.transform();
  auto ref_trans = ref_dem_georef.transform();
  
  double tol = 1e-6;
  if (std::abs(warped_trans(0, 0) - ref_trans(0, 0)) > tol ||
      std::abs(warped_trans(1, 1) - ref_trans(1, 1)) > tol)
    vw::vw_throw(vw::ArgumentErr() 
                << "The warped DEM and reference DEM have different grid sizes. Use "
                << "gdalwarp -r cubicspline to resample the warped DEM.\n");
  
  // Load the disparity
  vw::ImageViewRef<DpixT> disparity = vw::DiskImageView<DpixT>(opt.warped_to_ref_disp_file);
  
  if (opt.max_disp > 0) {
    vw::vw_out() << "Filtering the disparity to remove values larger than "
                 << opt.max_disp << ".\n";
    disparity = vw::per_pixel_filter(disparity, FilterDisp(opt.max_disp));
  }
  
  // Warped size must equal disparity size, otherwise there is a mistake
  if (masked_warped_dem.cols() != disparity.cols() ||
      masked_warped_dem.rows() != disparity.rows())
    vw::vw_throw(vw::ArgumentErr() 
                << "Error: The warped DEM and disparity sizes do not match.\n");
  
  // If to use a gcp_sigma image
  bool have_gcp_sigma_image = (!opt.gcp_sigma_image.empty());
  vw::ImageViewRef<vw::PixelMask<float>> gcp_sigma_image;
  float gcp_sigma_image_nodata = -std::numeric_limits<float>::max();
  vw::GeoReference gcp_sigma_image_georef;
  if (have_gcp_sigma_image) {
    vw::readGeorefImage(opt.gcp_sigma_image,
      gcp_sigma_image_nodata, gcp_sigma_image_georef, gcp_sigma_image);
    vw::vw_out() << "Using GCP sigma image: " << opt.gcp_sigma_image << "\n";
  }

  // Load the control network. This can be slow so left for last. Consider the
  // case of one match files or a prefix pointing to many match files. When
  // --max-pairwise-matches is 0, skip match loading entirely; the cnet will
  // be populated only from --input-gcp-list below.
  vw::ControlNetwork cnet("asp");
  if (opt.max_pairwise_matches == 0) {
    // Register the image names so add_ground_control_points can resolve
    // image references in the input GCP files.
    for (size_t i = 0; i < image_files.size(); i++)
      cnet.add_image_name(image_files[i]);
  } else {
    bool triangulate_control_points = true;
    std::map<std::pair<int, int>, std::string> match_files;
    if (!opt.match_file.empty()) {
      match_files[std::make_pair(0, 1)] = opt.match_file;
    } else {
      // Load all match files with no constraints
      int overlap_limit = image_files.size();
      bool match_first_to_last = true;
      asp::findMatchFiles(overlap_limit, match_first_to_last,
                          image_files, opt.clean_match_files_prefix,
                          opt.match_files_prefix, out_prefix,
                          asp::stereo_settings().matches_as_txt,
                          // Outputs
                          match_files);
    }

    int min_matches = 0; // Not used as we are just loading
    double min_triangulation_angle = 1e-10;
    double forced_triangulation_distance = -1.0;
    bool success = vw::build_control_network(triangulate_control_points,
                                             cnet, camera_models,
                                             image_files,
                                             match_files,
                                             min_matches,
                                             min_triangulation_angle,
                                             forced_triangulation_distance,
                                             opt.max_pairwise_matches,
                                             stereo_settings().matches_as_txt);
    if (!success)
      vw::vw_throw(vw::ArgumentErr() << "Failed to load the interest points.\n");
  }

  // Append GCPs from --input-gcp-list into the same cnet. Their ground
  // positions are measured on the warped DEM and will be mapped through the
  // disparity to the reference DEM in the same loop as the IP-derived points.
  if (!opt.input_gcp_list.empty()) {
    std::vector<std::string> input_gcp_files;
    asp::read_list(opt.input_gcp_list, input_gcp_files);
    int num_input_gcp
      = vw::add_ground_control_points(cnet, input_gcp_files,
                                      warped_dem_georef.datum());
    vw::vw_out() << "Loaded " << num_input_gcp
                 << " input GCP from " << input_gcp_files.size()
                 << " file(s) in " << opt.input_gcp_list << ".\n";
  }

  // Robust GCP ground positions via ray-to-DEM intersection (convergence-free),
  // not two-ray triangulation, so near-parallel same-look (push-frame) observations
  // do not mislocate. Returns (0, 0, 0) for GCP-type points; those input GCP keep
  // their own position in genWriteGcp.
  std::vector<vw::Vector3> dem_xyz_vec;
  {
    std::set<int> no_outliers;
    int dem_threads = single_threaded_cameras ? 1 : opt.num_threads;
    asp::updateTriPtsFromDem(cnet, no_outliers, camera_models,
                             warped_dem_georef, masked_warped_dem,
                             dem_xyz_vec, dem_threads); // output, then threads
  }

  genWriteGcp(ref_dem_georef, cnet, dem_xyz_vec, disparity,
              interp_ref_dem, warped_dem_georef, image_files,
              opt.gcp_sigma, opt.gcp_vertical_sigma, opt.search_len, opt.max_num_gcp,
              opt.num_threads,
              gcp_sigma_image, gcp_sigma_image_georef,
              opt.out_gcp);
  
  return 0;
}

} // end namespace asp

int main(int argc, char * argv[]) {
  try {
    asp::run_dem2gcp(argc, argv);    
  } ASP_STANDARD_CATCHES;
   
  return 0;      

}
