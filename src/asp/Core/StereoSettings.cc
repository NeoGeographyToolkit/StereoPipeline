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

/// \file StereoSettings.cc
///
#include <fstream>

#include <vw/Core/RunOnce.h>
#include <vw/Core/Log.h>

#include <asp/Core/AspProgramOptions.h>
#include <asp/Core/AspLog.h>
#include <asp/Core/StereoSettingsDesc.h>
#include <asp/Core/StereoSettings.h>
#include <asp/Core/PointUtils.h>

#include <boost/algorithm/string.hpp>
#include <boost/program_options.hpp>

namespace po = boost::program_options;
using namespace vw;

const double g_nan_val = std::numeric_limits<double>::quiet_NaN();

// Create a single instance of the StereoSettings
// ---------------------------------------------------
namespace {
  vw::RunOnce stereo_settings_once = VW_RUNONCE_INIT;
  boost::shared_ptr<asp::StereoSettings> stereo_settings_ptr;
  void init_stereo_settings() {
    stereo_settings_ptr = boost::shared_ptr<asp::StereoSettings>(new asp::StereoSettings());
  }
}

namespace asp {

StereoSettings& stereo_settings() {
  stereo_settings_once.run(init_stereo_settings);

  // Ensure StereoSettings are initialized
  if (!(*stereo_settings_ptr).initialized_stereo_settings) {
    // This call must happen first, otherwise we get into infinite
    // recursion.
    stereo_settings_ptr->initialized_stereo_settings = true;

    // Initialize the members of StereoSettings().
    vw::GdalWriteOptions opt;
    stereo_settings_ptr->initialize(opt);
  }

  return *stereo_settings_ptr;
}

void StereoSettings::initialize(vw::GdalWriteOptions & opt) {
  // This is a bug fix. Ensure that all members of this class as
  // well as opt itself are always initialized before using them,
  // whether in stereo, other ASP applications, or the unit
  // tests. What is going on below is the following. The call to
  // generate_config_file_options() specifies what the values of the
  // class members should be, then we parse and initialize them when
  // po::store is invoked. Note that we don't override any of the
  // options from the command line (that's done much later), hence
  // below we use empty command line options.

  po::options_description l_opts("");
  l_opts.add(asp::generate_config_file_options(opt));
      po::variables_map l_vm;
  try {
    int l_argc = 1; const char* l_argv[] = {""};
      po::store(po::command_line_parser(l_argc, l_argv).options(l_opts).style(po::command_line_style::unix_style).run(), l_vm);
      po::notify(l_vm);
  } catch (po::error const& e) {
    vw::vw_throw(vw::ArgumentErr() << "Error parsing input:\n"
                  << e.what() << "\n" << l_opts);
  }
}

StereoSettings::StereoSettings() {

  // This var will turn to true once all stereo settings were parsed
  // and all the members of this class are initialized.
  initialized_stereo_settings = false;

  default_corr_timeout = 900; // in seconds

  nodata_value = g_nan_val;
}

// Define our options that are available
// ----------------------------------------------------------
PreProcessingDescription::PreProcessingDescription():
  po::options_description("Preprocessing options") {

  StereoSettings& global = stereo_settings();

  (*this).add_options()
    ("alignment-method", po::value(&global.alignment_method)->default_value("affineepipolar"),
      "Alignment for input images. [affineepipolar, local_epipolar, homography, epipolar, none]")
    ("left-image-crop-win",
     po::value(&global.left_image_crop_win)->default_value(BBox2i(0, 0, 0, 0), "xoff yoff xsize ysize"),
      "Do stereo in a region of the left image. Default: use the entire image. "
      "This option forces redoing all the pre-processing steps if a run is resumed. "
      "The region be created by stereo_gui. See also right-image-crop-win and "
      "proj-win.")
    ("right-image-crop-win",
     po::value(&global.right_image_crop_win)->default_value(BBox2i(0, 0, 0, 0), 
                                                            "xoff yoff xsize ysize"),
      "When combined with left-image-crop-win, do stereo in given subregions of "
      "left and right images. The crop windows can be determined using stereo_gui. "
      "See also proj-win.")
    ("proj-win",
     po::value(&global.proj_win)->default_value(BBox2i(0, 0, 0, 0), "minx miny maxx maxy"),
     "Limit stereo to this projection window for input mapprojected images. This "
     "option forces redoing all the pre-processing steps in a resumed run. "
     "Available in build 2026-01 or later. See also left-image-crop-win and "
     "right-image-crop-win.")
    ("force-use-entire-range", po::bool_switch(&global.force_use_entire_range)->default_value(false)->implicit_value(true),
      "Normalize images based on the global min and max values from both images. Do not use this option with normalized cross correlation.")
    ("individually-normalize", po::bool_switch(&global.individually_normalize)->default_value(false)->implicit_value(true),
      "Individually normalize the input images between 0.0-1.0 using +- 2.5 sigmas about their mean values.")
    ("ip-per-tile", po::value(&global.ip_per_tile)->default_value(0),
      "How many interest points to detect in each 1024^2 image tile (default: automatic determination). This is before matching. Not all interest points will have a match. See also --matches-per-tile.")
    ("ip-per-image", po::value(&global.ip_per_image)->default_value(0),
      "How many interest points to detect in each image, before matching (default: automatic determination). Can set either this or --ip-per-tile.")
    ("matches-per-tile", po::value(&global.matches_per_tile)->default_value(0),
      "How many interest point matches to compute in each image tile (of size "
      "normally 1024^2 pixels). Use a value of --ip-per-tile a few times larger "
      "than this. See also --matches-per-tile-params.")
    ("ip-detect-method", po::value(&global.ip_detect_method)->default_value(0),
      "Interest point detection algorithm (0: Integral OBALoG (default), 1: OpenCV SIFT, 2: OpenCV ORB, 3: OpenCV AKAZE, 4: OpenCV BRISK, 5: OpenCV KAZE).")
    ("epipolar-threshold", po::value(&global.epipolar_threshold)->default_value(-1),
      "Maximum distance from the epipolar line to search for IP matches. Default: automatic calculation.")
    ("ip-edge-buffer", po::value(&global.ip_edge_buffer_percent)->default_value(0),
      "Remove IP within this percentage from the outer edges of an image pair (integer percent).")
    ("normalize-ip-tiles", po::bool_switch(&global.ip_normalize_tiles)->default_value(false)->implicit_value(true),
      "Individually normalize tiles used for IP detection.")
    ("dem", po::value(&global.dem)->default_value(""),
      "Input DEM for processing mapprojected images. Can be used instead of "
      "specifying the DEM as the last positional argument.")
    ("matches-as-txt",
     po::bool_switch(&global.matches_as_txt)->default_value(false)->implicit_value(true),
      "Read and write match files as plain text instead of binary.")
    ("ip-inlier-factor", po::value(&global.ip_inlier_factor)->default_value(0.2),
      "A higher factor will result in more interest points, but perhaps also more outliers, "
      "and a bigger search range.")
    ("ip-uniqueness-threshold", po::value(&global.ip_uniqueness_thresh)->default_value(0.8),
      "Min percentage distance between closest and second closest IP descriptors, a larger value allows more IP matches.")
    ("ip-nodata-radius", po::value(&global.ip_nodata_radius)->default_value(4),
      "Remove IP near nodata with this radius, in pixels.")
    ("ip-triangulation-max-error", po::value(&global.ip_triangulation_max_error)->default_value(-1),
      "When matching IP, filter out any pairs with a triangulation error higher than this.")
    ("ip-num-ransac-iterations", po::value(&global.ip_num_ransac_iterations)->default_value(1000),
      "How many RANSAC iterations to do in interest point matching.")
    ("disable-tri-ip-filter", po::bool_switch(&global.disable_tri_filtering)->default_value(false)->implicit_value(true),
      "Turn off the tri-ip filtering step.")
    ("ip-debug-images", po::bool_switch(&global.ip_debug_images)->default_value(false)->implicit_value(true),
      "Write debug images to disk when detecting and matching interest points.")
    ("num-obalog-scales", po::value(&global.num_scales)->default_value(-1),
      "How many scales to use if detecting interest points with OBALoG. If not specified, 8 will be used. More can help for images with high frequency artifacts.")
    ("nodata-value", po::value(&global.nodata_value)->default_value(g_nan_val),
      "Pixels with values less than or equal to this number are treated as no-data. This overrides the no-data values from input images.")
    ("stddev-mask-kernel", po::value(&global.nodata_stddev_kernel)->default_value(-1),
      "Size of kernel to be used in standard deviation filtering of input images. Must be > 1 and odd to be enabled. To be used with --stddev-mask-thresh.")
    ("stddev-mask-thresh", po::value(&global.nodata_stddev_thresh)->default_value(0.5),
      "Mask out pixels from input images where the local standard deviation score is less than this value. If set < 0, debug files (*stddev_filter_output.tif) will be written containing the filter output instead of masking out pixels.To be used with --stddev-mask-kernel.")
    ("skip-rough-homography", po::bool_switch(&global.skip_rough_homography)->default_value(false)->implicit_value(true),
      "Skip the step of performing datum-based rough homography if it fails.")
    ("no-datum", po::bool_switch(&global.no_datum)->default_value(false)->implicit_value(true),
      "Do not assume a reliable datum exists, such as for potato-shaped bodies.")
    ("skip-image-normalization", po::bool_switch(&global.skip_image_normalization)->default_value(false)->implicit_value(true),
      "Skip normalizing the input image values and removing nodata pixels, avoiding a normalized copy of the inputs. A speedup option for mapprojected input images. Requires no alignment, no crop windows, no bathymetry, a GDAL-supported input format, and --cost-mode 2, 3, or 4.")
    ("force-reuse-match-files", po::bool_switch(&global.force_reuse_match_files)->default_value(false)->implicit_value(true),
      "Force reusing the match files even if older than the images or cameras.")
    ("no-crop-on-alignment", po::bool_switch(&global.no_crop_on_alignment)->default_value(false)->implicit_value(true),
      "Do not crop the left and right images to their shared region during alignment, so a one-to-one correspondence is kept between the input left image pixels and the output disparity and point cloud. Used by wv_correct.")
    ("global-alignment-threshold", po::value(&global.global_alignment_threshold)->default_value(10),
      "Maximum distance from inlier interest point matches to the epipolar line when calculating the global affine epipolar alignment.")
    ("local-alignment-threshold", po::value(&global.local_alignment_threshold)->default_value(5),
      "Maximum distance from inlier interest point matches to the epipolar line when calculating the local affine epipolar alignment.")
    ("alignment-num-ransac-iterations", 
     po::value(&global.alignment_num_ransac_iterations)->default_value(1000),
      "How many RANSAC iterations to use for global or local epipolar alignment.")
    ("outlier-removal-params", po::value(&global.outlier_removal_params)->default_value(Vector2(95.0, 3.0), "pct factor"),
      "Outlier removal params (percentage and factor) to be used in filtering interest points and the disparity with the box-and-whisker algorithm. Set the percentage to 100 to turn this off.")
    ("matches-per-tile-params", 
     po::value(&global.matches_per_tile_params)->default_value(Vector2(1024, 1280), "1024 1280"),
      "To be used with --matches-per-tile. The first value is the image tile "
      "size for both images. A larger second value allows each right tile to "
      "further expand to this size, resulting in the tiles overlapping. This may be "
      "needed if the homography alignment between these images is not great, as "
      "this transform is used to pair up left and right image tiles.")
    ("datum", po::value(&global.datum)->default_value(""),
      "Set the planet datum. Options: WGS_1984, D_MOON (1,737,400 meters), "
      "D_MARS (3,396,190 meters), MOLA (3,396,000 meters), NAD83, WGS72, and NAD27. "
      "Also accepted: Earth (=WGS_1984), Mars (=D_MARS), Moon (=D_MOON). If not set, "
      "will be auto-guessed based on camera centers (for Earth, Mars, and Moon).")
    ("match-files-prefix",
     po::value(&global.match_files_prefix)->default_value(""),
      "Use the match file from this prefix. Normally contains match files "
      "created with bundle_adjust or parallel_stereo.")
    ("clean-match-files-prefix",
     po::value(&global.clean_match_files_prefix)->default_value(""),
      "Use as input the *-clean.match file from this prefix (this had the "
      "outliers filtered out).")
    ("band", po::value(&global.band)->default_value(-1),
      "Use this band (channel) from input images if more than one. The band count starts "
      "from 1. If not set and more than one band is present, use the first band and print a "
      "warning.")
    ("ip-match-radius", po::value(&global.ip_match_radius)->default_value(0),
      "For mapprojected images, before matching, drop interest points that have no counterpart in the other image within this many pixels (after transforming the interest point to the other image's pixel frame via the georeferences). The default (0) disables this.")
    ("flann-method", po::value(&global.flann_method)->default_value("auto"),
      "Choose the FLANN method for matching interest points. Options: 'kmeans': slower but "
      "deterministic, 'kdtree': faster (up to 6x) but not deterministic (starting with "
      "FLANN 1.9.2). The default ('auto') is to use 'kmeans' for 25,000 features or less "
      "and 'kdtree' otherwise. This does not apply to ORB feature matching.")
    ("left-image-clip", po::value(&global.left_image_clip)->default_value(""),
      "If --left-image-crop-win is used, replaced the left image cropped to that window with this clip.")
    ("right-image-clip", po::value(&global.right_image_clip)->default_value(""),
      "If --right-image-crop-win is used, replaced the right image cropped to that window with this clip.")
    ("accept-provided-mapproj-dem",
      po::bool_switch(&global.accept_provided_mapproj_dem)->default_value(false)->implicit_value(true),
      "Accept the DEM provided on the command line as the one mapprojection was done with, "
      "even if it disagrees with the DEM recorded in the geoheaders of input images.")
    ("allow-different-mapproject-gsd",
      po::bool_switch(&global.allow_different_mapproject_gsd)->default_value(false)->implicit_value(true),
      "Allow the left and right mapprojected images to have different GSD. This is "
      "for backward compatibility, and is not recommended.")
    ("allow-different-gsd-in-correlator-mode",
      po::bool_switch(&global.allow_different_gsd_in_correlator_mode)->default_value(false)->implicit_value(true),
      "Allow the left and right georeferenced images to have different GSD in "
      "correlator mode. Not recommended, as GSD mismatch causes drift in "
      "the disparity.")
    ("ortho-heights",
      po::value(&global.ortho_heights)->default_value(Vector2(g_nan_val, g_nan_val),
      "nan nan"),
      "It is assumed that the left and right input images have been mapprojected onto "
      "surfaces with the provided heights above a datum. The datum is read from the "
      "image geoheaders.")
    ("input-prefix-override",
     po::value(&global.input_prefix_override)->default_value(""),
      "Manually specify a different folder for input files. Needed during parallel stereo.")
    ("output-prefix-override",
     po::value(&global.output_prefix_override)->default_value(""),
      "Override the output prefix with this value. Needed during parallel stereo.")
    ("skip-tile-logs",
     po::bool_switch(&global.skip_tile_logs)->default_value(false)->implicit_value(true),
      "Do not write log files for per-tile runs. Set by parallel_stereo.")

    // For bathymetry correction
    ("left-bathy-mask", po::value(&global.left_bathy_mask),
      "Mask to use for the left image when doing bathymetry. Pixels classified as "
      "water must have non-positive value or be no-data in the mask, while land "
      "pixels must have positive value.")
    ("right-bathy-mask", po::value(&global.right_bathy_mask),
      "Mask to use for the right image when doing bathymetry. See also "
      "left-bathy-mask and --ortho-bathy-mask.")
    ("ortho-bathy-mask", po::value(&global.ortho_bathy_mask),
      "A single georeferenced (orthoimage) land/water mask to use for bathymetry, "
      "instead of the separate --left-bathy-mask and --right-bathy-mask. Each "
      "triangulated point is projected into this mask; if it lands on water the "
      "ray bending is applied. Pixels classified as water must have non-positive "
      "value or be no-data in the mask, while land pixels must have positive value. "
      "Cannot be used together with --left-bathy-mask or --right-bathy-mask.")
    ("bathy-plane", po::value(&global.bathy_plane),
      "Path to a plain-text plane, or a georeferenced water-surface raster (e.g., "
      "from a tide model), approximating the water surface, for "
      "bathymetry correction with underwater terrain. This corrects camera rays passing "
      "through water using Snell's law. If there is one plane per image, use "
      "--bathy-plane-list. Use together with --refraction-index.")
    ("bathy-plane-list", po::value(&global.bathy_plane_list)->default_value(""),
      "Path to a file containing a list of bathy plane files for bathymetry correction, "
      "if more than one. Set one plane file per line. Must specify one plane per input "
      "image, in the same order. Use with --refraction-index.")
    ("refraction-index", po::value(&global.refraction_index)->default_value(0),
      "The index of refraction of water to be used in bathymetry correction. "
      "Must be specified and bigger than 1. This index can be computed with "
      "the refr_index program.")
    ("output-cloud-type", po::value(&global.output_cloud_type)->default_value("all"),
      "When bathymetry correction is used, return only the triangulated cloud of points where the bathymetry correction was applied (option: 'bathy'), where it was not applied (option: 'topo'), or the full cloud (option: 'all'). The default is 'all'.")
    ("stop-after-stats",
      po::bool_switch(&global.stop_after_stats)->default_value(false)->implicit_value(true),
      "Stop after computing stereo statistics. Needed for stereo_dist.")
    ("stereo-dist-mode",
      po::bool_switch(&global.stereo_dist_mode)->default_value(false)->implicit_value(true),
     "In this mode (distributed stereo processing) reuse the stats, expand the left crop "
     "win by padding, auto-compute the right crop win, and skip stereo convergence angle "
     "calculation.")
    ("mapproj-geolocation-uncertainty", po::value(&global.mapproj_geoloc_uncertainty)->default_value(0),
      "For stereo with mapprojected images, set this to be a little larger than the estimated geolocation disagreement (in pixels on the ground) between the two images, for example due to the mapprojection DEM being misregistered with the cameras. This expands the shared region both images are restricted to for processing. This is needed only for the rare case of small overlap (such as thin CaSSIS framelets). If set much larger than needed, the shared region grows to include areas seen in only one image, which can add spurious matches and widen the search range. The default (0) does not expand the region.")
    ;
}

CorrelationDescription::CorrelationDescription():
  po::options_description("Correlation options") {

  StereoSettings& global = stereo_settings();
  (*this).add_options()
    ("prefilter-mode", po::value(&global.pre_filter_mode)->default_value(2),
      "Filter used to prepare images before performing correlation. Used only with the "
      "asp_bm algorithm. Options: 0 (none), 1 (subtracted mean), 2 (LoG).")
    ("prefilter-kernel-width",
      po::value(&global.prefilterKernelWidth)->default_value(1.5),
      "Sigma value for Gaussian kernel used with prefilter modes 1 and 2.")
    ("corr-seed-mode", po::value(&global.seed_mode)->default_value(1),
      "Correlation seed strategy. [0 None, 1 Use low-res disparity from stereo, 2 Use low-res disparity from provided DEM (see disparity-estimation-dem), 3 Use low-res disparity produced by sparse_disp (in development)]")
    ("min-matches", po::value(&global.min_matches)->default_value(-1),
      "The minimum number of interest point matches which must be found to estimate the "
      "search range. If fewer matches are found, the correlation is aborted. This option "
      "is named for consistency with other tools, such as bundle_adjust and jitter_solve. "
      "The default is 20. A value of 0 disables this check. To skip the interest-point-based "
      "search range estimation altogether, set the search range explicitly with "
      "--corr-search.")
    ("min-num-ip", po::value(&global.min_num_ip)->default_value(-1),
      "Alias for --min-matches, kept for backward compatibility. Only one of the two may "
      "be set.")
    ("corr-sub-seed-percent", po::value(&global.seed_percent_pad)->default_value(0.25),
      "Expand the search range by this factor when computing the low-resolution disparity.")
    ("disparity-range-expansion-percent", po::value(&global.disparity_range_expansion_percent)->default_value(20.0),
      "Expand the disparity range estimated from interest points by this percentage before computing the stereo correlation with local epipolar alignment.")
    ("cost-mode", po::value(&global.cost_mode)->default_value(2),
      "Correlation cost metric. [0 Absolute, 1 Squared, 2 Normalized Cross Correlation, 3 Census Transform (SGM only), 4 Ternary Census Transform (SGM only)]")
    ("xcorr-threshold", po::value(&global.xcorr_threshold)->default_value(2.0),
      "L-R vs R-L agreement threshold in pixels. A negative value disables this "
      "check, including for the low-resolution disparity D_sub.")
    ("min-xcorr-level", po::value(&global.min_xcorr_level)->default_value(0),
      "Minimum level to run xcorr check on (SGM only).")
    ("save-left-right-disparity-difference",
      po::bool_switch(&global.save_lr_disp_diff)->default_value(false)->implicit_value(true),
      "Save the discrepancy between left-to-right and right-to-left disparities. See the doc for more info.")

    ("corr-kernel", po::value(&global.corr_kernel)->default_value(Vector2i(21,21),"21 21"),
      "Kernel size used for integer correlator.")
    ("corr-search", po::value(&global.search_range)->default_value(BBox2(0,0,0,0), "auto"),
    "Disparity search range. Will be used to find low-resolution disparity. Specify in format: hmin vmin hmax vmax. The doc has more info.")
    ("max-disp-spread", po::value(&global.max_disp_spread)->default_value(-1.0),
      "If positive, limit the spread of the disparity to this value (horizontally and vertically, centered at the median value). Do not specify together with --corr-search-limit.")

    ("corr-search-limit",
      po::value(&global.corr_search_limit)->default_value(BBox2(0,0,0,0), "auto"),
      "Limit the automatically computed disparity search range to these bounds, specified as: hmin vmin hmax vmax. See also --max-disp-spread.")
    ("ip-filter-using-dem", po::value(&global.ip_filter_using_dem)->default_value(""),
      "Filter as outliers interest point matches whose triangulated height differs by more than given value from the height at the same location for the given DEM. All heights are in meters.  Specify as: '<dem file> <height diff>. Example: 'dem.tif 50.0'.")
    ("elevation-limit", po::value(&global.elevation_limit)->default_value(Vector2(0,0), "auto"),
      "Limit on expected elevation range: Specify as two values: min max.")
    // Note that we count later on the default for lon_lat_limit being BBox2(0,0,0,0).
    ("lon-lat-limit", po::value(&global.lon_lat_limit)->default_value(BBox2(0,0,0,0), "auto"),
      "Limit the triangulated interest points to this longitude-latitude range. The format is: lon_min lat_min lon_max lat_max.")
    ("corr-max-levels", po::value(&global.corr_max_levels)->default_value(5),
      "Max pyramid levels to process when using the integer correlator. (0 is just a single level).")
    // TODO: These parameters are used here, but are only set as filter options.
    //("rm-min-matches", po::value(&global.rm_min_matches)->default_value(60),
    //  "Minimum number of pixels to be matched to keep sample (for filter mode 2).")
    //("rm-threshold", po::value(&global.rm_threshold)->default_value(3),
    // "Maximum distance between samples to be considered still matched (for filter mode 2).")
    ("rm-quantile-percentile",
      po::value(&global.rm_quantile_percentile)->default_value(0.85),
      "Filter out pixels in D_sub where disparity > multiple*quantile.")
    ("rm-quantile-multiple", po::value(&global.rm_quantile_multiple)->default_value(-1),
    "Filter out pixels in D_sub where disparity > multiple*quantile. Set to a positive "
    "value to enable.")
    ("skip-low-res-disparity-comp",
      po::bool_switch(&global.skip_low_res_disparity_comp)->default_value(false)->implicit_value(true),
    "Skip the low-resolution disparity computation. This option is invoked from "
    "parallel_stereo.")
    ("compute-low-res-disparity-only", po::bool_switch(&global.compute_low_res_disparity_only)->default_value(false)->implicit_value(true),
    "Compute only the low-resolution disparity, skip the full-resolution disparity "
    "computation.")
    ("disparity-estimation-dem",
      po::value(&global.disparity_estimation_dem)->default_value(""),
      "The DEM to use in estimating the low-resolution disparity "
      "(when corr-seed-mode is 2).")
    ("disparity-estimation-dem-error",
      po::value(&global.disparity_estimation_dem_error)->default_value(0.0),
      "Error, or uncertainty, in meters, of the disparity estimation DEM.")
    ("disparity-estimation-sample-rate",
      po::value(&global.disparity_estimation_sample_rate)->default_value(1),
      "Use one out of this many samples along each row and column, "
      "for ---corr-seed-mode 2.")
    ("corr-timeout",
      po::value(&global.corr_timeout)->default_value(global.default_corr_timeout),
      "Correlation timeout for an image tile, in seconds.")
    ("stereo-algorithm",
      po::value(&global.stereo_algorithm)->default_value("asp_bm"),
      "Stereo algorithm to use. Options: asp_bm, asp_sgm, asp_mgm, asp_final_mgm, mgm (original author implementation), mgm_multi (multiscale mgm), opencv_sgbm, libelas, msmw, msmw2, and opencv_bm.")
    ("corr-blob-filter", po::value(&global.corr_blob_filter_area)->default_value(0),
      "Filter blobs this size or less in correlation pyramid step.")
    ("corr-tile-size", po::value(&global.corr_tile_size_ovr)->default_value(ASPGlobalOptions::corr_tile_size()),
      "Override the default tile size used for processing.")
    ("sgm-collar-size", po::value(&global.sgm_collar_size)->default_value(512),
      "Extend SGM calculation to this distance to increase accuracy at tile borders.")
    ("sgm-search-buffer", po::value(&global.sgm_search_buffer)->default_value(Vector2i(4,4),"4 4"),
      "Search range expansion for SGM down stereo pyramid levels.  Smaller values are faster, but greater change of blunders.")
    ("corr-memory-limit-mb", po::value(&global.corr_memory_limit_mb)->default_value(5*1024),
      "Keep correlation memory usage (per tile) close to this limit.  Important for SGM/MGM.")
    ("correlator-mode", po::bool_switch(&global.correlator_mode)->default_value(false)->implicit_value(true),
      "Function as an image correlator only (including with subpixel refinement). Assume no cameras, aligned input images, and stop before triangulation, so at filtered disparity.")

    ("stereo-debug", po::bool_switch(&global.stereo_debug)->default_value(false)->implicit_value(true),
      "Write stereo debug images and output.")
  ("local-alignment-debug", po::bool_switch(&global.local_alignment_debug)->default_value(false)->implicit_value(true),
    "Save the results of more intermediate steps when doing local alignment.");

   po::options_description backwards_compat_options("Aliased backwards compatibility options");

  // Do not add default values here. They may override the values set
  // earlier for these variables.
  backwards_compat_options.add_options()
    ("h-kernel", po::value(&global.corr_kernel[0]), "Correlation kernel width.")
    ("v-kernel", po::value(&global.corr_kernel[1]), "Correlation kernel height.")
    ("h-corr-min", po::value(&global.search_range.min()[0]), "Correlation window size min x.")
    ("h-corr-max", po::value(&global.search_range.max()[0]), "Correlation window size max x.")
    ("v-corr-min", po::value(&global.search_range.min()[1]), "Correlation window size min y.")
    ("v-corr-max", po::value(&global.search_range.max()[1]), "Correlation window size max y.");
  (*this).add(backwards_compat_options);
}

SubpixelDescription::SubpixelDescription(): po::options_description("Subpixel options") {

  StereoSettings& global = stereo_settings();
  (*this).add_options()
    ("subpixel-mode", po::value(&global.subpixel_mode)->default_value(1),
      "Subpixel algorithm. [0 None, 1 Parabola, 2 Bayes EM, 3 Affine, "
      "4 Phase Correlation 5 LK, 7 SGM None 8 SGM Linear, 9 SGM Poly4, "
      "10 SGM Cos, 11 SGM Parabola 12 SGM Blend]")
    ("subpix-from-blend", po::bool_switch(&global.subpix_from_blend)->default_value(false)->implicit_value(true),
      "For the input to subpixel, use the -B.tif file instead of the -D.tif file.")
    ("subpixel-kernel", po::value(&global.subpixel_kernel)->default_value(Vector2i(35,35), "35 35"),
      "Kernel size used for subpixel method.")
    ("disable-h-subpixel", po::bool_switch(&global.disable_h_subpixel)->default_value(false)->implicit_value(true),
      "Disable calculation of subpixel in horizontal direction.")
    ("disable-v-subpixel", po::bool_switch(&global.disable_v_subpixel)->default_value(false)->implicit_value(true),
      "Disable calculation of subpixel in vertical direction.")
    ("subpixel-max-levels", po::value(&global.subpixel_max_levels)->default_value(2),
      "Max pyramid levels to process when using the BayesEM refinement. (0 is just a single level).")
    ("phase-subpixel-accuracy", po::value(&global.phase_subpixel_accuracy)->default_value(20),
      "Accuracy to use for mode 4 phase subpixel.  Resolution is 1/this.  Larger values take more time.");


  po::options_description backwards_compat_options("Aliased backwards compatibility options");
  backwards_compat_options.add_options()
    ("subpixel-h-kernel", po::value(&global.subpixel_kernel[0]), "Subpixel kernel width.")
    ("subpixel-v-kernel", po::value(&global.subpixel_kernel[1]), "Subpixel kernel height.");
  (*this).add(backwards_compat_options);
}

FilteringDescription::FilteringDescription(): po::options_description("Filtering options") {
  StereoSettings& global = stereo_settings();
  (*this).add_options()
    ("filter-mode", po::value(&global.filter_mode)->default_value(1),
      "Disparity filter mode. [0 None, 1 Use mean difference to neighbors (invalidates fewer pixels), 2 Use thresholds (invalidates more pixels)]")
    ("rm-half-kernel", po::value(&global.rm_half_kernel)->default_value(Vector2i(5,5), "5 5"),
      "Low confidence pixel removal kernel (half sized). The two values must be "
      "equal and non-negative. For the low-resolution disparity D_sub the "
      "outlier removal uses this value divided by 5.")
    ("max-mean-diff", po::value(&global.max_mean_diff)->default_value(3),
      "Maximum difference between current pixel disparity and mean disparity of neighbors to still keep current disparity (for filter mode 1).")
    ("rm-min-matches", po::value(&global.rm_min_matches)->default_value(60),
      "Minimum number of pixels to be matched to keep sample (for filter mode 2). "
      "Also applied to the low-resolution disparity D_sub.")
    ("rm-threshold", po::value(&global.rm_threshold)->default_value(3),
      "Maximum distance between samples to be considered still matched (for filter "
      "mode 2). Also applied to the low-resolution disparity D_sub.")
    ("rm-cleanup-passes", po::value(&global.rm_cleanup_passes)->default_value(1),
      "Number of passes for cleanup during the post-processing phase.")
    ("enable-fill-holes", po::bool_switch(&global.enable_fill_holes)->default_value(false)->implicit_value(true),
      "Enable filling of holes in disparity using an inpainting method. Obsolete. It is suggested to use instead point2dem's analogous functionality.")
    ("disable-fill-holes", po::bool_switch(&global.disable_fill_holes)->default_value(false)->implicit_value(true),
      "Disable filling of holes using an inpainting method. Ignored and obsolete. To be removed in future versions of the software.")
    ("fill-holes-max-size", po::value(&global.fill_hole_max_size)->default_value(100000),
      "Holes with no more pixels than this number should be filled in.")
    ("edge-buffer-size", po::value(&global.edge_buffer_size)->default_value(-1),
      "Crop to be applied around image borders during filtering. If not set, and "
      "subpixel-mode is between 1 and 6 (inclusive), use the max of two subpixel-kernel "
      "values. Otherwise set to 5.")
    ("erode-max-size", po::value(&global.erode_max_size)->default_value(0),
      "Isolated blobs with no more pixels than this number should be removed.")
    ("median-filter-size", po::value(&global.median_filter_size)->default_value(0),
      "Filter subpixel results with a median filter of this size. Can only be used with texture smoothing.")
    ("texture-smooth-size", po::value(&global.disp_smooth_size)->default_value(0),
      "Kernel size to perform texture aware disparity smoothing with. Can only be used with median smoothing.")
    ("texture-smooth-scale", po::value(&global.disp_smooth_texture)->default_value(0.15),
      "Scaling factor for texture smoothing.  Larger is more smoothing.")
    ("gotcha-disparity-refinement", po::bool_switch(&global.gotcha_disparity_refinement)->default_value(false)->implicit_value(true),
      "Turn on the experimental Gotcha disparity refinement. It refines and overwrites F.tif. See the option 'casp-go-param-file' for customizing its behavior.")
    ("casp-go-param-file", po::value(&global.casp_go_param_file)->default_value(""),
      "The parameter file to use with Gotcha (and in the future other CASP-GO functionality) when invoking the 'gotcha-disparity-refinement' option. The default is to use the file 'share/CASP-GO_params.xml' shipped with ASP.")
    ;

  po::options_description backwards_compat_options("Aliased backwards compatibility options");
  // Do not add default values here. They may override the values set
  // earlier for these variables.
  backwards_compat_options.add_options()
    ("rm-h-half-kern", po::value(&global.rm_half_kernel[0]), "Filter kernel half width.")
    ("rm-v-half-kern", po::value(&global.rm_half_kernel[1]), "Filter kernel half height.");
  (*this).add(backwards_compat_options);
}

TriangulationDescription::TriangulationDescription():
  po::options_description("Triangulation options") {

  StereoSettings& global = stereo_settings();
  (*this).add_options()
    ("universe-center", po::value(&global.universe_center)->default_value("None"),
      "Center from which to measure the universe radius for the purpose of removing outliers. [Camera, Zero (planet center), None]")
    ("near-universe-radius", po::value(&global.near_universe_radius)->default_value(0.0),
      "Radius of inner boundary of universe in meters (remove points with radius smaller than that).")
    ("far-universe-radius", po::value(&global.far_universe_radius)->default_value(0.0),
      "Radius of outer boundary of universe in meters (remove points with radius larger than that).")
    ("min-triangulation-angle", po::value(&global.min_triangulation_angle)->default_value(-1.0),
      "The minimum angle, in degrees, at which rays must meet at a triangulated point to accept this point as valid. It must be positive. The internal default is somewhat less than 1 degree.")
  ("max-valid-triangulation-error",
    po::value(&global.max_valid_triangulation_error)->default_value(0),
      "If positive, points with triangulation error larger than this will be removed from the cloud. Measured in meters.")
    ("bundle-adjust-prefix", po::value(&global.bundle_adjust_prefix),
      "Use the camera adjustments obtained by previously running bundle_adjust with this output prefix.")
    ("propagate-errors", po::bool_switch(&global.propagate_errors)->default_value(false)->implicit_value(true),
      "Propagate the errors from the input cameras to the triangulated point cloud.")
    ("horizontal-stddev",
     po::value(&global.horizontal_stddev)->default_value(Vector2(0, 0), "0 0"),
     "If positive, propagate these left and right camera horizontal ground plane stddev through triangulation. To be used with --propagate-errors.")

    ("position-covariance-factor", po::value(&global.position_covariance_factor)->default_value(1.0),
      "Multiply the satellite position covariances by this number before propagating them to the triangulated point cloud. Applicable only to Maxar(DigitalGlobe) linescan cameras.")
    ("orientation-covariance-factor", po::value(&global.orientation_covariance_factor)->default_value(1.0),
      "Multiply the satellite quaternion covariances by this number before propagating them to the triangulated point cloud. Applicable only to Maxar(DigitalGlobe) linescan cameras.")

    ("unalign-disparity", po::bool_switch(&global.unalign_disparity)->default_value(false)->implicit_value(true),
    "Unalign the F.tif disparity to be between the raw images (before mapprojection or alignment). The result is saved to a file named <output prefix>-unaligned-D.tif.")
    ("num-matches-from-disparity", po::value(&global.num_matches_from_disparity)->default_value(0), "Create a match file with this many points uniformly sampled from the stereo disparity. The matches are between original images (that is, before any alignment or mapprojection). See also num-matches-from-disp-triplets.")
    ("num-matches-from-disp-triplets", po::value(&global.num_matches_from_disp_triplets)->default_value(0),
      "Create a match file with this many points uniformly sampled from the stereo "
      "disparity, while making sure that if there are more than two images, a set of ground "
      "features are represented by matches in at least three of them. See the documentation "
      "for more info.")
    ("point-cloud-rounding-error",
      po::value(&global.point_cloud_rounding_error)->default_value(0.0),
      "How much to round the output point cloud values, in meters (more rounding means less precision but potentially smaller size on disk). The inverse of a power of 2 is suggested. Default: 1/2^10 for Earth and proportionally less for smaller bodies, unless error propagation happens, when it is set by default to 1e-8 meters, to avoid introducing step artifacts in these errors.")
    ("save-double-precision-point-cloud", po::bool_switch(&global.save_double_precision_point_cloud)->default_value(false)->implicit_value(true),
      "Save the final point cloud in double precision rather than bringing the points closer to origin and saving as float (marginally more precision at twice the storage).")

    ("compute-point-cloud-center-only", po::bool_switch(&global.compute_point_cloud_center_only)->default_value(false)->implicit_value(true),
      "Only compute the center of triangulated point cloud and exit.")
    ("skip-point-cloud-center-comp", po::bool_switch(&global.skip_point_cloud_center_comp)->default_value(false)->implicit_value(true),
      "Skip the computation of the point cloud center. This option is invoked from parallel_stereo.")
    ("compute-error-vector", po::bool_switch(&global.compute_error_vector)->default_value(false)->implicit_value(true),
      "Compute the triangulation error vector, not just its length.")
    ("rigorous-rpc-intersect",
      po::bool_switch(&global.rigorous_rpc_intersect)->default_value(false)->implicit_value(true),
      "For RPC cameras, triangulate using the RPC-specific stereo model, which traces "
      "the RPC model rather than intersecting straight rays. By default, the generic "
      "stereo model is used.")
    ("enable-atmospheric-refraction-correction",
      po::bool_switch(&global.enable_atmospheric_refraction_correction)->default_value(false)->implicit_value(true),
      "Enable atmospheric refraction correction for Pleiades linescan cameras. By default, "
      "such a correction is enabled only for WorldView linescan cameras.")
    ("enable-velocity-aberration-correction",
      po::bool_switch(&global.enable_velocity_aberration_correction)->default_value(false)->implicit_value(true),
      "Enable velocity aberration correction for Pleiades linescan cameras. By default, "
      "such a correction is enabled only for WorldView linescan cameras.")
    ;
}

GUIDescription::GUIDescription(): po::options_description("GUI options") {
  StereoSettings& global = stereo_settings();
  (*this).add_options()
    ("grid-cols", po::value(&global.grid_cols)->default_value(std::numeric_limits<int>::max()),
      "Display images as tiles on a grid with this many columns. Default: Use one row.")
    ("window-size", po::value(&global.window_size)->default_value(Vector2i(1200,800),"1200 800"),
      "The width and height of the GUI window in pixels.")
    ("single-window,w", po::bool_switch(&global.single_window)->default_value(false)->implicit_value(true),
      "Show all images in the same window (with a dialog to choose among them) rather than next to each other.")
    ("view-several-side-by-side", po::bool_switch(&global.view_several_side_by_side)->default_value(false)->implicit_value(true),
      "View several images side-by-side, with a dialog to choose which images to show.")
    ("use-georef,g", po::bool_switch(&global.use_georef)->default_value(false)->implicit_value(true),
      "Plot the images in the projected coordinate system given by the georeference of the images.")
    ("hillshade", po::bool_switch(&global.hillshade)->default_value(false)->implicit_value(true),
      "Interpret the input images as DEMs and hillshade them.")
    ("color-hillshade", po::bool_switch(&global.color_hillshade)->default_value(false)->implicit_value(true),
      "Interpret the input images as DEMs, and apply both colorize and "
      "hillshade. The color range can be adjusted with --min and --max. Also "
      "available from the View menu.")

    ("hillshade-azimuth", po::value(&global.hillshade_azimuth)->default_value(300),
      "The azimuth value when showing hillshaded or colorized hillshaded images.")
    ("hillshade-elevation", po::value(&global.hillshade_elevation)->default_value(20),
      "The elevation value when showing hillshaded or colorized hillshaded images.")
    ("lowest-resolution-subimage-num-pixels", po::value(&global.lowest_resolution_subimage_num_pixels)->default_value(-1),
      "When building a pyramid of lower-resolution versions of an image, the coarsest image will have no more than this many pixels. If not set, it will internally default to 1000 x 1000. This is increased to 10000 x 10000 when loading .nvm files or with the --preview option.")
    ("view-matches", po::bool_switch(&global.view_matches)->default_value(false)->implicit_value(true),
      "Locate and display the interest point matches for a stereo pair.")
    ("match-file", po::value(&global.match_file)->default_value(""),
      "Display this match file instead of looking one up based on existing conventions (implies --view-matches).")
    ("gcp-file", po::value(&global.gcp_file)->default_value(""),
      "Display the GCP pixel coordinates for this GCP file (implies --view-matches).")
    ("gcp-sigma", po::value(&global.gcp_sigma)->default_value(1.0),
      "The sigma (uncertainty, in meters) to use for the GCPs. A smaller sigma suggests "
      "a more accurate GCP. See also option --fix-gcp-xyz in bundle adjustment.")
    ("dem-file", po::value(&global.dem_file)->default_value(""),
      "Use this DEM when creating GCP from images.")
      ("hide-all", po::bool_switch(&global.hide_all)->default_value(false)->implicit_value(true),
      "Start with all images turned off (if all images are in the same window, useful with a large number of images).")
    ("delete-temporary-files-on-exit", po::bool_switch(&global.delete_temporary_files_on_exit)->default_value(false)->implicit_value(true),
      "Delete any subsampled and other files created by the GUI when exiting.")
    ("pyramid-cache-dir", po::value(&global.pyramid_cache_dir)->default_value(""),
      "Store the image pyramids (overviews) in this directory, rather than in a .ovr "
      "file next to each input image.")
    ("create-image-pyramids-only", po::bool_switch(&global.create_image_pyramids_only)->default_value(false)->implicit_value(true),
      "Without starting the GUI, build multi-resolution pyramids for the inputs, to be able to load them fast later.")
    ("pairwise-matches", po::bool_switch(&global.pairwise_matches)->default_value(false)->implicit_value(true), "Show images side-by-side. If just two of them are selected, load their corresponding match file, determined by the output prefix. Also accessible from the menu.")
    ("pairwise-clean-matches", po::bool_switch(&global.pairwise_clean_matches)->default_value(false)->implicit_value(true), "Same as --pairwise-matches, but use *-clean.match files.")
    ("nvm", po::value(&global.nvm)->default_value(""),
      "Load this .nvm file having interest point matches. See also --nvm-no-shift. "
      "The rig_calibrator program can create such files. This option implies "
      "--pairwise-matches, --preview, and a larger value of "
      "--lowest-resolution-subimage-num-pixels.")
    ("nvm-no-shift", po::bool_switch(&global.nvm_no_shift)->default_value(false)->implicit_value(true),
      "Assume that the image features in the input nvm file were saved without "
      "being shifted to be relative to the optical center of the camera.")
    ("isis-cnet", po::value(&global.isis_cnet)->default_value(""),
      "Load a control network having interest point matches from this binary file "
      "in the ISIS jigsaw format. See also --nvm.")
    ("zoom-proj-win", po::value(&global.zoom_proj_win)->default_value(BBox2(0,0,0,0), ""),
      "Zoom to this proj win on startup. It is assumed that the images are georeferenced. Also accessible from the View menu. This implies --zoom-all-to-same-region.")
    ("zoom-all-to-same-region",
     po::bool_switch(&global.zoom_all_to_same_region)->default_value(false)->implicit_value(true),
     "Zoom all images to same region. Also accessible from the View menu.")
    ("csv-format", po::value(&global.csv_format_str)->default_value(""), asp::csv_opt_caption().c_str())
    ("csv-srs", po::value(&global.csv_srs)->default_value(""), "The PROJ or WKT string to use to interpret the entries in a CSV file. If not specified, try to use the --datum option.")
    ("csv-datum", po::value(&global.csv_datum)->default_value(""), "The datum to use when plotting a CSV file.")
    ("preview", po::bool_switch(&global.preview)->default_value(false)->implicit_value(true),
      "Load and display the images one at a time. The 'n' and 'p' keys can be used to cycle through them.")
    ("min", po::value(&global.min)->default_value(g_nan_val),
      "Value corresponding to 'coldest' color in the color map, when "
      "using --colorize or --colorbar, and plotting CSV data. Also used "
      "to manually set the minimum value in grayscale images. If not set, "
      "use the dataset minimum for color images, and estimate the minimum "
      "for grayscale images.")
    ("max", po::value(&global.max)->default_value(g_nan_val),
      "Value corresponding to the 'hottest' color in the color map, when "
      "using --colorize or --colorbar, and plotting CSV data. Also used "
      "to manually set the maximum value in grayscale images. If not set, "
      "use the dataset maximum for color images, and estimate the maximum "
      "for grayscale images.")
    ("plot-point-radius", po::value(&global.plot_point_radius)->default_value(2),
      "When plotting points from CSV files, let each point be drawn as a filled ball with this radius, in pixels.")
    ("font-size", po::value(&global.font_size)->default_value(9),
      "Set the font size.")
    ("background", po::value(&global.background)->default_value("black"),
      "Set the color of the display canvas behind and around the images "
      "(for example, 'black', 'white', or a hex value such as '#202020').")
    ("output-image", po::value(&global.output_image)->default_value(""),
      "Instead of showing the interactive GUI, render the images (with the "
      "current layout, colorization, hillshading, and background) to this "
      "file and exit. No window is created, so this works over a remote "
      "connection.")
    ("no-georef",
      po::bool_switch(&global.no_georef)->default_value(false)->implicit_value(true),
      "Do not use georeference information when displaying the data, even when it exists.")
      ;
}

// Options for stereo_parse
ParseDescription::ParseDescription(): po::options_description("stereo_parse options") {
  StereoSettings& global = stereo_settings();
  (*this).add_options()
  ("parallel-tile-size",
    po::value(&global.parallel_tile_size)->default_value(Vector2i(0,0),"0 0"),
    "Create tiles with these dimensions that are needed for parallel_stereo. Skip the "
    "tiles that, after being padded, do not contain valid disparities.")
  ("stereo-dist-tile-params",
    po::value(&global.stereo_dist_tile_params)->default_value(Vector2i(0,0),"0 0"),
    "Create the list of tiles with padding, in left image pixel units, that cover the "
    "region of overlap of left and right mapprojected images. Specify as two positive "
    "integers, having the tile size and padding, without quotes. Square tiles are "
    "assumed. The tile size is without taking into account the padding. For use with the "
    "stereo_dist distributed processing program. The list will be written to <output "
    "prefix>-distTileList.txt.")
  ("tile-at-location", po::value(&global.tile_at_loc)->default_value(""),
    "Find the tile in the current parallel_stereo run which generated the DEM portion "
    "having this lon-lat-height location. Specify as a string in quotes: 'lon lat "
    "height'. Use this option with stereo_parse and the rest of options used in "
    "parallel_stereo, including cameras, output prefix, etc. (except for those needed for "
    "tiling and parallelization). This does not work with mapprojected images.")
  ;
}

// Options for parallel_stereo. These are not used by the stereo
// executables, but accept them quietly so that when stereo_gui or
// stereo_parse is invoked with a parallel_stereo command it would
// not fail. Later, if parallel_stereo is invoked from stereo_gui,
// these will be passed on.
ParallelDescription::ParallelDescription(): po::options_description("parallel_stereo options") {
  StereoSettings& global = stereo_settings();
  (*this).add_options()
    ("nodes-list", po::value(&global.nodes_list)->default_value(""),
      "The list of computing nodes, one per line. If not provided, run on the local machine.")
    ("ssh", po::value(&global.ssh)->default_value(""),
      "Specify the path to an alternate version of the ssh tool to use.")
    ("processes", po::value(&global.processes)->default_value(-1),
      "The number of processes to use per node.")
    ("threads-multiprocess", po::value(&global.threads_multi)->default_value(-1),
      "The number of threads to use per process when running multiple processes.")
    ("threads-singleprocess",po::value(&global.threads_single)->default_value(-1),
      "The number of threads to use when running a single process (stereo_pprc and stereo_fltr).")
    ("entry-point,e", po::value(&global.entry_point)->default_value(0),
      "Stereo Pipeline entry point (an integer from 0-5).")
    ("stop-point", po::value(&global.stop_point)->default_value(6),
      "Stereo Pipeline stop point (an integer from 1-6). Stop before this step.")
    ("job-size-w", po::value(&global.job_size_w)->default_value(2048),
      "Pixel width of input image tile for a single process.")
    ("job-size-h", po::value(&global.job_size_h)->default_value(2048),
      "Pixel height of input image tile for a single process.")
    ("sparse-disp-options", po::value(&global.sparse_disp_options)->default_value(""),
      "Options to pass directly to sparse_disp. Use quotes around this string.")
    ("prev-run-prefix", po::value(&global.prev_run_prefix)->default_value(""),
      "Start at the triangulation stage while reusing the data from this prefix.")
    ("parallel-options", po::value(&global.parallel_options)->default_value(""),
      "Options to pass directly to GNU Parallel. Use quotes around this string.");
}

UndocOptsDescription::UndocOptsDescription():
  po::options_description("Undocumented options") {
  StereoSettings& global = stereo_settings();
  (*this).add_options()
    ("trans-crop-win", po::value(&global.trans_crop_win)->default_value(BBox2i(0, 0, 0, 0), "xoff yoff xsize ysize"), "Left image crop window in respect to L.tif. This is an internal option. [default: use the entire image].")
    ("attach-georeference-to-lowres-disparity", po::bool_switch(&global.attach_georeference_to_lowres_disparity)->default_value(false)->implicit_value(true),
      "If input images are georeferenced, make D_sub and D_sub_spread georeferenced.");
}

// This handles options which are not in stereo_settings(), but
// rather in 'opt'. So they are not config options set in
// stereo.default but only command-line options.
void addAspGlobalOptions(boost::program_options::options_description & description,
                          ASPGlobalOptions & opt) {
  description.add_options()
    ("session-type,t", po::value(&opt.stereo_session),
      "Select the stereo session type to use for processing. "
      "Usually the program can select this automatically by the file extension, "
      "except for XML cameras. See the doc for options.")
    ("stereo-file,s", po::value(&opt.stereo_default_filename)->default_value("./stereo.default"),
      "Explicitly specify the stereo.default file to use.");
}

po::options_description generate_config_file_options(vw::GdalWriteOptions& opt) {

  po::options_description cfg_options;
  cfg_options.add(vw::GdalWriteOptionsDescription(opt));
  cfg_options.add(PreProcessingDescription());
  cfg_options.add(CorrelationDescription());
  cfg_options.add(SubpixelDescription());
  cfg_options.add(FilteringDescription());
  cfg_options.add(TriangulationDescription());
  cfg_options.add(GUIDescription());
  cfg_options.add(ParseDescription());
  cfg_options.add(ParallelDescription());
  cfg_options.add(UndocOptsDescription());

  return cfg_options;
}

// TODO(oalexan1): More settings from validateStereoOptions() that only need
// stereo_settings() should be validated here.
void StereoSettings::validate() {
  using namespace boost::algorithm;

  to_lower(alignment_method);
  trim(alignment_method);
  VW_ASSERT(alignment_method == "none"       || alignment_method == "homography" ||
              alignment_method == "epipolar" || alignment_method == "affineepipolar" ||
              alignment_method == "local_epipolar",
              ArgumentErr() << "\"" <<  alignment_method
              << "\" is not a valid option for alignment-method.");

  to_lower(universe_center);
  trim(universe_center);
  VW_ASSERT(universe_center == "camera" || universe_center == "zero" ||
              universe_center == "none",
              ArgumentErr() << "\"" << universe_center
              << "\" is not a valid option for universe_center.");

  // Must have not have both ip per image and ip per tile set
  if (asp::stereo_settings().ip_per_image > 0 &&
      asp::stereo_settings().ip_per_tile > 0)
    vw::vw_throw(vw::ArgumentErr()
      << "Cannot set both --ip-per-image and --ip-per-tile.\n");

  // min-matches and min-num-ip are alternative names for the same thing. Resolve
  // them into min_matches. They default to -1 ("not set"), so a user can
  // explicitly request 0 (no minimum) without it being confused with the
  // default. Only one may be set. If neither is set, use the default of 20.
  if (min_matches >= 0 && min_num_ip >= 0)
    vw::vw_throw(vw::ArgumentErr()
      << "Cannot set both --min-matches and --min-num-ip. They are alternative "
      << "names for the same option.\n");
  if (min_num_ip >= 0)
    min_matches = min_num_ip;
  if (min_matches < 0)
    min_matches = 20;

  // The low-confidence pixel removal kernel must be square and non-negative.
  // Only the x component is used for the low-resolution disparity D_sub.
  if (rm_half_kernel[0] != rm_half_kernel[1] || rm_half_kernel[0] < 0)
    vw::vw_throw(vw::ArgumentErr()
      << "The value of --rm-half-kernel must have two equal non-negative "
      << "entries.\n");
}

void StereoSettings::write_copy(int argc, char *argv[],
                                std::string const& input_file,
                                std::string const& output_file) const {

  std::ifstream in(input_file.c_str());
  std::ofstream out(output_file.c_str());

  // Write some log information
  out << "# ASP stereo configuration copy" << "\n";
  out << "# " << current_posix_time_string() << "\n";
  out << "# > ";
  for (int i = 0; i < argc; i++) {
    if (i)
      out << " ";
    out << std::string(argv[i]);
  }
  out << "\n\n";

  out << in.rdbuf();
  in.close();
  out.close();
}

bool StereoSettings::is_search_defined() const {
  return !(search_range.min() == Vector2() && search_range.max() == Vector2());
}

} // end namespace asp
