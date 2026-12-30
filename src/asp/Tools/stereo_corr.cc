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

/// \file stereo_corr.cc
///

#include <asp/Algorithms/DisparityProcessing.h>
#include <asp/Core/DemDisparity.h>
#include <asp/Algorithms/InterestPointMatching.h>
#include <asp/Algorithms/IpMatchingAlgs.h>
#include <asp/Algorithms/LocalAlignment.h>
#include <asp/Core/StereoSettings.h>
#include <asp/Sessions/StereoSession.h>
#include <asp/Tools/stereo.h>
#include <asp/Core/Macros.h>
#include <asp/Core/EnvUtils.h>
#include <asp/Core/FileUtils.h>
#include <asp/Core/AspLog.h>

#include <vw/Stereo/CorrelationView.h>
#include <vw/Stereo/CostFunctions.h>
#include <vw/Stereo/SGM.h>
#include <vw/Stereo/DisparityMap.h>
#include <vw/Core/StringUtils.h>
#include <vw/InterestPoint/MatcherIO.h>
#include <vw/Stereo/Correlation.h>
#include <vw/Core/Stopwatch.h>
#include <vw/FileIO/DiskImageView.h>
#include <vw/FileIO/EnvUtils.h>
#include <vw/Cartography/GeoReferenceUtils.h>

#include <xercesc/util/PlatformUtils.hpp>

using namespace vw;

namespace asp {

typedef vw::ImageViewRef<vw::PixelMask<vw::Vector2f>> DispImageRef;

/// Returns the properly cast cost mode type
vw::CostFunctionType get_cost_mode_value() {
  switch(stereo_settings().cost_mode) {
  case 0: return vw::ABSOLUTE_DIFFERENCE;
  case 1: return vw::SQUARED_DIFFERENCE;
  case 2: return vw::CROSS_CORRELATION;
  case 3: return vw::CENSUS_TRANSFORM;
  case 4: return vw::TERNARY_CENSUS_TRANSFORM;
  default: 
    vw_throw(ArgumentErr() << "Unknown value " << stereo_settings().cost_mode
             << " for cost-mode.\n");
  };
}

/// Determine the proper subpixel mode to be used with SGM correlation
SemiGlobalMatcher::SgmSubpixelMode get_sgm_subpixel_mode() {

  switch(stereo_settings().subpixel_mode) {
  case  7: return SemiGlobalMatcher::SUBPIXEL_NONE;
  case  8: return SemiGlobalMatcher::SUBPIXEL_LINEAR;
  case  9: return SemiGlobalMatcher::SUBPIXEL_POLY4;
  case 10: return SemiGlobalMatcher::SUBPIXEL_COSINE;
  case 11: return SemiGlobalMatcher::SUBPIXEL_PARABOLA;
  case 12: return SemiGlobalMatcher::SUBPIXEL_LC_BLEND;
  default: return SemiGlobalMatcher::SUBPIXEL_NONE; // This includes stereo_rfne subpixel modes
  };
}

// Return true if the disparity has at least one valid pixel
bool hasValidDisp(DispImageRef const& disp) {
  ImageView<PixelMask<Vector2f>> disp_copy = disp;
  for (int col = 0; col < disp_copy.cols(); col++) {
    for (int row = 0; row < disp_copy.rows(); row++) {
      if (is_valid(disp_copy(col, row)))
        return true;
    }
  }
  return false;
}

// Read the search range from D_sub, and scale it to the full image
// - Throws if no valid disparity data was read in from D_sub
void read_search_range_from_D_sub(vw::ImageView<vw::PixelMask<vw::Vector2f>> const& sub_disp,
                                  vw::Vector2 const& upsample_scale,
                                  bool verbose) {

  // No D_sub is generated or should be used for seed mode 0.
  if (stereo_settings().seed_mode == 0)
    return;

  BBox2 search_range = vw::get_disparity_range(sub_disp);
  if (search_range.fully_empty())
    vw_throw(ArgumentErr() << "D_sub view did not contain any valid data!");

  search_range.min() = floor(elem_prod(search_range.min(), upsample_scale));
  search_range.max() = ceil (elem_prod(search_range.max(), upsample_scale));
  
  // If the width or height of the box is 0, expand it a bit, otherwise
  // VisionWorkbench will think it is empty and print it with no width or height.
  if (search_range.min().x() == search_range.max().x()) {
    search_range.min().x() -= 0.5;
    search_range.max().x() += 0.5;
  }
  if (search_range.min().y() == search_range.max().y()) {
    search_range.min().y() -= 0.5;
    search_range.max().y() += 0.5;
  } 
  
  stereo_settings().search_range = search_range;
  
  // This ensures the search range is not printed in the D_sub log but not in the 
  // full res correlation log, where it will be printed again anyway right before
  // correlation starts.
  if (verbose)
    vw_out() << "\t--> Full-res search range based on D_sub: " << search_range << "\n";
}

/// Produces the low-resolution disparity file D_sub
void produce_lowres_disparity(ASPGlobalOptions & opt) {

  // Set up handles to read the input images
  DiskImageView<vw::uint8> Lmask(opt.in_prefix + "-lMask.tif"),
    Rmask(opt.in_prefix + "-rMask.tif");

  DiskImageView<PixelGray<float>> left_sub (opt.in_prefix + "-L_sub.tif"),
    right_sub(opt.in_prefix + "-R_sub.tif");

  DiskImageView<uint8> left_mask_sub (opt.in_prefix+"-lMask_sub.tif"),
    right_mask_sub(opt.in_prefix+"-rMask_sub.tif");

  Vector2 downsample_scale(double(left_sub.cols()) / double(Lmask.cols()),
                           double(left_sub.rows()) / double(Lmask.rows()));

  double mean_scale = (downsample_scale[0] + downsample_scale[1]) / 2.0;

  // Compute the initial search range in the subsampled image
  BBox2 search_range(floor(elem_prod(downsample_scale, stereo_settings().search_range.min())),
                     ceil(elem_prod(downsample_scale, stereo_settings().search_range.max())));

  vw::CorrelationAlgorithm stereo_alg
    = asp::stereo_alg_to_num(stereo_settings().stereo_algorithm);

  std::string d_sub_file = opt.in_prefix + "-D_sub.tif";
  std::string spread_file = opt.in_prefix + "-D_sub_spread.tif";

  if (stereo_settings().seed_mode != 3 && fs::exists(spread_file)) {
    // Wipe any potentially old spread file, unless seed_mode is 3, when 
    // sparse_disp does the work.
    fs::remove(spread_file);
  }

  if (stereo_settings().seed_mode == 1) {

    // D_sub respects the user's --xcorr-threshold, including a negative
    // value, which disables the left-right cross-check (forward-only).
    // Previously this was forced to a minimum of 2 for D_sub.

    // Use low-res correlation to get the low-res disparity
    Vector2 expansion(search_range.width(), search_range.height());
    expansion *= stereo_settings().seed_percent_pad / 2.0f;
    // Expand by the user selected amount. Default is 25%.
    search_range.min() -= expansion;
    search_range.max() += expansion;

    //VW_OUT(DebugMessage,"asp") << "D_sub search range: " << search_range << " px\n";
    vw_out() << "D_sub search range: " << search_range << " px\n";
    vw::CostFunctionType cost_mode = get_cost_mode_value();
    Vector2i kernel_size  = stereo_settings().corr_kernel;
    int corr_timeout      = 5*stereo_settings().corr_timeout; // 5x, so try hard
    // Half kernel size used by CorrelationView for low-confidence pixel
    // removal at each pyramid level of the low-resolution disparity D_sub.
    // This is the same --rm-half-kernel option that controls the
    // full-resolution disparity filtering. Its default (5 5) matches the
    // value previously hard-coded here, so this is non-breaking. Set
    // --rm-half-kernel 0 0 to turn off this removal. Only the x component
    // is used, as the kernel is square here.
    const int rm_half_kernel = stereo_settings().rm_half_kernel[0];
    double seconds_per_op = 0.0;
    if (corr_timeout > 0)
      seconds_per_op = calc_seconds_per_op(cost_mode, kernel_size);

    SemiGlobalMatcher::SgmSubpixelMode sgm_subpixel_mode = get_sgm_subpixel_mode();
    Vector2i sgm_search_buffer = stereo_settings().sgm_search_buffer;
    
    ImageView<PixelMask<float>> * lr_disp_diff = NULL;
    Vector2i region_ul = Vector2i(0, 0);

    int blob_filter_area = stereo_settings().corr_blob_filter_area * mean_scale;
    if (stereo_settings().rm_quantile_multiple > 0.0) {
      // Don't combine blob filtering with quantile filtering
      blob_filter_area = 0;
    }

    // Process the entire D_sub in memory as it is small enough
    int collar_size = 0; // Since there won't be tiles as the all the processing is done at once
    vw::vw_out() << "Computing the low-resolution disparity.\n";
    // Use here a stop watch, as this takes forever.
    vw::Stopwatch sw;
    sw.start();
    ImageView<PixelMask<Vector2f>> d_sub =
      vw::pyramid_correlate
      (// Compute image correlation using the PyramidCorrelationView class
       left_sub, right_sub, left_mask_sub, right_mask_sub,
       vw::PREFILTER_LOG, stereo_settings().prefilterKernelWidth,
       search_range, kernel_size, cost_mode, corr_timeout, seconds_per_op, 
       stereo_settings().xcorr_threshold, stereo_settings().min_xcorr_level,
       rm_half_kernel, stereo_settings().corr_max_levels, stereo_alg, 
       collar_size, sgm_subpixel_mode, sgm_search_buffer, stereo_settings().corr_memory_limit_mb,
       blob_filter_area, lr_disp_diff, region_ul, stereo_settings().stereo_debug);

    if (stereo_settings().rm_quantile_multiple <= 0.0) {
      // Filter D_sub using thresholds (the default). As of build 2026/6 the
      // pixel threshold and rejection fraction come from --rm-threshold and
      // --rm-min-matches (previously these were scaled by 2/3 and 0.5/0.6 for
      // D_sub). The half-kernel is --rm-half-kernel divided by 5, because
      // D_sub is low-resolution and needs a smaller window than the
      // full-resolution disparity (filtered in stereo_fltr). With the default
      // --rm-half-kernel of 5 this is a half-kernel of 1 (the historical
      // value); a value below 5 gives 0, which disables this removal for
      // D_sub. Integer division, so the half-kernel is always an integer.
      int dsub_half_kernel = stereo_settings().rm_half_kernel.x() / 5;
      if (dsub_half_kernel > 0) // a zero half-kernel disables this removal
        d_sub = rm_outliers_using_thresh(d_sub, dsub_half_kernel, dsub_half_kernel,
                                         stereo_settings().rm_threshold,
                                         stereo_settings().rm_min_matches/100.0);
    } else {
      // Filter D_sub using quantiles
      d_sub = rm_outliers_using_quantiles
        (d_sub, stereo_settings().rm_quantile_percentile,
         stereo_settings().rm_quantile_multiple);
    }

    vw_out() << "Writing: " << d_sub_file << std::endl;
    vw::block_write_gdal_image
      (// Write to disk
       d_sub_file, d_sub, opt,
       TerminalProgressCallback("asp", "\t--> Low-resolution disparity:"));
    // Check elapsed time
    sw.stop();
    vw_out() << "Low-resolution disparity computation took " << sw.elapsed_seconds() << " s.\n";

    // Read D_sub back from disk, filter it, and write it back.
    // Avoid the pinhole session as that one has no datum which we need.
    // Avoid the correlator mode as then there are no cameras.
    if (stereo_settings().outlier_removal_params[0] < 100.0 &&
        opt.session->have_datum()                           &&
        !stereo_settings().correlator_mode) {
      
      vw::TransformPtr tx_left = opt.session->tx_left();
      vw::TransformPtr tx_right = opt.session->tx_right();
      boost::shared_ptr<vw::CameraModel> left_camera_model, right_camera_model;
      opt.session->camera_models(left_camera_model, right_camera_model);
      const bool use_sphere_for_non_earth = true;
      vw::Datum datum = opt.session->get_datum(left_camera_model.get(),
                                               use_sphere_for_non_earth);
      
      asp::filter_D_sub(opt, tx_left, tx_right,
                        left_camera_model, right_camera_model, datum, d_sub_file,
                        stereo_settings().outlier_removal_params);
    }

    if (stereo_settings().max_disp_spread > 0.0)
      asp::dispSpreadFilterIO(opt, d_sub_file, stereo_settings().max_disp_spread);
    
  } else if (stereo_settings().seed_mode == 2) {

    // Use a DEM to get the low-res disparity
    boost::shared_ptr<vw::CameraModel> left_camera_model, right_camera_model;
    opt.session->camera_models(left_camera_model, right_camera_model);
    vw::TransformPtr tx_left = opt.session->tx_left();
    vw::TransformPtr tx_right = opt.session->tx_right();
    produce_dem_disparity(opt, tx_left, tx_right, left_camera_model, right_camera_model, 
                          opt.session->name());
    
  } else if (stereo_settings().seed_mode == 3) {
    // D_sub is already generated by now by sparse_disp
  }

  // Read this to print some text while still in low-res disparity
  // computation mode.  Next time we call this it will be per
  // individual tile so it will go to different log files.
  if (stereo_settings().seed_mode > 0) {
    bool verbose = true;
    ImageView<PixelMask<Vector2f>> sub_disp;
    vw::Vector2 upsample_scale;
    load_D_sub_and_scale(opt.out_prefix, d_sub_file, sub_disp, upsample_scale);
    try {
      read_search_range_from_D_sub(sub_disp, upsample_scale, verbose);
    }
    catch(const std::exception &e) {
      vw_out() << e.what() << std::endl;
    }
  }

} // End produce_lowres_disparity

// TODO(oalexan1): move this to InterestPointMatching.cc
BBox2 get_search_range_from_ip_hists(vw::Histogram const& hist_x,
                                     vw::Histogram const& hist_y,
                                     double edge_discard_percentile,
                                     double search_scale) {

  const double min_percentile = edge_discard_percentile;
  const double max_percentile = 1.0 - edge_discard_percentile;

  const Vector2 FORCED_EXPANSION = Vector2(30,2); // Must expand range by at least this much
  size_t min_bin_x = hist_x.get_percentile(min_percentile);
  size_t min_bin_y = hist_y.get_percentile(min_percentile);
  size_t max_bin_x = hist_x.get_percentile(max_percentile);
  size_t max_bin_y = hist_y.get_percentile(max_percentile);
  Vector2 search_min(hist_x.get_bin_center(min_bin_x), hist_y.get_bin_center(min_bin_y));
  Vector2 search_max(hist_x.get_bin_center(max_bin_x), hist_y.get_bin_center(max_bin_y));
  Vector2 search_center = (search_max + search_min) / 2.0;
  Vector2 d_min = search_min - search_center; // TODO: Make into a bbox function!
  Vector2 d_max = search_max - search_center;

  // Enforce a minimum expansion on the search range in each direction
  Vector2 min_expand = d_min*search_scale;
  Vector2 max_expand = d_max*search_scale;

  for (int i = 0; i < 2; ++i) {
    if (min_expand[i] > -1*FORCED_EXPANSION[i])
      min_expand[i] = -1*FORCED_EXPANSION[i];
    if (max_expand[i] < FORCED_EXPANSION[i])
      max_expand[i] = FORCED_EXPANSION[i];
  }
  
  search_min = search_center + min_expand;
  search_max = search_center + max_expand;

  Vector2 search_minI(floor(search_min[0]), floor(search_min[1])); // Round outwards
  Vector2 search_maxI(ceil (search_max[0]), ceil (search_max[1]));

  return BBox2(search_minI, search_maxI);
}

/// Use existing interest points to compute a search range, when --seed-mode is 1.
BBox2 approximate_search_range(ASPGlobalOptions & opt, std::string const& match_filename) {

  vw_out() << "\t--> Using interest points to determine search window.\n";
  std::vector<vw::InterestPoint> in_left_ip, in_right_ip, matched_left_ip, matched_right_ip;

  // The interest points must have been created outside this function
  if (!fs::exists(match_filename))
    vw_throw(ArgumentErr() << "Missing IP file: " << match_filename);
  
  vw_out() << "\t    * Loading match file: " << match_filename << "\n";
  vw::read_match_file(match_filename, in_left_ip, in_right_ip, stereo_settings().matches_as_txt);

  // TODO(oalexan1): Add here filter_ip_using_cameras, but take into account
  // that the datum may not exist!

  // TODO(oalexan1): Add filter ip using reprojection error!
  
  // Align the ip, so go ip between left.tif and right.tif to ones between
  // L.tif and R.tif. If the matches are already between L.tif and R.tif
  // then do nothing.
  // TODO(oalexan1): Having this as a special case is annoying. Do something about this.
  bool matches_as_txt = stereo_settings().matches_as_txt;
  std::string aligned_match_file = vw::match_filename(opt.in_prefix, "L.tif", "R.tif",
                                                      matches_as_txt);
  if (match_filename != aligned_match_file)
    align_ip(opt.session->tx_left(), opt.session->tx_right(), in_left_ip, in_right_ip);
  
  // Camera models
  boost::shared_ptr<vw::CameraModel> left_camera_model, right_camera_model;
  opt.session->camera_models(left_camera_model, right_camera_model);

  // Filter out IPs which fall outside the specified elevation range
  // TODO(oalexan1): This must go to stereo_pprc.
  if (!stereo_settings().correlator_mode && opt.session->have_datum()) {
    bool use_sphere_for_non_earth = true;
    vw::Datum datum = opt.session->get_datum(left_camera_model.get(),
                                             use_sphere_for_non_earth);
    // Set up the transforms before the call to avoid indeterminate behavior
    auto tx_left = opt.session->tx_left(); 
    auto tx_right = opt.session->tx_right();
    asp::filter_ip_by_lonlat_and_elevation(tx_left, tx_right, 
                                           left_camera_model.get(),
                                           right_camera_model.get(),
                                           datum, in_left_ip, in_right_ip,
                                           stereo_settings().elevation_limit,
                                           stereo_settings().lon_lat_limit,
                                           matched_left_ip, matched_right_ip);
  } else {
    // No cameras in this mode
    matched_left_ip = in_left_ip;
    matched_right_ip = in_right_ip;
  }

  // TODO(oalexan1): Consider adding filter_ip_using_cameras().
  // Note that D_sub later on already filters based on cameras.
  Vector2 disp_params = stereo_settings().outlier_removal_params;
  bool quiet = false;
  if (disp_params[0] < 100.0)
    asp::filter_ip_by_disparity(disp_params[0], disp_params[1], quiet,
                                matched_left_ip, matched_right_ip); 

  // Filter ip using DEM
  if (stereo_settings().ip_filter_using_dem != "" &&
      !stereo_settings().correlator_mode          &&
      opt.session->have_datum()) {
    auto tx_left = opt.session->tx_left();
    auto tx_right = opt.session->tx_right();
    ip_filter_using_dem(stereo_settings().ip_filter_using_dem,  
                        tx_left, tx_right,
                        left_camera_model, right_camera_model,  
                        matched_left_ip,  matched_right_ip);
  }
  
  // Quit if we don't have the requested number of IP.
  if (static_cast<int>(matched_left_ip.size()) < stereo_settings().min_matches)
    vw_throw(ArgumentErr() << "Number of IPs left after filtering is "
             << matched_left_ip.size()
             << " which is less than the required amount of "
             << stereo_settings().min_matches << ". Aborting stereo_corr.\n"
             << " - Consider removing the run directory and restarting stereo,\n"
             << "   while setting --ip-per-tile 200 or some other larger number.\n"
             << " - Consider decreasing --min-matches to accept these matches.\n"
             << " - To skip this interest-point-based search range estimation,\n"
             << "   set the search range explicitly with --corr-search.\n"
             << " - Check if your input images are similar enough in illumination\n"
             << "   and if they have enough overlap.\n");
  
  // Find search window based on interest point matches
  size_t num_ip = matched_left_ip.size();
  vw_out(InfoMessage, "asp") << "Estimating search range with " 
                             << num_ip << " interest points.\n";

  // Record the disparities for each point pair
  const double BIG_NUM   =  99999999;
  const double SMALL_NUM = -99999999;
  std::vector<double> dx, dy;
  double min_dx = BIG_NUM, max_dx = SMALL_NUM,
    min_dy = BIG_NUM, max_dy = SMALL_NUM;
  for (size_t i = 0; i < num_ip; i++) {
    
    double diffX = matched_right_ip[i].x - matched_left_ip[i].x;
    double diffY = matched_right_ip[i].y - matched_left_ip[i].y;
    dx.push_back(diffX);
    dy.push_back(diffY);
    if (diffX < min_dx) min_dx = diffX;
    if (diffY < min_dy) min_dy = diffY;
    if (diffX > max_dx) max_dx = diffX;
    if (diffY > max_dy) max_dy = diffY;
  }

  BBox2 search_range(Vector2(min_dx, min_dy), Vector2(max_dx, max_dy));
  vw_out(InfoMessage,"asp") << "Initial search range: " << search_range << std::endl;

  const int MAX_SEARCH_WIDTH = 4000; // Try to avoid searching this width
  const int MIN_SEARCH_WIDTH = 200;  // Under this width don't filter IP.
  const Vector2i MINIMAL_EXPAND(10,1);

  // If the input search range is too small, expand it a little. Likely there
  // are not enough interest points to find it accurately.
  bool filter_using_histogram = true;
  if (std::max(search_range.width(), search_range.height()) <= MIN_SEARCH_WIDTH) {
    search_range.min() -= MINIMAL_EXPAND; // BBox2.expand() function does not always work!!!!
    search_range.max() += MINIMAL_EXPAND;
    vw_out(InfoMessage, "asp") << "Using expanded search range: " << search_range << "\n";
    filter_using_histogram = false; // histogram filtering can be too aggressive
  }

  if (filter_using_histogram) {
    // Compute histograms
    const int NUM_BINS = 1000000; // Accuracy is important with scaled pixels
    vw::Histogram hist_x(NUM_BINS, min_dx, max_dx);
    vw::Histogram hist_y(NUM_BINS, min_dy, max_dy);
    for (size_t i = 0; i < dx.size(); ++i){
      hist_x.add_value(dx[i]);
      hist_y.add_value(dy[i]);
    }

    // Gradually increase the filtering
    const double PERCENTILE_CUTOFF = 1.0 - stereo_settings().outlier_removal_params[0]/100.0;
    double search_scale = (2.0/3.0) * stereo_settings().outlier_removal_params[1]; // for bwd compat
    const double PERCENTILE_CUTOFF_INC = 0.05; //  until the search width is reasonable.
    const double MAX_PERCENTILE_CUTOFF = 0.201;

    double current_percentile_cutoff = PERCENTILE_CUTOFF;
    int search_width = MAX_SEARCH_WIDTH + 1;
    while (current_percentile_cutoff > 0.0) { // no point in using a 0 cutoff
      // Remove some outliers based on histogram and then multiply by a factor.
      // This can be an overestimate.
      BBox2 hist_search_range
        = get_search_range_from_ip_hists(hist_x, hist_y, current_percentile_cutoff,
                                         search_scale);

      // Use the hist_search_range to perhaps narrow down the search range
      search_range.crop(hist_search_range);

      vw_out() << "Refined search range using a histogram and --outlier-removal-params: "
               << search_range << "\n";
    
      search_width = search_range.width();
    
      // Increase the percentile cutoff in case we need to filter out more IP
      current_percentile_cutoff += PERCENTILE_CUTOFF_INC;
      if (current_percentile_cutoff > MAX_PERCENTILE_CUTOFF) {
        if (search_width < MAX_SEARCH_WIDTH)
          vw_out() << "Exceeded maximum filter cutoff of " << MAX_PERCENTILE_CUTOFF
                   << ", keeping current search range\n";
        break; // No more filtering is possible, exit the loop.
      }
      
      if (search_width < MAX_SEARCH_WIDTH)
        break; // Happy with search range, exit the loop.
      else
        vw_out() << "Search width of " << search_width << " is greater than desired limit of "
                 << MAX_SEARCH_WIDTH << ", retrying with more aggressive IP filter.\n";
    } // End search range determination loop
  }
  
  if (stereo_settings().max_disp_spread > 0.0) {
    BBox2 spread_box = search_range_using_spread(stereo_settings().max_disp_spread,
                                                 matched_left_ip, matched_right_ip);
    search_range.crop(spread_box); // Need this because spread_box may be an overestimate
    vw_out() << "Refined search range using --max-disp-spread: " << search_range << "\n";
  }
  
  // Prevent any dimension from being length zero, otherwise future parts to ASP will fail.
  // TODO(oalexan1): Fix ASP and SGM handling of small boxes.
  // The issue is that a box with one point is considered empty.
  // See BBox.h.
  // Currently code has a minimum search height of 5!
  if (search_range.empty())
    vw_throw(ArgumentErr() << "Computed an empty search range!");
  
  return search_range;
} // End function approximate_search_range

/// The first step of correlation computation.
void lowres_correlation(ASPGlobalOptions & opt) {

  vw_out() << "\n[ " << current_posix_time_string()
           << " ]: Stage 1 --> LOW-RESOLUTION CORRELATION\n";

  bool crop_left  = (stereo_settings().left_image_crop_win  != BBox2i(0, 0, 0, 0));
  bool crop_right = (stereo_settings().right_image_crop_win != BBox2i(0, 0, 0, 0));

  // Working out search range if need be
  if (stereo_settings().is_search_defined()) {
    vw_out() << "\t--> Using user-defined search range: " 
      << stereo_settings().search_range << "\n";

    // Update user provided search range based on input crops
    if (crop_left && !crop_right)
      stereo_settings().search_range += stereo_settings().left_image_crop_win.min();
    if (!crop_left && crop_right)
      stereo_settings().search_range -= stereo_settings().right_image_crop_win.min();

  } else if (stereo_settings().seed_mode == 2) {
    // Do nothing as we will compute the search range based on D_sub
  } else if (stereo_settings().seed_mode == 3) {
    // Do nothing as low-res disparity (D_sub) is already provided by sparse_disp
  } else { // Regular seed mode. Also arrives here fro seed-mode 0. See note in caller.

    // Load IP from disk
    std::string match_filename;
    bool matches_as_txt = stereo_settings().matches_as_txt;
    bool have_aligned_matches = (stereo_settings().alignment_method == "none" ||
                                  stereo_settings().alignment_method == "epipolar");
    if (have_aligned_matches)
      match_filename = vw::match_filename(opt.in_prefix, "L.tif", "R.tif",
                                          matches_as_txt);
    else
      match_filename = asp::stereoMatchFile(opt.session->left_cropped_image(crop_left),
                                            opt.session->right_cropped_image(crop_right),
                                            opt.in_prefix, matches_as_txt);
    // The interest points must exist by now
    if (!fs::exists(match_filename))
      vw_throw(ArgumentErr() << "Missing IP matches file: " << match_filename);
      
      // This function applies filtering to find good points
      stereo_settings().search_range = approximate_search_range(opt, match_filename);

  } // End of case where we had to calculate the search range

  // If the user specified a search range limit, apply it here.
  if ((stereo_settings().corr_search_limit.min() != Vector2i()) || 
      (stereo_settings().corr_search_limit.max() != Vector2i())) {     
    stereo_settings().search_range.crop(stereo_settings().corr_search_limit);
    vw_out() << "\t--> Search range constrained to: "
             << stereo_settings().search_range << "\n";
    if (stereo_settings().search_range.fully_empty())
      vw_throw(ArgumentErr() << "The search range does not overlap with "
               << "--corr-search-limit.\n");
  }

  // At this point stereo_settings().search_range is populated

  DiskImageView<vw::uint8> Lmask(opt.in_prefix + "-lMask.tif"),
    Rmask(opt.in_prefix + "-rMask.tif");

  // Performing disparity on sub images
  if (stereo_settings().seed_mode > 0) {

    // Reuse prior existing D_sub if it exists, unless we
    // are cropping the images each time, when D_sub must
    // be computed anew each time.
    bool crop_left  = (stereo_settings().left_image_crop_win  != BBox2i(0, 0, 0, 0));
    bool crop_right = (stereo_settings().right_image_crop_win != BBox2i(0, 0, 0, 0));
    
    std::string sub_disp_file = opt.in_prefix + "-D_sub.tif";

    // Also need to rebuild if the inputs changed after the mask files were produced.
    bool inputs_changed = (!first_is_newer(sub_disp_file, opt.in_file1,  opt.in_file2,
                                           opt.cam_file1, opt.cam_file2));

    bool rebuild = crop_left || crop_right || inputs_changed || 
                   (asp::stereo_settings().max_disp_spread > 0.0);

    try {
      vw_log().console_log().rule_set().add_rule(-1,"fileio");
      if (!fs::exists(sub_disp_file)) // Check for existence, or else an error will be printed 
        rebuild = true;
      else
        DiskImageView<PixelMask<Vector2f>> test(sub_disp_file);
      vw_settings().reload_config();
    } catch (vw::IOErr const& e) {
      vw_settings().reload_config();
      rebuild = true;
    } catch (vw::ArgumentErr const& e) {
      // Throws on a corrupted file.
      vw_settings().reload_config();
      rebuild = true;
    }

    if (rebuild) {
      // D_sub is a pair-level product, so it must not be made in a tile run
      if (opt.in_prefix != opt.out_prefix)
        vw_throw(ArgumentErr() << "Cannot compute the low-resolution disparity "
                 << "when the input and output prefixes differ.\n");
      // It will be rebuilt except for seed-mode 3 when sparse_disp takes care of it.
      produce_lowres_disparity(opt);
    } else {
      vw_out() << "\t--> Using cached low-resolution disparity: " << sub_disp_file << "\n";
    }
  }

  vw_out() << "\n[ " << current_posix_time_string()
           << " ]: LOW-RESOLUTION CORRELATION FINISHED\n";
} // End lowres_correlation

/// This correlator takes a low resolution disparity image as an input
/// so that it may narrow its search range for each tile that is processed.
class SeededCorrelatorView: public ImageViewBase<SeededCorrelatorView> {
  ImageViewRef<PixelGray<float>>   m_left_image;
  ImageViewRef<PixelGray<float>>   m_right_image;
  ImageViewRef<vw::uint8> m_left_mask;
  ImageViewRef<vw::uint8> m_right_mask;
  DispImageRef m_sub_disp;
  DispImageRef m_sub_disp_spread;
  BBox2 m_sub_disp_range;
  ImageView<PixelMask<float>> * m_lr_disp_diff;

  // Settings
  Vector2  m_upscale_factor;
  BBox2i   m_seed_bbox;
  Vector2i m_kernel_size;
  vw::CostFunctionType m_cost_mode;
  int      m_corr_timeout;
  double   m_seconds_per_op;
  Vector2  m_region_ul; // the upper-left corner of the region containing all pixels to process
public:

  // Set these input types here instead of making them template arguments
  typedef ImageViewRef<PixelGray<float>>    ImageType;
  typedef ImageViewRef<vw::uint8>           MaskType;
  typedef ImageType::pixel_type InputPixelType;

  SeededCorrelatorView(ImageType             const& left_image,
                       ImageType             const& right_image,
                       MaskType              const& left_mask,
                       MaskType              const& right_mask,
                       DispImageRef          const& sub_disp,
                       DispImageRef          const& sub_disp_spread,
                       Vector2i              const& kernel_size,
                       vw::CostFunctionType cost_mode,
                       int corr_timeout, double seconds_per_op,
                       Vector2i const& region_ul,
                       ImageView<PixelMask<float>> * lr_disp_diff):
    m_left_image(left_image.impl()), m_right_image(right_image.impl()),
    m_left_mask (left_mask.impl ()), m_right_mask (right_mask.impl ()),
    m_sub_disp(sub_disp.impl()), m_sub_disp_spread(sub_disp_spread.impl()),
    m_kernel_size(kernel_size),  m_cost_mode(cost_mode),
    m_corr_timeout(corr_timeout), m_seconds_per_op(seconds_per_op),
    m_region_ul(region_ul), m_lr_disp_diff(lr_disp_diff) {
    m_upscale_factor[0] = double(m_left_image.cols()) / m_sub_disp.cols();
    m_upscale_factor[1] = double(m_left_image.rows()) / m_sub_disp.rows();
    m_seed_bbox = bounding_box(m_sub_disp);
    m_sub_disp_range = vw::get_disparity_range(m_sub_disp);
  }

  // Image View interface
  typedef PixelMask<Vector2f> pixel_type;
  typedef pixel_type          result_type;
  typedef ProceduralPixelAccessor<SeededCorrelatorView> pixel_accessor;

  inline int32 cols  () const { return m_left_image.cols(); }
  inline int32 rows  () const { return m_left_image.rows(); }
  inline int32 planes() const { return 1; }

  inline pixel_accessor origin() const { return pixel_accessor(*this, 0, 0); }

  inline pixel_type operator()(double /*i*/, double /*j*/, int32 /*p*/ = 0) const {
    vw_throw(NoImplErr() << "SeededCorrelatorView::operator()(...) is not implemented");
    return pixel_type();
  }

  /// Does the work
  typedef CropView<ImageView<pixel_type>> prerasterize_type;
  inline prerasterize_type prerasterize(BBox2i const& bbox) const {

    vw::CorrelationAlgorithm stereo_alg
      = asp::stereo_alg_to_num(stereo_settings().stereo_algorithm);
    
    // User strategies
    BBox2 local_search_range;
    if (stereo_settings().seed_mode > 0) {

      // The low-res version of bbox
      BBox2i seed_bbox(elem_quot(bbox.min(), m_upscale_factor),
                       elem_quot(bbox.max(), m_upscale_factor));
      seed_bbox.expand(1);
      seed_bbox.crop(m_seed_bbox);
      // Get the disparity range in d_sub corresponding to this tile.
      VW_OUT(DebugMessage, "stereo") 
        << "\nGetting disparity range for : " << seed_bbox << "\n";
      DispImageRef disparity_in_box = crop(m_sub_disp, seed_bbox);

      // A seed window with no valid D_sub cell gives no range. Use the range
      // of all of D_sub then.
      bool has_valid_seed = hasValidDisp(disparity_in_box);
      if (has_valid_seed) {
        local_search_range = vw::get_disparity_range(disparity_in_box);
      } else {
        local_search_range = m_sub_disp_range;
        vw::vw_out(vw::WarningMessage) << "No valid low-resolution disparity for tile "
          << bbox << ". Using the low-resolution disparity range of the full image.\n";
      }

      bool has_sub_disp_spread = (m_sub_disp_spread.cols() != 0 &&
                                  m_sub_disp_spread.rows() != 0);
      // Sanity check: If m_sub_disp_spread was provided, it better have the same size as sub_disp.
      if (has_sub_disp_spread &&
          m_sub_disp_spread.cols() != m_sub_disp.cols() &&
          m_sub_disp_spread.rows() != m_sub_disp.rows()){
        vw_throw(ArgumentErr() << "D_sub and D_sub_spread must have equal sizes.\n");
      }

      if (has_sub_disp_spread && has_valid_seed) {
        // Expand the disparity range by m_sub_disp_spread.
        DispImageRef spread_in_box = crop(m_sub_disp_spread, seed_bbox);
        BBox2 spread = vw::get_disparity_range(spread_in_box);
        // The spread may be negative if the box is empty
        spread.max()[0] = std::max(spread.max()[0], 0.0); 
        spread.max()[1] = std::max(spread.max()[1], 0.0);
        local_search_range.min() -= spread.max();
        local_search_range.max() += spread.max();
      } //endif has_sub_disp_spread

      local_search_range = grow_bbox_to_int(local_search_range);
      // Expand local_search_range by 1. This is necessary since
      // m_sub_disp is integer-valued, and perhaps the search
      // range was supposed to be a fraction of integer bigger.
      local_search_range.expand(1);

      // Scale the search range to full-resolution
      local_search_range.min() = floor(elem_prod(local_search_range.min(),m_upscale_factor));
      local_search_range.max() = ceil (elem_prod(local_search_range.max(),m_upscale_factor));

      // If the user specified a search range limit, apply it here.
      if ((stereo_settings().corr_search_limit.min() != Vector2i()) || 
          (stereo_settings().corr_search_limit.max() != Vector2i())) {     
        local_search_range.crop(stereo_settings().corr_search_limit);
        vw_out() << "\t--> Local search range constrained to: "
                 << local_search_range << "\n";
      }
    } else { // seed mode == 0
      local_search_range = stereo_settings().search_range;
    }

    // A tile whose search range does not meet --corr-search-limit gets no disparity
    if (local_search_range.fully_empty()) {
      vw::vw_out(vw::WarningMessage) << "Empty search range for tile " << bbox
        << ". Writing an empty disparity for it.\n";
      ImageView<pixel_type> empty_disp(bbox.width(), bbox.height());
      return CropView<ImageView<result_type>>(empty_disp,
                                              -bbox.min().x(), -bbox.min().y(),
                                              cols(), rows());
    }

    SemiGlobalMatcher::SgmSubpixelMode sgm_subpixel_mode = get_sgm_subpixel_mode();
    Vector2i sgm_search_buffer = stereo_settings().sgm_search_buffer;

    // Now we are ready to actually perform correlation.
    // Half kernel for the per-tile correlation filtering. Respect the user's
    // --rm-half-kernel (previously hard-coded to 5). The low-res D_sub filter
    // uses it divided by 5, as D_sub is lower resolution.
    const int rm_half_kernel = stereo_settings().rm_half_kernel[0];
    vw::PrefilterModeType prefilter_mode =
      static_cast<vw::PrefilterModeType>(stereo_settings().pre_filter_mode);
    DispImageRef disparity_map
      = vw::pyramid_correlate(m_left_image,   m_right_image,
                              m_left_mask,    m_right_mask,
                              prefilter_mode,
                              stereo_settings().prefilterKernelWidth,
                              local_search_range,
                              m_kernel_size,  m_cost_mode,
                              m_corr_timeout, m_seconds_per_op,
                              stereo_settings().xcorr_threshold,
                              stereo_settings().min_xcorr_level,
                              rm_half_kernel,
                              stereo_settings().corr_max_levels,
                              stereo_alg,
                              stereo_settings().sgm_collar_size,
                              sgm_subpixel_mode, sgm_search_buffer,
                              stereo_settings().corr_memory_limit_mb,
                              stereo_settings().corr_blob_filter_area,
                              m_lr_disp_diff, m_region_ul, 
                              stereo_settings().stereo_debug);

    // Crop the disparity to given box, bringing all the computation in the box
    // in memory. 
    ImageView<pixel_type> cropped_disp = crop(disparity_map, bbox);

    // Place the result in the appropriate place in the virtual image
    return CropView<ImageView<result_type>>(cropped_disp,
                                            -bbox.min().x(), -bbox.min().y(),
                                            cols(), rows());
  } // End function prerasterize_helper

  template <class DestT>
  inline void rasterize(DestT const& dest, BBox2i bbox) const {
    vw::rasterize(prerasterize(bbox), dest, bbox);
  }
}; // End class SeededCorrelatorView

/// Stereo correlation function using ASP's block-matching and MGM/SGM
/// algorithms which can handle a 2D disparity.
void stereo_correlation_2D(ASPGlobalOptions& opt) {

  // The first thing we will do is compute the low-resolution correlation.

  // Note that even when we are told to skip low-resolution correlation,
  // we must still go through the motions when seed_mode is 0, to be
  // able to get a search range, even though we don't write D_sub then.
  if (!stereo_settings().skip_low_res_disparity_comp || stereo_settings().seed_mode == 0)
    lowres_correlation(opt);

  if (stereo_settings().compute_low_res_disparity_only) 
    return; // Just computed the low-res disparity, so quit.

  std::string d_sub_file  = opt.in_prefix + "-D_sub.tif";
  std::string spread_file = opt.in_prefix + "-D_sub_spread.tif";

  // Load D_sub
  ImageView<PixelMask<Vector2f>> sub_disp;
  vw::Vector2 upsample_scale;
  if (stereo_settings().seed_mode > 0)
    load_D_sub_and_scale(opt.in_prefix, d_sub_file, sub_disp, upsample_scale);
  
  // Load D_sub_spread
  DispImageRef sub_disp_spread;
  if (stereo_settings().seed_mode == 2 ||  stereo_settings().seed_mode == 3) {
    // D_sub_spread is mandatory for seed_mode 2 and 3.
    sub_disp_spread = DiskImageView<PixelMask<Vector2f>>(spread_file);
  } else if (stereo_settings().seed_mode == 1) {
    // D_sub_spread is optional for seed_mode 1, we use it only if it is provided.
    if (fs::exists(spread_file)) {
      try {
        sub_disp_spread = DiskImageView<PixelMask<Vector2f>>(spread_file);
      }
      catch (...) {}
    }
  }

  // If the user set --max-disp-spread, filter by it again in each process,
  // as maybe the D_sub on disk was from an older run with this filter not
  // applied.
  if (asp::stereo_settings().seed_mode > 0 && asp::stereo_settings().max_disp_spread > 0.0)
    asp::dispSpreadFilter(sub_disp, asp::stereo_settings().max_disp_spread, upsample_scale);
    
  bool verbose = false; // We already printed the message above
  read_search_range_from_D_sub(sub_disp, upsample_scale, verbose);

  // If the user specified a search range limit, apply it here.
  if ((stereo_settings().corr_search_limit.min() != Vector2i()) || 
      (stereo_settings().corr_search_limit.max() != Vector2i())) {     
    stereo_settings().search_range.crop(stereo_settings().corr_search_limit);
    vw_out() << "\t--> Detected search range constrained to: "
             << stereo_settings().search_range << "\n";
    if (stereo_settings().search_range.fully_empty())
      vw_throw(ArgumentErr() << "The search range does not overlap with "
               << "--corr-search-limit.\n");
  }

  // Load data for full-resolution processing
  std::string left_image_file = opt.in_prefix + "-L.tif";
  std::string right_image_file = opt.in_prefix + "-R.tif";
  
  boost::shared_ptr<DiskImageResource>
    left_rsrc (vw::DiskImageResourcePtr(left_image_file)),
    right_rsrc(vw::DiskImageResourcePtr(right_image_file));

  // Load the normalized images.
  DiskImageView<PixelGray<float>> left_disk_image(left_rsrc), right_disk_image(right_rsrc);
  
  DiskImageView<vw::uint8> Lmask(opt.in_prefix + "-lMask.tif"),
    Rmask(opt.in_prefix + "-rMask.tif");
  
  vw::CostFunctionType cost_mode = get_cost_mode_value();
  Vector2i kernel_size = stereo_settings().corr_kernel;
  BBox2i left_trans_crop_win = stereo_settings().trans_crop_win;
  int corr_timeout   = stereo_settings().corr_timeout;
  double seconds_per_op = 0.0;
  if (corr_timeout > 0)
    seconds_per_op = calc_seconds_per_op(cost_mode, kernel_size);

  // Prepare for saving the LR to RL disparity difference.
  ImageView<PixelMask<float>> * lr_disp_diff_ptr = NULL;
  ImageView<PixelMask<float>> lr_disp_diff;
  Vector2i region_ul = left_trans_crop_win.min();
  if (stereo_settings().save_lr_disp_diff) {
    // This image is allocated fully in memory, so need to check if it fits.
    if (left_trans_crop_win.width() > 20000 || left_trans_crop_win.height() > 20000)
      vw_throw(ArgumentErr() << "Detected an unreasonably large image. Use "
               << "parallel_stereo (with reasonably-sized tiles) if desired to invoke "
               << "--save-left-right-disparity-difference.\n");
    
    lr_disp_diff.set_size(left_trans_crop_win.width(), left_trans_crop_win.height());
    for (int col = 0; col < lr_disp_diff.cols(); col++) {
      for (int row = 0; row < lr_disp_diff.rows(); row++) {
        lr_disp_diff(col, row) = 0;
        lr_disp_diff(col, row).invalidate();
      }
    }
    lr_disp_diff_ptr = &lr_disp_diff;
  }

  // Set up the reference to the stereo disparity code
  // - Processing is limited to left_trans_crop_win for use with parallel_stereo.
  DispImageRef fullres_disparity =
    crop(SeededCorrelatorView(left_disk_image, right_disk_image, Lmask, Rmask,
                              sub_disp, sub_disp_spread, kernel_size, 
                              cost_mode, corr_timeout, seconds_per_op,
                              region_ul, lr_disp_diff_ptr), 
         left_trans_crop_win);

  // With SGM, we must do the entire image chunk as one
  // tile. Otherwise, if it gets done in smaller tiles, there will be
  // artifacts at tile boundaries.
  vw::CorrelationAlgorithm stereo_alg
    = asp::stereo_alg_to_num(stereo_settings().stereo_algorithm);
  
  bool using_sgm = (stereo_alg > vw::VW_CORRELATION_BM &&
                    stereo_alg < vw::VW_CORRELATION_OTHER);
  if (using_sgm) {
    Vector2i image_size = bounding_box(fullres_disparity).size();
    int max_dim = std::max(image_size[0], image_size[1]);
    if (stereo_settings().corr_tile_size_ovr < max_dim)
      vw_throw(ArgumentErr()
               << "Error: SGM processing is not permitted with "
               << "a tile size smaller than the image!\n"
               << "Value of --corr-tile-size is " << stereo_settings().corr_tile_size_ovr
               << " but image size is " << image_size << ".\n" 
               << "Increase --corr-tile-size so the entire image fits in one tile, or "
               << "use parallel_stereo. Note that making --corr-tile-size "
               << "larger than 9000 or so may cause GDAL to crash.\n\n");
  }

  // Provide the user with some feedback of what we are actually going to use.
  // This does not make sense for local_epipolar alignment.
  if (stereo_settings().alignment_method != "local_epipolar") {
    vw_out() << "\t--------------------------------------------------\n";
    vw_out() << "\t   Kernel size:    " << stereo_settings().corr_kernel << "\n";
    vw_out() << "\t   Search range:   " << stereo_settings().search_range << "\n";
    vw_out() << "\t   Cost mode:      " << stereo_settings().cost_mode << "\n";
    vw_out(DebugMessage) << "\t   XCorr threshold: "
                         << stereo_settings().xcorr_threshold << "\n";
    vw_out(DebugMessage) << "\t   Prefilter:       "
                           << stereo_settings().pre_filter_mode << "\n";
    vw_out(DebugMessage) << "\t   Prefilter size:  "
                         << stereo_settings().prefilterKernelWidth << "\n";
    vw_out() << "\t--------------------------------------------------\n";
  }
  
  vw::GeoReference left_georef;
  bool   has_left_georef = read_georeference(left_georef,  opt.in_prefix + "-L.tif");
  bool   has_nodata      = false;
  double nodata          = -32768.0;

  std::string d_file = opt.out_prefix + "-D.tif";
  vw_out() << "Writing: " << d_file << "\n";
  auto tpc = TerminalProgressCallback("asp", "\t--> Correlation :");

  if (stereo_alg > vw::VW_CORRELATION_BM) {
    // SGM and external algorithms perform subpixel correlation in
    // this step, so write out floats.
    
    // Rasterize the image first as one block, then write it out using multiple small blocks.
    // - If we don't do this, the output image file is not tiled and handles very slowly.
    // - This is possible because with SGM the image must be small enough to fit in memory.
    ImageView<PixelMask<Vector2f>> result = fullres_disparity;
    opt.raster_tile_size = Vector2i(ASPGlobalOptions::rfne_tile_size(), // small block size
                                    ASPGlobalOptions::rfne_tile_size());
    vw::block_write_gdal_image(d_file, result,
                               has_left_georef, left_georef,
                               has_nodata, nodata, opt, tpc);

  } else {
    // Otherwise cast back to integer results to save on storage space.
    vw::block_write_gdal_image(d_file, 
                               pixel_cast<PixelMask<Vector2i>>(fullres_disparity),
                               has_left_georef, left_georef,
                               has_nodata, nodata, opt, tpc);
  }

  if (stereo_settings().save_lr_disp_diff) {
    bool has_lr_disp_nodata = true;
    float lr_disp_nodata = -32768.0;
    std::string lr_disp_diff_file = opt.out_prefix + "-L-R-disp-diff.tif";
    vw_out() << "Writing: " << lr_disp_diff_file << "\n";
    opt.raster_tile_size = Vector2i(ASPGlobalOptions::rfne_tile_size(), // small block size
                                    ASPGlobalOptions::rfne_tile_size());
    auto tpc = TerminalProgressCallback("asp", "\t--> L-R-disp-diff :");
    vw::block_write_gdal_image(lr_disp_diff_file,
                               apply_mask(lr_disp_diff, lr_disp_nodata),
                               has_left_georef, left_georef,
                               has_lr_disp_nodata, lr_disp_nodata, opt, tpc);
  }
  
  return;
} // End function stereo_correlation_2D

// Adjust for the fact that tile_crop_win may not be the same as left_trans_crop_win.
template <class PixelT>
void adjustForCropWin(ImageView<PixelMask<PixelT>> const& input_img,
                      BBox2i const& tile_crop_win,
                      BBox2i const& left_trans_crop_win,
                      ImageView<PixelMask<PixelT>>& out_img) {

  out_img = vw::ImageView<PixelMask<PixelT>>(tile_crop_win.width(), tile_crop_win.height());
  
  for (int col = 0; col < tile_crop_win.width(); col++) {
    for (int row = 0; row < tile_crop_win.height(); row++) {
      Vector2 pix = Vector2(col, row) + tile_crop_win.min();
      if (left_trans_crop_win.contains(pix)) {
        out_img(col, row)
          = input_img(pix.x() - left_trans_crop_win.min().x(),
                      pix.y() - left_trans_crop_win.min().y());
      } else {
        out_img(col, row) = PixelMask<PixelT>();
        out_img(col, row).invalidate();
      }
    }
  }
}

// A small function we will invoke repeatedly to save the disparity
void save_disparity(ASPGlobalOptions& opt,
                    ImageView<PixelMask<Vector2f>> unaligned_disp_2d,
                    std::string const& out_disp_file) {
  
  vw::GeoReference georef;
  bool   has_georef  = false;
  bool   has_nodata  = false;
  double nodata      = -32768.0;
  vw_out() << "Writing: " << out_disp_file << "\n";
  opt.raster_tile_size = Vector2i(ASPGlobalOptions::rfne_tile_size(),
                                  ASPGlobalOptions::rfne_tile_size());
  opt.gdal_options["TILED"] = "YES";
  vw::block_write_gdal_image(out_disp_file, unaligned_disp_2d,
                             has_georef, georef,
                             has_nodata, nodata, opt,
                             TerminalProgressCallback
                             ("asp", "\t--> Correlation :"));
}

// A small function to save the l-r-diff file
void save_lr_disp_diff(ASPGlobalOptions& opt,
                    vw::ImageView<vw::PixelMask<float>> unaligned_lr_disp_diff,
                    std::string const& lr_disp_diff_file) {
  
  vw::GeoReference georef;
  bool  has_georef  = false;
  bool  has_lr_disp_nodata = true;
  float lr_disp_nodata = -32768.0;
  vw_out() << "Writing: " << lr_disp_diff_file << "\n";
  opt.raster_tile_size = Vector2i(ASPGlobalOptions::rfne_tile_size(), // small block size
                                  ASPGlobalOptions::rfne_tile_size());
  opt.gdal_options["TILED"] = "YES";
  auto tpc = TerminalProgressCallback("asp", "\t--> L-R-disp-diff :");
  vw::block_write_gdal_image(lr_disp_diff_file,
                             apply_mask(unaligned_lr_disp_diff, lr_disp_nodata),
                             has_georef, georef,
                             has_lr_disp_nodata, lr_disp_nodata, 
                             opt, tpc);
}

// Write an empty disparity of given dimensions
void save_empty_disparity(ASPGlobalOptions& opt,
                          vw::BBox2i const& crop_win,
                          std::string const& out_disp_file) {

  vw::ImageView<PixelMask<Vector2f>> disp;
  disp.set_size(crop_win.width(), crop_win.height());
  
  for (int col = 0; col < disp.cols(); col++) {
    for (int row = 0; row < disp.rows(); row++) {
      disp(col, row) = PixelMask<Vector2f>();
      disp(col, row).invalidate();
    }
  }

  save_disparity(opt, disp, out_disp_file);
}
                    
/// Stereo correlation function using 1D correlation algorithms
/// (implemented in ASP and external ones). Local alignment will be
/// performed before those algorithms are invoked.
// TODO(oalexan1): This function is too long and needs to be split.
void stereo_correlation_1D(ASPGlobalOptions& opt) {

  // The low-res disparity computation, if desired, happens on the full images,
  // which is incompatible with local alignment and stereo for pairs of tiles.
  if (stereo_settings().compute_low_res_disparity_only) 
    return;
  
  // The dimensions of the tile and the final disparity
  BBox2i tile_crop_win = stereo_settings().trans_crop_win;

  // The left_trans_crop_win will be obtained by tile_crop_win by maybe growing it a bit
  BBox2i left_trans_crop_win, right_trans_crop_win;
  int max_tile_size = stereo_settings().corr_tile_size_ovr;
  Matrix<double> left_local_mat  = vw::identity_matrix<3>();
  Matrix<double> right_local_mat = vw::identity_matrix<3>();
  std::string left_aligned_file, right_aligned_file;
  int min_disp = -1, max_disp = -1;
  std::string out_disp_file = opt.out_prefix + "-D.tif";

  // Ensure the disparity is always recreated
  if (fs::exists(out_disp_file)) 
    fs::remove(out_disp_file);  

  std::string alg_name, user_opts;
  asp::parse_stereo_alg_name_and_opts(stereo_settings().stereo_algorithm,  
                                      alg_name, user_opts);
  vw_out() << "Using algorithm: " << alg_name << std::endl;

  // The msmw and msmw2 algorithms expects the input tif images to not
  // be tiled.  Accommodate it, then revert to the original when this
  // is no longer necessary.
  Vector2 orig_tile_size = opt.raster_tile_size;
  bool write_nodata = true;
  if (alg_name == "msmw" || alg_name == "msmw2") {
    opt.gdal_options["TILED"] = "NO";
    opt.raster_tile_size = vw::Vector2(-1, -1);
    write_nodata = false; // To avoid warnings from the tif reader in msmw
  }

  double left_extra_factor = 1.0, right_extra_factor = 1.0;
  bool success = false;
  std::string err_msg;
  boost::shared_ptr<vw::CameraModel> left_camera_model, right_camera_model;
  opt.session->camera_models(left_camera_model, right_camera_model);
  bool use_sphere_for_non_earth = true;
  vw::Datum datum = opt.session->get_datum(left_camera_model.get(),
                                           use_sphere_for_non_earth);
  // Try local alignment. If a tile lacks enough interest points for the
  // epipolar fit, retry once with both tile boxes expanded, bringing in more
  // texture and interest points (growing the left box is what directly cures a
  // texture-poor tile). The final disparity is cropped back to the nominal tile
  // by adjustForCropWin (below), so a grown box does not change the output tile
  // size and downstream blending is unaffected. On the retry, local_alignment
  // scales the interest-point count by the box area so the match density does
  // not drop (the reason this retry was previously disabled). If it still fails,
  // an empty disparity is written for the tile and processing continues, so a
  // few holes do not abort the run.
  int num_local_align_attempts = 3;  // localalign-grow: 3rd pass at 4x
  for (int attempt = 1; attempt <= num_local_align_attempts; attempt++) {
    if (attempt >= 2) {
      vw_out() << "Local alignment retry (attempt " << attempt
               << "): expanding the tile boxes and scaling interest points.\n";
      left_extra_factor  = (attempt == 2) ? 2.0 : 4.0;
      right_extra_factor = (attempt == 2) ? 2.0 : 4.0;
    }
    try {
      local_alignment(// Inputs
                      opt, alg_name, opt.session->name(),
                      max_tile_size, left_extra_factor, right_extra_factor,
                      tile_crop_win, write_nodata,
                      left_camera_model.get(),
                      right_camera_model.get(),
                      datum,
                      // Outputs
                      left_trans_crop_win, right_trans_crop_win,
                      left_local_mat, right_local_mat,
                      left_aligned_file, right_aligned_file,  
                      min_disp, max_disp);
      success = true;
      break;
    } catch(std::exception const& e){
      err_msg = e.what();
    }
  }
  if (!success) {
    // Surface the underlying exception so a swallowed throw does not
    // silently write empty disparity per tile.
    vw_out(vw::WarningMessage)
      << "Local alignment failed for tile: " << tile_crop_win
      << ". Writing empty disparity. Exception: "
      << err_msg << "\n";
    save_empty_disparity(opt, tile_crop_win, out_disp_file);
    return;
  }

  vw_out() << "Min and max disparities: " << min_disp << ", " << max_disp << ".\n";

  // If the user specified a search range limit, apply it here.
  if ((stereo_settings().corr_search_limit.min() != Vector2i()) || 
      (stereo_settings().corr_search_limit.max() != Vector2i())) {     
    int min_limit = stereo_settings().corr_search_limit.min().x();
    int max_limit = stereo_settings().corr_search_limit.max().x();
    min_disp = std::max(min_disp, min_limit);
    max_disp = std::min(max_disp, max_limit);
    vw_out() << "Min and max_disparities constrained, based on "
             << "--corr-search-limit, to: " << min_disp << ", " << max_disp << ".\n";

    if (min_disp > max_disp) {
      vw_out(vw::WarningMessage) << "Empty search range for tile: " << tile_crop_win
        << ". Writing empty disparity.\n";
      save_empty_disparity(opt, tile_crop_win, out_disp_file);
      return;
    }
  }
  
  vw::ImageView<PixelMask<Vector2f>> unaligned_disp_2d;
  vw::ImageView<vw::PixelMask<float>> unaligned_lr_disp_diff;
  vw::CorrelationAlgorithm stereo_alg
    = asp::stereo_alg_to_num(stereo_settings().stereo_algorithm);
  
  if (stereo_alg < vw::VW_CORRELATION_OTHER) {

    // ASP algorithms

    // Mask the locally alignment images which were written with NaN nodata.
    float nan  = std::numeric_limits<float>::quiet_NaN();
    ImageView<PixelMask<PixelGray<float>>> left_image
      = vw::create_mask(DiskImageView<PixelGray<float>>(left_aligned_file), nan);
    ImageView<PixelMask<PixelGray<float>>> right_image
      = vw::create_mask(DiskImageView<PixelGray<float>>(right_aligned_file), nan);
    
    ImageView<vw::uint8> left_mask
      = channel_cast_rescale<vw::uint8>(select_channel(left_image, 1));
    ImageView<vw::uint8> right_mask
      = channel_cast_rescale<vw::uint8>(select_channel(right_image, 1));
    
    vw::CostFunctionType cost_mode = get_cost_mode_value();
    Vector2i kernel_size = stereo_settings().corr_kernel;
    int corr_timeout = stereo_settings().corr_timeout;
    stereo_settings().seed_mode = 0; // no seed

    // The search range. Put here 2 for the upper limit in y as the
    // interval in y is [lower_limit, upper_limit).
    stereo_settings().search_range.min() = vw::Vector2i(min_disp, -1);
    stereo_settings().search_range.max() = vw::Vector2i(max_disp, 2);
    
    double seconds_per_op = 0.0;
    if (corr_timeout > 0)
      seconds_per_op = calc_seconds_per_op(cost_mode, kernel_size);

    // Start with no seed. The current tile is rather small, which, when coupled
    // with pyramid levels is enough to get away without a seed. And the external
    // methods can't use a seed anyway.
    ImageView<PixelMask<Vector2f>> sub_disp;
    ImageView<PixelMask<Vector2f>> sub_disp_spread;

    // Prepare for saving the LR to RL disparity difference.
    ImageView<PixelMask<float>> * lr_disp_diff_ptr = NULL;
    ImageView<PixelMask<float>> lr_disp_diff;
    Vector2i region_ul(0, 0); // We compute the disparity on the full tile below, not a crop
    if (stereo_settings().save_lr_disp_diff) {
      lr_disp_diff.set_size(left_image.cols(), left_image.rows());
      for (int col = 0; col < lr_disp_diff.cols(); col++) {
        for (int row = 0; row < lr_disp_diff.rows(); row++) {
          lr_disp_diff(col, row) = 0;
          lr_disp_diff(col, row).invalidate();
        }
      }
      lr_disp_diff_ptr = &lr_disp_diff;
    }
    
    // Find the disparity
    ImageView<PixelMask<Vector2f> > aligned_disp_2d =
      crop(SeededCorrelatorView(apply_mask(left_image, nan),    // left image
                                apply_mask(right_image, nan),   // right image
                                left_mask, right_mask,
                                sub_disp, sub_disp_spread, kernel_size, 
                                cost_mode, corr_timeout, seconds_per_op,
                                region_ul, lr_disp_diff_ptr), 
           bounding_box(left_image));

    if (stereo_settings().local_alignment_debug) {
      // Write the aligned 2D disparity to disk, for debugging
      vw::GeoReference georef;
      bool   has_georef = false;
      bool   has_nodata = false;
      double nodata = std::numeric_limits<float>::quiet_NaN();
      std::string aligned_disp_file = opt.out_prefix + "-aligned-disparity_2D.tif";
      vw_out() << "Writing: " << aligned_disp_file << "\n";
      vw::block_write_gdal_image(aligned_disp_file, aligned_disp_2d,
                                 has_georef, georef,
                                 has_nodata, nan, opt,
                                 TerminalProgressCallback
                                 ("asp", "\t--> Disparity :"));
    }
    
    // Undo the alignment
    asp::unalign_2d_disparity(// Inputs
                              aligned_disp_2d,
                              left_trans_crop_win, right_trans_crop_win,  
                              left_local_mat, right_local_mat,  
                              // Output
                              unaligned_disp_2d);

    if (stereo_settings().save_lr_disp_diff)
      asp::unalign_masked_image(// Inputs
                                lr_disp_diff, left_trans_crop_win, left_local_mat,
                                // Output
                                unaligned_lr_disp_diff);
      
  } else if (stereo_alg == vw::VW_CORRELATION_OTHER) {

    // External algorithms using 1D disparity
    // TODO(oalexan1): Make this into a function

    // Set the default options for all algorithms
    std::string default_opts;
    if (alg_name == "mgm") {

      default_opts = std::string("MEDIAN=1 CENSUS_NCC_WIN=5 ")
        + "USE_TRUNCATED_LINEAR_POTENTIALS=1 TSGM=3 -s vfit -t census -O 8 "
        + "-r " + vw::num_to_str(min_disp) + " -R " + vw::num_to_str(max_disp);

    } else if (alg_name == "mgm_multi") {

      // Multiscale MGM. The -S option sets the number of scales. The
      // other defaults follow the multiscale examples of the mgm authors.
      default_opts = std::string("REMOVESMALLCC=25 MINDIFF=1 CENSUS_NCC_WIN=5 SUBPIX=1 ")
        + "-S 3 -s vfit -t census -O 8 "
        + "-r " + vw::num_to_str(min_disp) + " -R " + vw::num_to_str(max_disp);

    } else if (alg_name == "opencv_bm") {
      default_opts = std::string("-block_size 21 -texture_thresh 10 -prefilter_cap 31 ") +
        "-uniqueness_ratio 15 -speckle_size 100 -speckle_range 32 -disp12_diff 1";
      
    } else if (alg_name == "opencv_sgbm") {
      
      default_opts = std::string("-mode sgbm -block_size 3 -P1 8 -P2 32 -prefilter_cap 63 ") +
        "-uniqueness_ratio 10 -speckle_size 100 -speckle_range 32 -disp12_diff 1";
      
    } else if (alg_name == "msmw") {
      default_opts = std::string("-i 1 -n 4 -p 4 -W 5 -x 9 -y 9 -r 1 -d 1 -t -1 ")
        + "-s 0 -b 0 -o 0.25 -f 0 -P 32 "
        + "-m " + vw::num_to_str(min_disp) + " -M " + vw::num_to_str(max_disp);
      
    } else if (alg_name == "msmw2") {
      default_opts = std::string("-i 1 -n 4 -p 4 -W 5 -x 9 -y 9 -r 1 -d 1 -t -1 ")
        + "-s 0 -b 0 -o -0.25 -f 0 -P 32 -D 0 -O 25 -c 0 "
        + "-m " + vw::num_to_str(min_disp) + " -M " + vw::num_to_str(max_disp);
      
    } else if (alg_name == "libelas"){
      // For some reasons libelas fails with a tight search range
      int extra = 10 + std::max(0, min_disp);
      vw_out() << "For libelas, grow the search range on each end by " << extra << ".\n";
      default_opts = std::string("-support_threshold 0.85 -support_texture 10 ")
        + "-candidate_stepsize 5 -incon_window_size 5 "
        + "-incon_threshold 5 -incon_min_support 5 "
        + "-add_corners 0 -grid_size 20 "
        + "-beta 0.02 -gamma 3 -sigma 1 -sradius 2 "
        + "-match_texture 1 -lr_threshold 2 -speckle_sim_threshold 1 "
        + "-speckle_size 200 -ipol_gap_width 3 -filter_median 0 "
        + "-filter_adaptive_mean 1 -postprocess_only_left 0 "
        + "-disp_min " + vw::num_to_str(min_disp - extra) + " "
        + "-disp_max " + vw::num_to_str(max_disp + extra);
    }else {
      // No defaults for other algorithms
    }

    // Parse the algorithm options and environmental variables from the default
    // options and append the user options (the latter take precedence).
    std::string options, env_vars;
    std::map<std::string, std::string> option_map;
    std::map<std::string, std::string> env_vars_map;
    asp::extract_opts_and_env_vars(default_opts + " " + user_opts,  
                                   options, option_map,
                                   env_vars, env_vars_map);

    std::string aligned_disp_file = opt.out_prefix + "-aligned-disparity.tif";
    std::string mask_file = opt.out_prefix + "-disparity-mask.tif";

    // Ensure the disparity is always recreated
    if (fs::exists(aligned_disp_file)) 
      fs::remove(aligned_disp_file);  
    if (fs::exists(mask_file)) 
      fs::remove(mask_file);  
    
    vw::ImageView<float> aligned_disp;
    if (alg_name == "opencv_bm") {
      // Call the OpenCV BM algorithm
      std::string mode = "bm";
      int dummy_p1 = -1, dummy_p2 = -1; // Only needed for SGBM
      call_opencv_bm_or_sgbm(left_aligned_file, right_aligned_file,
                             mode,
                             atoi(option_map["-block_size"].c_str()),  
                             min_disp, max_disp,  
                             atoi(option_map["-prefilter_cap"].c_str()),  
                             atoi(option_map["-uniqueness_ratio"].c_str()),  
                             atoi(option_map["-speckle_size"].c_str()),  
                             atoi(option_map["-speckle_range"].c_str()),  
                             atoi(option_map["-disp12_diff"].c_str()),  
                             atoi(option_map["-texture_thresh"].c_str()),
                             dummy_p1, dummy_p2,
                             opt, aligned_disp_file,  
                             // Output
                             aligned_disp);

    } else if (alg_name == "opencv_sgbm") {
      // Call the OpenCV SGBM algorithm
      int dummy_texture_thresh = -1; // only needed for BM
      call_opencv_bm_or_sgbm(left_aligned_file, right_aligned_file,
                             option_map["-mode"],
                             atoi(option_map["-block_size"].c_str()),  
                             min_disp, max_disp,  
                             atoi(option_map["-prefilter_cap"].c_str()),  
                             atoi(option_map["-uniqueness_ratio"].c_str()),  
                             atoi(option_map["-speckle_size"].c_str()),  
                             atoi(option_map["-speckle_range"].c_str()),  
                             atoi(option_map["-disp12_diff"].c_str()),  
                             dummy_texture_thresh,
                             atoi(option_map["-P1"].c_str()),  
                             atoi(option_map["-P2"].c_str()),  
                             opt, aligned_disp_file,  
                             // Output
                             aligned_disp);
    } else {

      // Read the list of plugins
      std::map<std::string, std::string> plugins, plugin_libs;
      asp::parse_plugins_list(plugins, plugin_libs);

      auto it1 = plugins.find(alg_name);
      auto it2 = plugin_libs.find(alg_name);
      if (it1 == plugins.end() || it2 == plugin_libs.end()) 
        vw_throw(ArgumentErr() << "Could not lookup plugin: " << alg_name << ".\n");
      
      std::string plugin_path = it1->second;
      std::string plugin_lib = it2->second;

      // Set up the environemnt
      vw::setEnvVar("LD_LIBRARY_PATH", plugin_lib);   // For Linux
      vw::setEnvVar("DYLD_LIBRARY_PATH", plugin_lib); // For OSX
      vw_out() << "Path to libraries: " << plugin_lib << std::endl;
      for (auto it = env_vars_map.begin(); it != env_vars_map.end(); it++)
        vw::setEnvVar(it->first, it->second);
      
      // Call an external program which will write the disparity to disk
      std::string cmd = plugin_path + " " + options + " " 
        + left_aligned_file + " " + right_aligned_file + " " + aligned_disp_file;
      
      if (alg_name == "msmw" || alg_name == "msmw2")
        cmd += " " + mask_file; // Provide the mask file

      int timeout = stereo_settings().corr_timeout;

      if (env_vars != "") 
        vw_out() << "Using environmental variables: " << env_vars << "\n";

      vw_out() << "Executing: " << cmd << "\n";

      // Use a system call
      system(cmd.c_str());
      
      // Read the disparity from disk. This may fail, for example, the
      // disparity may time out or it may not have good data. In that
      // case just make an empty disparity, as we don't want
      // the processing of the full image to fail because of a tile.
      try {
        aligned_disp = DiskImageView<float>(aligned_disp_file);
      } catch(std::exception const& e){
        // If this tile fails, write an empty disparity
        vw_out() << e.what() << std::endl;
        save_empty_disparity(opt, tile_crop_win, out_disp_file);
        return;
      }
      
      if (alg_name == "msmw" || alg_name == "msmw2") {
        // TODO(oalexan1): Make this into a function
        // Apply the mask, which for this algorithm is stored separately.
        // For that need to read things in memory.
        ImageView<float> local_disp(aligned_disp.cols(), aligned_disp.rows());
        DiskImageView<vw::uint8> mask(mask_file);

        if (local_disp.cols() != mask.cols() || local_disp.rows() != mask.rows()) 
          vw_throw(ArgumentErr() << "Expecting that the following images would "
                   << "have the same dimensions: "
                   << aligned_disp_file << ' ' << mask_file << ".\n");
          
        float nan = std::numeric_limits<float>::quiet_NaN();
        for (int col = 0; col < local_disp.cols(); col++) {
          for (int row = 0; row < local_disp.rows(); row++) {
            if (mask(col, row) != 0) 
              local_disp(col, row) = aligned_disp(col, row);
            else
              local_disp(col, row) = nan;
          }
        }
        
        // Assign the image we just made to the handle
        aligned_disp = local_disp;
      }
    }

    try {
      // Sanity check. Temporarily load the left image.
      DiskImageView<float> left_image(left_aligned_file);
      if (aligned_disp.cols() != left_image.cols() || 
          aligned_disp.rows() != left_image.rows()) 
        vw_throw(ArgumentErr() << "Expecting that the 1D disparity " << aligned_disp_file
                 << " would have the same dimensions as the left image " << left_aligned_file
                 << ".\n");
    } catch(std::exception const& e){
      // If this tile fails, write an empty disparity
      vw_out() << e.what() << std::endl;
      save_empty_disparity(opt, tile_crop_win, out_disp_file);
      return;
    }

    if (0) {
      // TODO(oalexan1): Make this into a function. Filter the disparity.
      // This needs more testing.
      // Wipe disparities which map to an invalid pixel
      float nan  = std::numeric_limits<float>::quiet_NaN();
      ImageView<PixelMask<PixelGray<float>>> left_masked_image
        = vw::create_mask(DiskImageView<PixelGray<float>>(left_aligned_file), nan);
      ImageView<PixelMask<PixelGray<float>>> right_masked_image
        = vw::create_mask(DiskImageView<PixelGray<float>>(right_aligned_file), nan);
      
      // invalid value for a PixelMask
      PixelMask<PixelGray<float>> nodata_mask = PixelMask<PixelGray<float>>(); 
      ImageViewRef<PixelMask<PixelGray<float>>> interp_right_masked_image
      = interpolate(right_masked_image, BilinearInterpolation(),
                    ValueEdgeExtension<PixelMask<PixelGray<float>>>(nodata_mask));
      
      for (int col = 0; col < left_masked_image.cols(); col++) {
        for (int row = 0; row < left_masked_image.rows(); row++) {

          if (std::isnan(aligned_disp(col, row))) 
            continue;  // already nan

          // If the left pixel is not valid, the disparity cannot be valid
          if (!is_valid(left_masked_image(col, row))) {
            aligned_disp(col, row) = nan;
            continue;
          }

          // If the right pixel is not valid, the disparity cannot be valid
          Vector2 right_pix(col + aligned_disp(col, row), row);
          if (!is_valid(interp_right_masked_image(right_pix.x(), right_pix.y()))) 
            aligned_disp(col, row) = nan;
        }
      }
    }
    
    // Undo the alignment
    asp::unalign_1d_disparity(// Inputs
                              aligned_disp,
                              left_trans_crop_win, right_trans_crop_win,  
                              left_local_mat, right_local_mat,  
                              // Output
                              unaligned_disp_2d);
  }

  // Undo the logic needed for msmw
  if (alg_name == "msmw" || alg_name == "msmw2") {
    opt.gdal_options["TILED"] = "YES";
    opt.raster_tile_size = orig_tile_size;
  }

  // Adjust for the fact that tile_crop_win may not be the same as left_trans_crop_win.
  vw::ImageView<PixelMask<Vector2f>> cropped_disp;
  adjustForCropWin(unaligned_disp_2d, tile_crop_win, left_trans_crop_win, cropped_disp);
  save_disparity(opt, cropped_disp, out_disp_file);
  
  // If unaligned_lr_disp_diff is not empty, adjust it and save it
  if (unaligned_lr_disp_diff.cols() > 0) {
    vw::ImageView<vw::PixelMask<float>> cropped_diff;
    adjustForCropWin(unaligned_lr_disp_diff, tile_crop_win, left_trans_crop_win, cropped_diff);
    std::string lr_disp_diff_file = opt.out_prefix + "-L-R-disp-diff.tif";
    save_lr_disp_diff(opt, cropped_diff, lr_disp_diff_file);
  }

} // End function stereo_correlation_1D

} // namespace asp

// Report how many SGM tiles this process emptied (no valid search ranges, from a
// small mask, a degenerate search range, or the memory limit), so a run that
// silently emptied many tiles does not look fully successful.
void reportSgmEmptyTiles() {
  long long total = 0, empty = 0;
  vw::get_sgm_tile_counts(total, empty);
  if (empty > 0)
    vw_out(vw::WarningMessage) << "SGM/MGM left " << empty << " of " << total
      << " tiles empty (" << (100.0 * double(empty) / double(total))
      << "%), for lack of valid search ranges. If this fraction is large, raise "
      << "--corr-memory-limit-mb.\n";
}

int main(int argc, char* argv[]) {

  try {
    xercesc::XMLPlatformUtils::Initialize();
    
    bool verbose = false;
    asp::ASPGlobalOptions opt;
    std::string output_prefix;
    asp::parseStereoArgs(argc, argv, asp::CorrelationDescription(),
                         verbose, output_prefix, opt);

    // Leave the number of parallel block threads equal to the default unless we
    //  are using SGM in which case only one block at a time should be processed.
    // - Processing multiple blocks is possible, but it is better to use a larger blocks
    //   with more threads applied to the single block.
    // - Thread handling is still a little confusing because opt.num_threads is ONLY used
    //   to control the number of parallel image blocks written at a time.  Everything else
    //   reads directly from vw_settings().default_num_threads()
    vw::CorrelationAlgorithm stereo_alg
      = asp::stereo_alg_to_num(asp::stereo_settings().stereo_algorithm);
    bool using_sgm = (stereo_alg > vw::VW_CORRELATION_BM &&
                      stereo_alg < vw::VW_CORRELATION_OTHER);
    opt.num_threads = vw_settings().default_num_threads();
    if (using_sgm)
      opt.num_threads = 1;

    if (stereo_alg != vw::VW_CORRELATION_BM) {
      // SGM/MGM works best with no prefilter. That one is also turned
      // off in CorrelationView.h.
      vw_out() << "\t--> Using no pre-processing filter with stereo algorithm: "
               << asp::stereo_settings().stereo_algorithm << std::endl;
      asp::stereo_settings().pre_filter_mode = 0;
    } else {
      switch (asp::stereo_settings().pre_filter_mode){
      case 2:
        vw_out() << "\t--> Using LOG pre-processing filter with "
                 << asp::stereo_settings().prefilterKernelWidth << " sigma blur.\n"; 
      break;
      case 1:
        vw_out() << "\t--> Using subtracted mean pre-processing filter with "
                 << asp::stereo_settings().prefilterKernelWidth << " sigma blur.\n";
        break;
      default:
        vw_out() << "\t--> Using No pre-processing filter." << std::endl;
      }
    }

    // Integer correlator requires large tiles
    //---------------------------------------------------------
    int ts = asp::stereo_settings().corr_tile_size_ovr;

    // GDAL block write sizes must be a multiple to 16 so if the input value is
    //  not a multiple of 16 increase it until it is.
    const int TILE_MULTIPLE = 16;
    if (ts % TILE_MULTIPLE != 0)
      ts = ((ts / TILE_MULTIPLE) + 1) * TILE_MULTIPLE;
      
    opt.raster_tile_size = Vector2i(ts, ts);
    vw_out() << "\n[ " << asp::current_posix_time_string() << " ]: Stage 1 --> CORRELATION\n";

    // Track how many SGM tiles come back empty in this process (reported below).
    vw::reset_sgm_tile_counts();

    if (asp::stereo_settings().alignment_method == "local_epipolar") {
      // Need to have the low-res 2D disparity to later guide the
      // per-tile correlation. Use here the ASP MGM algorithm as the
      // most reliable one, unless we do good old block-matching
      if (asp::stereo_settings().compute_low_res_disparity_only) {
        if (asp::stereo_settings().stereo_algorithm != "asp_bm")
          asp::stereo_settings().stereo_algorithm = "asp_mgm";
        asp::stereo_correlation_2D(opt);
        reportSgmEmptyTiles();
        return 0;
      }
      // This will be invoked per-tile.
      asp::stereo_correlation_1D(opt);
    } else {
      // Do 2D correlation. The first time this is invoked it will
      // compute the low-res disparity unless told not to.
      asp::stereo_correlation_2D(opt);
    }

    // This will have no effect for non asp_sgm/asp_mgm algorithms as the
    // counter won't be incremented.
    reportSgmEmptyTiles();

    vw_out() << "\n[ " << asp::current_posix_time_string() << " ]: CORRELATION FINISHED\n";
    
    xercesc::XMLPlatformUtils::Terminate();
  } ASP_STANDARD_CATCHES;

  return 0;
}
