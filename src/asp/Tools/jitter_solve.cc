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

/// \file jitter_adjust.cc
///
/// Use n adjustments for every camera, placed at several lines in the image
// with interpolation between them. The pdf doc has more info.

// TODO(oalexan1): Move some UsgsAstroLsSensorModel functions from
// here and from LinescanDGModel.cc to CsmUtils.cc.

// TODO(oalexan1): Why jitter_solve does not use all threads?

#include <asp/Sessions/StereoSessionFactory.h>
#include <asp/Sessions/CameraUtils.h>
#include <asp/Camera/CsmModel.h>
#include <asp/Camera/CsmUtils.h>
#include <asp/Camera/BundleAdjustCamera.h>
#include <asp/Camera/BundleAdjustGcp.h>
#include <asp/Camera/BundleAdjustOutliers.h>
#include <asp/asp_config.h>
#include <asp/IsisIO/BundleAdjustIsis.h>
#include <asp/Camera/JitterSolveCostFuns.h>
#include <asp/Camera/JitterSolveUtils.h>
#include <asp/Camera/JitterSolveOrbit.h>
#include <asp/Camera/BaseCostFuns.h>
#include <asp/Rig/RigConfig.h>
#include <asp/Camera/JitterSolveRigUtils.h>
#include <asp/Camera/LinescanUtils.h>
#include <asp/Camera/BundleAdjustResiduals.h>
#include <asp/Core/Macros.h>
#include <asp/Core/AspProgramOptions.h>
#include <asp/Core/AspLog.h>
#include <asp/Core/StereoSettings.h>
#include <asp/Core/BaseCameraUtils.h>
#include <asp/Core/BundleAdjustUtils.h>
#include <asp/Core/GCP.h>
#include <asp/Core/IpMatchingAlgs.h>
#include <asp/Core/CameraTransforms.h>
#include <asp/Core/ImageUtils.h>
#include <asp/Core/PointUtils.h>
#include <asp/Core/FileUtils.h>
#include <asp/Core/Nvm.h>
#include <asp/Core/Bathymetry.h>

#include <vw/BundleAdjustment/ControlNetwork.h>
#include <vw/Image/ImageChannels.h>
#include <vw/BundleAdjustment/ControlNetworkLoader.h>
#include <vw/Core/Stopwatch.h>
#include <vw/Math/RandomSet.h>
#include <vw/Cartography/CameraBBox.h>
#include <vw/Cartography/GeoReferenceBaseUtils.h>
#include <vw/Camera/CameraImage.h>
#include <vw/Cartography/DatumUtils.h>
#include <vw/FileIO/FileTypes.h>
#include <vw/FileIO/FileUtils.h>

#include <usgscsm/UsgsAstroLsSensorModel.h>
#include <usgscsm/UsgsAstroFrameSensorModel.h>
#include <usgscsm/Utilities.h>

#include <xercesc/util/PlatformUtils.hpp>

#include <set>

namespace po = boost::program_options;
namespace fs = boost::filesystem;

using namespace vw;

namespace asp {

// A scoped timer for profiling the non-eval phases. Prints the elapsed seconds
// when it goes out of scope. Grep the log for "jitter_timing:".
struct PhaseTimer {
  vw::Stopwatch sw;
  std::string name;
  PhaseTimer(std::string const& n): name(n) { sw.start(); }
  ~PhaseTimer() {
    sw.stop();
    vw::vw_out() << "jitter_timing: " << name << " = " << sw.elapsed_seconds() << " s\n";
  }
};

struct Options: public asp::BaBaseOptions {
  int num_lines_per_position, num_lines_per_orientation, num_anchor_points_per_image,
    num_anchor_points_per_tile;
  std::string anchor_weight_image;
  std::string anchor_dem, rig_config;
  int num_anchor_points_extra_lines;
  bool initial_camera_constraint, fix_rig_translations, fix_rig_rotations,
    use_initial_rig_transforms;
  double quat_norm_weight, anchor_weight, anchor_dem_uncertainty, roll_weight,
    yaw_weight, smoothness_weight, orientation_uncertainty;
  int max_num_tri_points;
  double max_anchor_to_tri_points_ratio;
  int max_anchor_points_total; // computed from the ratio, not a direct option
  std::map<int, int> cam2group;
  std::set<int> fixed_cameras_indices;
  std::string orbit_uncertainty_str;
  vw::Vector2 orbit_uncertainty;
  double orbit_uncertainty_power;
  int orbit_polynomial_degree;
  std::string orbit_along_track_uncertainty_str;
  vw::Vector2 orbit_along_track_uncertainty;
  std::string orbit_curve_uncertainty_str;
  vw::Vector2 orbit_curve_uncertainty;
  double orbit_continuity_uncertainty;
  double bracket_len;
};

void handle_arguments(int argc, char *argv[], Options& opt, rig::RigSet & rig) {

  po::options_description general_options("");
  general_options.add_options()
    ("output-prefix,o",  po::value(&opt.out_prefix), "Prefix for output filenames.")
    ("session-type,t",   po::value(&opt.stereo_session)->default_value(""),
     "Select the stereo session type to use for processing. Usually the program "
     "can select this automatically by the file extension, except for xml cameras. "
     "See the doc for options.")
    ("input-adjustments-prefix",  po::value(&opt.input_prefix),
     "Prefix to read initial adjustments from, written by bundle_adjust. "
     "Not required. Cameras in .json files in ISD or model state format "
     "can be passed in with no adjustments.")
    ("num-lines-per-position", po::value(&opt.num_lines_per_position)->default_value(-1),
     "Resample the input camera positions and velocities, using this many lines per "
     "produced position and velocity. If not set, use the positions and velocities "
     "from the CSM file as they are.")
    ("num-lines-per-orientation", po::value(&opt.num_lines_per_orientation)->default_value(-1),
     "Resample the input camera orientations, using this many lines per produced "
     "orientation. If not set, use the orientations from the CSM file as they are.")
    ("match-first-to-last",
     po::bool_switch(&opt.match_first_to_last)->default_value(false)->implicit_value(true),
     "Match first several images to last several images by extending the logic of "
     "--overlap-limit past the last image to the earliest ones.")
    ("overlap-limit",        po::value(&opt.overlap_limit)->default_value(0),
     "Limit the number of subsequent images to search for matches to the current image "
     "to this value. By default match all images.")
    ("match-files-prefix",  po::value(&opt.match_files_prefix)->default_value(""),
     "Use the match files from this prefix. The order of images in each interest point "
     "match file need not be the same as for input images.")
    ("clean-match-files-prefix",  po::value(&opt.clean_match_files_prefix)->default_value(""),
     "Use as input match files the *-clean.match files from this prefix. The order of "
     "images in each interest point match file need not be the same as for input images.")
    ("matches-as-txt",
     po::bool_switch(&asp::stereo_settings().matches_as_txt)->default_value(false)->implicit_value(true),
     "Read and write match files as plain text instead of binary. See the documentation "
     "for details.")
    ("isis-cnet", po::value(&opt.isis_cnet)->default_value(""),
     "Read a control network having interest point matches from this binary file "
     "in the ISIS jigsaw format. This can be used with any images and cameras "
     "supported by ASP.")
    ("nvm", po::value(&opt.nvm)->default_value(""),
     "Read a control network having interest point matches from this file in the NVM "
     "format. This can be used with any images and cameras supported by ASP.")
    ("min-matches", po::value(&opt.min_matches)->default_value(30),
     "Set the minimum  number of matches between images that will be considered.")
    ("max-pairwise-matches", po::value(&opt.max_pairwise_matches)->default_value(10000),
     "Reduce the number of matches per pair of images to at most this "
     "number, by selecting a random subset, if needed. This happens "
     "when setting up the optimization, and before outlier filtering. "
     "Set to 0 to load no matches (use with GCP only).")
    ("max-num-tri-points", po::value(&opt.max_num_tri_points)->default_value(-1),
     "If positive, reduce the number of triangulated (tie) points to at most this "
     "number, by selecting a random subset. This happens after filtering outliers "
     "with --max-initial-reprojection-error, and complements the per-pair limit set "
     "by --max-pairwise-matches. It helps balance and bound the problem size for "
     "very large networks. See also --max-gcp-to-tri-points-ratio and "
     "--max-anchor-points-to-tri-points-ratio.")
    ("max-gcp-to-tri-points-ratio",
     po::value(&opt.max_gcp_to_tri_points_ratio)->default_value(-1.0),
     "If non-negative, reduce the number of ground control points (GCP) to at most "
     "this ratio times the number of triangulated (tie) points (counted after any "
     "reduction from --max-num-tri-points), by selecting a random subset. This keeps "
     "the GCP from dominating the problem.")
    ("max-anchor-points-to-tri-points-ratio",
     po::value(&opt.max_anchor_to_tri_points_ratio)->default_value(-1.0),
     "If non-negative, reduce the number of anchor points to at most this ratio times "
     "the number of triangulated (tie) points (counted after any reduction from "
     "--max-num-tri-points), by selecting a random subset. The anchor points are first "
     "created with --num-anchor-points or --num-anchor-points-per-tile (one of which "
     "must be set), then pruned. Requires --anchor-dem.")
    ("min-triangulation-angle", po::value(&opt.min_triangulation_angle)->default_value(0.1),
     "The minimum angle, in degrees, at which rays must meet at a triangulated point to "
     "accept this point as valid. It must be a positive value.")
    ("max-initial-reprojection-error",
     po::value(&opt.max_init_reproj_error)->default_value(20),
     "Filter as outliers any triangulated points that have a reprojection error "
     "(in pixels) of more than this value, with the initial cameras. Since jitter "
     "corrections are supposed to be small and cameras bundle-adjusted by now, "
     "this value need not be too big. Does not apply to GCP.")
    ("max-gcp-reproj-err",
     po::value(&opt.max_gcp_reproj_err)->default_value(-1.0),
     "If positive, after each pass remove GCPs whose mean reprojection error "
     "(averaged over all cameras seeing that point) is more than this, in pixels.")
    ("gcp-robust-threshold",
     po::value(&opt.gcp_robust_threshold)->default_value(-1.0),
     "If positive, apply a robust cost function (of type --cost-function) to the "
     "ground control point (GCP) residuals, with this threshold. The GCP residual "
     "is the difference between the optimized and measured GCP position, divided "
     "by the GCP sigma from the GCP file. The threshold should be comparable to "
     "the largest such normalized residual to expect from reasonable GCP. This "
     "attenuates the contribution of noisy GCP. See also --max-gcp-reproj-err.")
    ("cost-function", po::value(&opt.cost_function)->default_value("Cauchy"),
     "Choose the robust cost function to use, as in bundle_adjust, from: Cauchy, "
     "PseudoHuber, Huber, L1, L2. This selects the loss applied to the robust "
     "residuals.")
    ("robust-threshold", po::value(&opt.robust_threshold)->default_value(0.5),
     "Set the threshold for the Cauchy robust cost function. Increasing this makes "
     "the solver focus harder on the larger errors.")
    ("image-list", po::value(&opt.image_list)->default_value(""),
     "A file containing the list of images, when they are too many to specify on the "
     "command line. Use space or newline as separator. See also --camera-list.")
    ("camera-list", po::value(&opt.camera_list)->default_value(""),
     "A file containing the list of cameras, when they are too many to specify on "
     "the command line. If the images have embedded camera information, such as for ISIS, "
     "this file may be omitted, or specify the image names instead of camera names.")
    ("parameter-tolerance",  po::value(&opt.parameter_tolerance)->default_value(1e-12),
     "Stop when the relative error in the variables being optimized is less than this.")
    ("num-iterations",       po::value(&opt.num_iterations)->default_value(500),
     "Set the maximum number of iterations.")
    ("tri-weight", po::value(&opt.tri_weight)->default_value(0.1),
     "The weight to give to the constraint that optimized triangulated points stay "
      "close to original triangulated points. A positive value will help ensure the "
      "cameras do not move too far, but a large value may prevent convergence. It is "
      "suggested to use here 0.1 to 0.5. This will be divided by ground sample distance "
      "(GSD) to convert this constraint to pixel units, since the reprojection errors "
      "are in pixels. See also --tri-robust-threshold. Does not apply to GCP or points "
      "constrained by a DEM.")
    ("tri-robust-threshold",
     po::value(&opt.tri_robust_threshold)->default_value(0.1),
     "The robust threshold to attenuate large differences between initial and "
     "optimized triangulation points, after multiplying them by --tri-weight and "
     "dividing by GSD. This is less than --robust-threshold, as the primary goal "
     "is to reduce pixel reprojection errors, even if that results in big differences "
      "in the triangulated points. It is suggested to not modify this value, "
      "and adjust instead --tri-weight.")
    ("heights-from-dem",   po::value(&opt.heights_from_dem)->default_value(""),
     "Assuming the cameras have already been bundle-adjusted and aligned to a "
     "known DEM, constrain the triangulated points to be close to this DEM. See also "
     "--heights-from-dem-list and --heights-from-dem-uncertainty.")
    ("heights-from-dem-list", po::value(&opt.heights_from_dem_list)->default_value(""),
     "Specify a list of DEMs to constrain against, one per line, in a plain text "
     "file. This is analogous to --heights-from-dem, but for several DEMs. Useful "
     "for co-optimizing over multiple sites. The DEMs may overlap. Where they do "
     "and disagree on a point's height, the first listed DEM is used and a warning "
     "is printed.")
    ("heights-from-dem-uncertainty",
     po::value(&opt.heights_from_dem_uncertainty)->default_value(-1.0),
     "The DEM uncertainty (1 sigma, in meters). Must be positive. A smaller value "
     "constrains more the triangulated points to the DEM specified via --heights-from-dem.")
    ("heights-from-dem-robust-threshold",
     po::value(&opt.heights_from_dem_robust_threshold)->default_value(0.1),
     "The robust threshold to use to keep the triangulated points close to the DEM if "
      "specified via --heights-from-dem. This is applied after the point differences "
      "are divided by --heights-from-dem-uncertainty. It will attenuate large height "
      "difference outliers. It is suggested to not modify this value, and adjust instead "
      "--heights-from-dem-uncertainty.")
    ("num-anchor-points", po::value(&opt.num_anchor_points_per_image)->default_value(0),
     "How many anchor points to create per image. They will be uniformly distributed. "
     "Anchor points are strongly recommended (together with --anchor-dem and "
     "--anchor-dem-uncertainty) to keep the solution stable, especially for linescan "
     "cameras. Mutually exclusive with --num-anchor-points-per-tile.")
    ("num-anchor-points-per-tile",
     po::value(&opt.num_anchor_points_per_tile)->default_value(0),
     "How many anchor points to create per 1024 x 1024 image tile. They will be uniformly "
     "distributed. Useful when images of vastly different sizes (such as frame and "
     "linescan) are used together. Mutually exclusive with --num-anchor-points.")
    ("anchor-dem-uncertainty", po::value(&opt.anchor_dem_uncertainty)->default_value(-1.0),
     "The uncertainty of anchor points (1 sigma, measured in meters on the ground). Each "
     "anchor ground point, where a ray through an anchor pixel meets the anchor DEM, is "
     "held fixed, and this sets the strength of the reprojection error that ties the camera "
     "to that point. A smaller value holds the cameras more firmly. The anchor cost is in "
     "pixels, so this ground uncertainty is converted to pixels by dividing by the ground "
     "sample distance at each anchor point. Set also --num-anchor-points and --anchor-dem. "
     "See the manual for the full discussion.")
    ("anchor-weight", po::value(&opt.anchor_weight)->default_value(0.0),
     "Obsolete. A raw weight on each anchor point reprojection error, in pixels, not "
     "adjusted for the ground sample distance. Use --anchor-dem-uncertainty instead, which "
     "is in meters on the ground and easier to interpret. Mutually exclusive with it. This "
     "option will be removed in a future version.")
    ("anchor-dem",  po::value(&opt.anchor_dem)->default_value(""),
     "Use this DEM to create anchor points.")
    ("num-anchor-points-extra-lines",
     po::value(&opt.num_anchor_points_extra_lines)->default_value(0),
     "Start placing anchor points this many lines before first image line "
     "and after last image line. Applies only to linescan cameras.")
    ("camera-position-uncertainty",
     po::value(&opt.camera_position_uncertainty_str)->default_value(""),
     "A file having on each line the image name and the horizontal and vertical camera "
     "position uncertainty (1 sigma, in meters). This strongly constrains the movement of "
     "cameras, potentially at the expense of accuracy. To have the same uncertainties for "
     "all cameras, pass instead of a file name two values separated by a comma (no "
     "spaces).")
    ("camera-position-uncertainty-power",
     po::value(&opt.camera_position_uncertainty_power)->default_value(2.0),
     "A higher value makes the cost function rise more steeply when "
     "--camera-position-uncertainty is close to being violated. Must be at least 2. "
     "See the documentation for details.")
    ("orbital-group-list", po::value(&opt.orbital_group_list)->default_value(""),
     "Pull the position samples of the linescan cameras in each group to one smooth "
     "orbit curve. Pass a comma-separated list of files, each listing the images of "
     "one group. Set the strength with --orbit-uncertainty.")
    ("orbit-uncertainty",
     po::value(&opt.orbit_uncertainty_str)->default_value(""),
     "The horizontal (across-track) and vertical uncertainty, in meters (1 sigma), of "
     "the camera position samples relative to the orbit curve. Two values, separated "
     "by a comma.")
    ("orbit-uncertainty-power",
     po::value(&opt.orbit_uncertainty_power)->default_value(2.0),
     "A higher value makes the orbit constraint rise more steeply past "
     "--orbit-uncertainty. Must be at least 2.")
    ("orbit-polynomial-degree",
     po::value(&opt.orbit_polynomial_degree)->default_value(2),
     "The degree of the polynomial in the along-track coordinate that models the "
     "orbit curve, in ECEF. Can be 1, 2, or 3.")
    ("orbit-along-track-uncertainty",
     po::value(&opt.orbit_along_track_uncertainty_str)->default_value(""),
     "Also constrain the camera position samples along the orbit. Two values, in "
     "meters (1 sigma), separated by a comma: the uncertainty of each sample relative "
     "to its initial along-track position, allowing for one offset per camera and "
     "one stretch rate per orbital group, and the uncertainty of each camera offset. "
     "Needs --orbital-group-list.")
    ("orbit-curve-uncertainty",
     po::value(&opt.orbit_curve_uncertainty_str)->default_value(""),
     "Keep the orbit curve of each orbital group near its initial fit. Two values, "
     "the across-track and vertical uncertainty in meters (1 sigma), applied at the "
     "ends and the middle of the group, separated by a comma. Needs "
     "--orbital-group-list.")
    ("orbit-continuity-uncertainty",
     po::value(&opt.orbit_continuity_uncertainty)->default_value(0.0),
     "Keep consecutive cameras of each orbital group in agreement where their pose "
     "times overlap. Only cameras pointing within a degree of each other are "
     "paired. The position difference, and the orientation difference as a "
     "ground displacement, have this uncertainty, in meters (1 sigma). Needs "
     "--orbital-group-list.")
    ("camera-position-weight", po::value(&opt.camera_position_weight)->default_value(0.0),
     "A soft constraint to keep the camera positions close to the original values. "
     "It is meant to prevent a wholesale shift of the cameras. It can impede "
     "the reduction in reprojection errors. It adjusts to the ground sample distance "
     "and the number of interest points in the images. The computed "
     "discrepancy is attenuated with --camera-position-robust-threshold.")
    ("camera-position-robust-threshold",
     po::value(&opt.camera_position_robust_threshold)->default_value(0.1),
     "The robust threshold to attenuate large discrepancies between initial and "
     "optimized camera positions with the option --camera-position-weight. "
     "This is less than --robust-threshold, as the primary goal "
     "is to reduce pixel reprojection errors, even if that results in big differences "
     "in the camera positions. It is suggested to not modify this value, "
     "and adjust instead --camera-position-weight.")
    ("reference-terrain", po::value(&opt.reference_terrain)->default_value(""),
     "An externally provided trustworthy reference terrain to use as a constraint. It can "
     "be either a DEM or a point cloud in CSV format. It must be well-aligned with the "
     "input cameras.")
    ("max-num-reference-points",
     po::value(&opt.max_num_reference_points)->default_value(50000),
     "Maximum number of (randomly picked) points from the --reference-terrain dataset.")
    ("stereo-prefix-list", po::value(&opt.stereo_prefix_list)->default_value(""),
     "List of stereo prefixes (one per line) having disparities for the "
     "--reference-terrain option.")
    ("reference-terrain-uncertainty",
     po::value(&opt.reference_terrain_uncertainty)->default_value(1.0),
     "The uncertainty (1 sigma, in meters), for the dataset in --reference-terrain. "
     "A smaller value will result in a stronger constraint. It is suggested to not "
     "not make this too small as it may prevent convergence.")
    ("reference-terrain-robust-threshold",
     po::value(&opt.reference_terrain_robust_threshold)->default_value(0.1),
     "The robust threshold, in pixels, for the option --reference-terrain. It is suggested "
     "to not modify this value, and adjust instead --reference-terrain-uncertainty.")
    ("csv-format",
     po::value(&opt.csv_format_str)->default_value(""), asp::csv_opt_caption().c_str())
    ("csv-srs",
     po::value(&opt.csv_srs)->default_value(""),
     "The PROJ or WKT string for interpreting the entries in input CSV files.")
    ("rotation-weight", po::value(&opt.rotation_weight)->default_value(0.0),
     "A higher weight will penalize more deviations from the original camera "
     "orientations. This is not recommended. Use instead ground constraints and "
     "--camera-position-uncertainty.")
    ("orientation-uncertainty",
     po::value(&opt.orientation_uncertainty)->default_value(0.0),
     "A per-pose metric on the camera orientations (1 sigma, in meters). For "
     "each orientation sample, penalize the ground displacement (on a sphere at the "
     "mean terrain radius) relative to its initial value. Use a value similar to "
     "--anchor-dem-uncertainty. The resulting orientation changes are reported in "
     "meters, see the orientation offsets file.")
    ("fixed-image-list", po::value(&opt.fixed_image_list_str)->default_value(""),
     "A file having a list of images (separated by spaces or newlines) whose "
     "cameras should be kept fixed during optimization. Not supported with a rig.")
    ("mapproj-dem", po::value(&opt.mapproj_dem)->default_value(""),
     "If specified, mapproject every pair of matched interest points onto this DEM "
     "and compute their distance, then percentiles of such distances for each image "
     "vs the rest and each image pair. This is done after bundle adjustment "
     "and outlier removal. Measured in meters.")
    ("ip-side-filter-percent",  po::value(&opt.ip_edge_buffer_percent)->default_value(-1.0),
     "Remove matched IPs this percentage from the image left/right sides.")
    ("forced-triangulation-distance",
     po::value(&opt.forced_triangulation_distance)->default_value(-1),
     "When triangulation fails, for example, when input cameras are inaccurate, "
     "artificially create a triangulation point this far ahead of the camera, in units "
     "of meter.")
    ("update-isis-cubes-with-csm-state",
     po::bool_switch(&opt.update_isis_cubes_with_csm_state)->default_value(false)->implicit_value(true),
     "Save the model state of optimized CSM cameras as part of the .cub files. Any prior "
     "version and any SPICE data will be deleted. Mapprojected images obtained with prior "
     "version of the cameras must no longer be used in stereo.")
    ("num-passes",
     po::value(&opt.num_passes)->default_value(2),
     "How many passes of jitter solving to do, with given number of iterations in each "
     "pass.")
    ("rig-config", po::value(&opt.rig_config)->default_value(""),
     "Assume that the cameras are acquired with a set of rigs with this configuration "
     "file. The intrinsics will be read, but not the transforms between sensors, as those "
     "will be auto-computed (unless --use-initial-rig-transforms is set). The optimized "
     "rig, including the sensor transforms, will be saved.")
    ("fix-rig-translations",
     po::bool_switch(&opt.fix_rig_translations)->default_value(false)->implicit_value(true),
     "Fix the translation component of the transforms between the sensors on a "
     "rig.")
     ("fix-rig-rotations",
      po::bool_switch(&opt.fix_rig_rotations)->default_value(false)->implicit_value(true),
     "Fix the rotation component of the transforms between the sensors on a "
     "rig.")
    ("bracket-len", po::value(&opt.bracket_len)->default_value(0.6, "0.6"),
     "With a rig, the pose samples of a non-reference linescan camera past its first "
     "and last image lines may be linearly extrapolated from the reference-sensor "
     "cameras up to this many seconds. Otherwise the image is not used. Lower this "
     "for high-resolution sensors.")
    ("use-initial-rig-transforms",
     po::bool_switch(&opt.use_initial_rig_transforms)->default_value(false)->implicit_value(true),
     "Use the transforms between the sensors (ref_to_sensor_transform) of the rig "
     "given by --rig-config, instead of computing them from the poses of individual "
     "cameras.")
    ("quat-norm-weight", po::value(&opt.quat_norm_weight)->default_value(1.0),
     "How much weight to give to the constraint that the norm of each quaternion must be 1.")
    ("weight-image", po::value(&opt.weight_image)->default_value(""),
     "Given a georeferenced image with float values, for each initial triangulated "
     "point find its location in the image and closest pixel value. Multiply the "
     "reprojection errors in the cameras for this point by this weight value. The solver "
     "will focus more on optimizing points with a higher weight. Points that fall "
     "outside the image and weights that are non-positive, NaN, or equal to nodata "
     "will be ignored.")
     ("anchor-weight-image", po::value(&opt.anchor_weight_image)->default_value(""),
     "Weight image for anchor points. Limits where anchor points are placed and their "
     "weight. These weights multiply the per-anchor weight derived from "
     "--anchor-dem-uncertainty. See also --weight-image.")
    ("roll-weight", po::value(&opt.roll_weight)->default_value(0.0),
     "A weight to penalize the deviation of camera roll orientation as measured from the "
     "along-track direction. Pass in a large value, such as 1e+5. This is best used only "
     "with linescan cameras created with sat_sim. With non-synthetic cameras, add the "
     "--initial-camera-constraint option. Use with --camera-position-weight 1e+6 or so, to "
     "tightly constrain the camera positions.")
    ("yaw-weight", po::value(&opt.yaw_weight)->default_value(0.0),
     "A weight to penalize the deviation of camera yaw orientation as measured from the "
     "along-track direction. Pass in a large value, such as 1e+5. This is best used only "
     "with linescan cameras created with sat_sim. With non-synthetic cameras, add the "
     "--initial-camera-constraint option. Use with --camera-position-weight 1e+6 or so, to "
     "tightly constrain the camera positions.")
     ("smoothness-weight", po::value(&opt.smoothness_weight)->default_value(0.0),
      "A weight to penalize high-frequency changes in the sequence of orientations "
      "in the linescan cameras being optimized. This is internally adjusted based "
      "on the initial curvature of the sequence of orientations. A value of 0.01 "
      "to 0.1 is recommended. This may impede convergence if high. Use with "
      "--camera-position-weight 1e+6 or so, to tightly constrain the camera positions.")
    ("initial-camera-constraint",
     po::bool_switch(&opt.initial_camera_constraint)->default_value(false),
     "When constraining roll and yaw, measure these not in the satellite along-track/ "
     "across-track/down coordinate system, but relative to the initial camera poses. This "
     "is experimental. Internally, the roll weight will then be applied to the camera "
     "pitch angle (rotation around the camera y axis), because the camera coordinate "
     "system is rotated by 90 degrees in the sensor plane relative to the satellite "
     "coordinate system. The goal is the same, to penalize deviations that are not "
     "aligned with satellite pitch.")
    ("fix-gcp-xyz",
     po::bool_switch(&opt.fix_gcp_xyz)->default_value(false)->implicit_value(true),
     "If the GCP are highly accurate, use this option to not float them during the optimization.")
    ("use-lon-lat-height-gcp-error",
     po::bool_switch(&opt.use_llh_error)->default_value(false)->implicit_value(true),
     "Constrain the triangulated points tied to GCP in the longitude, latitude, and height "
     "space, instead of ECEF. The standard deviations in the GCP file are applied in "
     "degrees for latitude and longitude and in meters for height.")
    ("use-neu-gcp-error",
     po::bool_switch(&opt.use_neu_error)->default_value(false)->implicit_value(true),
     "Constrain the triangulated points tied to GCP in the local North, East, and Up "
     "frame at each GCP, instead of ECEF. The three standard deviations in the GCP file "
     "are applied along North, East, and Up, in meters.")
    ("accept-provided-mapproj-dem",
     po::bool_switch(&asp::stereo_settings().accept_provided_mapproj_dem)->default_value(false)->implicit_value(true),
     "Accept the DEM provided on the command line as the one mapprojection was done with, "
     "even if it disagrees with the DEM recorded in the geoheaders of input images.")
    // For bathymetry correction
    ("bathy-mask-list",
     po::value(&asp::stereo_settings().bathy_mask_list)->default_value(""),
     "List of masks to use for bathymetry. Must be one per input image and 1-to-1 with "
     "the images. Pixels classified as water must have non-positive value or be no-data "
     "in the mask, while land pixels must have positive value. This is preliminary work. "
     "This program does not yet model bathymetry.")
    ("bathy-plane",
     po::value(&asp::stereo_settings().bathy_plane),
      "Path to a file containing a plane approximating the water surface, for "
      "bathymetry correction with underwater terrain. This corrects camera rays passing "
      "through water using Snell's law. If multiple images are used and they have "
      "different water surfaces use --bathy-plane-list. Use together with "
      "--refraction-index. See also --bathy-mask-list.")
    ("bathy-plane-list", 
     po::value(&asp::stereo_settings().bathy_plane_list)->default_value(""),
     "Path to a file containing a list of bathy plane files for bathymetry correction, "
     "if more than one. Set one plane file per line. Must specify one plane per input "
     "image, in the same order. Use with --bathy-mask-list and --refraction-index.")
    ("refraction-index",
     po::value(&asp::stereo_settings().refraction_index)->default_value(0),
      "The index of refraction of water to be used in bathymetry correction. "
      "Must be specified and bigger than 1. This index can be computed with "
      "the refr_index program.")
    ("save-cnet-as-gcp",
      po::bool_switch(&opt.save_cnet_as_gcp)->default_value(false)->implicit_value(true),
     "Save the optimized control network, after outlier filtering, in the "
     "format used by ground control points (GCP), including any input GCP. "
     "The xyz sigma is 1 meter for regular non-GCP triangulated points and the "
     "value of --heights-from-dem-uncertainty for DEM-constrained points.")
    ;
    general_options.add(vw::GdalWriteOptionsDescription(opt));
  po::options_description positional("");
  positional.add_options()
    ("input-files", po::value(&opt.image_files));

  po::positional_options_description positional_desc;
  positional_desc.add("input-files", -1);

  std::string usage("<images> <cameras> -o <output prefix> [options]");
  bool allow_unregistered = false;
  std::vector<std::string> unregistered;
  po::variables_map vm =
    asp::check_command_line(argc, argv, opt, general_options, general_options,
                            positional, positional_desc, usage,
                            allow_unregistered, unregistered);

  // Stereo settings must be set after the command line arguments are parsed.

  // TODO(oalexan1): This old option may need to be wiped given the newer
  // recent outlier filtering.
  asp::stereo_settings().ip_edge_buffer_percent = opt.ip_edge_buffer_percent;

  // Do this check first, as the output prefix is needed to log to file. This
  // will be triggered when called with no arguments, so print the general
  // options, which functions as the help message.
  if (opt.out_prefix == "")
    vw_throw(ArgumentErr() << "Missing the output prefix.\n" << usage
             << general_options);

  // Create the output directory
  vw::create_out_dir(opt.out_prefix);

  // Turn on logging to file (after the output directory is created)
  asp::log_to_file(argc, argv, "", opt.out_prefix);

  // For Glog
  google::InitGoogleLogging(argv[0]);

  // This must be done early
  boost::to_lower(opt.stereo_session);

  // Normalize the cost function name, as get_loss_function expects it lower case
  boost::to_lower(opt.cost_function);

  // Separate out GCP files
  bool rm_from_input_list = true;
  opt.gcp_files = vw::get_files_with_ext(opt.image_files, ".gcp", rm_from_input_list);

  if (!opt.image_list.empty()) {
    // Read the images and cameras and put them in 'images_or_cams' to be parsed later
    if (!opt.image_files.empty())
      vw_throw(ArgumentErr() << "The option --image-list was specified, but also "
               << "images or cameras on the command line.\n");
    asp::IntrinsicOptions intr_opts;
    read_image_cam_lists(opt.image_list, opt.camera_list,
      opt.image_files, opt.camera_files, intr_opts); // outputs
    if (intr_opts.num_sensors != 0 || !intr_opts.cam2sensor.empty())
      vw::vw_throw(vw::ArgumentErr() << "Cannot handle intrinsics with jitter_solve.\n");
  } else {
    std::vector<std::string> images_or_cams = opt.image_files;
    bool ensure_equal_sizes = true;
    asp::separate_images_from_cameras(images_or_cams,
                                      opt.image_files, opt.camera_files, // outputs
                                      ensure_equal_sizes);

    // This is needed when several frame camera images are acquired in quick succession
    asp::readGroupStructure(images_or_cams, opt.cam2group);
  }

  // Throw if there are duplicate camera file names.
  asp::check_for_duplicates(opt.image_files, opt.camera_files, opt.out_prefix);

  // Sanity check
  const int num_images = opt.image_files.size();
  if (opt.image_files.size() != opt.camera_files.size())
    vw_throw(ArgumentErr() << "Must have as many cameras as  have images.\n");

  if (opt.image_files.empty())
    vw_throw(ArgumentErr() << "Missing input image files.\n");

  // Find the indices of the images whose cameras are kept fixed
  opt.fixed_cameras_indices.clear();
  if (!opt.fixed_image_list_str.empty()) {
    if (!opt.rig_config.empty())
      vw_throw(ArgumentErr() << "The option --fixed-image-list is not supported "
               << "with a rig.\n");
    std::vector<std::string> fixed_images;
    asp::read_list(opt.fixed_image_list_str, fixed_images);
    std::map<std::string, int> all_indices;
    for (size_t it = 0; it < opt.image_files.size(); it++)
      all_indices[opt.image_files[it]] = it;
    for (size_t it = 0; it < fixed_images.size(); it++) {
      auto map_it = all_indices.find(fixed_images[it]);
      if (map_it == all_indices.end())
        vw_throw(ArgumentErr() << "Could not find image " << fixed_images[it]
                 << " read via --fixed-image-list among the input images.\n");
      opt.fixed_cameras_indices.insert(map_it->second);
    }
    vw_out() << "Number of cameras to keep fixed: "
             << opt.fixed_cameras_indices.size() << "\n";
  }

  // Must have this early check to print a clear message about unsupported
  // camera before any error thrown by StereoSessionFactory.
  std::string err_str;
  try {
    std::string input_dem = ""; // No DEM
    bool allow_map_promote = false, quiet = true;
    asp::SessionPtr session;
      session = asp::StereoSessionFactory::create
                      (opt.stereo_session, // may change
                      opt, opt.image_files[0], opt.image_files[0],
                      opt.camera_files[0], opt.camera_files[0],
                      opt.out_prefix, input_dem,
                      allow_map_promote, quiet);
  } catch (const std::exception& e) {
    // Catch and record any error
    err_str = e.what();
  }
  // First check for unexpected sessions.
  if (!asp::isLinescanCsmSession(opt.stereo_session))
    vw_throw(ArgumentErr() << "Session " << opt.stereo_session
             << " is not supported in jitter_solve. Check your camera files and/or "
             << "specify the -t (--session-type) option.\n");
  // Throw any other errors
  if (err_str != "")
    vw_throw(ArgumentErr() << err_str << "\n");

  if (opt.overlap_limit < 0)
    vw_throw(ArgumentErr() << "Must allow search for matches between "
             << "at least each image and its subsequent one.\n");

  // By default, try to match all of the images
  if (opt.overlap_limit == 0)
    opt.overlap_limit = opt.image_files.size();

  int num_pref = int(!opt.match_files_prefix.empty())
      + int(!opt.clean_match_files_prefix.empty())
      + int(!opt.isis_cnet.empty()) + int(!opt.nvm.empty());
  if (num_pref > 1)
    vw_throw(ArgumentErr() << "Must specify no more than one of: --match-files-prefix, "
             << "--clean-match-files-prefix, --isis-cnet, --nvm.\n");
 if (num_pref == 0 && opt.gcp_files.empty())
    vw_throw(ArgumentErr() << "Neither interest point matches nor GCP were passed in.\n");

  if (opt.max_init_reproj_error <= 0.0)
    vw_throw(ArgumentErr() << "Must have a positive --max-initial-reprojection-error.\n");

  if (opt.tri_weight < 0.0)
    vw_throw(ArgumentErr() << "The value of --tri-weight must be non-negative.\n");

  if (opt.robust_threshold <= 0.0)
    vw_throw(ArgumentErr() << "The value of --robust-threshold must be positive.\n");

  if (opt.tri_robust_threshold <= 0.0)
    vw_throw(ArgumentErr() << "The value of --tri-robust-threshold must be positive.\n");

  // This is a bug fix. The user by mistake passed in an empty height-from-dem string.
  if (!vm["heights-from-dem"].defaulted() && opt.heights_from_dem.empty())
    vw_throw(ArgumentErr()
             << "The value of --heights-from-dem is empty. "
             << "Then it must not be set at all.\n");

  if (!vm["heights-from-dem-list"].defaulted() && opt.heights_from_dem_list.empty())
    vw_throw(ArgumentErr()
             << "The value of --heights-from-dem-list is empty. "
             << "Then it must not be set at all.\n");

  if (!opt.heights_from_dem.empty() && !opt.heights_from_dem_list.empty())
    vw_throw(ArgumentErr()
             << "Cannot set both --heights-from-dem and --heights-from-dem-list. "
             << "Use one or the other.\n");

  // Either the single DEM or the list of DEMs enables the height constraint.
  bool have_heights_from_dem
    = (!opt.heights_from_dem.empty() || !opt.heights_from_dem_list.empty());

   // Same for opt.anchor_dem
   if (!vm["anchor-dem"].defaulted() && opt.anchor_dem.empty())
    vw_throw(ArgumentErr()
             << "The value of --anchor-dem is empty. Then it must not be set at all.\n");

  if (!vm["heights-from-dem-uncertainty"].defaulted() && !have_heights_from_dem)
    vw_throw(ArgumentErr()
             << "The value of --heights-from-dem-uncertainty is set, but neither "
             << "--heights-from-dem nor --heights-from-dem-list is set.\n");

  if (have_heights_from_dem && opt.heights_from_dem_uncertainty <= 0.0)
    vw_throw(ArgumentErr()
             << "The value of --heights-from-dem-uncertainty must be positive.\n");

  if (opt.heights_from_dem_robust_threshold <= 0.0)
    vw_throw(ArgumentErr()
             << "The value of --heights-from-robust-threshold must be positive.\n");

  // Options for reference terrain
  if (!vm["reference-terrain"].defaulted() && opt.reference_terrain.empty())
    vw_throw(ArgumentErr()
             << "The value of --reference-terrain is set and empty. "
             << "Then it must not be set at all.\n");
  if (!vm["reference-terrain-uncertainty"].defaulted() &&
      vm["reference-terrain"].defaulted())
    vw_throw(ArgumentErr()
             << "The value of --reference-terrain-uncertainty is set, "
             << "but --reference-terrain is not set.\n");
  if (opt.reference_terrain_uncertainty <= 0.0)
    vw_throw(ArgumentErr() << "The value of --reference-terrain-uncertainty must be "
              << "positive.\n");
  if (opt.reference_terrain_robust_threshold <= 0.0)
    vw_throw(ArgumentErr() << "The value of --heights-from-robust-threshold must be "
              << "positive.\n");
  if (!opt.reference_terrain.empty()) {

    if (opt.stereo_prefix_list.empty())
      vw_throw(ArgumentErr()
               << "Must set --stereo-prefix-list when --reference-terrain is set.\n");
    if (!opt.rig_config.empty())
      vw_throw(ArgumentErr()
               << "Cannot use --rig-config with --reference-terrain.\n");

    // Must have --csv-format unless the reference terrain is a DEM
    if (opt.csv_format_str.empty()) {
      vw::GeoReference georef;
      bool has_georef = vw::has_image_extension(opt.reference_terrain) &&
                        vw::read_georeference(georef, opt.reference_terrain);
      if (!has_georef)
        vw_throw(ArgumentErr()
                 << "Must set --csv-format when --reference-terrain is set "
                 << "the terrain is not a DEM.\n");
    }
  }

  bool have_camera_position_uncertainty = !opt.camera_position_uncertainty_str.empty();
  bool have_datum = true; // Jitter solving always expects a datum
  bool user_set_param_tol = !vm["parameter-tolerance"].defaulted();
  if (have_camera_position_uncertainty)
   asp::handleCameraPositionUncertainty(opt, have_datum, user_set_param_tol);
  vw::vw_out() << "Parameter tolerance: " << opt.parameter_tolerance << "\n";

  if (opt.use_llh_error && opt.use_neu_error)
    vw_throw(ArgumentErr()
             << "Cannot use both --use-lon-lat-height-gcp-error and --use-neu-gcp-error.\n");

  if (opt.rotation_weight < 0)
    vw_throw(ArgumentErr() << "The rotation weight must be non-negative.\n");

  if (opt.orientation_uncertainty < 0)
    vw_throw(ArgumentErr() << "The orientation uncertainty must be non-negative.\n");

  if (opt.camera_position_weight < 0)
    vw_throw(ArgumentErr() << "The value of --camera-position-weight must be n"
                           << "non-negative.\n");

  if (opt.camera_position_robust_threshold <= 0.0)
    vw_throw(ArgumentErr() << "The value of --camera-position-robust-threshold "
                            << "must be positive.\n");

  if (opt.quat_norm_weight <= 0)
    vw_throw(ArgumentErr() << "The quaternion norm weight must be positive.\n");

  if (opt.roll_weight < 0.0)
    vw_throw(ArgumentErr() << "The roll weight must be non-negative.\n");

  if (opt.yaw_weight < 0.0)
    vw_throw(ArgumentErr() << "The yaw weight must be non-negative.\n");

  // The smoothness weight must be non-negative
  if (opt.smoothness_weight < 0.0)
    vw_throw(ArgumentErr() << "The smoothness weight must be non-negative.\n");

  // Handle the roll/yaw constraint DEM
  if ((opt.roll_weight > 0 || opt.yaw_weight > 0) &&
     !have_heights_from_dem && opt.anchor_dem == "")
      vw::vw_throw(ArgumentErr() << "Cannot use the roll/yaw constraint without a DEM. "
        << "Set --heights-from-dem, --heights-from-dem-list, or --anchor-dem.\n");

  if (opt.num_anchor_points_per_image < 0)
    vw_throw(ArgumentErr() << "The number of anchor points must be non-negative.\n");
  if (opt.num_anchor_points_per_tile < 0)
    vw_throw(ArgumentErr() << "The number of anchor points per tile must be non-negative.\n");

  // Cannot have anchor points both per image and per tile
  if (opt.num_anchor_points_per_image > 0 && opt.num_anchor_points_per_tile > 0)
    vw_throw(ArgumentErr() << "Cannot have anchor points both per image and per tile.\n");

  if (opt.anchor_weight < 0)
    vw_throw(ArgumentErr() << "The anchor weight must be non-negative.\n");

  // The anchor DEM uncertainty (1 sigma, in meters on the ground) is the
  // preferred way to set the anchor constraint strength, instead of the
  // harder-to-interpret anchor weight. The two are mutually exclusive. The
  // uncertainty is in meters, but the anchor cost is a reprojection error in
  // pixels, so the uncertainty is converted to a pixel value by dividing by the
  // ground sample distance at each anchor point (see calcAnchorPoints). The
  // legacy --anchor-weight is a raw pixel weight (deprecated).
  if (!vm["anchor-weight"].defaulted() && !vm["anchor-dem-uncertainty"].defaulted())
    vw_throw(ArgumentErr() << "Cannot set both --anchor-weight and "
             << "--anchor-dem-uncertainty. The latter is preferred.\n");
  if (!vm["anchor-dem-uncertainty"].defaulted() && opt.anchor_dem_uncertainty <= 0)
    vw_throw(ArgumentErr() << "The value of --anchor-dem-uncertainty must be positive.\n");

  if ((opt.anchor_dem_uncertainty > 0 || opt.anchor_weight > 0 ||
       opt.num_anchor_points_per_image > 0 ||
       opt.num_anchor_points_per_tile > 0 || opt.num_anchor_points_extra_lines > 0) &&
      opt.anchor_dem.empty())
    vw::vw_throw(vw::ArgumentErr() << "Anchor points parameters have been specified. "
                 << "Must set  --anchor-dem.\n");

  // The anchor ratio prunes the anchor points after they are created, so an
  // anchor creation mechanism must still be set.
  if (opt.max_anchor_to_tri_points_ratio >= 0) {
    if (opt.num_anchor_points_per_image <= 0 && opt.num_anchor_points_per_tile <= 0)
      vw_throw(ArgumentErr() << "Must set --num-anchor-points or "
               << "--num-anchor-points-per-tile to create anchor points when using "
               << "--max-anchor-points-to-tri-points-ratio.\n");
    if (opt.anchor_dem.empty())
      vw_throw(ArgumentErr() << "Must set --anchor-dem when using "
               << "--max-anchor-points-to-tri-points-ratio.\n");
  }

  // Must have at least one pass
  if (opt.num_passes < 1)
    vw_throw(ArgumentErr() << "Must have at least one pass.\n");

  bool have_rig = !opt.rig_config.empty();

  // The orbit constraint
  if (!opt.orbital_group_list.empty()) {
    std::vector<double> vals = vw::str_to_std_vec(opt.orbit_uncertainty_str, ",");
    if (vals.size() != 2 || vals[0] <= 0 || vals[1] <= 0)
      vw_throw(ArgumentErr() << "With --orbital-group-list, set --orbit-uncertainty "
               << "to two positive values separated by a comma.\n");
    opt.orbit_uncertainty = vw::Vector2(vals[0], vals[1]);
    if (opt.orbit_uncertainty_power < 2.0)
      vw_throw(ArgumentErr() << "The value of --orbit-uncertainty-power must be at "
               << "least 2.\n");
    if (opt.orbit_polynomial_degree < 1 || opt.orbit_polynomial_degree > 3)
      vw_throw(ArgumentErr() << "The value of --orbit-polynomial-degree must be 1, "
               << "2, or 3.\n");
  } else if (!opt.orbit_uncertainty_str.empty()) {
    vw_throw(ArgumentErr() << "The option --orbit-uncertainty needs "
             << "--orbital-group-list.\n");
  }
  opt.orbit_along_track_uncertainty = vw::Vector2(0, 0);
  if (!opt.orbit_along_track_uncertainty_str.empty()) {
    if (opt.orbital_group_list.empty())
      vw_throw(ArgumentErr() << "The option --orbit-along-track-uncertainty needs "
               << "--orbital-group-list.\n");
    std::vector<double> vals
      = vw::str_to_std_vec(opt.orbit_along_track_uncertainty_str, ",");
    if (vals.size() != 2 || vals[0] <= 0 || vals[1] <= 0)
      vw_throw(ArgumentErr() << "Set --orbit-along-track-uncertainty to two positive "
               << "values separated by a comma.\n");
    opt.orbit_along_track_uncertainty = vw::Vector2(vals[0], vals[1]);
  }
  opt.orbit_curve_uncertainty = vw::Vector2(0, 0);
  if (!opt.orbit_curve_uncertainty_str.empty()) {
    if (opt.orbital_group_list.empty())
      vw_throw(ArgumentErr() << "The option --orbit-curve-uncertainty needs "
               << "--orbital-group-list.\n");
    std::vector<double> vals
      = vw::str_to_std_vec(opt.orbit_curve_uncertainty_str, ",");
    if (vals.size() != 2 || vals[0] <= 0 || vals[1] <= 0)
      vw_throw(ArgumentErr() << "Set --orbit-curve-uncertainty to two positive "
               << "values separated by a comma.\n");
    opt.orbit_curve_uncertainty = vw::Vector2(vals[0], vals[1]);
  }
  if (opt.orbit_continuity_uncertainty < 0)
    vw_throw(ArgumentErr() << "The value of --orbit-continuity-uncertainty must be "
             << "non-negative.\n");
  if (opt.orbit_continuity_uncertainty > 0 && opt.orbital_group_list.empty())
    vw_throw(ArgumentErr() << "The option --orbit-continuity-uncertainty needs "
             << "--orbital-group-list.\n");
  if (have_rig) {
    bool have_rig_transforms = opt.use_initial_rig_transforms;
    rig::readRigConfig(opt.rig_config, have_rig_transforms, rig);

    for (size_t i = 0; i < rig.cam_params.size(); i++) {
      auto const& params = rig.cam_params[i];
      if (params.GetDistortion().size() != 0)
        vw::vw_throw(vw::ArgumentErr() << "Distortion is not supported in jitter_solve.\n");
    }

    if (opt.roll_weight > 0 || opt.yaw_weight > 0)
      vw::vw_throw(vw::ArgumentErr() << "Cannot use the roll/yaw constraint with a rig.\n");
  }

  if (opt.bracket_len < 0)
    vw_throw(ArgumentErr() << "The value of --bracket-len must be non-negative.\n");

  if (!have_rig &&
      (opt.use_initial_rig_transforms || opt.fix_rig_translations || opt.fix_rig_rotations))
    vw::vw_throw(vw::ArgumentErr() << "Cannot use --use-initial-rig-transforms, "
                 << "--fix-rig-translations, or --fix-rig-rotations without a rig.\n");

  // If have both anchor DEM and height-from-dem, and these are difrerent, print
  // a warming that the user should check for their agreement.
  if (!opt.anchor_dem.empty() && !opt.heights_from_dem.empty() &&
      opt.anchor_dem != opt.heights_from_dem)
    vw::vw_out(vw::WarningMessage)
      << "The values of --anchor-dem and --heights-from-dem are different. "
      << "Check (with geodiff) that these are in agreement.\n";

  asp::bathyChecks(opt.stereo_session, asp::stereo_settings(), opt.image_files.size());

  return;
}

// Apply the input adjustments to the CSM cameras. Resample linescan models.
// Get pointers to the underlying CSM cameras, as need to manipulate
// those directly. This modifies camera_models in place.
void initResampleCsmCams(Options                     const& opt,
                         std::vector<vw::CamPtr>     const& camera_models,
                         std::vector<asp::CsmModel*>      & csm_models) {

  // Wipe the output
  csm_models.clear();

  for (size_t icam = 0; icam < camera_models.size(); icam++) {
    asp::CsmModel * csm_cam = asp::csm_model(camera_models[icam]);

    // Sanity check
    if (csm_cam == NULL)
      vw::vw_throw(vw::ArgumentErr() << "Expecting CSM cameras.\n");

    if (!opt.input_prefix.empty())
      asp::applyAdjustmentToCsmCamera(opt.image_files[icam],
                                      opt.camera_files[icam],
                                      opt.input_prefix,
                                      camera_models[icam],
                                      csm_cam);

    // Get the underlying linescan model or frame model
    UsgsAstroLsSensorModel * ls_model
      = dynamic_cast<UsgsAstroLsSensorModel*>((csm_cam->m_gm_model).get());
    UsgsAstroFrameSensorModel * frame_model
      = dynamic_cast<UsgsAstroFrameSensorModel*>((csm_cam->m_gm_model).get());

    if (ls_model == NULL && frame_model == NULL)
      vw_throw(ArgumentErr()
               << "Expecting the cameras to be of CSM linescan or frame type.\n");

    // Normalize quaternions. Later, the quaternions being optimized will
    // be kept close to being normalized.  This makes it easy to ensure
    // that quaternion interpolation gives good results, especially that
    // some quaternions may get optimized and some not.
    if (ls_model != NULL) {
      asp::normalizeQuaternions(ls_model);
      // The provided tabulated positions, velocities and quaternions may be too few,
      // so resample them with --num-lines-per-position and --num-lines-per-orientation,
      // if those are set. A fixed camera is kept as given.
      if (opt.fixed_cameras_indices.find(icam) == opt.fixed_cameras_indices.end())
        resampleModel(opt.num_lines_per_position, opt.num_lines_per_orientation,
                      ls_model);
    } else if (frame_model != NULL) {
      normalizeQuaternions(frame_model);
    } else {
      vw::vw_throw(vw::ArgumentErr()
        << "Expecting the cameras to be of CSM linescan or frame type.\n");
    }

    csm_models.push_back(csm_cam);
  }
}

// Create structures for pixels, xyz, and weights, to be used in optimization.
// Later there will be another pass to add weights for the anchor points.
// Here more points may be flagged as outliers.
void createProblemStructure(Options                      const& opt,
                            asp::CRN                    const& crn,
                            vw::ControlNetwork       const& cnet,
                            std::vector<double>          const& tri_points_vec,
                            // Outputs
                            std::set<int> & outliers,
                            std::vector<std::vector<asp::JitterObs>> & obs_vec) {

  // If to use a weight image
  bool have_weight_image = (!opt.weight_image.empty());
  vw::ImageViewRef<vw::PixelMask<float>> weight_image;
  float weight_image_nodata = -std::numeric_limits<float>::max();
  vw::GeoReference weight_image_georef;
  if (have_weight_image)
    vw::readGeorefImage(opt.weight_image,
      weight_image_nodata, weight_image_georef, weight_image);

  int num_cameras = opt.camera_models.size();

  // Wipe and resize
  obs_vec.resize(0);
  obs_vec.resize(num_cameras);

  for (int icam = 0; icam < (int)crn.size(); icam++) {
    for (auto fiter = crn[icam].begin(); fiter != crn[icam].end(); fiter++) {

      // The index of the 3D point
      int ipt = (**fiter).m_point_id;

      if (outliers.find(ipt) != outliers.end())
        continue; // Skip outliers

      // The observed value for the projection of point with index ipt into
      // the camera with index icam.
      Vector2 observation = (**fiter).m_location;

      // Per-IP pixel sigma. Default match files store (1, 1). A NaN sigma
      // is treated as a sigma of 1.0. A non-positive sigma is skipped
      // (matches bundle_adjust).
      // The jitter cost functor uses a scalar weight applied to both axes,
      // so anisotropic sigma collapses to weight = 2 / (sigma_x + sigma_y).
      Vector2 pixel_sigma = (**fiter).m_scale;
      if (!asp::sanitizePixelSigma(pixel_sigma)) {
        outliers.insert(ipt);
        continue;
      }
      double weight = 2.0 / (pixel_sigma[0] + pixel_sigma[1]);

      // If we have a weight image, use it to scale the weight
      if (have_weight_image) {
        const double * tri_point = &tri_points_vec[0] + ipt * NUM_XYZ_PARAMS;
        Vector3 ecef(tri_point[0], tri_point[1], tri_point[2]);
        vw::PixelMask<float> img_wt
          = vw::closestPixelVal(weight_image, weight_image_georef, ecef);

        // Flag bad weights as outliers
        if (!is_valid(img_wt) || std::isnan(img_wt.child()) || img_wt.child() <= 0.0) {
          outliers.insert(ipt);
          continue;
        }

        weight *= img_wt.child();
      }

      bool is_anchor = false;
      obs_vec[icam].push_back(asp::JitterObs(observation, weight, is_anchor, ipt));
    }
  }

  return;
}

// Run one pass of solving for jitter. At each pass the cameras we have so far
// are used to triangulate the points and the DEM constraint is refreshed if
// applicable, and then the cameras are optimized. More than one pass
// was shown to improve the accuracy.
void jitterSolvePass(int                                 pass,
                     bool                                have_rig,
                     Options                      const& opt,
                     asp::CRN                     const& crn,
                     std::vector<RigCamInfo>      const& rig_cam_info,
                     TimestampMap                 const& timestamp_map,
                     // Outputs
                     vw::ControlNetwork                & cnet,
                     std::set<int>                     & outliers,
                     std::vector<asp::CsmModel*>       & csm_models,
                     std::vector<std::vector<vw::Vector3>> & orig_cam_positions,
                     std::vector<double>               & orig_tri_points_vec,
                     std::vector<std::vector<double>>  & orig_curvatures,
                     std::vector<std::vector<asp::OrientationSampleRays>> & orig_orientation_rays,
                     std::vector<asp::OrbitGroup>      & orig_orbit_groups,
                     rig::RigSet                       & rig,
                     std::vector<double>               & ref_to_curr_sensor_vec) {

  vw::vw_out() << "\nJitter solving pass: " << pass << "\n";
  PhaseTimer t_pass("jitterSolvePass total (incl. Ceres solve)");

  // If some of the input cameras are frame, need to store position and
  // quaternion variables for them outside the camera model.
  // TODO(oalexan1): Revisit this decision now that frame camera
  // params are no longer private.
  std::vector<double> frame_params;
  initFrameCameraParams(csm_models, frame_params);

  // Update tri points from DEM and create anchor xyz from DEM.
  bool have_dem = (!opt.heights_from_dem.empty() || !opt.heights_from_dem_list.empty());
  std::vector<Vector3> dem_xyz_vec;
  vw::GeoReference dem_georef, anchor_georef;
  ImageViewRef<PixelMask<double>> interp_anchor_dem;
  bool warn_only = false; // for jitter solving we always know well the datum
  if (have_dem) {
    PhaseTimer t("read heights-from-dem and update tri points");
    // The DEM datum is checked inside, against opt.datum. This also returns the
    // first DEM's georef in dem_georef, used below for the roll/yaw constraint.
    asp::updateTriPtsFromDemList(cnet, outliers, opt.camera_models,
                                 opt.heights_from_dem, opt.heights_from_dem_list,
                                 &opt.datum,
                                 dem_xyz_vec, dem_georef, // outputs
                                 opt.num_threads); // CSM cameras are thread-safe
  }
  if (opt.anchor_dem != "") {
    vw::vw_out() << "Reading the DEM for the --anchor-dem constraint.\n";
    asp::create_interp_dem(opt.anchor_dem, anchor_georef, interp_anchor_dem);
    vw::checkDatumConsistency(opt.datum, anchor_georef.datum(), warn_only);
  }

  // Handle the roll/yaw constraint DEM. We already checked that one of thse cases should work
  vw::GeoReference roll_yaw_georef;
  if (opt.roll_weight > 0 || opt.yaw_weight > 0) {
    if (have_dem) {
      // dem_georef is the first heights-from-dem DEM's georef
      roll_yaw_georef = dem_georef;
      vw::vw_out() << "Using the DEM from --heights-from-dem "
                   << "for the roll/yaw constraint.\n";
    } else if (opt.anchor_dem != "") {
      roll_yaw_georef = anchor_georef;
      vw::vw_out() << "Using the DEM from --anchor-dem for the roll/yaw constraint.\n";
    }
  }

  int num_cameras = opt.camera_models.size();
  if (num_cameras < 1)
    vw_throw(ArgumentErr() << "Expecting at least one input camera.\n");

  // Put the triangulated points in a vector. Update the cnet from the DEM,
  // if we have one. Later will add here the anchor points.
  std::vector<double> local_orig_tri_points_vec, tri_points_vec;
  asp::formTriVec(dem_xyz_vec, have_dem, opt.heights_from_dem_uncertainty,
    cnet, local_orig_tri_points_vec, tri_points_vec); // outputs

  // The per-camera pixel observations (tie points and anchor points) used in
  // optimization. Each carries its pixel, weight, anchor flag, and xyz index.
  std::vector<std::vector<asp::JitterObs>> obs_vec;
  {
    PhaseTimer t("create problem structure");
    createProblemStructure(opt, crn, cnet, tri_points_vec,
                           // Outputs
                           outliers, obs_vec);
  }

  // Find anchor points and append them to obs_vec. Anchors need a count and a
  // strength, set either via --anchor-dem-uncertainty (meters) or the legacy
  // --anchor-weight (pixels).
  if ((opt.num_anchor_points_per_image > 0 || opt.num_anchor_points_per_tile > 0) &&
       (opt.anchor_dem_uncertainty > 0 || opt.anchor_weight > 0))
    asp::calcAnchorPoints(opt,
                          opt.num_anchor_points_per_image,
                          opt.num_anchor_points_per_tile,
                          opt.num_anchor_points_extra_lines,
                          opt.max_anchor_points_total,
                          opt.fixed_cameras_indices,
                          opt.anchor_dem_uncertainty,
                          opt.anchor_weight,
                          opt.anchor_weight_image,
                          interp_anchor_dem, anchor_georef, csm_models,
                          // Append to these
                          obs_vec,
                          local_orig_tri_points_vec, tri_points_vec);

  // Print a summary of the counts actually used, after any reductions. The
  // triangulated points and GCP are counted from the control network, skipping
  // outliers. The anchor points are counted from the problem structure. This is
  // done once, as these do not change across passes.
  if (pass == 0) {
    int num_tri = 0, num_gcp = 0, num_anchor = 0;
    for (int ipt = 0; ipt < (int)cnet.size(); ipt++) {
      if (outliers.find(ipt) != outliers.end())
        continue;
      if (cnet[ipt].type() == vw::ControlPoint::GroundControlPoint)
        num_gcp++;
      else
        num_tri++; // DEM-constrained points counted as tri here too
    }
    for (size_t icam = 0; icam < obs_vec.size(); icam++)
      for (size_t it = 0; it < obs_vec[icam].size(); it++)
        if (obs_vec[icam][it].is_anchor)
          num_anchor++;
    vw::vw_out() << "Number of triangulated points: " << num_tri << "\n";
    vw::vw_out() << "Number of ground control points: " << num_gcp << "\n";
    vw::vw_out() << "Number of anchor points: " << num_anchor << "\n";
  }

  // Save the original camera positions and triangulated points for the initial pass
  if (pass == 0) {
    orig_tri_points_vec = local_orig_tri_points_vec;
    asp::calcCameraCenters(opt.stereo_session, opt.camera_models, orig_cam_positions);
  }

  // The above structures must not be resized anymore, as we will get pointers
  // to individual blocks within them.

  // Need this in order to undo the multiplication by weight before saving the residuals
  std::vector<double> weight_per_residual;

  // Per-reprojection-residual metadata, recorded in add order, for saving residuals
  std::vector<asp::JitterResidualMeta> residual_meta;

  // The problem to solve
  ceres::Problem problem;

  // In order to add a proportional camera constraint, we need to know the
  // median weight per camera and their count. These are different for anchor
  // and non-anchor points.  
  std::vector<std::vector<double>> weight_per_cam(2);
  std::vector<std::vector<double>> count_per_cam(2);

  // Add reprojection errors. Get back weights_per_cam, count_per_cam.
  addReprojCamErrs(opt, crn, obs_vec, csm_models,
                   have_rig, rig, rig_cam_info, opt.cam2group, timestamp_map,
                   opt.fix_rig_translations, opt.fix_rig_rotations,
                   // Outputs
                   tri_points_vec, frame_params, weight_per_residual,
                   residual_meta,
                   weight_per_cam, count_per_cam, ref_to_curr_sensor_vec,
                   problem);

  // Label the residual blocks of each constraint type, to report their cost.
  // There is one reprojection block per residual_meta entry, ties before anchors.
  std::vector<asp::CostTerm> cost_terms;
  if (residual_meta.size() != size_t(problem.NumResidualBlocks()))
    vw::vw_throw(vw::ArgumentErr()
                 << "Book-keeping error for the reprojection residuals.\n");
  int num_ties = 0;
  for (size_t i = 0; i < residual_meta.size(); i++) {
    if (residual_meta[i].is_anchor)
      continue;
    if (num_ties != int(i))
      vw::vw_throw(vw::ArgumentErr() << "Expecting tie points before anchor points.\n");
    num_ties++;
  }
  asp::recordCostTerm("tie points", num_ties, cost_terms);
  asp::recordCostTerm("anchor points", residual_meta.size(), cost_terms);

  // Add the DEM constraint. We check earlier that only one
  // of the two options below can be set at a time.
  if (have_dem)
    addDemConstraint(opt, dem_xyz_vec, outliers, cnet,
                     // Outputs
                     tri_points_vec,
                     weight_per_residual,  // append
                     problem);
  asp::recordCostTerm("heights from DEM", problem.NumResidualBlocks(), cost_terms);

  // Add the constraint to keep triangulated points close to initial values
  // This does not need a DEM or alignment.
  // This must happen after any DEM-based constraint is set, and won't
  // apply to tri points already constrained by the DEM (so it will
  // work only where the DEM is missing).
  if (opt.tri_weight > 0)
    addTriConstraint(opt, outliers, cnet, crn,
                     // Outputs
                     tri_points_vec,
                     weight_per_residual,  // append
                     problem);
  asp::recordCostTerm("triangulated points (tri-weight)", problem.NumResidualBlocks(),
                      cost_terms);

  // Add a cost function meant to tie up to known disparities (option
  // --reference-terrain). The structures below must persist until the end.
  std::vector<int> left_indices, right_indices;
  std::vector<asp::SessionPtr> sessions;
  std::vector<vw::TransformPtr> left_trans, right_trans;
  std::vector<std::string> disp_files;
  std::vector<DispPtr> disp_vec;
  std::vector<vw::Vector3> reference_vec;
  std::vector<std::vector<int>> ref_indices;
  vw::ImageView<float> mapproj_dem;
  if (opt.reference_terrain != "") {
    asp::parseStereoRuns(opt.stereo_prefix_list, opt.image_files,
                         // Outputs
                         left_indices, right_indices, sessions, left_trans, right_trans,
                         disp_files);
    asp::addRefTerrainCostFun(opt, csm_models, left_indices, right_indices,
                              left_trans, right_trans, disp_files,
                              // Outputs
                              problem, disp_vec, mapproj_dem,
                              weight_per_residual, // append
                                         reference_vec, ref_indices);
  }
  asp::recordCostTerm("reference terrain", problem.NumResidualBlocks(), cost_terms);

  // Add the GCP constraint. GCP can come from GCP files or ISIS cnet.
  addGcpConstraint(opt, outliers, opt.use_llh_error, opt.use_neu_error,
                   opt.fix_gcp_xyz, cnet, tri_points_vec,
                   weight_per_residual, problem); // outputs
  asp::recordCostTerm("GCP", problem.NumResidualBlocks(), cost_terms);

  // Add the constraint to keep the camera positions close to initial values.
  // Note that in the second pass the initial values are the ones optimized in
  // the first pass. 
  // TODO(oalexan1): It is not clear how to best handle this. Also revisit
  // for bundle adjustment.
  if (opt.camera_position_uncertainty.size() > 0)
    addHardCamPositionConstraint(opt, outliers, crn, csm_models, count_per_cam,
                                 have_rig, rig, rig_cam_info,
                                 // Outputs
                                 frame_params, weight_per_residual, problem);
  asp::recordCostTerm("camera position uncertainty", problem.NumResidualBlocks(),
                      cost_terms);

  // Add another type of constraint to keep the camera positions close to initial values.
  // The earlier one is recommended as this one was not fully sorted out.
  // TODO(oalexan1): Need to wipe this option. The above does better.
  if (opt.camera_position_weight > 0)
    addSoftCamPositionConstraint(opt, outliers, crn, csm_models,
                                 weight_per_cam, count_per_cam,
                                 have_rig, rig, rig_cam_info,
                                 // Outputs
                                 frame_params, weight_per_residual, problem);
  asp::recordCostTerm("camera position weight", problem.NumResidualBlocks(),
                      cost_terms);

  // Pull the position samples of each orbital group to one orbit curve. The
  // curve is fit to the current samples at the start of each pass. With the curve
  // prior, later passes use the orbit frame of the first pass, so the curves can be
  // compared with the first one.
  bool have_curve_prior = (opt.orbit_curve_uncertainty[0] > 0);
  std::vector<asp::OrbitGroup> orbit_groups;
  std::vector<std::vector<asp::OrbitSampleDev>> init_orbit_devs;
  if (!opt.orbital_group_list.empty()) {
    std::vector<asp::OrbitGroup> const* frame_groups = NULL;
    if (have_curve_prior && pass > 0)
      frame_groups = &orig_orbit_groups;
    asp::buildOrbitGroups(opt.orbital_group_list, opt.orbit_polynomial_degree,
                          opt.image_files, csm_models, frame_groups,
                          orbit_groups); // output
    if (pass == 0)
      orig_orbit_groups = orbit_groups;
    // With a rig, only the reference-sensor cameras have their own poses, and the
    // others follow them, so only those can be in an orbital group.
    if (have_rig) {
      for (auto const& group: orbit_groups) {
        for (int icam: group.cams) {
          if (!rig.isRefSensor(rig_cam_info[icam].sensor_id))
            vw_throw(ArgumentErr() << "With --rig-config, an orbital group can "
                     << "have only images acquired with a reference sensor. Found: "
                     << opt.image_files[icam] << "\n");
        }
      }
    }
    asp::orbitDeviations(orbit_groups, csm_models, init_orbit_devs);
    asp::printOrbitDeviations("Initial", init_orbit_devs);
    asp::addOrbitConstraint(csm_models, opt.orbit_uncertainty,
                            opt.orbit_uncertainty_power,
                            // Outputs
                            orbit_groups, weight_per_residual, problem);
  }
  asp::recordCostTerm("orbit", problem.NumResidualBlocks(), cost_terms);
  if (!orbit_groups.empty() && opt.orbit_along_track_uncertainty[0] > 0)
    asp::addOrbitAlongConstraint(csm_models, opt.orbit_along_track_uncertainty,
                                 opt.orbit_uncertainty_power,
                                 // Outputs
                                 orbit_groups, weight_per_residual, problem);
  asp::recordCostTerm("orbit along-track", problem.NumResidualBlocks(), cost_terms);
  if (!orbit_groups.empty() && have_curve_prior)
    asp::addOrbitCurvePrior(orig_orbit_groups, opt.orbit_curve_uncertainty,
                            // Outputs
                            orbit_groups, weight_per_residual, problem);
  asp::recordCostTerm("orbit curve", problem.NumResidualBlocks(), cost_terms);

  // Add constraints to keep quat norm close to 1, and make rotations 
  // not change too much.
  // TODO(oalexan1): Need to parameterize the rotations with axis angle, then
  // convert from / to quaternions.
  addQuatNormRotationConstraints(opt, outliers, crn, csm_models,
                                 have_rig, rig, rig_cam_info,
                                 opt.quat_norm_weight,
                                 // Outputs
                                 frame_params,
                                 weight_per_residual,  // append
                                 problem);
  asp::recordCostTerm("quaternion norm and rotation weight",
                      problem.NumResidualBlocks(), cost_terms);

  if (opt.roll_weight > 0 || opt.yaw_weight > 0)
    addRollYawConstraint(opt, crn, csm_models, roll_yaw_georef,
                         opt.cam2group,
                         opt.initial_camera_constraint,
                         opt.roll_weight, opt.yaw_weight,
                         // Outputs
                         frame_params, weight_per_residual, problem); // outputs
  asp::recordCostTerm("roll and yaw", problem.NumResidualBlocks(), cost_terms);

  // Add the smoothness constraint. This is a constraint on the curvature of the
  // sequence of poses.
  if (opt.smoothness_weight > 0)
    asp::addSmoothnessConstraint(opt, csm_models, opt.smoothness_weight,
                                 have_rig, rig, rig_cam_info,
                                 // Outputs
                                 weight_per_residual, orig_curvatures,
                                 problem);
  asp::recordCostTerm("smoothness", problem.NumResidualBlocks(), cost_terms);

  // The mean terrain radius (ECEF meters) for the orientation constraint and
  // report, from sampling a DEM: prefer the anchor DEM, then the first
  // heights-from-dem DEM, then fall back to a datum radius.
  double mean_radius = 0.0;
  bool got_radius = false;
  if (opt.anchor_dem != "")
    got_radius = asp::meanDemRadius(interp_anchor_dem, anchor_georef, opt.datum,
                                    mean_radius);
  if (!got_radius && have_dem) {
    // The heights-from-dem view is not kept around, so open the first such DEM.
    // This is a lazy view, so the full raster is not loaded.
    std::string ht_dem_file = opt.heights_from_dem;
    if (ht_dem_file.empty() && !opt.heights_from_dem_list.empty()) {
      std::vector<std::string> dem_files;
      asp::read_list(opt.heights_from_dem_list, dem_files);
      if (!dem_files.empty())
        ht_dem_file = dem_files[0];
    }
    if (!ht_dem_file.empty()) {
      vw::GeoReference ht_georef;
      vw::ImageViewRef<vw::PixelMask<double>> ht_masked_dem;
      asp::create_masked_dem(ht_dem_file, ht_georef, ht_masked_dem);
      got_radius = asp::meanDemRadius(ht_masked_dem, ht_georef, opt.datum,
                                      mean_radius);
    }
  }
  if (!got_radius)
    mean_radius = asp::meanDatumRadius(opt.datum);

  // Tie consecutive cameras of each orbital group where their pose times overlap
  if (!orbit_groups.empty() && pass == 0)
    asp::printOrbitContinuity("Initial", orbit_groups, csm_models, opt.image_files,
                              mean_radius);
  if (!orbit_groups.empty() && opt.orbit_continuity_uncertainty > 0)
    asp::addOrbitContinuityConstraint(csm_models, orbit_groups,
                                      opt.orbit_continuity_uncertainty, mean_radius,
                                      // Outputs
                                      weight_per_residual, problem);
  asp::recordCostTerm("orbit continuity", problem.NumResidualBlocks(), cost_terms);

  // Snapshot the initial look rays (first pass, like orig_cam_positions) so the
  // orientation change can be reported as a ground displacement later. Done
  // whether or not the orientation constraint is in use.
  if (pass == 0)
    asp::collectOrientationRays(opt, csm_models, mean_radius,
                                orig_orientation_rays);

  // Add the per-pose orientation-uncertainty constraint (metric faux anchors).
  if (opt.orientation_uncertainty > 0)
    asp::addOrientationUncertaintyConstraint(opt, csm_models,
                                             opt.orientation_uncertainty, mean_radius,
                                             // Outputs
                                             weight_per_residual, problem);
  asp::recordCostTerm("orientation uncertainty", problem.NumResidualBlocks(),
                      cost_terms);
  if (cost_terms.empty() || cost_terms.back().end != problem.NumResidualBlocks())
    vw::vw_throw(vw::ArgumentErr()
                 << "Some residual blocks are not assigned a constraint type.\n");

  // Hold constant the pose blocks of the cameras in --fixed-image-list
  if (!opt.fixed_cameras_indices.empty())
    asp::setFixedCameras(opt.fixed_cameras_indices, csm_models, frame_params, problem);

  // Save residuals before optimization
  std::vector<double> mean_pixel_residuals;
  if (pass == 0) {
    std::string residual_prefix = opt.out_prefix + "-initial_residuals";
    saveJitterResiduals(problem, residual_prefix, opt, cnet, crn, opt.datum,
                   tri_points_vec, outliers, weight_per_residual,
                   residual_meta,
                   reference_vec, ref_indices,
                   mean_pixel_residuals);
  }

  // Set up the problem
  ceres::Solver::Options options;
  options.gradient_tolerance  = 1e-16;
  options.function_tolerance  = 1e-16;
  options.parameter_tolerance = opt.parameter_tolerance; // default is 1e-12
  options.max_num_iterations                = opt.num_iterations;
  options.max_num_consecutive_invalid_steps = std::max(20, opt.num_iterations/5); // try hard
  options.minimizer_progress_to_stdout      = true;
  if (opt.single_threaded_cameras)
    options.num_threads = 1;
  else
    options.num_threads = opt.num_threads;
  // This is supposed to help with speed in a certain size range
  options.linear_solver_type = ceres::SPARSE_SCHUR;
  options.use_explicit_schur_complement = true;
  options.linear_solver_type  = ceres::ITERATIVE_SCHUR;
  options.preconditioner_type = ceres::SCHUR_JACOBI;
  options.use_explicit_schur_complement = false; // Only matters with ITERATIVE_SCHUR

  int num_eval_threads = options.num_threads;
  asp::reportCostPerTerm(problem, cost_terms, "before optimization", num_eval_threads);

  // Solve the problem
  vw_out() << "Starting the Ceres optimizer.\n";

  ceres::Solver::Summary summary;
  {
    PhaseTimer t("ceres solve (optimization)");
    ceres::Solve(options, &problem, &summary);
  }
  vw_out() << summary.FullReport() << "\n";
  asp::reportCostPerTerm(problem, cost_terms, "after optimization", num_eval_threads);
  if (summary.termination_type == ceres::NO_CONVERGENCE)
    vw_out() << "Found a valid solution, but did not reach the actual minimum. "
             << "This is expected, and likely the produced solution is good enough.\n";

  // Update the cameras given the optimized parameters
  updateCameras(have_rig, rig, rig_cam_info,
                opt.cam2group, timestamp_map, ref_to_curr_sensor_vec,
                csm_models, frame_params);

  // By now camera_models has been updated in-place. Compute the optimized
  // camera centers.
  std::vector<std::vector<vw::Vector3>> opt_cam_positions;
  asp::calcCameraCenters(opt.stereo_session, opt.camera_models, opt_cam_positions);

  // Save residuals after optimization
  std::string residual_prefix = opt.out_prefix + "-final_residuals";
  {
    PhaseTimer t("save final residuals (pointmap + stats)");
    saveJitterResiduals(problem, residual_prefix, opt, cnet, crn, opt.datum,
                   tri_points_vec, outliers, weight_per_residual,
                   residual_meta,
                   reference_vec, ref_indices,
                   mean_pixel_residuals);
  }

  // Filter GCP outliers based on mean reprojection error
  if (opt.max_gcp_reproj_err > 0)
    asp::filterGcpOutliers(cnet, mean_pixel_residuals,
                           opt.max_gcp_reproj_err, outliers);

  // Save the optimized camera models
  {
    PhaseTimer t("save output cameras");
    saveCsmCameras(opt.out_prefix, opt.stereo_session,
                   opt.image_files, opt.camera_files,
                   opt.camera_models, opt.update_isis_cubes_with_csm_state);
  }

  if (have_rig) {
    // Update the rig with the optimized transforms and save it
    asp::updateRig(ref_to_curr_sensor_vec, rig);
    std::string rig_config = opt.out_prefix + "-rig_config.txt";
    rig::writeRigConfig(rig_config, have_rig, rig);
  }

  // Write many types of stats. These are done together as they rely on
  // reloading interest point matches, which is expensive.
  bool remove_outliers = true, propagate_errors = false, save_clean_matches = false;
  vw::Vector<double> horizontal_stddev_vec; // not used
  std::set<std::pair<int, int>> no_obs_outliers; // jitter_solve has no per-observation outliers
  {
    PhaseTimer t("reporting: reload matches + mapproj offsets");
    asp::matchFilesProcessing(cnet,
                              asp::BaBaseOptions(opt), // note the slicing
                              opt.camera_models, // these have been updated
                              remove_outliers, outliers, no_obs_outliers, opt.mapproj_dem,
                              propagate_errors, horizontal_stddev_vec,
                              save_clean_matches, opt.match_files,
                              stereo_settings().matches_as_txt);
  }

  // Deviation of the position samples from the orbit curve
  if (!orbit_groups.empty()) {
    std::vector<std::vector<asp::OrbitSampleDev>> final_orbit_devs;
    asp::orbitDeviations(orbit_groups, csm_models, final_orbit_devs);
    asp::printOrbitDeviations("Final", final_orbit_devs);
    asp::printOrbitAlongTrack(orbit_groups, final_orbit_devs);
    if (have_curve_prior)
      asp::printOrbitCurveChange(orig_orbit_groups, orbit_groups);
    asp::printOrbitContinuity("Final", orbit_groups, csm_models, opt.image_files,
                              mean_radius);
    asp::saveOrbitDeviations(opt.out_prefix, opt.image_files, orbit_groups,
                             init_orbit_devs, final_orbit_devs);
  }

  // Compute the change in camera centers
  std::string cam_offsets_file = opt.out_prefix + "-camera_offsets.txt";
  if (opt.datum.name() != asp::UNSPECIFIED_DATUM)
    asp::saveCameraOffsets(opt.datum, opt.image_files,
                           orig_cam_positions, opt_cam_positions,
                           cam_offsets_file);

  // Report the change in camera orientation as a ground displacement (meters),
  // using the look rays snapshotted at the start.
  std::string orientation_offsets_file = opt.out_prefix + "-orientation_offsets.txt";
  asp::saveOrientationOffsets(opt, csm_models, orig_orientation_rays,
                              opt.orientation_uncertainty,
                              orientation_offsets_file);

  // Resize the tri_points_vec to eliminate the anchor points that were appended.
  // The number of those can be variable in each pass and those do not contribute
  // to the triangulation offsets. This must be at the end.
  int num_tri_points = cnet.size();
  size_t tri_len = num_tri_points*NUM_XYZ_PARAMS;
  if (orig_tri_points_vec.size() < tri_len || tri_points_vec.size() < tri_len)
    vw_throw(ArgumentErr() << "Expecting more triangulated points.\n");
  orig_tri_points_vec.resize(tri_len);
  tri_points_vec.resize(tri_len);
  std::string tri_offsets_file = opt.out_prefix + "-triangulation_offsets.txt";
  asp::saveTriOffsetsPerCamera(opt.image_files, outliers,
                               orig_tri_points_vec, tri_points_vec,
                               crn, tri_offsets_file);

  // Write the ground control point offset report. The cameras have been updated
  // in place, so pass them to also report the GCP reprojection against the
  // optimized and the input (as-written) control.
  asp::saveGcpReport(opt.out_prefix, cnet, tri_points_vec, outliers, opt.datum,
                     opt.camera_models, crn);

  // Save the optimized control network in GCP format, after outlier filtering
  if (opt.save_cnet_as_gcp) {
    std::string gcp_file = opt.out_prefix + "-cnet.gcp";
    std::string sigma_frame = opt.use_neu_error ? "neu" : "";
    asp::saveCnetAsGcp(cnet, tri_points_vec, outliers, opt.datum,
                       opt.image_files, sigma_frame, gcp_file);
  }

} // end jitterSolvePass

// With a rig, remove the non-reference linescan images whose acquisition times are
// not covered by the reference-sensor cameras, with a warning for each.
void dropRigImagesNotCovered(rig::RigSet const& rig, Options & opt,
                             std::vector<asp::CsmModel*> & csm_models) {

  std::vector<RigCamInfo> rig_cam_info;
  populateInitRigCamInfo(rig, opt.image_files, opt.camera_files, csm_models,
                         rig_cam_info);
  std::vector<int> drop_indices;
  findRigImagesToDrop(rig, csm_models, rig_cam_info, opt.bracket_len, drop_indices);
  if (drop_indices.empty())
    return;

  std::set<int> drop(drop_indices.begin(), drop_indices.end());
  std::vector<std::string> image_files, camera_files;
  std::vector<vw::CamPtr> camera_models;
  std::vector<asp::CsmModel*> kept_csm_models;
  std::map<int, int> cam2group;
  int num_non_ref = 0;
  for (size_t icam = 0; icam < opt.image_files.size(); icam++) {
    if (drop.find(icam) != drop.end())
      continue;
    auto it = opt.cam2group.find(icam);
    if (it != opt.cam2group.end())
      cam2group[image_files.size()] = it->second;
    if (!rig.isRefSensor(rig_cam_info[icam].sensor_id))
      num_non_ref++;
    image_files.push_back(opt.image_files[icam]);
    camera_files.push_back(opt.camera_files[icam]);
    camera_models.push_back(opt.camera_models[icam]);
    kept_csm_models.push_back(csm_models[icam]);
  }
  if (num_non_ref == 0)
    vw_throw(ArgumentErr() << "With --rig-config, no image of a non-reference "
             << "sensor is covered in time by the reference-sensor cameras.\n");

  vw_out() << "Using " << image_files.size() << " out of " << opt.image_files.size()
           << " images.\n";
  opt.image_files   = image_files;
  opt.camera_files  = camera_files;
  opt.camera_models = camera_models;
  opt.cam2group     = cam2group;
  csm_models        = kept_csm_models;
}

void run_jitter_solve(int argc, char* argv[]) {

  // Parse arguments and perform validation
  Options opt;
  rig::RigSet rig;
  handle_arguments(argc, argv, opt, rig);

  // Load the cameras
  bool approximate_pinhole_intrinsics = false;
  {
    PhaseTimer t("load cameras");
    asp::load_cameras(opt.image_files, opt.camera_files, opt.out_prefix, opt,
                      approximate_pinhole_intrinsics,
                      // Outputs
                      opt.stereo_session,  // may change
                      opt.single_threaded_cameras,
                      opt.camera_models);
  }

  // Find the datum.
  // TODO(oalexan1): Integrate this into load_cameras, to avoid loading
  // the cameras twice. Do this also in bundle_adjust.cc.
  asp::SessionPtr session(NULL);
  bool found_datum = asp::datum_from_camera(opt.image_files[0], opt.camera_files[0],
                                             // Outputs
                                             opt.stereo_session, session, opt.datum);
  if (!found_datum)
    vw_throw(ArgumentErr() << "No datum was found in the input cameras.\n");

  // Apply the input adjustments to the cameras. Resample linescan models.
  // Get pointers to the underlying CSM cameras, as need to manipulate
  // those directly. These will result in changes to the input cameras.
  std::vector<asp::CsmModel*> csm_models;
  {
    PhaseTimer t("resample csm cameras");
    initResampleCsmCams(opt, opt.camera_models, csm_models);
  }

  // Preparations if having a rig 
  // TODO(oalexan1): Must check that there exist images for all rig sensors, and
  // there are no images without a rig. Otherwise the results are quietly bad.
  bool have_rig = (opt.rig_config != "");
  if (have_rig)
    dropRigImagesNotCovered(rig, opt, csm_models);
  std::vector<RigCamInfo> rig_cam_info;
  std::vector<double> ref_to_curr_sensor_vec;
  TimestampMap timestamp_map;
  if (have_rig)
    populateRigCamInfo(rig, opt.image_files, opt.camera_files, csm_models,
                       opt.cam2group, opt.use_initial_rig_transforms,
                       // Outputs
                       rig_cam_info, ref_to_curr_sensor_vec, timestamp_map);

  // Make a list of all the image pairs to find matches for. Some quantities
  // below are not needed but are part of the API.
  if (opt.isis_cnet.empty() && opt.nvm.empty()) {
    PhaseTimer t("find match files");
    asp::findMatchFiles(opt.overlap_limit, opt.match_first_to_last,
                        opt.image_files, opt.clean_match_files_prefix,
                        opt.match_files_prefix, opt.out_prefix,
                        asp::stereo_settings().matches_as_txt,
                        // Outputs
                        opt.match_files);
  }

  // Build control network and perform triangulation with adjusted input cameras
  vw::ControlNetwork cnet("jitter_solve");
  if (opt.isis_cnet != "") {
    asp::IsisCnetData isisCnetData; // isis cnet (if loaded)
    vw::vw_out() << "Reading ISIS control network: " << opt.isis_cnet << "\n";
#if defined(ASP_HAVE_PKG_ISIS) && ASP_HAVE_PKG_ISIS == 1
    asp::loadIsisCnet(opt.isis_cnet, opt.image_files,
                      cnet, isisCnetData); // outputs
#else
    vw::vw_throw(vw::ArgumentErr() << "ISIS control networks are not supported "
                 << "in this build (ASP was built without ISIS).\n");
#endif // ASP_HAVE_PKG_ISIS
  } else if (opt.nvm != "") {
      // Assume the features are stored shifted relative to optical center
      bool nvm_no_shift = false;
      std::vector<Eigen::Affine3d> world_to_cam; // poses will not be used
      std::map<std::string, Eigen::Vector2d> optical_offsets;
      asp::readNvmAsCnet(opt.nvm, opt.image_files, nvm_no_shift,
                         cnet, world_to_cam, optical_offsets); // outputs
  } else {
    PhaseTimer t("build control network (load matches + triangulate)");
    bool triangulate_control_points = true;
    vw::build_control_network(triangulate_control_points,
                              cnet, // output
                              opt.camera_models, opt.image_files,
                              opt.match_files, opt.min_matches,
                              opt.min_triangulation_angle*(M_PI/180.0),
                              opt.forced_triangulation_distance,
                              opt.max_pairwise_matches,
                              stereo_settings().matches_as_txt);
  }

  // The counts of triangulated points, GCP, and anchor points are printed later,
  // after any reductions, together as a summary (:numref:`jitter_anchor_points`).
  if (!opt.gcp_files.empty()) {
    std::string sigma_frame;
    bool skip_datum_check = false;
    vw::add_ground_control_points(cnet, opt.gcp_files, opt.datum,
                                  skip_datum_check, &sigma_frame);
    asp::checkGcpSigmaFrame(sigma_frame, opt.use_llh_error, opt.use_neu_error);
    checkGcpRadius(opt.datum, cnet);
  }

  if (cnet.empty())
      vw::vw_throw(vw::ArgumentErr()
              << "Failed to build a control network. Check the bundle adjustment directory "
              << "for matches and if the match files satisfy the naming convention "
              << "<prefix>-<image1>__<image2>.match. "
              << "Or, if using an .nvm file, ISIS cnet, or GCP, check those.\n");

  // TODO(oalexan1): Is it possible to avoid using CRNs?
  asp::CRN crn;
  crn.from_cnet(cnet);

  if ((int)crn.size() != opt.camera_models.size())
    vw_throw(ArgumentErr() << "Book-keeping error, the size of CameraRelationNetwork "
             << "must equal the number of images.\n");

  // Flag as outliers points with initial reprojection error bigger than
  // a certain amount. This assumes that the input cameras are very accurate.
  std::set<int> outliers;
  {
    PhaseTimer t("flag initial outliers (reproject all matches)");
    flag_initial_outliers(cnet, crn, opt.camera_models, opt.max_init_reproj_error,
                          // Output
                          outliers);
  }
  vw_out() << "Removed " << outliers.size()
    << " outliers based on initial reprojection error.\n";

  // Balance the problem for large networks. Reduce the triangulated points,
  // then the GCP and anchor points relative to the reduced triangulated point
  // count. These are flagged as outliers (the control network is not modified),
  // and done once here so the selection is stable across passes. Anchor points
  // are not in the control network; they are generated per pass, so here we only
  // set their per-image count.
  {
    // Count the current inlier triangulated (non-GCP) points and GCP
    int cur_tri = 0, cur_gcp = 0;
    for (int ipt = 0; ipt < (int)cnet.size(); ipt++) {
      if (outliers.find(ipt) != outliers.end())
        continue;
      if (cnet[ipt].type() == vw::ControlPoint::GroundControlPoint)
        cur_gcp++;
      else
        cur_tri++; // DEM-constrained points counted as tri here too
    }

    // The triangulated point count after any reduction. This is the denominator
    // for the GCP and anchor ratios.
    int tri_budget = cur_tri;
    if (opt.max_num_tri_points >= 0)
      tri_budget = std::min(cur_tri, opt.max_num_tri_points);

    int gcp_budget = cur_gcp;
    if (opt.max_gcp_to_tri_points_ratio >= 0)
      gcp_budget = std::min(cur_gcp,
                   (int)round(opt.max_gcp_to_tri_points_ratio * tri_budget));

    if (opt.max_num_tri_points >= 0 || opt.max_gcp_to_tri_points_ratio >= 0)
      vw::subsample_control_network(cnet, tri_budget, gcp_budget, outliers);

    // The anchor points are created per image or per tile, then pruned at random
    // to this total. Creation and pruning are both needed. The actual reduction
    // is reported later, when the anchor points are created.
    opt.max_anchor_points_total = -1;
    if (opt.max_anchor_to_tri_points_ratio >= 0)
      opt.max_anchor_points_total
        = (int)round(opt.max_anchor_to_tri_points_ratio * tri_budget);
  }

  // It is convenient to compute these inside the first pass rather than outside.
  // They should not go out of scope until the end of the program.
  std::vector<std::vector<vw::Vector3>> orig_cam_positions;
  std::vector<double> orig_tri_points_vec;
  std::vector<std::vector<double>> orig_curvatures;
  std::vector<std::vector<asp::OrientationSampleRays>> orig_orientation_rays;
  std::vector<asp::OrbitGroup> orig_orbit_groups;

  // Do this many passes
  for (int pass = 0; pass < opt.num_passes; pass++)
    jitterSolvePass(pass, have_rig, opt, crn, rig_cam_info,
                    timestamp_map,
                    // Outputs
                    cnet, outliers, csm_models,
                    orig_cam_positions,
                    orig_tri_points_vec, orig_curvatures,
                    orig_orientation_rays, orig_orbit_groups,
                    rig, ref_to_curr_sensor_vec);

  return;
}

} // end namespace asp

int main(int argc, char* argv[]) {

  try {
    xercesc::XMLPlatformUtils::Initialize();

    asp::run_jitter_solve(argc, argv);

    xercesc::XMLPlatformUtils::Terminate();
  } ASP_STANDARD_CATCHES;

  return 0;
}
