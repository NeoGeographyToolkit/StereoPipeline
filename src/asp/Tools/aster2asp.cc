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

// This program works with ASTER V004 data, in .hdf format, and with older V0003
// data, when the inputs are expected to be a directory.

// For V003, data. The workflow is as follows. Take as input a directory of
// ASTER images. Apply radiometric correction to the VNIR_Band3N and VNIR_Band3B
// images, writing <output-prefix>-Band3N.tif and <output-prefix>-Band3B.tif.
// Generate RPC coefficients from input metadata and write
// <output-prefix>-Band3N.xml and <output-prefix>-Band3B.xml. These files can
// then be used as input for stereo with -t rpc.

// References:
// -----------
// ASTER User Handbook Version 2
// https://asterweb.jpl.nasa.gov/content/03_data/04_Documents/aster_user_guide_v2.pdf
//
// ASTER User Guide Version 4 (for V004 HDF format)
// https://lpdaac.usgs.gov/documents/2265/ASTER_User_Guide_V4_pcP80n5.pdf
//
// https://lpdaac.usgs.gov/documents/175/ASTER_L1_Product_Specifications.pdf

// IMPROVEMENT OF DEM GENERATION FROM ASTER IMAGES USING SATELLITE
// JITTER ESTIMATION AND OPEN SOURCE IMPLEMENTATION
// Luc Girod, Christopher Nutha, and Andreas Kaab
// http://www.int-arch-photogramm-remote-sens-spatial-inf-sci.net/XL-1-W5/249/2015/isprsarchives-XL-1-W5-249-2015.pdf

#include <asp/Camera/RPCModelGen.h>
#include <asp/Core/AspProgramOptions.h>
#include <asp/Core/AsterProc.h>
#include <asp/Core/FileUtils.h>
#include <asp/Core/Macros.h>

#include <vw/Cartography/Datum.h>
#include <vw/Cartography/GeoReference.h>
#include <vw/Core/StringUtils.h>
#include <vw/FileIO/DiskImageView.h>
#include <vw/FileIO/FileUtils.h>

#include <boost/algorithm/string.hpp>
#include <boost/filesystem.hpp>
#include <boost/program_options.hpp>

#include <fstream>
#include <iomanip>
#include <vector>

namespace fs = boost::filesystem;
namespace po = boost::program_options;

using namespace vw;

struct Options: public vw::GdalWriteOptions {
  std::string input, output_prefix;
  double min_height, max_height;
  std::int64_t num_samples;
  double penalty_weight;
  bool keep_tmp_dir;
  Options(): min_height(-1), max_height(-1), num_samples(-1), penalty_weight(-1),
             keep_tmp_dir(false) {}
};

void handle_arguments(int argc, char *argv[], Options &opt) {

  po::options_description general_options("");
  general_options.add_options()
  ("output-prefix,o", po::value(&opt.output_prefix), "Specify the output prefix.")
  ("min-height", po::value(&opt.min_height)->default_value(0),
   "The minimum height (in meters) above the WGS84 datum of the simulation "
   "box in which to compute the RPC approximation.")
  ("max-height", po::value(&opt.max_height)->default_value(8.0e+3),
   "The maximum height (in meters) above the WGS84 datum of the simulation "
   "box in which to compute the RPC approximation.")
  ("num-samples", po::value(&opt.num_samples)->default_value(100),
   "How many samples to use between the minimum and maximum heights.")
  ("penalty-weight", po::value(&opt.penalty_weight)->default_value(0.1),
   "Penalty weight to use to keep the higher-order RPC coefficients small. "
   "Higher penalty weight results in smaller such coefficients.")
  ("keep-tmp-dir", po::bool_switch(&opt.keep_tmp_dir)->default_value(false),
   "Keep the temporary directory where HDF data is extracted (for debugging).")
  ;

  general_options.add(vw::GdalWriteOptionsDescription(opt));

  po::options_description positional("");
  positional.add_options()
  ("input", po::value(&opt.input), "An ASTER HDF file or input data directory.");

  po::positional_options_description positional_desc;
  positional_desc.add("input", 1);

  std::string usage("<input hdf or directory> -o <output prefix>");
  bool allow_unregistered = false;
  std::vector<std::string> unregistered;
  po::variables_map vm = asp::check_command_line(argc, argv, opt, general_options,
                                                 general_options, positional,
                                                 positional_desc, usage,
                                                 allow_unregistered, unregistered);

  if (opt.input.empty())
    vw_throw(ArgumentErr() << "Missing input.\n"
                           << usage << general_options);

  if (opt.output_prefix.empty())
    vw_throw(ArgumentErr() << "Missing output prefix.\n"
                           << usage << general_options);

  // Create the output directory
  vw::create_out_dir(opt.output_prefix);
}

// See if the input file matches the given pattern. If yes, store the result
// in matched_file. If matched_file is not empty originally, that means
// we have more than one match, which is not good.
bool match_file(std::string const &input_file, std::string const &pattern,
                std::string &matched_file) {

  std::size_t it = input_file.find(pattern);

  // No match
  if (it == std::string::npos)
    return false;

  // Check if it does not match at the end of the string
  if (it + pattern.size() != input_file.size())
    return false;

  // Must match L1A images
  if (input_file.find("L1A") == std::string::npos)
    return false;

  // We expect only one match
  if (matched_file != "")
    vw_throw(ArgumentErr() << "Found two files matching: '" << pattern
                           << "'. Those are: " << matched_file << " and "
                           << input_file << "\n");

  matched_file = input_file;

  return true;
}

// Identify the appropriate inputs in the ASTER directory
void locate_inputs(Options const &opt, std::string &nadir_image,
                   std::string &back_image, std::string &nadir_sat_pos,
                   std::string &back_sat_pos, std::string &nadir_sight_vec,
                   std::string &back_sight_vec, std::string &nadir_corr_table,
                   std::string &back_corr_table, std::string &nadir_longitude,
                   std::string &back_longitude, std::string &nadir_latitude,
                   std::string &back_latitude, std::string &nadir_lattice_point,
                   std::string &back_lattice_point) {

  // Iterate through all files
  for (fs::directory_iterator itr(opt.input); itr != fs::directory_iterator(); itr++) {

    std::string file = itr->path().string();

    match_file(file, "VNIR_Band3N.ImageData.tif", nadir_image);
    match_file(file, "VNIR_Band3B.ImageData.tif", back_image);

    match_file(file, "VNIR_Band3N.SatellitePosition.txt", nadir_sat_pos);
    match_file(file, "VNIR_Band3B.SatellitePosition.txt", back_sat_pos);

    match_file(file, "VNIR_Band3N.SightVector.txt", nadir_sight_vec);
    match_file(file, "VNIR_Band3B.SightVector.txt", back_sight_vec);

    match_file(file, "VNIR_Band3N.RadiometricCorrTable.txt", nadir_corr_table);
    match_file(file, "VNIR_Band3B.RadiometricCorrTable.txt", back_corr_table);

    match_file(file, "VNIR_Band3N.Longitude.txt", nadir_longitude);
    match_file(file, "VNIR_Band3B.Longitude.txt", back_longitude);

    match_file(file, "VNIR_Band3N.Latitude.txt", nadir_latitude);
    match_file(file, "VNIR_Band3B.Latitude.txt", back_latitude);

    match_file(file, "VNIR_Band3N.LatticePoint.txt", nadir_lattice_point);
    match_file(file, "VNIR_Band3B.LatticePoint.txt", back_lattice_point);
  }

  if (nadir_image == "")
    vw_throw(ArgumentErr() << "Could not locate the nadir-looking camera image "
                           << "(VNIR_Band3N.ImageData.tif).\n");
  if (back_image == "")
    vw_throw(
        ArgumentErr() << "Could not locate the backward-looking camera image "
                      << "(VNIR_Band3B.ImageData.tif).\n");

  if (nadir_sat_pos == "")
    vw_throw(ArgumentErr()
             << "Could not locate the nadir-looking satellite position "
             << "(VNIR_Band3N.SatellitePosition.txt).\n");
  if (back_sat_pos == "")
    vw_throw(
        ArgumentErr() << "Could not locate the back-looking satellite position "
                      << "(VNIR_Band3B.SatellitePosition.txt).\n");

  if (nadir_sight_vec == "")
    vw_throw(ArgumentErr() << "Could not locate the nadir-looking sight vector "
                           << "(VNIR_Band3N.SightVector.txt).\n");
  if (back_sight_vec == "")
    vw_throw(ArgumentErr() << "Could not locate the back-looking sight vector "
                           << "(VNIR_Band3B.SightVector.txt).\n");

  if (nadir_corr_table == "")
    vw_throw(
        ArgumentErr()
        << "Could not locate the nadir-looking radiometric correction table "
        << "(VNIR_Band3N.RadiometricCorrTable.txt).\n");
  if (back_corr_table == "")
    vw_throw(
        ArgumentErr()
        << "Could not locate the back-looking radiometric correction table "
        << "(VNIR_Band3B.RadiometricCorrTable.txt).\n");

  if (nadir_longitude == "")
    vw_throw(
        ArgumentErr() << "Could not locate the nadir-looking longitude file "
                      << "(VNIR_Band3N.Longitude.txt).\n");
  if (back_longitude == "")
    vw_throw(
        ArgumentErr() << "Could not locate the back-looking longitude file "
                      << "(VNIR_Band3B.Longitude.txt).\n");

  if (nadir_latitude == "")
    vw_throw(
        ArgumentErr() << "Could not locate the nadir-looking latitude file "
                      << "(VNIR_Band3N.Latitude.txt).\n");
  if (back_latitude == "")
    vw_throw(ArgumentErr() << "Could not locate the back-looking latitude file "
                           << "(VNIR_Band3B.Latitude.txt).\n");

  if (nadir_lattice_point == "")
    vw_throw(ArgumentErr()
             << "Could not locate the nadir-looking lattice point file "
             << "(VNIR_Band3N.LatticePoint.txt).\n");
  if (back_lattice_point == "")
    vw_throw(
        ArgumentErr() << "Could not locate the back-looking lattice point file "
                      << "(VNIR_Band3B.LatticePoint.txt).\n");
}

// Generate lon-lat-height to image pixel correspondences that we will
// use to create the RPC model.
void generate_point_pairs(double min_height, double max_height,
                          std::int64_t num_samples,
                          double penalty_weight,
                          std::string const &sat_pos_file,
                          std::string const &sight_vec_file,
                          std::string const &longitude_file,
                          std::string const &latitude_file,
                          std::string const &lattice_file,
                          // Outputs
                          std::vector<std::vector<vw::Vector3>> &world_sight_mat,
                          Vector3 &llh_scale,
                          Vector3 &llh_offset, Vector2 &pixel_scale,
                          Vector2 &pixel_offset,
                          Vector<double> &normalized_llh,
                          Vector<double> &normalized_pixels) {

  // Read the sight vectors
  std::vector<Vector3> sight_vec;
  asp::read_3d_points(sight_vec_file, sight_vec);

  // Read the satellite positions
  std::vector<Vector3> sat_pos;
  asp::read_3d_points(sat_pos_file, sat_pos);

  std::int64_t num_rows = sat_pos.size();
  std::int64_t num_pts = sight_vec.size();
  std::int64_t num_cols = num_pts / num_rows;

  // Sight vector in world coordinates
  world_sight_mat.clear();
  world_sight_mat.resize(num_rows);

  if (num_rows * num_cols != num_pts)
    vw_throw(ArgumentErr() << "Found " << num_rows << " satellite positions in "
                           << sat_pos_file << " and " << num_pts
                           << " sight vectors in " << sight_vec_file
                           << ". The latter must be a multiple of the former.");

  // For each satellite position there many sight vectors
  // corresponding to pixel positions on that image line. Clone the
  // satellite positions to make them one per each sight vector. It is
  // easier to work with things that way later.
  std::vector<Vector3> full_sat_pos(num_pts);
  std::int64_t count = 0;
  for (std::int64_t row = 0; row < num_rows; row++) {
    for (std::int64_t col = 0; col < num_cols; col++) {
      full_sat_pos[count] = sat_pos[row];
      count++;
    }
  }
  if (count != num_pts)
    vw_throw(ArgumentErr() << "Book-keeping failure!\n");

  std::vector<double> longitude;
  asp::read_vec(longitude_file, longitude);
  if (std::int64_t(longitude.size()) != num_pts)
    vw_throw(ArgumentErr() << "Expecting " << num_pts << " longitude values in "
                           << longitude_file << " but got instead "
                           << longitude.size() << ".\n");

  std::vector<double> latitude;
  asp::read_vec(latitude_file, latitude);
  if (std::int64_t(latitude.size()) != num_pts)
    vw_throw(ArgumentErr() << "Expecting " << num_pts << " latitude values in "
                           << latitude_file << " but got instead "
                           << latitude.size() << ".\n");

  // Convert geocentric latitude to geodetic latitude.
  // This applies to BOTH V003 (directory format) and V004 (HDF format) data:
  //  - V003: ASTER provided geocentric lat/lon in text files
  //  - V004: We compute geocentric lat/lon to match V003 convention
  // Formula from pages 60 and 79 of ASTER V2 User Guide:
  // https://asterweb.jpl.nasa.gov/content/03_data/04_Documents/aster_user_guide_v2.pdf
  // Geodetic = Arctan [(tan (Latitude)) / 0.99330562]
  double deg2rad = M_PI / 180.0;
  for (std::size_t i = 0; i < latitude.size(); i++) {
    latitude[i] = atan(tan(deg2rad * latitude[i]) / 0.99330562) / deg2rad;
  }

  std::vector<Vector2> pixels;
  asp::read_2d_points(lattice_file, pixels);
  if (std::int64_t(pixels.size()) != num_pts)
    vw_throw(ArgumentErr() << "Expecting " << num_pts << " pixels in "
                           << lattice_file << " but got instead "
                           << pixels.size() << ".\n");

  // Convert from geodetic coordinates to xyz
  vw::Datum datum;
  datum.set_well_known_datum("WGS84");
  std::vector<Vector3> ground_xyz(num_pts);
  for (std::int64_t i = 0; i < num_pts; i++)
    ground_xyz[i] =
        datum.geodetic_to_cartesian(Vector3(longitude[i], latitude[i], 0));

  // Create the sight vectors, from the camera center to the ground, in world
  // coordinates, rather than in spacecraft coordinates, like sight_vec.
  for (std::int64_t pt = 0; pt < num_pts; pt++) {
    Vector3 G = ground_xyz[pt];
    Vector3 C = full_sat_pos[pt];
    std::int64_t row = pt / num_cols;
    world_sight_mat[row].push_back((G - C) / norm_2(G - C));
  }
  if (world_sight_mat.empty() ||
      (std::int64_t)world_sight_mat[0].size() != num_cols)
    vw_throw(ArgumentErr() << "Incorrect number of world sight vectors.\n");

  // Form num_samples layers between min_height and max_height.
  // Each point there will have its corresponding pixel value.
  std::int64_t num_total_pts = num_pts * num_samples;
  std::vector<Vector3> all_llh(num_total_pts);
  std::vector<Vector2> all_pixels(num_total_pts);
  count = 0;
  for (std::int64_t sample = 0; sample < num_samples; sample++) {
    double height = min_height + double(sample) * (max_height - min_height) /
                                     (num_samples - 1.0);

    // Find an xyz position at roughly that height on the line
    // connecting the original ground point and the satellite
    // center. We need to solve a quadratic equation for that. We
    // assume the Earth is a sphere.
    for (std::int64_t pt = 0; pt < num_pts; pt++) {

      Vector3 A = ground_xyz[pt];
      Vector3 B = full_sat_pos[pt];
      Vector3 D = B - A;

      // Find t such that norm(A + t*D) = norm(A) + height
      double d = dot_prod(A, D) * dot_prod(A, D) +
                 dot_prod(D, D) * (height * height + 2 * norm_2(A) * height);
      double t = (-dot_prod(A, D) + sqrt(d)) / dot_prod(D, D);
      Vector3 P = A + t * D;

      all_llh[count] = datum.cartesian_to_geodetic(P);
      all_pixels[count] = pixels[pt];
      count++;
    }
  }

  // Find the range of lon-lat-heights
  BBox3 llh_box;
  for (std::size_t i = 0; i < all_llh.size(); i++)
    llh_box.grow(all_llh[i]);

  // Find the range of pixels
  BBox2 pixel_box;
  for (std::size_t i = 0; i < all_pixels.size(); i++)
    pixel_box.grow(all_pixels[i]);

  llh_scale = (llh_box.max() - llh_box.min()) / 2.0;  // half range
  llh_offset = (llh_box.max() + llh_box.min()) / 2.0; // center point

  pixel_scale = (pixel_box.max() - pixel_box.min()) / 2.0;  // half range
  pixel_offset = (pixel_box.max() + pixel_box.min()) / 2.0; // center point

  normalized_llh.set_size(asp::RPCModel::GEODETIC_COORD_SIZE * num_total_pts);
  normalized_pixels.set_size(asp::RPCModel::IMAGE_COORD_SIZE * num_total_pts +
                             asp::RpcSolveLMA::NUM_PENALTY_TERMS);
  for (std::size_t i = 0; i < normalized_pixels.size(); i++) {
    // Important: The extra penalty terms are all set to zero here.
    normalized_pixels[i] = 0.0;
  }

  // Form the arrays of normalized pixels and normalized llh
  for (std::int64_t pt = 0; pt < num_total_pts; pt++) {

    // Normalize the pixel to -1 <> 1 range
    Vector3 llh_n = elem_quot(all_llh[pt] - llh_offset, llh_scale);
    Vector2 pixel_n = elem_quot(all_pixels[pt] - pixel_offset, pixel_scale);

    subvector(normalized_llh, asp::RPCModel::GEODETIC_COORD_SIZE * pt,
              asp::RPCModel::GEODETIC_COORD_SIZE) = llh_n;
    subvector(normalized_pixels, asp::RPCModel::IMAGE_COORD_SIZE * pt,
              asp::RPCModel::IMAGE_COORD_SIZE) = pixel_n;
  }

  return;
}

// Save an XML file having all RPC information
void save_xml(std::int64_t image_cols, std::int64_t image_rows,
              std::vector<std::vector<Vector2>> const &lattice_mat,
              std::vector<std::vector<Vector3>> const &sight_mat,
              std::vector<std::vector<Vector3>> const &world_sight_mat,
              std::vector<Vector3> const &sat_pos, Vector3 const &llh_scale,
              Vector3 const &llh_offset, Vector2 const &pixel_scale,
              Vector2 const &pixel_offset,
              asp::RPCModel::CoeffVec const &line_num,
              asp::RPCModel::CoeffVec const &line_den,
              asp::RPCModel::CoeffVec const &samp_num,
              asp::RPCModel::CoeffVec const &samp_den,
              std::vector<double> const &obs_times,
              std::string const &out_cam_file) {

  std::string lineoffset = vw::num_to_str(pixel_offset.y());
  std::string sampoffset = vw::num_to_str(pixel_offset.x());
  std::string latoffset = vw::num_to_str(llh_offset.y());
  std::string longoffset = vw::num_to_str(llh_offset.x());
  std::string heightoffset = vw::num_to_str(llh_offset.z());

  std::string linescale = vw::num_to_str(pixel_scale.y());
  std::string sampscale = vw::num_to_str(pixel_scale.x());
  std::string latscale = vw::num_to_str(llh_scale.y());
  std::string longscale = vw::num_to_str(llh_scale.x());
  std::string heightscale = vw::num_to_str(llh_scale.z());

  std::string linenumcoef = vw::vec_to_str(line_num);
  std::string linedencoef = vw::vec_to_str(line_den);
  std::string sampnumcoef = vw::vec_to_str(samp_num);
  std::string sampdencoef = vw::vec_to_str(samp_den);

  vw_out() << "Writing: " << out_cam_file << std::endl;
  std::ofstream ofs(out_cam_file.c_str());

  ofs << "<isd>\n";

  // Rigorous camera model

  // Lattice points
  ofs << "    <LATTICE_POINT>\n";
  for (std::size_t row = 0; row < lattice_mat.size(); row++) {
    for (std::size_t col = 0; col < lattice_mat[row].size(); col++) {
      ofs << vw::vec_to_str(lattice_mat[row][col]) << std::endl;
    }
    ofs << std::endl;
  }
  ofs << "    </LATTICE_POINT>\n";

  // Sight vector
  ofs << "    <SIGHT_VECTOR>\n";
  for (std::size_t row = 0; row < sight_mat.size(); row++) {
    for (std::size_t col = 0; col < sight_mat[row].size(); col++) {
      ofs << vw::vec_to_str(sight_mat[row][col]) << std::endl;
    }
    ofs << std::endl;
  }
  ofs << "    </SIGHT_VECTOR>\n";

  // Sight vector in world coordinates
  ofs << "    <WORLD_SIGHT_VECTOR>\n";
  for (std::size_t row = 0; row < world_sight_mat.size(); row++) {
    for (std::size_t col = 0; col < world_sight_mat[row].size(); col++) {
      ofs << vw::vec_to_str(world_sight_mat[row][col]) << std::endl;
    }
    ofs << std::endl;
  }
  ofs << "    </WORLD_SIGHT_VECTOR>\n";

  // Satellite position
  ofs << "    <SAT_POS>\n";
  for (std::size_t row = 0; row < sat_pos.size(); row++) {
    ofs << vw::vec_to_str(sat_pos[row]) << std::endl;
  }
  ofs << "    </SAT_POS>\n";

  // The observation time of each satellite position, in seconds since
  // 2000-01-01 12:00:00, if known
  if (!obs_times.empty()) {
    ofs << "    <OBSERVATION_TIME>\n";
    ofs << std::setprecision(17);
    for (size_t row = 0; row < obs_times.size(); row++)
      ofs << obs_times[row] << "\n";
    ofs << "    </OBSERVATION_TIME>\n";
  }

  // Image size
  ofs << "    <IMAGE_COLS>" << image_cols << "</IMAGE_COLS>\n";
  ofs << "    <IMAGE_ROWS>" << image_rows << "</IMAGE_ROWS>\n";

  // RPC
  ofs << "    <RPB>\n";
  ofs << "        <SATID>ASTER_L1A_VNIR_Band3</SATID>\n";
  ofs << "        <IMAGE>\n";
  ofs << "            <LINEOFFSET>"         << lineoffset   << "</LINEOFFSET>\n";
  ofs << "            <SAMPOFFSET>"         << sampoffset   << "</SAMPOFFSET>\n";
  ofs << "            <LATOFFSET>"          << latoffset    << "</LATOFFSET>\n";
  ofs << "            <LONGOFFSET>"         << longoffset   << "</LONGOFFSET>\n";
  ofs << "            <HEIGHTOFFSET>"       << heightoffset << "</HEIGHTOFFSET>\n";
  ofs << "            <LINESCALE>"          << linescale    << "</LINESCALE>\n";
  ofs << "            <SAMPSCALE>"          << sampscale    << "</SAMPSCALE>\n";
  ofs << "            <LATSCALE>"           << latscale     << "</LATSCALE>\n";
  ofs << "            <LONGSCALE>"          << longscale    << "</LONGSCALE>\n";
  ofs << "            <HEIGHTSCALE>"        << heightscale  << "</HEIGHTSCALE>\n";
  ofs << "            <LINENUMCOEFList>\n";
  ofs << "                <LINENUMCOEF>"    << linenumcoef  << "</LINENUMCOEF>\n";
  ofs << "            </LINENUMCOEFList>\n";
  ofs << "            <LINEDENCOEFList>\n";
  ofs << "                <LINEDENCOEF>"    << linedencoef  << "</LINEDENCOEF>\n";
  ofs << "            </LINEDENCOEFList>\n";
  ofs << "            <SAMPNUMCOEFList>\n";
  ofs << "                <SAMPNUMCOEF>"    << sampnumcoef  << "</SAMPNUMCOEF>\n";
  ofs << "            </SAMPNUMCOEFList>\n";
  ofs << "            <SAMPDENCOEFList>\n";
  ofs << "                <SAMPDENCOEF>"    << sampdencoef  << "</SAMPDENCOEF>\n";
  ofs << "            </SAMPDENCOEFList>\n";
  ofs << "        </IMAGE>\n";
  ofs << "    </RPB>\n";
  ofs << "</isd>\n";
  ofs.close();
}

// Create XML files containing rigorous camera info, and compute the RPC
// coefficients as well.
void gen_xml(double min_height, double max_height, std::int64_t num_samples,
             double penalty_weight, std::string const &image_file,
             std::string const &sat_pos_file, std::string const &sight_vec_file,
             std::string const &longitude_file,
             std::string const &latitude_file, std::string const &lattice_file,
             std::string const &out_cam_file) {

  std::vector<std::vector<Vector2>> lattice_mat;
  asp::read_matrix_from_file(lattice_file, lattice_mat);

  std::vector<std::vector<Vector3>> sight_mat;
  asp::read_matrix_from_file(sight_vec_file, sight_mat);

  if (lattice_mat.empty() || sight_mat.empty() ||
      lattice_mat.size() != sight_mat.size() ||
      lattice_mat[0].size() != sight_mat[0].size()) {
    vw_throw(ArgumentErr()
             << "Inconsistent lattice point and sight vector information.\n");
  }

  // Read the satellite positions
  std::vector<Vector3> sat_pos;
  asp::read_3d_points(sat_pos_file, sat_pos);
  if (sat_pos.size() != sight_mat.size())
    vw_throw(
        ArgumentErr()
        << "Inconsistent satellite position and sight vector information.\n");

  Vector3 llh_scale, llh_offset;
  Vector2 pixel_scale, pixel_offset;
  Vector<double> normalized_llh;
  Vector<double> normalized_pixels;
  std::vector<std::vector<vw::Vector3>>
      world_sight_mat;  // sight dir in world coords
  generate_point_pairs(min_height, max_height, num_samples, penalty_weight, sat_pos_file,
                       sight_vec_file, longitude_file, latitude_file, lattice_file,
                       // Outputs
                       world_sight_mat, llh_scale, llh_offset, pixel_scale, pixel_offset,
                       normalized_llh, normalized_pixels);

  // Find the RPC coefficients
  asp::RPCModel::CoeffVec line_num, line_den, samp_num, samp_den;
  bool refine_only = false;
  asp::gen_rpc(penalty_weight, normalized_llh, normalized_pixels, refine_only,
               // Outputs
               line_num, line_den, samp_num, samp_den);

  DiskImageView<float> input_img(image_file);
  std::int64_t image_cols = input_img.cols();
  std::int64_t image_rows = input_img.rows();

  // The observation time of each satellite position, if extracted. Each row has
  // the days since 1958-01-01, the milliseconds of the day as two 16-bit words,
  // and the microseconds.
  std::vector<double> obs_times;
  std::string obs_time_file = sat_pos_file;
  boost::replace_last(obs_time_file, "SatellitePosition.txt", "ObservationTime.txt");
  if (obs_time_file != sat_pos_file && fs::exists(obs_time_file)) {
    std::ifstream ifs(obs_time_file.c_str());
    double day = 0, ms_high = 0, ms_low = 0, usec = 0;
    while (ifs >> day >> ms_high >> ms_low >> usec)
      obs_times.push_back(asp::asterObsTimeToJ2000(day, ms_high, ms_low, usec));
    if (obs_times.size() != sat_pos.size())
      vw_throw(ArgumentErr() << "The number of observation times does not agree "
               << "with the number of satellite positions.\n");
    for (size_t row = 1; row < obs_times.size(); row++) {
      if (obs_times[row] <= obs_times[row - 1])
        vw_throw(ArgumentErr() << "The observation times must be increasing.\n");
    }
  }

  save_xml(image_cols, image_rows, lattice_mat, sight_mat, world_sight_mat,
           sat_pos, llh_scale, llh_offset, pixel_scale, pixel_offset, line_num,
           line_den, samp_num, samp_den, obs_times, out_cam_file);
}

int main(int argc, char *argv[]) {

  Options opt;
  try {
    handle_arguments(argc, argv, opt);

    // Track if we created a temp directory (for cleanup later)
    std::string hdfOutDir = "";

    // Check if input is an HDF file and extract data if so
    if (boost::iends_with(opt.input, ".hdf")) {
      vw_out() << "Reading HDF file: " << opt.input << "\n";
      hdfOutDir = asp::genTmpDir(opt.output_prefix);
      vw_out() << "Creating directory " << hdfOutDir
               << " for extracting data from HDF.\n";
      asp::extractHdfData(opt.input, hdfOutDir);
      vw_out() << "HDF extraction complete.\n";
      // Point the input to the temp directory so the rest of the code can find the files
      opt.input = hdfOutDir;
    }

    std::string nadir_image, back_image, nadir_sat_pos, back_sat_pos;
    std::string nadir_sight_vec, back_sight_vec;
    std::string nadir_corr_table, back_corr_table;
    std::string nadir_longitude, back_longitude;
    std::string nadir_latitude, back_latitude;
    std::string nadir_lattice_point, back_lattice_point;

    locate_inputs(opt, nadir_image, back_image, nadir_sat_pos, back_sat_pos,
                  nadir_sight_vec, back_sight_vec, nadir_corr_table,
                  back_corr_table, nadir_longitude, back_longitude,
                  nadir_latitude, back_latitude, nadir_lattice_point,
                  back_lattice_point);

    std::string out_nadir_image = opt.output_prefix + "-Band3N.tif";
    std::string out_back_image = opt.output_prefix + "-Band3B.tif";

    std::string out_nadir_cam = opt.output_prefix + "-Band3N.xml";
    std::string out_back_cam = opt.output_prefix + "-Band3B.xml";

    // Oddly, writing the xml files first, with output prefix "run", results in
    // images later wiping the xml camera files. So write the images before the
    // xml files.
    asp::applyRadiometricCorrections(nadir_image, nadir_corr_table,
                                     out_nadir_image, opt);
    asp::applyRadiometricCorrections(back_image, back_corr_table,
                                     out_back_image, opt);

    vw_out() << "Computing the camera models.\n";
    gen_xml(opt.min_height, opt.max_height, opt.num_samples, opt.penalty_weight,
            nadir_image, nadir_sat_pos, nadir_sight_vec, nadir_longitude,
            nadir_latitude, nadir_lattice_point, out_nadir_cam);
    gen_xml(opt.min_height, opt.max_height, opt.num_samples, opt.penalty_weight,
            back_image, back_sat_pos, back_sight_vec, back_longitude,
            back_latitude, back_lattice_point, out_back_cam);

    // Clean up temporary directory if we created one
    if (!hdfOutDir.empty()) {
      if (opt.keep_tmp_dir) {
        vw_out() << "Keeping temporary directory: " << hdfOutDir << "\n";
      } else {
        vw_out() << "Removing temporary directory: " << hdfOutDir << "\n";
        fs::remove_all(hdfOutDir);
      }
    }
  }
  ASP_STANDARD_CATCHES;

  return 0;
}
