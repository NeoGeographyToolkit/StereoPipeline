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

#include <asp/Core/FileUtils.h>

#include <vw/FileIO/FileTypes.h>
#include <vw/FileIO/FileUtils.h>
#include <vw/Cartography/GeoReference.h>
#include <vw/Core/Log.h>

#include <gdal.h>
#include <cpl_vsi.h>

#include <boost/filesystem/path.hpp>
#include <boost/filesystem/operations.hpp>
#include <boost/algorithm/string/case_conv.hpp>
#include <boost/algorithm/string/predicate.hpp>
#include <boost/algorithm/string/replace.hpp>

#include <fstream>
#include <sstream>

namespace fs = boost::filesystem;

namespace asp {

  // Return true if this is a GDAL virtual file system path, such as /vsizip/.
  bool isVsiPath(std::string const& file) {
    return (file.rfind("/vsi", 0) == 0); // the GDAL prefix is case-sensitive
  }

  // Return true if this file exists, local or a GDAL virtual file system path.
  // Only existence is queried, so no data is fetched for a remote path.
  bool fileExists(std::string const& file) {
    if (!isVsiPath(file))
      return fs::exists(file);
    VSIStatBufL stat_buf;
    return (VSIStatExL(file.c_str(), &stat_buf, VSI_STAT_EXISTS_FLAG) == 0);
  }

  // Modification time of a local file or of a GDAL virtual file system path
  // (for a remote object this is its Last-Modified time, 0 if unknown).
  std::time_t fileModTime(std::string const& file) {
    if (!isVsiPath(file))
      return boost::filesystem::last_write_time(file);
    VSIStatBufL stat_buf;
    if (VSIStatL(file.c_str(), &stat_buf) != 0)
      return 0;
    return stat_buf.st_mtime;
  }

  // Return true if the first file exists and is newer than all of the other files.
  bool first_is_newer(std::string              const& test_file, 
                      std::vector<std::string> const& other_files) {
    if (!fileExists(test_file))
      return false;
    std::time_t test_time = fileModTime(test_file);
    for (size_t i = 0; i < other_files.size(); i++) {
      if (other_files[i] == "") // Ignore blank files that were passed in.
        continue;
      if (!fileExists(other_files[i]))
        return false;
      std::time_t t = fileModTime(other_files[i]);
      if (test_time < t)
        return false;
    }
    return true;
  }

  bool first_is_newer(std::string const& test_file, std::string const& f1) {
    std::vector<std::string> vec(1);
    vec[0] = f1;
    return first_is_newer(test_file, vec);
  }
  bool first_is_newer(std::string const& test_file, 
                      std::string const& f1, std::string const& f2) {
    std::vector<std::string> vec(2);
    vec[0] = f1;  vec[1] = f2;
    return first_is_newer(test_file, vec);
  }
  bool first_is_newer(std::string const& test_file, 
                      std::string const& f1, std::string const& f2,
                      std::string const& f3, std::string const& f4) {
    std::vector<std::string> vec(4);
    vec[0] = f1;  vec[1] = f2;
    vec[2] = f3;  vec[3] = f4;
    return first_is_newer(test_file, vec);
  }

  // Read a vector of doubles from a file
  void read_vec(std::string const& filename, std::vector<double> & vals) {
    vals.clear();
    std::ifstream ifs(filename.c_str());
    if (!ifs.good()) 
      vw::vw_throw(vw::ArgumentErr() << "Could not open file: " << filename);
    
    double val;
    while (ifs >> val)
      vals.push_back(val);
    ifs.close();
  }

  void read_2d_points(std::string const& file, std::vector<vw::Vector2> & points) {

    std::ifstream ifs(file.c_str());
    if (!ifs.good())
      vw::vw_throw(vw::ArgumentErr() << "Could not open file for reading: " << file << "\n");
  
    double a, b;
    points.clear();
    while (ifs >> a >> b){
      vw::Vector2 p(a, b);
      points.push_back(p);
    }
  }

  void read_3d_points(std::string const& file,
                      std::vector<vw::Vector3> & points) {

    std::ifstream ifs(file.c_str());
    if (!ifs.good())
      vw::vw_throw(vw::ArgumentErr() << "Could not open file for reading: " << file << "\n");

    double a, b, c;
    points.clear();
    while (ifs >> a >> b >> c) {
      vw::Vector3 p(a, b, c);
      points.push_back(p);
    }
  }

// Write a vector of strings from a file, one per line.
void write_list(std::string const& file, std::vector<std::string> const & list) {
  std::ofstream fh(file.c_str());
  for (size_t i = 0; i < list.size(); i++)
    fh << list[i] << std::endl;
  fh.close();
}

// Read a vector of strings from a file, with spaces and newlines acting as separators.
// Throw an exception if the list is empty.
void read_list(std::string const& file, std::vector<std::string> & list) {
  list.clear();
  std::ifstream fh(file);
  std::string val;
  while (fh >> val)
    list.push_back(val);

  if (list.empty())
    vw::vw_throw(vw::ArgumentErr() << "Could not read any entries from: " << file << ".\n");

  fh.close();
}

// Read the target name (planet name) from the plain text portion of an ISIS cub
// file or from a CSM file. Will return "UNKNOWN" if the target name cannot be
// found.
std::string read_target_name(std::string const& filename) {

  std::string target = "UNKNOWN";
  
  std::ifstream handle;
  handle.open(filename.c_str());
  if (handle.fail())
    return target; // No luck
  
  std::string line;
  int count = 0;
  while (getline(handle, line, '\n')) {
    if (line == "End") 
      return target; // No luck, reached the end of the text part of the cub

    // If the input file is a .tif rather than a .cub, it could have several
    // GB and not have this info anyway, so exist early.
    count++;
    if (count > 1000)
      break;
    
    // Find the line having TargetName
    boost::to_lower(line);
    if (line.find("targetname") == std::string::npos) 
      continue;

    // Replace the equal sign with a space and read the second
    // non-space entry from this line
    boost::replace_all(line, "=", " ");
    std::istringstream iss(line);
    std::string val;
    if (! (iss >> val >> target)) 
      continue;

    // Wipe any commas, quotes, or spaces (this is for CSM files)
    boost::replace_all(target, ",", "");
    boost::replace_all(target, "\"", "");
    boost::replace_all(target, " ", "");
    
    boost::to_upper(target);
    
    // If empty, return UNKNOWN
    if (target == "")
       target = "UNKNOWN";
    
    // Found a target, no need to go on   
    return target;
  }
  
  return target;
}

// Given a vector of files, with each file being an image, camera,
// or a text file having images or cameras, return the list of
// all found images and cameras. This is a local auxiliary 
// function not exposed in the header file.
void readImagesCamsOrLists(std::vector<std::string> const & in,
                           std::vector<std::string>       & out) {

  // Wipe the output
  out.clear();

  for (size_t i = 0; i < in.size(); i++) {

    if (vw::has_image_extension(in[i]) || vw::has_cam_extension(in[i])) {
    
      // Simply append the image or camera to the list
      out.push_back(in[i]);
      
    } else {

      // Read the list, append all entries from it
      std::string ext = vw::get_extension(in[i]);
      if (ext == ".txt") {

        std::vector<std::string> list;
        asp::read_list(in[i], list);
        for (size_t j = 0; j < list.size(); j++) 
            out.push_back(list[j]);
            
      } else if (boost::iends_with(in[i], ".adjust")) {
        vw::vw_throw(vw::ArgumentErr() << "The file " << in[i] << " is an adjustment. "
                  << "Use the original cameras and the option "
                  << "--bundle-adjust-prefix.\n");
      } else {
        vw::vw_throw(vw::ArgumentErr() << "Unknown file type passed on input: "
          << in[i] << ".\n");
      }
    }
  }

  return;
} 

// Given a list of images/cameras and/or lists of such things, put the images
// and the cameras in separate vectors.
void separate_images_from_cameras(std::vector<std::string> const& inputs,
                                  std::vector<std::string>      & images,
                                  std::vector<std::string>      & cameras,
                                  bool ensure_equal_sizes) {

  // There are N images and possibly N camera paths.
  // There are several situations:
  // 1. img1.cub ... imgN.cub for ISIS with non-proj images
  // 2. img1.tif ... imgN.tif img1.cub ... imgN.cub for ISIS with proj images
  // 3. img1.tif ... imgN.tif for RPC with embedded RPC in the tif files 
  // 4. img1.tif ... imgN.tif cam1 .... camN for all other cases.

  // Consider the case when some of the inputs are lists of images/cameras
  std::vector<std::string> inputs2;
  readImagesCamsOrLists(inputs, inputs2);

  // Check that all files exist (fileExists also accepts GDAL /vsi paths)
  for (size_t i = 0; i < inputs2.size(); i++) {
    if (!fileExists(inputs2[i])) {
      vw::vw_throw(vw::ArgumentErr() << "Cannot find the file: " << inputs2[i] << ".\n");
      return;
    }
  }
  
  // Images and cameras may be interleaved. Separate them.
  images.clear();
  cameras.clear();
  for (size_t i = 0; i < inputs2.size(); i++) {
    if (vw::has_image_extension(inputs2[i]))
      images.push_back(inputs2[i]);
    else if (vw::has_cam_extension(inputs2[i]))
      cameras.push_back(inputs2[i]);
    else if (boost::iends_with(inputs2[i], ".adjust"))
      vw::vw_throw(vw::ArgumentErr() << "The file " << inputs2[i] << " is an adjustment. "
                << "Use the original cameras and the option "
                << "--bundle-adjust-prefix.\n");  
    else 
      vw::vw_throw(vw::ArgumentErr() << "Unknown file type passed on input: "
                << inputs2[i] << ".\n");
  }

  // Then concatenate them again, but with the images first and the cameras
  // second.
  inputs2.clear();
  for (size_t i = 0; i < images.size(); i++)  
    inputs2.push_back(images[i]);
  for (size_t i = 0; i < cameras.size(); i++) 
    inputs2.push_back(cameras[i]);
  images.clear();
  cameras.clear();

  // See if we have cub files and/or camera files (.cub files are also cameras)  
  bool has_cub    = false;
  bool has_nocub  = false;
  bool has_cam    = false;
  for (size_t i = 0; i < inputs2.size(); i++) {
    std::string ext = vw::get_extension(inputs2[i]);
    if (ext == ".cub")
      has_cub   = true;
    if (ext != ".cub")
      has_nocub = true;
    if (vw::has_cam_extension(inputs2[i]))
      has_cam   = true;
  }
  
  // Let the first half of the data be images, and the second half be cameras.
  // Unless we have only .cub files, when all the data are images.
  // Special case: if all are .cub and we have an even number >= 4, check if
  // the first half are map-projected (have georef). This handles cam2map
  // asp_map output where map-projected .cub + camera .cub are all .cub.
  bool all_cub_mapproj = false;
  if (has_cub && !has_nocub && inputs2.size() >= 4 && inputs2.size() % 2 == 0) {
    int half = inputs2.size() / 2;
    bool first_half_has_georef = true;
    for (int i = 0; i < half; i++) {
      vw::GeoReference georef;
      bool has_geo = false;
      try {
        has_geo = vw::read_georeference(georef, inputs2[i]);
      } catch (...) {}
      if (!has_geo) {
        first_half_has_georef = false;
        break;
      }
    }
    if (first_half_has_georef) {
      all_cub_mapproj = true;
      vw::vw_out() << "Detected map-projected .cub inputs with camera .cub files.\n";
    }
  }
  if (((has_cub && !has_nocub) && !all_cub_mapproj) || (!has_cam)) {
    // Only cubes (non-mapprojected), or only non-cameras, cases 1 and 3 above
    for (size_t i = 0; i < inputs2.size(); i++)
      images.push_back(inputs2[i]);
  } else {
    // Images and cameras (cameras could be cubes)
    if (inputs2.size() % 2 != 0)
      vw::vw_throw(vw::ArgumentErr() << "Expecting as many images as cameras.\n");
    
    int half = inputs2.size()/2;
    for (int i = 0;    i < half;   i++) images.push_back(inputs2[i]);
    for (int i = half; i < 2*half; i++) cameras.push_back(inputs2[i]);
  }
  
  // Verification for images
  for (size_t i = 0; i < images.size(); i++) {
    if (!vw::has_image_extension(images[i])) {
      vw::vw_throw(vw::ArgumentErr() 
                   << "Expecting an image, got: " << images[i] << ".\n");
    }
  }

  // Verification for cameras
  for (size_t i = 0; i < cameras.size(); i++) {
    if (!vw::has_cam_extension(cameras[i])) {
      vw::vw_throw(vw::ArgumentErr() 
                   << "Expecting a camera, got: " << cameras[i] << ".\n");
    }
  }

  if (images.size() != cameras.size() && !cameras.empty()) {
    vw::vw_throw(vw::ArgumentErr() 
                 << "Expecting the number of images and cameras to agree.\n");
  }

  if (ensure_equal_sizes) {
    while (cameras.size() < images.size())
      cameras.push_back("");
  }

  return;
}

// Parse a matrix of fixed-size vectors from a stream. Each line has vec_size
// doubles. Empty lines (or lines starting with a space) separate matrix rows.
void read_matrix_from_stream(std::string const& source, std::istream & str,
                             int vec_size,
                             // Output
                             std::vector<std::vector<std::vector<double>>> & mat) {
  mat.clear();
  bool first_row = true;
  int num_cols = 0;
  std::vector<std::vector<double>> row;
  char line[2048];
  while (str.getline(line, 2048)) {
    // An empty line or one starting with a space is a separator
    if ((line[0] == '\0' || line[0] == ' ') && !row.empty()) {
      if (first_row) {
        num_cols = row.size();
        first_row = false;
      }
      if (num_cols != int(row.size()))
        vw::vw_throw(vw::ArgumentErr()
                     << "Failed parsing a matrix from: " << source
                     << ". Not all rows have the same size.\n");
      mat.push_back(row);
      row.clear();
      continue;
    }
    if (line[0] == '\0' || line[0] == ' ')
      continue;
    // Read elements
    std::istringstream is(line);
    std::vector<double> v(vec_size, 0.0);
    for (int p = 0; p < vec_size; p++) {
      if (!(is >> v[p]))
        vw::vw_throw(vw::ArgumentErr()
                     << "Failed parsing " << vec_size
                     << " elements from line " << std::string(line)
                     << " in file " << source << "\n");
    }
    row.push_back(v);
  }
  // Last row
  if (!row.empty())
    mat.push_back(row);
}

// Convert a raw double matrix to a matrix of Vector2
void convertToVec2(std::vector<std::vector<std::vector<double>>> const& raw,
                   std::vector<std::vector<vw::Vector2>> & mat) {
  mat.resize(raw.size());
  for (size_t r = 0; r < raw.size(); r++) {
    mat[r].resize(raw[r].size());
    for (size_t c = 0; c < raw[r].size(); c++)
      mat[r][c] = vw::Vector2(raw[r][c][0], raw[r][c][1]);
  }
}

// Convert a raw double matrix to a matrix of Vector3
void convertToVec3(std::vector<std::vector<std::vector<double>>> const& raw,
                   std::vector<std::vector<vw::Vector3>> & mat) {
  mat.resize(raw.size());
  for (size_t r = 0; r < raw.size(); r++) {
    mat[r].resize(raw[r].size());
    for (size_t c = 0; c < raw[r].size(); c++)
      mat[r][c] = vw::Vector3(raw[r][c][0], raw[r][c][1], raw[r][c][2]);
  }
}

void read_matrix_from_file(std::string const& file,
                           std::vector<std::vector<vw::Vector2>> & mat) {
  std::ifstream ifs(file.c_str());
  std::vector<std::vector<std::vector<double>>> raw;
  read_matrix_from_stream(file, ifs, 2, raw);
  convertToVec2(raw, mat);
}

void read_matrix_from_file(std::string const& file,
                           std::vector<std::vector<vw::Vector3>> & mat) {
  std::ifstream ifs(file.c_str());
  std::vector<std::vector<std::vector<double>>> raw;
  read_matrix_from_stream(file, ifs, 3, raw);
  convertToVec3(raw, mat);
}

void read_matrix_from_string(std::string const& str,
                             std::vector<std::vector<vw::Vector2>> & mat) {
  std::istringstream iss(str);
  std::vector<std::vector<std::vector<double>>> raw;
  read_matrix_from_stream(str, iss, 2, raw);
  convertToVec2(raw, mat);
}

void read_matrix_from_string(std::string const& str,
                             std::vector<std::vector<vw::Vector3>> & mat) {
  std::istringstream iss(str);
  std::vector<std::vector<std::vector<double>>> raw;
  read_matrix_from_stream(str, iss, 3, raw);
  convertToVec3(raw, mat);
}

// Re-serialize a VRT so it works at a new location. The internal paths are
// made absolute. No pixels are read or written.
void serializeVrt(std::string const& input_file,
                  std::string const& output_file) {

  GDALDatasetH in_ds = GDALOpen(input_file.c_str(), GA_ReadOnly);
  if (in_ds == NULL)
    vw::vw_throw(vw::ArgumentErr() << "Cannot open: " << input_file << ".\n");

  GDALDriverH drv = GDALGetDriverByName("VRT");
  GDALDatasetH out_ds = GDALCreateCopy(drv, output_file.c_str(), in_ds,
                                       FALSE, NULL, NULL, NULL);
  if (out_ds == NULL) {
    GDALClose(in_ds);
    vw::vw_throw(vw::ArgumentErr() << "Failed to write: " << output_file << ".\n");
  }

  GDALClose(out_ds);
  GDALClose(in_ds);
  vw::vw_out() << "Wrote: " << output_file << " (re-serialized VRT copy of "
               << input_file << ")\n";
}

// Point an output image to an input image for skip_image_normalization mode.
// A VRT is re-serialized (see serializeVrt); any other input is symlinked with
// a path relative to the output directory. Nothing is done if the output exists.
void linkOrSerializeImage(std::string const& input_file,
                          std::string const& out_prefix,
                          std::string const& output_file) {

  namespace fs = boost::filesystem;

  if (fs::exists(output_file))
    return;

  if (vw::has_vrt_extension(input_file)) {
    serializeVrt(input_file, output_file);
    return;
  }

  fs::path out_dir = fs::path(out_prefix).parent_path();
  fs::path rel = out_dir.empty() ? fs::path(input_file) :
                 vw::make_file_relative_to_dir(fs::path(input_file), out_dir);
  fs::create_symlink(rel, output_file);
  vw::vw_out() << "Created symlink: " << output_file << " -> " << rel << "\n";
}

// Create symlinks to the input images for skip_image_normalization mode.
// The symlinks are relative to the output directory. VRT inputs are
// re-serialized rather than symlinked (see serializeVrt).
void createSymLinks(std::string const& left_input_file,
                    std::string const& right_input_file,
                    std::string const& out_prefix,
                    std::string      & left_output_file,
                    std::string      & right_output_file) {

  left_output_file  = out_prefix + "-L.tif";
  right_output_file = out_prefix + "-R.tif";

  linkOrSerializeImage(left_input_file,  out_prefix, left_output_file);
  linkOrSerializeImage(right_input_file, out_prefix, right_output_file);
}

} // end namespace asp
