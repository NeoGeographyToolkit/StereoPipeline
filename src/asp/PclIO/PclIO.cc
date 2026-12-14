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

// Write point clouds in the binary PCD and PLY formats PCL wrote.

#include <vw/Image/ImageViewRef.h>
#include <vw/FileIO/FileUtils.h>
#include <asp/PclIO/PclIO.h>
#include <asp/PclIO/PointCloudWriter.h>

#include <boost/filesystem.hpp>
#include <boost/algorithm/string.hpp>


namespace fs = boost::filesystem;

namespace asp {
  
void writeCloud(vw::ImageViewRef<vw::Vector<double, 4>> cloud,
                vw::ImageViewRef<float> out_texture,
                vw::ImageViewRef<float> weight,
                std::string const& cloud_file) {
      
  std::string ext = fs::path(cloud_file).extension().string();
  boost::algorithm::to_lower(ext);
  if (ext != ".pcd" && ext != ".ply") 
    vw::vw_throw(vw::ArgumentErr() << "The input point cloud extension must be .pcd or .ply.");

  // Create the output directory
  vw::create_out_dir(cloud_file);

  // Save the cloud
  std::cout << "Writing: " << cloud_file << std::endl;

  bool write_ply = (ext == ".ply");
  if (write_ply) {

    // Write ply
    std::vector<asp::PointXYZI> pc;
    pc.reserve(size_t(cloud.cols()) * cloud.rows()); // 64-bit, avoid overflow

    for (std::int64_t col = 0; col < cloud.cols(); col++) {
      for (std::int64_t row = 0; row < cloud.rows(); row++) {
        vw::Vector<double, 4> const& Q = cloud(col, row); // alias
        if (subvector(Q, 0, 3) != vw::Vector3() && weight(col, row) > 0) {
          asp::PointXYZI P;
          P.x         = Q[0];
          P.y         = Q[1];
          P.z         = Q[2];
          P.intensity = out_texture(col, row);  // intensity
          pc.push_back(P);
        }
      }
    }

    asp::writePlyBinary(cloud_file, pc);

  } else {
        
    // Write pcd
    std::vector<asp::PointNormalXYZ> pc;
    pc.reserve(size_t(cloud.cols()) * cloud.rows()); // 64-bit, avoid overflow

    for (std::int64_t col = 0; col < cloud.cols(); col++) {
      for (std::int64_t row = 0; row < cloud.rows(); row++) {
        vw::Vector<double, 4> const& Q = cloud(col, row); // alias
        if (subvector(Q, 0, 3) != vw::Vector3() && weight(col, row) > 0) {
          asp::PointNormalXYZ P;
          P.x         = Q[0];
          P.y         = Q[1];
          P.z         = Q[2];
          // As expected by VoxBlox
          P.normal_x  = out_texture(col, row);  // intensity
          P.normal_y  = weight(col, row); // weight
          P.normal_z  = Q[3]; // intersection error
          P.curvature = 0;  // ensure initialization
          pc.push_back(P);
        }
      }
    }

    asp::writePcdBinary(cloud_file, pc.size(), 1, pc);
  }
  
  return;
}

} // end namespace asp
