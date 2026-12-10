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

// Minimal writers for binary PCD and PLY point clouds. These reproduce,
// byte for byte, the files that PCL's savePCDFileBinary() and
// savePLYFileBinary() wrote for the two point types ASP used
// (pcl::PointNormal and pcl::PointXYZI), without depending on PCL.

#ifndef __ASP_PCLIO_POINT_CLOUD_WRITER_H__
#define __ASP_PCLIO_POINT_CLOUD_WRITER_H__

#include <cstdint>
#include <string>
#include <vector>

namespace asp {

// One point of a PointNormal cloud, as laid out in the file
// (7 packed floats, 28 bytes).
struct PointNormalXYZ {
  float x, y, z, normal_x, normal_y, normal_z, curvature;
};

// One point of a PointXYZI cloud, as laid out in the file
// (4 packed floats, 16 bytes).
struct PointXYZI {
  float x, y, z, intensity;
};

// Write a binary PCD file with fields x y z normal_x normal_y normal_z
// curvature, all float32, with the given WIDTH and HEIGHT. The number of
// points must be width * height. Points are in row-major order.
void writePcdBinary(std::string const& file, std::int64_t width, std::int64_t height,
                    std::vector<PointNormalXYZ> const& points);

// Write a binary little-endian PLY file with float properties x y z
// intensity, followed by the "camera" element PCL emits (identity pose,
// viewport = number of points by 1).
void writePlyBinary(std::string const& file, std::vector<PointXYZI> const& points);

} // end namespace asp

#endif // __ASP_PCLIO_POINT_CLOUD_WRITER_H__
