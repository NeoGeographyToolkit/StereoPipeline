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

#include <asp/PclIO/PointCloudWriter.h>

#include <vw/Core/Exception.h>

#include <cstdio>
#include <fstream>
#include <sstream>

namespace asp {

namespace {

void writeAll(std::ofstream & ofs, void const* data, std::size_t bytes,
              std::string const& file) {
  ofs.write(reinterpret_cast<char const*>(data), bytes);
  if (!ofs)
    vw::vw_throw(vw::IOErr() << "Failed to write: " << file);
}

} // end anonymous namespace

void writePcdBinary(std::string const& file, std::int64_t width, std::int64_t height,
                    std::vector<PointNormalXYZ> const& points) {

  static_assert(sizeof(PointNormalXYZ) == 7 * sizeof(float),
                "PointNormalXYZ must be packed");
  if (width * height != std::int64_t(points.size()))
    vw::vw_throw(vw::ArgumentErr() << "writePcdBinary: width * height must equal "
                 << "the number of points.");

  std::ostringstream header;
  header << "# .PCD v0.7 - Point Cloud Data file format\n"
         << "VERSION 0.7\n"
         << "FIELDS x y z normal_x normal_y normal_z curvature\n"
         << "SIZE 4 4 4 4 4 4 4\n"
         << "TYPE F F F F F F F\n"
         << "COUNT 1 1 1 1 1 1 1\n"
         << "WIDTH " << width << "\n"
         << "HEIGHT " << height << "\n"
         << "VIEWPOINT 0 0 0 1 0 0 0\n"
         << "POINTS " << points.size() << "\n"
         << "DATA binary\n";

  std::ofstream ofs(file, std::ios::binary);
  if (!ofs)
    vw::vw_throw(vw::IOErr() << "Failed to open for writing: " << file);
  std::string h = header.str();
  writeAll(ofs, h.data(), h.size(), file);
  if (!points.empty())
    writeAll(ofs, points.data(), points.size() * sizeof(PointNormalXYZ), file);
}

void writePlyBinary(std::string const& file, std::vector<PointXYZI> const& points) {

  static_assert(sizeof(PointXYZI) == 4 * sizeof(float), "PointXYZI must be packed");

  std::ostringstream header;
  header << "ply\n"
         << "format binary_little_endian 1.0\n"
         << "comment PCL generated\n"
         << "element vertex " << points.size() << "\n"
         << "property float x\n"
         << "property float y\n"
         << "property float z\n"
         << "property float intensity\n"
         << "element face 0\n"
         << "element camera 1\n"
         << "property float view_px\n"
         << "property float view_py\n"
         << "property float view_pz\n"
         << "property float x_axisx\n"
         << "property float x_axisy\n"
         << "property float x_axisz\n"
         << "property float y_axisx\n"
         << "property float y_axisy\n"
         << "property float y_axisz\n"
         << "property float z_axisx\n"
         << "property float z_axisy\n"
         << "property float z_axisz\n"
         << "property float focal\n"
         << "property float scalex\n"
         << "property float scaley\n"
         << "property float centerx\n"
         << "property float centery\n"
         << "property int viewportx\n"
         << "property int viewporty\n"
         << "property float k1\n"
         << "property float k2\n"
         << "end_header\n";

  std::ofstream ofs(file, std::ios::binary);
  if (!ofs)
    vw::vw_throw(vw::IOErr() << "Failed to open for writing: " << file);
  std::string h = header.str();
  writeAll(ofs, h.data(), h.size(), file);
  if (!points.empty())
    writeAll(ofs, points.data(), points.size() * sizeof(PointXYZI), file);

  // The camera element: origin at zero, identity axes, no intrinsics,
  // viewport = cloud width x height (the cloud is unorganized, so N x 1).
  float cam[17] = {0, 0, 0,  1, 0, 0,  0, 1, 0,  0, 0, 1,  0, 0, 0, 0, 0};
  std::int32_t viewport[2] = {std::int32_t(points.size()), 1};
  float k[2] = {0, 0};
  writeAll(ofs, cam, sizeof(cam), file);
  writeAll(ofs, viewport, sizeof(viewport), file);
  writeAll(ofs, k, sizeof(k), file);
}

} // end namespace asp
