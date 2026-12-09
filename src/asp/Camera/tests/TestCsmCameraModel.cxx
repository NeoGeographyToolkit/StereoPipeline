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

#include <asp/Camera/CsmModel.h>
#include <asp/Camera/CsmUtils.h>
#include <usgscsm/UsgsAstroLsSensorModel.h>
#include <boost/shared_ptr.hpp>
#include <test/Helpers.h>
#include <iomanip>

using namespace vw;

namespace asp {

TEST(CSM_camera, basic_check) {

  // Shipped sample CTX ISD file.
  std::string sample_isd = "ctx.json";

  CsmModel csm;
  csm.load_model(sample_isd);

  std::cout << "Size = " << csm.get_image_size() << std::endl;

  // Do some simple model tests
  const double eps = 0.005;
  for (int i = 0; i < 4; i++) {
    std::cout << "i = " << i << std::endl;
    Vector2 pix(i*100,i*100);
    std::cout << "pix = " << pix << std::endl;
    Vector3 center = csm.camera_center(pix);
    std::cout << "center = " << center << std::endl;
    Vector3 vec    = csm.pixel_to_vector(pix);
    std::cout << "vec = " << vec << std::endl;
    Vector3 pt     = center + vec * 10000;
    std::cout << " pt = " << pt << std::endl;
    Vector2 pixel;
    try {
      pixel = csm.point_to_pixel(pt);
    } catch(...) {continue;}
    std::cout << " pixel = " << pixel << std::endl;
    EXPECT_VECTOR_NEAR(pix, pixel, eps);
    std::cout << std::endl;
  }
}

// Crop a linescan camera. The cropped camera must agree with the original one,
// with the line shifted, at the first and last lines and within the margin.
TEST(CSM_camera, linescan_crop) {

  CsmModel full;
  full.load_model("ctx.json");
  UsgsAstroLsSensorModel * full_ls
    = dynamic_cast<UsgsAstroLsSensorModel*>(full.m_gm_model.get());
  ASSERT_TRUE(full_ls != NULL);
  int full_lines = full_ls->m_nLines, num_samples = full_ls->m_nSamples;

  // Start line, number of lines, margin. Crops at the start, middle, and end.
  std::vector<Vector3i> crops = {Vector3i(0, 500, 0), Vector3i(3000, 2000, 100),
                                 Vector3i(full_lines - 700, 700, 0)};
  for (auto const& c: crops) {
    int start_line = c[0], num_lines = c[1], margin = c[2];
    CsmModel crop;
    full.deep_copy(crop);
    UsgsAstroLsSensorModel * crop_ls
      = dynamic_cast<UsgsAstroLsSensorModel*>(crop.m_gm_model.get());
    ASSERT_TRUE(crop_ls != NULL);
    cropLinescan(start_line, num_lines, margin, crop_ls);

    EXPECT_EQ(crop_ls->m_nLines, num_lines);
    EXPECT_EQ(crop_ls->m_nSamples, num_samples);
    EXPECT_LT(crop_ls->m_numPositions, full_ls->m_numPositions);
    EXPECT_LT(crop_ls->m_numQuaternions, full_ls->m_numQuaternions);

    std::vector<double> lines = {-margin - 0.5, double(-margin), 0.0, 0.5, 1.0,
                                 0.5 * num_lines, num_lines - 1.0, num_lines - 0.5,
                                 num_lines + margin - 0.5};
    std::vector<double> samples = {0.0, 0.5 * num_samples, num_samples - 1.0};
    double max_ctr = 0.0, max_dir = 0.0, max_pix = 0.0;
    for (double line: lines) {
      // Skip lines outside the original image
      if (line + start_line < 0 || line + start_line > full_lines - 0.5)
        continue;
      for (double samp: samples) {
        Vector2 crop_pix(samp, line), full_pix(samp, line + start_line);
        Vector3 full_ctr = full.camera_center(full_pix);
        Vector3 full_dir = full.pixel_to_vector(full_pix);
        max_ctr = std::max(max_ctr, norm_2(crop.camera_center(crop_pix) - full_ctr));
        max_dir = std::max(max_dir, norm_2(crop.pixel_to_vector(crop_pix) - full_dir));

        // Project a point seen by the original camera into the cropped one
        Vector3 pt = full_ctr + 300000.0 * full_dir;
        max_pix = std::max(max_pix, norm_2(crop.point_to_pixel(pt) - crop_pix));
      }
    }
    std::cout << "Crop " << c << ": max center diff (m) " << max_ctr
              << ", max direction diff " << max_dir
              << ", max pixel diff " << max_pix << std::endl;
    EXPECT_LT(max_ctr, 1e-6);
    EXPECT_LT(max_dir, 1e-12);
    EXPECT_LT(max_pix, 1e-6);
  }
}

} // namespace asp
