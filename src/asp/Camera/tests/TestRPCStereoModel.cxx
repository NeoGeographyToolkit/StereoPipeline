// __BEGIN_LICENSE__
//  Copyright (c) 2006-2026, United States Government as represented by the
//  Administrator of the National Aeronautics and Space Administration. All
//  rights reserved.
//
//  The NASA Vision Workbench is licensed under the Apache License,
//  Version 2.0 (the "License"); you may not use this file except in
//  compliance with the License. You may obtain a copy of the License at
//  http://www.apache.org/licenses/LICENSE-2.0
//
//  Unless required by applicable law or agreed to in writing, software
//  distributed under the License is distributed on an "AS IS" BASIS,
//  WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
//  See the License for the specific language governing permissions and
//  limitations under the License.
// __END_LICENSE__

// TestRPCStereoModel.h

// This also contains the RPCModel tests so they should be separated out some time.

#include <vw/Camera/CameraModel.h>
#include <vw/Stereo/StereoModel.h>
#include <vw/Cartography/Datum.h>
#include <test/Helpers.h>
#include <asp/Camera/XMLBase.h>
#include <asp/Camera/RPC_XML.h>
#include <asp/Camera/LinescanDGModel.h>
#include <asp/Camera/RPCModel.h>
#include <asp/Camera/RPCStereoModel.h>
#include <asp/Core/StereoSettings.h>
#include <xercesc/util/PlatformUtils.hpp>

using namespace vw;

namespace asp {

/// Load an RPC camera file
/// - TODO: Remove this once we have a nice RPC load function outside the Loader class.
boost::shared_ptr<vw::CameraModel> load_rpc_camera_model(std::string const& path) {
  // Try the default loading method
  RPCModel* rpc_model = NULL;
  try {
    RPCXML rpc_xml; // This is for reading XML files
    rpc_xml.read_from_file(path);
    rpc_model = new RPCModel(*rpc_xml.rpc_ptr()); // Copy the value
  } catch (...) {}

  // We don't catch an error here because the user will need to
  // know of a failure at this point.
  return boost::shared_ptr<asp::RPCModel>(rpc_model);
}

// Compare the stereo models on the given pixel pairs. Each pair is (pixels1[i],
// pixels2[i]), in the raw images of the first and second camera. Returns the 
// points triangulated by the RPC stereo model.
std::vector<Vector3>
test_stereo_models(const std::string &path1, const std::string &path2,
                   std::vector<Vector2> const& pixels1,
                   std::vector<Vector2> const& pixels2,
                   double tol, double err_tol) {

  // Load the camera models
  boost::shared_ptr<vw::CameraModel> camPtr1, camPtr2;

  // Object to handle camera model loading
  camPtr1 = load_rpc_camera_model(path1);
  camPtr2 = load_rpc_camera_model(path2);

  // Set up the stereo models
  vw::StereoModel     plainStereoModel(camPtr1.get(), camPtr2.get());
  asp::RPCStereoModel rpcStereoModel  (camPtr1.get(), camPtr2.get());

  RPCModel const* rpc_cam1 = dynamic_cast<RPCModel const*>(camPtr1.get());
  EXPECT_TRUE(rpc_cam1 != NULL);
  if (rpc_cam1 == NULL)
    return std::vector<Vector3>();
  double height_guess = rpc_cam1->lonlatheight_offset()[2];

  // Try out a bunch of pixel pairs
  EXPECT_EQ(pixels1.size(), pixels2.size());
  int num_pixels = std::min(pixels1.size(), pixels2.size());
  std::vector<Vector3> points;
  double errorPlain, errorRpc;
  for (int i = 0; i < num_pixels; i++) {
    // Use both stereo models to find the ray intersection
    Vector3 xyzPlain = plainStereoModel(pixels1[i], pixels2[i], errorPlain);
    Vector3 xyzRpc   = rpcStereoModel  (pixels1[i], pixels2[i], errorRpc);

    EXPECT_VECTOR_NEAR(xyzPlain, xyzRpc, tol);
    EXPECT_NEAR(errorPlain, errorRpc, err_tol);

    points.push_back(xyzRpc);
  }

  return points;
}

// Test with synthetic pixel pairs which are not true matches.
void test_stereo_models(const std::string &path1, const std::string &path2) {

  // Generate a bunch of pixel pairs
  const int NUM_PIXELS = 10;
  Vector2 pixelBase(10000, 10000);
  std::vector<Vector2> pixels1(NUM_PIXELS), pixels2(NUM_PIXELS);
  for (int i = 0; i < NUM_PIXELS; i++) {
    pixels1[i] = pixelBase + Vector2(i, 0);
    pixels2[i] = pixelBase;
  }
  // These are not real stereo matches so the errors are high
  test_stereo_models(path1, path2, pixels1, pixels2, 1e-4, 50.0);
}



TEST(RPCStereoModel, wvMatchTest) {
  xercesc::XMLPlatformUtils::Initialize();

  // Real stereo matches between two WorldView-1 images of Antarctic ice.
  const int NUM_PIXELS = 10;
  double data[NUM_PIXELS][5] = {
    {26431.538, 21105.859, 24348.512, 19087.737, 33.2},
    {26561.199, 20599.558, 24449.749, 18708.584, 32.5},
    {26897.696, 20085.395, 24709.510, 18367.859, 31.9},
    {27003.190, 19499.808, 24791.288, 17915.165, 31.1},
    {27166.698, 19104.334, 24923.433, 17635.291, 30.2},
    {27025.464, 21318.432, 24801.048, 19383.410, 34.0},
    {27227.576, 20804.182, 24959.301, 19017.850, 33.4},
    {27495.842, 20342.347, 25164.149, 18702.828, 32.9},
    {27706.363, 19807.967, 25329.112, 18322.613, 32.2},
    {27914.396, 19397.889, 25490.424, 18037.390, 31.5}};
  std::vector<Vector2> pixels1(NUM_PIXELS), pixels2(NUM_PIXELS);
  for (int i = 0; i < NUM_PIXELS; i++) {
    pixels1[i] = Vector2(data[i][0], data[i][1]);
    pixels2[i] = Vector2(data[i][2], data[i][3]);
  }

  std::vector<Vector3> points
    = test_stereo_models("wv_test3a.xml", "wv_test3b.xml", pixels1, pixels2,
                         1.0, 1.0);

  // Verify that the triangulated coordinates are near the reported DEM height
  vw::Datum datum("WGS84");
  ASSERT_EQ(int(points.size()), NUM_PIXELS);
  for (int i = 0; i < NUM_PIXELS; i++) {
    Vector3 llh = datum.cartesian_to_geodetic(points[i]);
    EXPECT_NEAR(llh[2], data[i][4], 5.0);
  }

  xercesc::XMLPlatformUtils::Terminate();
}


TEST(StereoSessionRPC, CheckStereo) {

  xercesc::XMLPlatformUtils::Initialize();

  RPCXML xml1, xml2;
  xml1.read_from_file("dg_example1.xml");
  xml2.read_from_file("dg_example4.xml");
  RPCModel model1(*xml1.rpc_ptr());
  RPCModel model2(*xml2.rpc_ptr());
  std::cout << std::endl;

  RPCStereoModel RPC_stereo(&model1, &model2);
  double error;
  RPC_stereo(Vector2(), Vector2(), error);
  // These pixel values don't have a proper intersection
  EXPECT_NEAR(error, 0.0, 1e-3);

  xercesc::XMLPlatformUtils::Terminate();
}

} // namespace asp
