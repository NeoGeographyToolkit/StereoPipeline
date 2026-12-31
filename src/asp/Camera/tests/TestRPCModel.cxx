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

// TestRPCModel.cxx

// Tests for RPCModel, RPC XML reading, and triangulation with RPC cameras.

#include <vw/Camera/CameraModel.h>
#include <vw/Stereo/StereoModel.h>
#include <vw/Cartography/Datum.h>
#include <test/Helpers.h>
#include <asp/Camera/XMLBase.h>
#include <asp/Camera/RPC_XML.h>
#include <asp/Camera/LinescanDGModel.h>
#include <asp/Camera/RPCModel.h>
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

TEST(RPCModel, rpb) {
  RPCModel m("sample.RPB"); // Read and check the values from this file.

  EXPECT_NEAR(m.line_num_coeff()[3],      -3.071606965e-01, 1e-8);
  EXPECT_NEAR(m.lonlatheight_offset()[0], -122.373300,      1e-4);
  EXPECT_NEAR(m.xy_scale()[1],             531.0,           1e-1);
}

TEST(RPCXML, ReadRPC) {
  xercesc::XMLPlatformUtils::Initialize();

  RPCXML xml;

  EXPECT_FALSE(xml.is_good());

  xml.read_from_file("dg_example1.xml");

  EXPECT_TRUE(xml.is_good());

  EXPECT_VECTOR_NEAR(Vector2(17564,11856), xml.rpc_ptr()->xy_offset(), 1e-6);
  EXPECT_VECTOR_NEAR(Vector2(17927,12384), xml.rpc_ptr()->xy_scale(), 1e-6);
  EXPECT_VECTOR_NEAR(Vector3(-105.2903,39.7454,2281), xml.rpc_ptr()->lonlatheight_offset(), 1e-6);
  EXPECT_VECTOR_NEAR(Vector3(.1345,.1003,637), xml.rpc_ptr()->lonlatheight_scale(), 1e-6);
  EXPECT_NEAR(4.683662e-3, xml.rpc_ptr()->line_num_coeff()[0], 1e-6);
  EXPECT_NEAR(4.395393e-6, xml.rpc_ptr()->line_num_coeff()[19], 1e-6);
  EXPECT_NEAR(1, xml.rpc_ptr()->line_den_coeff()[0], 1e-6);
  EXPECT_NEAR(-3.71156e-8, xml.rpc_ptr()->line_den_coeff()[19], 1e-6);
  EXPECT_NEAR(-7.306375e-3, xml.rpc_ptr()->sample_num_coeff()[0], 1e-6);
  EXPECT_NEAR(-1.585929e-6, xml.rpc_ptr()->sample_num_coeff()[19], 1e-6);
  EXPECT_NEAR(1, xml.rpc_ptr()->sample_den_coeff()[0], 1e-6);
  EXPECT_NEAR(-1.211995e-7, xml.rpc_ptr()->sample_den_coeff()[19], 1e-6);

  xercesc::XMLPlatformUtils::Terminate();
}

TEST(RPCModel, InstantiateTest) {
  xercesc::XMLPlatformUtils::Initialize();

  // Create an RPC Model
  RPCXML xml;
  xml.read_from_file("dg_example1.xml");
  RPCModel model(*xml.rpc_ptr());

  // Verify some of the values
  EXPECT_NEAR(4.683662e-3, model.line_num_coeff()[0], 1e-6);
  EXPECT_NEAR(1, model.line_den_coeff()[0], 1e-6);
  EXPECT_NEAR(-7.306375e-3, model.sample_num_coeff()[0], 1e-6);
  EXPECT_NEAR(1, model.sample_den_coeff()[0], 1e-6);
  EXPECT_VECTOR_NEAR(Vector2(17564,11856), model.xy_offset(), 1e-3);
  EXPECT_VECTOR_NEAR(Vector2(17927,12384), model.xy_scale(), 1e-3);

  // Verify the Jacobian numerically
  Vector3 location(-105.29,39.745,2281);
  double tol = 1e-4;
  Matrix<double, 2, 3> Je = model.geodetic_to_pixel_Jacobian(location);
  Matrix<double, 2, 3> Jn = model.geodetic_to_pixel_numerical_Jacobian(location, tol);
  double relErr = max(abs(Je-Jn))/max(abs(Je));
  EXPECT_LT(relErr, 1e-5);

  // Verify that if we go from pixel to lonlat and back, then we
  // arrive at the starting point.
  Vector2 pix(0, 0);
  double h = 10.0;
  Vector2 lonlat  = model.image_to_ground(pix, h);
  Vector2 pix_out = model.geodetic_to_pixel(Vector3(lonlat[0], lonlat[1], h));
  EXPECT_LT(norm_2(pix - pix_out), 1.0e-9);

  // Verify that nothing segfaults or has a run time error.
  EXPECT_NO_THROW(model.calculate_terms(location));
  EXPECT_NO_THROW(model.terms_Jacobian3(location));
  EXPECT_NO_THROW(model.normalization_Jacobian(location));
  EXPECT_NO_THROW(model.geodetic_to_pixel_Jacobian(location));
  EXPECT_NO_THROW(model.geodetic_to_pixel(location));
  EXPECT_NO_THROW(model.pixel_to_vector(Vector2()));
  EXPECT_NO_THROW(model.camera_center(Vector2()));

  xercesc::XMLPlatformUtils::Terminate();
}

TEST(RPCModel, CheckStereo) {

  xercesc::XMLPlatformUtils::Initialize();

  RPCXML xml1, xml2;
  xml1.read_from_file("dg_example1.xml");
  xml2.read_from_file("dg_example4.xml");
  RPCModel model1(*xml1.rpc_ptr());
  RPCModel model2(*xml2.rpc_ptr());
  std::cout << std::endl;

  vw::StereoModel RPC_stereo(&model1, &model2);
  double error;
  RPC_stereo(Vector2(), Vector2(), error);

  // These pixel values don't have a proper intersection
  //EXPECT_NEAR( error, 54682.96251543280232, 1e-3 );
  // Ballpark tolerance.
  EXPECT_NEAR(error, 54705.95473285091, 100.0);
  xercesc::XMLPlatformUtils::Terminate();
}

/// Make sure that the AdjustedCameraModel class handles cropping with RPC models
TEST(RPCModel, CheckRpcCrop) {

  xercesc::XMLPlatformUtils::Initialize();

  // Load the camera model as DG and RPC
  boost::shared_ptr<vw::CameraModel> rpcModel = load_rpc_camera_model("dg_example1.xml");

  boost::shared_ptr<vw::CameraModel> dgModel  = load_dg_camera_model_from_xml("dg_example1.xml");

  // Verify that the RPC and DG models are similar
  Vector2 testPix(100, 200);
  Vector3 rpcVector = rpcModel->pixel_to_vector(testPix);
  Vector3 dgVector  = dgModel->pixel_to_vector(testPix);
  EXPECT_LT(norm_2(rpcVector - dgVector), 1.0e-4);

  // Now try the same thing with a cropped image
  Vector2 pixel_offset(40, 80);
  Vector3 position_correction;
  Quaternion<double> pose_correction = Quat(vw::identity_matrix<3>());

  boost::shared_ptr<vw::CameraModel> croppedRpc(
    new vw::AdjustedCameraModel(rpcModel, position_correction, pose_correction, pixel_offset));
  boost::shared_ptr<vw::CameraModel> croppedDg(
    new vw::AdjustedCameraModel(dgModel, position_correction, pose_correction, pixel_offset));

  rpcVector = croppedRpc->pixel_to_vector(testPix);
  dgVector  = croppedDg->pixel_to_vector(testPix);
  EXPECT_LT(norm_2(rpcVector - dgVector), 1.0e-4);

  xercesc::XMLPlatformUtils::Terminate();
}

} // namespace asp
