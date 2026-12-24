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

#include <vw/Math/Matrix.h>
#include <vw/Camera/CameraModel.h>
#include <vw/Core/Exception.h>

#include <asp/IsisIO/IsisInterfaceSAR.h>

// ISIS 
#include <Camera.h>
#include <CameraDetectorMap.h>
#include <CameraDistortionMap.h>
#include <CameraGroundMap.h>
#include <CameraFocalPlaneMap.h>
#include <Distance.h>
#include <iTime.h>
#include <Target.h>
#include <SurfacePoint.h>
#include <Displacement.h>

#include <algorithm>
#include <vector>

using namespace vw;

namespace asp {

// Constructor
IsisInterfaceSAR::IsisInterfaceSAR(std::string const& filename):
  IsisInterface(filename), m_alphacube(*m_cube) {

  // Gutting Isis::Camera
  m_groundmap  = m_camera->GroundMap();
  m_distortmap = m_camera->DistortionMap();
  m_focalmap   = m_camera->FocalPlaneMap();
  m_detectmap  = m_camera->DetectorMap();

  // Set the shape to be the ellipsoid.  This will ensure that ground
  // points will be on the ellipsoid, which is needed in
  // pixel_to_vector().
  m_camera->IgnoreElevationModel(true);
}

Vector2 IsisInterfaceSAR::point_to_pixel(Vector3 const& point) const {

  // Project into the camera. The body-fixed point is passed to ISIS as is.
  Isis::SurfacePoint sp(Isis::Displacement(point[0], Isis::Displacement::Meters),
                        Isis::Displacement(point[1], Isis::Displacement::Meters),
                        Isis::Displacement(point[2], Isis::Displacement::Meters));
  if (!m_groundmap->SetGround(sp))
    vw_throw(vw::PixelToRayErr() << "Failed in SetGround().");
      
  m_distortmap->SetUndistortedFocalPlane(m_groundmap->FocalPlaneX(), m_groundmap->FocalPlaneY());

  // ISIS pixels start with 1.
  return Vector2(m_camera->Sample() - 1.0, m_camera->Line() - 1.0);
}

Vector3 IsisInterfaceSAR::pixel_to_vector(Vector2 const& pix) const {

  // Find the camera center
  Vector3 cam_ctr = camera_center(pix);

  // Find the intersection with the ground. The ground is defined
  // in the constructor to be the ellipsoid. The camera center also
  // sets the image pixel, so the intersection with ground is computed
  // already. Fetch it in body-fixed coordinates, so no datum is needed.
  Vector3 ground_pt;
  m_camera->Coordinate(&ground_pt[0]);
  ground_pt *= 1000.0; // km to meters

  // The desired vector is the normalized direction from the camera
  // center to the ground
  Vector3 dir = ground_pt - cam_ctr;
  return dir / norm_2(dir);
}

Vector3 IsisInterfaceSAR::camera_center(Vector2 const& pix) const {

  Vector2 isis_pix = pix + Vector2(1,1);

  if (!m_camera->SetImage(isis_pix[0], isis_pix[1]))
    vw_throw(vw::PixelToRayErr() << "Failed in SetImage().");

  vw::Vector3 center;
  m_camera->instrumentPosition(&center[0]);
  center *= 1000.0; // km to meters
  
  return center;
}

Quat IsisInterfaceSAR::camera_pose(Vector2 const& pix) const {
  vw_throw(NoImplErr() << "camera_pose() not implemented for ISIS SAR cameras.");

  return vw::Quat();
}

} // namespace asp
