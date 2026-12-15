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

#include <asp/Camera/JitterSolveRigUtils.h>
#include <asp/Rig/RigConfig.h>

#include <test/Helpers.h>

#include <vector>

// Two consecutive reference (nadir) images, and a back-looking image whose times
// span the end of the first and the start of the second. Each time must map to
// the reference image covering it, preferring the closest middle time where both
// do, and a reference image must map to itself.
TEST(JitterSolveRig, RefCamForTime) {
  rig::RigSet rig;
  rig.cam_set = {{"nadir", "back"}};
  rig.cam_names = {"nadir", "back"};

  std::vector<asp::RigCamInfo> info(3);
  // Nadir 1, times 0 to 10
  info[0].cam_index = 0;
  info[0].sensor_id = 0;
  info[0].rig_group = "strip";
  info[0].beg_pose_time = 0.0;
  info[0].end_pose_time = 10.0;
  info[0].mid_group_time = 5.0;
  info[0].ref_cam_index = 0;
  // Nadir 2, times 9 to 19 (overlaps nadir 1 at 9 to 10)
  info[1].cam_index = 1;
  info[1].sensor_id = 0;
  info[1].rig_group = "strip";
  info[1].beg_pose_time = 9.0;
  info[1].end_pose_time = 19.0;
  info[1].mid_group_time = 14.0;
  info[1].ref_cam_index = 1;
  // Back, times 6 to 16, default reference nadir 1
  info[2].cam_index = 2;
  info[2].sensor_id = 1;
  info[2].rig_group = "strip";
  info[2].beg_pose_time = 6.0;
  info[2].end_pose_time = 16.0;
  info[2].mid_group_time = 11.0;
  info[2].ref_cam_index = 0;

  EXPECT_EQ(asp::refCamForTime(rig, info, 2, 7.0), 0);  // only nadir 1 covers it
  EXPECT_EQ(asp::refCamForTime(rig, info, 2, 9.4), 0);  // both, nadir 1 is closer
  EXPECT_EQ(asp::refCamForTime(rig, info, 2, 9.6), 1);  // both, nadir 2 is closer
  EXPECT_EQ(asp::refCamForTime(rig, info, 2, 15.0), 1); // only nadir 2 covers it
  EXPECT_EQ(asp::refCamForTime(rig, info, 2, 30.0), 0); // none, the default
  // A reference camera is its own reference, even where another one is closer
  EXPECT_EQ(asp::refCamForTime(rig, info, 0, 9.9), 0);
  EXPECT_EQ(asp::refCamForTime(rig, info, 1, 9.1), 1);

  // A camera in another group is not used
  info[1].rig_group = "other";
  EXPECT_EQ(asp::refCamForTime(rig, info, 2, 15.0), 0);
}
