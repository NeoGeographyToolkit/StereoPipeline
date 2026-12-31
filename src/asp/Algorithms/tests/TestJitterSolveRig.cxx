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

#include <asp/Algorithms/JitterSolveRigUtils.h>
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
  EXPECT_EQ(asp::refCamForTime(rig, info, 2, 30.0), 1); // none, the nearest span
  EXPECT_EQ(asp::refCamForTime(rig, info, 2, -1.0), 0); // none, the nearest span
  // A reference camera is its own reference, even where another one is closer
  EXPECT_EQ(asp::refCamForTime(rig, info, 0, 9.9), 0);
  EXPECT_EQ(asp::refCamForTime(rig, info, 1, 9.1), 1);

  // A camera in another group is not used
  info[1].rig_group = "other";
  EXPECT_EQ(asp::refCamForTime(rig, info, 2, 15.0), 0);
}

// The back image times must be covered by the reference (nadir) images: fully
// covered, a tail past the last nadir image, and a gap between two nadir images.
TEST(JitterSolveRig, UncoveredTimeSpan) {
  rig::RigSet rig;
  rig.cam_set = {{"nadir", "back"}};
  rig.cam_names = {"nadir", "back"};

  std::vector<asp::RigCamInfo> info(3);
  // Nadir 1, times 0 to 10, and nadir 2, times 9 to 19
  info[0].sensor_id = 0;
  info[0].rig_group = "strip";
  info[0].beg_pose_time = 0.0;
  info[0].end_pose_time = 10.0;
  info[1].sensor_id = 0;
  info[1].rig_group = "strip";
  info[1].beg_pose_time = 9.0;
  info[1].end_pose_time = 19.0;
  // Back
  info[2].sensor_id = 1;
  info[2].rig_group = "strip";

  double beg = 0.0, end = 0.0;
  int num = 51;

  // Times 6 to 16, all covered
  EXPECT_FALSE(asp::uncoveredTimeSpan(rig, info, 2, 6.0, 16.0, num, beg, end));

  // Times 12 to 22, the part after 19 is not covered. Samples are 0.2 apart.
  EXPECT_TRUE(asp::uncoveredTimeSpan(rig, info, 2, 12.0, 22.0, num, beg, end));
  EXPECT_NEAR(beg, 19.2, 1e-10);
  EXPECT_NEAR(end, 22.0, 1e-10);

  // A gap between the nadir images, from 10 to 12
  info[1].beg_pose_time = 12.0;
  EXPECT_TRUE(asp::uncoveredTimeSpan(rig, info, 2, 6.0, 16.0, num, beg, end));
  EXPECT_NEAR(beg, 10.2, 1e-10);
  EXPECT_NEAR(end, 11.8, 1e-10);

  // A nadir image of another group does not count
  info[1].beg_pose_time = 9.0;
  info[1].rig_group = "other";
  EXPECT_TRUE(asp::uncoveredTimeSpan(rig, info, 2, 6.0, 16.0, num, beg, end));
  EXPECT_NEAR(beg, 10.2, 1e-10);
  EXPECT_NEAR(end, 16.0, 1e-10);
}

// A back image is usable only if its lines are covered by the reference (nadir)
// images, and its pose samples past the lines are within the bracket length.
TEST(JitterSolveRig, RigTimesUsable) {
  rig::RigSet rig;
  rig.cam_set = {{"nadir", "back"}};
  rig.cam_names = {"nadir", "back"};

  std::vector<asp::RigCamInfo> info(3);
  // Nadir 1, times 0 to 10, and nadir 2, times 9 to 19
  info[0].sensor_id = 0;
  info[0].rig_group = "strip";
  info[0].beg_pose_time = 0.0;
  info[0].end_pose_time = 10.0;
  info[1].sensor_id = 0;
  info[1].rig_group = "strip";
  info[1].beg_pose_time = 9.0;
  info[1].end_pose_time = 19.0;
  // Back
  info[2].sensor_id = 1;
  info[2].rig_group = "strip";

  double beg = 0.0, end = 0.0, extrap = 0.0;
  int num = 51;
  double bracket_len = 0.6;

  // Lines and samples covered
  EXPECT_TRUE(asp::rigTimesUsable(rig, info, 2, 6.0, 16.0, 5.5, 16.5, bracket_len,
                                  num, beg, end, extrap));
  EXPECT_NEAR(extrap, 0.0, 1e-10);

  // Lines covered, samples 0.4 past the last nadir image, within the bracket
  EXPECT_TRUE(asp::rigTimesUsable(rig, info, 2, 8.0, 18.5, 7.5, 19.4, bracket_len,
                                  num, beg, end, extrap));
  EXPECT_NEAR(extrap, 0.4, 1e-10);

  // Lines covered, samples 1 past the last nadir image, beyond the bracket
  EXPECT_FALSE(asp::rigTimesUsable(rig, info, 2, 8.0, 18.5, 7.5, 20.0, bracket_len,
                                   num, beg, end, extrap));
  EXPECT_NEAR(extrap, 1.0, 1e-10);

  // Lines past the last nadir image. No allowance for lines.
  EXPECT_FALSE(asp::rigTimesUsable(rig, info, 2, 9.0, 19.2, 8.5, 19.3, bracket_len,
                                   num, beg, end, extrap));
  EXPECT_GT(end, 19.0);

  // The distance to the nearest nadir span
  EXPECT_NEAR(asp::refCoverageGap(rig, info, 2, 12.0), 0.0, 1e-10);
  EXPECT_NEAR(asp::refCoverageGap(rig, info, 2, 21.0), 2.0, 1e-10);
  EXPECT_NEAR(asp::refCoverageGap(rig, info, 2, -0.5), 0.5, 1e-10);
}

// Only a non-reference camera tied to the rig has its poses found from the rig. A
// reference camera, and a non-reference camera not covered in time, are solved for
// on their own.
TEST(JitterSolveRig, RigDerived) {
  rig::RigSet rig;
  rig.cam_set = {{"nadir", "back"}};
  rig.cam_names = {"nadir", "back"};

  asp::RigCamInfo nadir, back;
  nadir.sensor_id = 0;
  back.sensor_id = 1;
  EXPECT_FALSE(asp::rigDerived(rig, nadir));
  EXPECT_TRUE(asp::rigDerived(rig, back));
  back.on_rig = false;
  EXPECT_FALSE(asp::rigDerived(rig, back));
}
