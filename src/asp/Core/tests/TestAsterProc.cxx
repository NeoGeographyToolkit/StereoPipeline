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

#include <test/Helpers.h>
#include <asp/Core/AsterProc.h>

// ObservationTime records of the first lattice row of the nadir and back
// bands of an ASTER L1A scene (2001-08-24). The nadir one is
// 2001-08-24 18:50:55.970231, which is 51951055.970231 seconds after
// 2000-01-01 12:00:00. The back camera sees that ground about a minute later.
TEST(AsterProc, ObsTimeToJ2000) {
  double nadir = asp::asterObsTimeToJ2000(15941, 1035, 26210, 231);
  EXPECT_NEAR(nadir, 51951055.970231, 1e-6);
  double back = asp::asterObsTimeToJ2000(15941, 1036, 14329, 806);
  EXPECT_NEAR(back - nadir, 53.655575, 1e-6);
}
