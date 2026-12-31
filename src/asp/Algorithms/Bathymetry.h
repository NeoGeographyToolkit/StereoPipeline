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


/// \file Bathymetry.h
///

#ifndef __ASP_ALGORITHMS_BATHYMETRY_H__
#define __ASP_ALGORITHMS_BATHYMETRY_H__

#include <string>

namespace vw {
  struct BathyData;
}

namespace asp {

class StereoSettings;

// Check that all settings are consistent for doing or not doing bathymetry correction
void bathyChecks(std::string const& session_name,
                 asp::StereoSettings const& stereo_settings,
                 int num_images);

// If to apply bathy correction
bool doBathy(asp::StereoSettings const& stereo_settings);

// True when a single georeferenced ortho land/water mask is used instead of
// the separate per-image left and right masks.
bool useOrthoBathyMask(asp::StereoSettings const& stereo_settings);

// Helper function to read bathy planes from either a direct string or a list file.
// Returns space-separated string of plane files suitable for vw::readBathyPlanes().
std::string readBathyPlanesStrOrList(std::string const& bathy_plane_files,
                                     std::string const& bathy_plane_list);

// Read all bathy data
void readBathyData(int num_images,
                   std::string const& bathy_mask_list,
                   std::string const& bathy_plane_files,
                   std::string const& bathy_plane_list,
                   float refraction_index,
                   vw::BathyData & bathy_data);

// Validate loaded bathy data for internal consistency. Checks that either all
// bathy components are present or none are, and that sizes match num_images.
// Call after readBathyData().
void validateBathyData(vw::BathyData const& bathy_data, int num_images);

// Check if bathymetry correction should be applied. Returns true if bathy data
// is loaded and valid. Note: Full validation is done at load time by
// validateBathyData().
bool hasBathy(vw::BathyData const& bathy_data);

} // end namespace asp

#endif //__ASP_ALGORITHMS_BATHYMETRY_H__
