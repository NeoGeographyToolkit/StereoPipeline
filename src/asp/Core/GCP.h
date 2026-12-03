// __BEGIN_LICENSE__
//  Copyright (c) 2006-2013, United States Government as represented by the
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

/// \file GCP.h
///
/// GCP logic
///
#ifndef __ASP_CORE_GCP_H__
#define __ASP_CORE_GCP_H__

#include <vw/BundleAdjustment/ControlNetwork.h>

#include <string>
#include <vector>

namespace asp { 
  class MatchList;

  // A structure for storing a GCP
  struct Gcp {
    vw::ControlPoint cp;
    vw::Vector3 llh;
    vw::Vector3 sigma;
  };

  // Write GCP to a file. If ignore_pixel_sigma is true, or if a measure's
  // pixel sigma is non-positive, use a pixel sigma of 1. If sigma_frame is
  // non-empty ('xyz' or 'neu'), record it as a '# sigma_frame:' header line.
  void writeGcp(std::string const& gcpFile,
                vw::GeoReference const& geo,
                std::vector<Gcp> const& gcp_vec,
                std::vector<std::string> const& image_files,
                bool ignore_pixel_sigma,
                std::string const& sigma_frame = "");

  // Ensure the sigma frame set in the GCP files (empty if not set) agrees with
  // the --use-neu-gcp-error and --use-lon-lat-height-gcp-error options.
  void checkGcpSigmaFrame(std::string const& sigma_frame, bool use_llh_error,
                          bool use_neu_error);

  // Produce and write a GCP file. Can throw exceptions.
  void genWriteGcp(std::vector<std::string> const& image_files,
                   std::string const& gcp_file,
                   std::string const& dem_file,
                   asp::MatchList const& matchlist,
                   double xyz_sigma);

} // namespace asp

#endif  // __ASP_CORE_GCP_H__
