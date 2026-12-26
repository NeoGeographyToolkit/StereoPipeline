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

#include <asp/Core/AspLog.h>
#include <asp/asp_date_config.h>
#include <asp/asp_config.h>

#include <vw/FileIO/LogUtils.h>

#include <boost/date_time/posix_time/posix_time.hpp>

#include <sstream>
#include <string>
#include <vector>

std::string asp::current_posix_time_string() {
  return boost::posix_time::to_simple_string(boost::posix_time::second_clock::local_time());
}

void asp::log_to_file(int argc, char *argv[],
                      std::string stereo_default_filename,
                      std::string out_prefix) {

  std::ostringstream os;
  os << "ASP " << ASP_VERSION << "\n";
#if defined(ASP_COMMIT_ID)
  os << "Build ID: " << ASP_COMMIT_ID << "\n";
#endif
#if defined(ASP_BUILD_DATE)
  os << "Build date: " << ASP_BUILD_DATE << "\n";
#endif

  std::vector<std::string> extra_files;
  extra_files.push_back(stereo_default_filename);
  vw::logToFile(argc, argv, out_prefix, os.str(), extra_files);
}
