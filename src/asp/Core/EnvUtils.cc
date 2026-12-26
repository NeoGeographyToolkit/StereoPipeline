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

#include <asp/Core/EnvUtils.h>
#include <vw/Core/Exception.h>
#include <vw/Core/Log.h>
#include <vw/FileIO/EnvUtils.h>

#include <vw/vw_config.h> // must come before asp_config.h, defines VW_BOOST_VERSION
#include <asp/asp_config.h> // defines ASP_HAVE_PKG_ISIS

#include <boost/filesystem.hpp>
#include <boost/dll.hpp>

#include <cstdlib>
#include <iostream>
#include <unistd.h>

namespace fs = boost::filesystem;

namespace asp {

// A function to set the environmental variables ISISROOT, QT_PLUGIN_PATH,
// GDAL_DATA, and PROJ_LIB. In packaged build mode, set these with the help of
// the base directory of the distribution. These are needed especially for the
// conda build, when the ASP executables don't have a wrapper around them. For
// the tarball build, some of this logic is duplicated in the script in
// BinaryBuilder/dist-add/libexec/libexec-funcs.sh which is then called by the
// wrapper.
void set_asp_env_vars() {
    
  // Find the path to the base of the package and see if it works.
  std::string base_dir = boost::dll::program_location().parent_path().parent_path().string();

#if defined(ASP_HAVE_PKG_ISIS) && ASP_HAVE_PKG_ISIS == 1
  // Set ISISROOT and check for IsisPreferences
  if (!fs::exists(base_dir + "/IsisPreferences")) {
    base_dir = ASP_DEPS_DIR; // This is defined at compile time
    if (!fs::exists(base_dir + "/IsisPreferences")) {
      // If nothing works, try the ASP_DEPS_DIR env variable
      char * ptr = getenv("ASP_DEPS_DIR");
      if (ptr) 
        base_dir = ptr;
      if (ptr == NULL || !fs::exists(base_dir + "/IsisPreferences")) {
        vw::vw_throw(vw::ArgumentErr() << "Cannot find the directory having IsisPreferences. "
                     << "Try setting it as the environmental variable ASP_DEPS_DIR.");
      }
    }
  }
  vw::setEnvVar("ISISROOT", base_dir);
  if (!fs::exists(std::string(getenv("ISISROOT")) + "/IsisPreferences")) 
    vw::vw_throw(vw::ArgumentErr() << "Cannot find IsisPreferences in "
                 << getenv("ISISROOT"));
#endif // ASP_HAVE_PKG_ISIS
  
  // Set QT_PLUGIN_PATH. Qt6 plugins are in lib/qt6/plugins; keep the older
  // plugins/ dir as a fallback for Qt5, matching the tarball wrapper in
  // BinaryBuilder/dist-add/libexec/libexec-funcs.sh. Note that plugins/ also
  // holds ASP's stereo correlation plugins, which are found separately via the
  // plugin list, not through QT_PLUGIN_PATH.
  // Fall back to the compile-time deps dir only if the install root has neither
  // Qt plugin location. Do not swap away just because lib/qt6/plugins is missing,
  // as a tarball may ship only the older plugins/ dir. The swap must also stay
  // consistent for GDAL_DATA and PROJ_LIB below, which use base_dir too.
  if (!fs::exists(base_dir + "/lib/qt6/plugins") && !fs::exists(base_dir + "/plugins"))
    base_dir = ASP_DEPS_DIR; // This is defined at compile time
  std::string qt_path = base_dir + "/lib/qt6/plugins:" + base_dir + "/plugins";
  vw::setEnvVar("QT_PLUGIN_PATH", qt_path);
  // A missing Qt plugin dir only affects the GUI. Warn rather than abort, so
  // command-line tools that use no Qt, such as point2dem, still run.
  if (!fs::exists(base_dir + "/lib/qt6/plugins") && !fs::exists(base_dir + "/plugins"))
    vw::vw_out(vw::WarningMessage) << "Cannot find Qt plugins in "
                 << qt_path << ". The GUI may not work.\n";

  // Set GDAL_DATA, GDAL_DRIVER_PATH, PROJ_LIB, and PROJ_DATA, and check the
  // data dirs exist. The GDAL plugins may be in lib/gdalplugins or lib, as
  // BinaryBuilder moves them.
  // TODO(oalexan1): Figure out why this happens.
  vw::setGdalEnvVars(base_dir);
  if (!fs::exists(std::string(getenv("GDAL_DATA"))))
    vw::vw_throw(vw::ArgumentErr() << "Cannot find GDAL data in "
                 << getenv("GDAL_DATA"));
  vw::setProjEnvVars(base_dir);
  if (!fs::exists(std::string(getenv("PROJ_DATA"))))
    vw::vw_throw(vw::ArgumentErr() << "Cannot find PROJ data in "
                 << getenv("PROJ_DATA"));

  // Force the US English locale as long as ASP is running to avoid
  // ISIS choking on a decimal separator which shows up as a comma for
  // some reason.
  vw::setLocaleEnvVars();
}

} // end namespace asp
