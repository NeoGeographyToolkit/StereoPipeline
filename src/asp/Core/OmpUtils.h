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

/// \file OmpUtils.h
///

#ifndef __ASP_CORE_OMP_UTILS_H__
#define __ASP_CORE_OMP_UTILS_H__

#include <atomic>
#include <exception>

namespace asp {

// Run the body of an OpenMP loop iteration. An exception that leaves an OpenMP
// loop terminates the program, so record the first one, skip the remaining
// iterations, and rethrow it with rethrowIfError() after the loop.
class OmpExceptionCatcher {
public:
  OmpExceptionCatcher(): m_has_error(false) {}

  template <class Func>
  void run(Func const& func) {
    if (m_has_error)
      return;
    try {
      func();
    } catch (...) {
      #pragma omp critical(OmpExceptionCatcher)
      {
        if (!m_error)
          m_error = std::current_exception();
      }
      m_has_error = true;
    }
  }

  void rethrowIfError() {
    if (m_error)
      std::rethrow_exception(m_error);
  }

private:
  std::exception_ptr m_error;
  std::atomic<bool> m_has_error;
};

} // end namespace asp

#endif // __ASP_CORE_OMP_UTILS_H__
