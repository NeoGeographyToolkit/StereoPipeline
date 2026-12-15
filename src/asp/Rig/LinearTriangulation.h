// Copyright (c) 2010 libmv authors.
//
// Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to
// deal in the Software without restriction, including without limitation the
// rights to use, copy, modify, merge, publish, distribute, sublicense, and/or
// sell copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included in
// all copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
// AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING
// FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS
// IN THE SOFTWARE.

// Copyright (c) 2012, 2013 Pierre MOULON.

// This Source Code Form is subject to the terms of the Mozilla Public
// License, v. 2.0. If a copy of the MPL was not distributed with this
// file, You can obtain one at http://mozilla.org/MPL/2.0/.

// Adapted from OpenMVG.

#ifndef ASP_RIG_LINEAR_TRIANGULATION_H
#define ASP_RIG_LINEAR_TRIANGULATION_H

#include <Eigen/Core>

#include <utility>
#include <vector>

namespace rig {

// Form the 3x4 projection matrix P = K * [R | t]
void projectionMatrix(Eigen::Matrix3d const& K, Eigen::Matrix3d const& R,
                      Eigen::Vector3d const& t, Eigen::Matrix<double, 3, 4> * P);

// Triangulate a point seen in several images with the iterated linear method
class LinearTriangulation {
public:
  // Add a camera projection matrix and the pixel observed in that camera
  void add(Eigen::Matrix<double, 3, 4> const& P, Eigen::Vector2d const& pix);

  // Compute the 3D point
  Eigen::Vector3d compute(int iter = 3) const;

  // Minimum depth of the point among the cameras. Set by compute().
  double minDepth() const { return m_zmin; }

private:
  mutable double m_zmin = 0.0;
  std::vector<std::pair<Eigen::Matrix<double, 3, 4>, Eigen::Vector2d>> m_views;
};

} // end namespace rig

#endif // ASP_RIG_LINEAR_TRIANGULATION_H
