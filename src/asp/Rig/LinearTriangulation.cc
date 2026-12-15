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

#include <asp/Rig/LinearTriangulation.h>

#include <Eigen/Dense>

#include <limits>

namespace rig {

// Form the 3x4 projection matrix P = K * [R | t]
void projectionMatrix(Eigen::Matrix3d const& K, Eigen::Matrix3d const& R,
                      Eigen::Vector3d const& t, Eigen::Matrix<double, 3, 4> * P) {
  Eigen::Matrix<double, 3, 4> Rt;
  Rt << R, t;
  *P = K * Rt;
}

// Add a camera projection matrix and the pixel observed in that camera
void LinearTriangulation::add(Eigen::Matrix<double, 3, 4> const& P,
                              Eigen::Vector2d const& pix) {
  m_views.emplace_back(P, pix);
}

// Iterated weighted linear least squares. Each pass weighs the equations
// of a camera by the inverse depth of the point in that camera.
Eigen::Vector3d LinearTriangulation::compute(int iter) const {

  int nviews = int(m_views.size());
  Eigen::Matrix3d AtA;
  Eigen::Vector3d Atb, X;
  Eigen::VectorXd weights = Eigen::VectorXd::Constant(nviews, 1.0);
  for (int it = 0; it < iter; it++) {
    AtA.fill(0.0);
    Atb.fill(0.0);
    for (int i = 0; i < nviews; i++) {
      Eigen::Matrix<double, 3, 4> const& P = m_views[i].first;
      Eigen::Vector2d const& p = m_views[i].second;
      double w = weights[i];

      Eigen::Vector3d v1, v2;
      for (int j = 0; j < 3; j++) {
        v1[j] = w * (P(0, j) - p(0) * P(2, j));
        v2[j] = w * (P(1, j) - p(1) * P(2, j));
        Atb[j] += w * (v1[j] * (p(0) * P(2, 3) - P(0, 3))
                       + v2[j] * (p(1) * P(2, 3) - P(1, 3)));
      }

      for (int k = 0; k < 3; k++) {
        for (int j = 0; j <= k; j++) {
          double v = v1[j] * v1[k] + v2[j] * v2[k];
          AtA(j, k) += v;
          if (j < k) AtA(k, j) += v;
        }
      }
    }

    X = AtA.inverse() * Atb;

    // Update the minimum depth and the weights
    m_zmin = std::numeric_limits<double>::max();
    for (int i = 0; i < nviews; i++) {
      Eigen::Vector3d xProj = m_views[i].first * X.homogeneous();
      double z = xProj(2);
      if (z < m_zmin)
        m_zmin = z;
      weights[i] = 1.0 / z;
    }
  }

  return X;
}

} // end namespace rig
