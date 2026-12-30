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

// Orbit constraint for jitter_solve. See JitterSolveOrbit.h.

#include <asp/Algorithms/JitterSolveOrbit.h>
#include <asp/Camera/BaseCostFuns.h>
#include <asp/Camera/CsmModel.h>
#include <asp/Camera/CsmUtils.h>
#include <asp/Algorithms/JitterSolveCostFuns.h>
#include <asp/Core/BundleAdjustUtils.h>
#include <asp/Core/FileUtils.h>

#include <vw/Core/Exception.h>
#include <vw/Core/Log.h>
#include <vw/Math/Statistics.h>

#include <usgscsm/UsgsAstroLsSensorModel.h>
#include <usgscsm/Utilities.h>
#include <ceres/ceres.h>
#include <Eigen/Dense>
#include <boost/algorithm/string.hpp>

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <map>
#include <sstream>

namespace asp {

const int NUM_XYZ = 3;

// The linescan model of a camera, or throw
UsgsAstroLsSensorModel * orbitLsModel(asp::CsmModel * csm_model) {
  UsgsAstroLsSensorModel * ls_model
    = dynamic_cast<UsgsAstroLsSensorModel*>((csm_model->m_gm_model).get());
  if (ls_model == NULL)
    vw::vw_throw(vw::ArgumentErr() << "The orbit constraint (--orbital-group-list) "
             << "applies only to CSM linescan cameras.\n");
  return ls_model;
}

vw::Vector3 orbitFrameCoords(OrbitGroup const& group, vw::Vector3 const& ecef) {
  vw::Vector3 p = ecef - group.origin;
  return vw::Vector3(vw::dot_prod(p, group.along),
                     vw::dot_prod(p, group.across),
                     vw::dot_prod(p, group.up));
}

// Evaluate a polynomial with the given coefficients at t
double orbitPoly(double const* c, int degree, double t) {
  double val = 0.0, tk = 1.0;
  for (int k = 0; k <= degree; k++) {
    val += c[k] * tk;
    tk *= t;
  }
  return val;
}

// Derivative of the polynomial with respect to t
double orbitPolyDeriv(double const* c, int degree, double t) {
  double val = 0.0, tk = 1.0;
  for (int k = 1; k <= degree; k++) {
    val += k * c[k] * tk;
    tk *= t;
  }
  return val;
}

vw::Vector2 orbitCurve(OrbitGroup const& group, double along) {
  double t = along / group.half_len;
  int n = group.degree + 1;
  return vw::Vector2(orbitPoly(&group.coeffs[0], group.degree, t),
                     orbitPoly(&group.coeffs[n], group.degree, t));
}

// Least squares fit of a polynomial of given degree to (t, y) values
void fitOrbitPoly(std::vector<double> const& t, std::vector<double> const& y,
                  int degree, double * coeffs) {
  int n = degree + 1;
  Eigen::MatrixXd A(t.size(), n);
  Eigen::VectorXd b(t.size());
  for (size_t i = 0; i < t.size(); i++) {
    double tk = 1.0;
    for (int k = 0; k < n; k++) {
      A(i, k) = tk;
      tk *= t[i];
    }
    b(i) = y[i];
  }
  Eigen::VectorXd x = A.colPivHouseholderQr().solve(b);
  for (int k = 0; k < n; k++)
    coeffs[k] = x(k);
}

void buildOrbitGroups(std::string const& orbital_group_list,
                      int degree,
                      std::vector<std::string> const& image_files,
                      std::vector<asp::CsmModel*> const& csm_models,
                      std::vector<OrbitGroup> const* frame_groups,
                      std::vector<bool> const& skip_cam,
                      // Outputs
                      std::vector<OrbitGroup> & groups) {

  groups.clear();
  if (orbital_group_list.empty())
    return;

  if (degree < 1 || degree > 3)
    vw::vw_throw(vw::ArgumentErr() << "The orbit polynomial degree must be "
                 << "1, 2, or 3.\n");

  std::map<std::string, int> image2cam;
  for (size_t i = 0; i < image_files.size(); i++)
    image2cam[image_files[i]] = i;

  std::vector<std::string> group_files;
  boost::split(group_files, orbital_group_list, boost::is_any_of(","));
  std::vector<int> cam2group(image_files.size(), -1);

  for (size_t g = 0; g < group_files.size(); g++) {
    std::string group_file = group_files[g];
    boost::trim(group_file);
    if (group_file.empty())
      continue;

    std::vector<std::string> images;
    asp::read_list(group_file, images);
    OrbitGroup group;
    group.degree = degree;
    for (size_t j = 0; j < images.size(); j++) {
      auto it = image2cam.find(images[j]);
      if (it == image2cam.end())
        vw::vw_throw(vw::ArgumentErr() << "Orbital group file '" << group_file
                     << "' has image '" << images[j]
                     << "' that is not among the input images.\n");
      int icam = it->second;
      if (!skip_cam.empty() && skip_cam[icam])
        continue;
      if (cam2group[icam] >= 0)
        vw::vw_throw(vw::ArgumentErr() << "Image '" << images[j]
                     << "' is listed in more than one orbital group.\n");
      cam2group[icam] = groups.size();
      orbitLsModel(csm_models[icam]); // check it is linescan
      group.cams.push_back(icam);
    }
    if (group.cams.empty())
      vw::vw_throw(vw::ArgumentErr() << "Orbital group file '" << group_file
                   << "' has no valid images.\n");
    groups.push_back(group);
  }

  for (size_t g = 0; g < groups.size(); g++) {
    OrbitGroup & group = groups[g];

    // All position samples of the group
    std::vector<vw::Vector3> samples;
    for (int icam: group.cams) {
      UsgsAstroLsSensorModel * ls = orbitLsModel(csm_models[icam]);
      int num = ls->m_positions.size() / NUM_XYZ;
      for (int s = 0; s < num; s++)
        samples.push_back(vw::Vector3(ls->m_positions[NUM_XYZ * s + 0],
                                      ls->m_positions[NUM_XYZ * s + 1],
                                      ls->m_positions[NUM_XYZ * s + 2]));
    }
    if (samples.size() < 2)
      vw::vw_throw(vw::ArgumentErr() << "An orbital group needs at least two "
                   << "position samples.\n");

    bool reuse_frame = (frame_groups != NULL && frame_groups->size() == groups.size());
    if (reuse_frame) {
      // Use the frame of the given groups, so the curves are comparable
      OrbitGroup const& fg = (*frame_groups)[g];
      group.origin = fg.origin;
      group.along = fg.along;
      group.up = fg.up;
      group.across = fg.across;
    } else {
      // The frame origin is the mean of the samples. The along-track direction is
      // the main direction of the samples, up is the radial direction at the origin
      // made perpendicular to it, and across-track is perpendicular to both.
      group.origin = vw::Vector3();
      for (auto const& s: samples)
        group.origin += s;
      group.origin /= double(samples.size());
      Eigen::Matrix3d cov = Eigen::Matrix3d::Zero();
      for (auto const& s: samples) {
        Eigen::Vector3d d(s[0] - group.origin[0], s[1] - group.origin[1],
                          s[2] - group.origin[2]);
        cov += d * d.transpose();
      }
      Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> es(cov);
      Eigen::Vector3d main_dir = es.eigenvectors().col(2); // largest eigenvalue
      group.along = vw::Vector3(main_dir(0), main_dir(1), main_dir(2));
      vw::Vector3 radial = vw::normalize(group.origin);
      group.up = vw::normalize(radial
                                     - vw::dot_prod(radial, group.along) * group.along);
      group.across = vw::cross_prod(group.up, group.along);
    }

    // Initial curve, fit to the samples
    std::vector<double> t(samples.size()), a(samples.size()), h(samples.size());
    group.half_len = 0.0;
    std::vector<vw::Vector3> frame(samples.size());
    for (size_t i = 0; i < samples.size(); i++) {
      frame[i] = orbitFrameCoords(group, samples[i]);
      group.half_len = std::max(group.half_len, std::abs(frame[i][0]));
    }
    if (reuse_frame)
      group.half_len = (*frame_groups)[g].half_len;
    if (group.half_len <= 0.0)
      vw::vw_throw(vw::ArgumentErr() << "The position samples of an orbital group "
                   << "do not extend along track.\n");
    for (size_t i = 0; i < samples.size(); i++) {
      t[i] = frame[i][0] / group.half_len;
      a[i] = frame[i][1];
      h[i] = frame[i][2];
    }
    int n = degree + 1;
    group.coeffs.assign(2 * n, 0.0);
    fitOrbitPoly(t, a, degree, &group.coeffs[0]);
    fitOrbitPoly(t, h, degree, &group.coeffs[n]);

    vw::vw_out() << "Orbital group " << g << ": " << group.cams.size()
                 << " cameras, " << samples.size() << " position samples, "
                 << "along-track extent " << 2.0 * group.half_len / 1000.0
                 << " km, polynomial degree " << degree << ".\n";
  }
}

// Pull a position sample to the orbit curve of its group. Two residuals, the
// across-track and vertical deviations normalized by their uncertainties. The map
// from ECEF to the orbit frame is linear. The Jacobian is analytic, as numerical
// differences on large ECEF values are inaccurate.
class OrbitDevError: public ceres::CostFunction {
public:
  OrbitDevError(OrbitGroup const& group, vw::Vector3 const& init_ecef,
                vw::Vector2 const& uncertainty, double power):
    m_degree(group.degree), m_half_len(group.half_len),
    m_init_ecef(init_ecef), m_uncertainty(uncertainty), m_power(power) {

    set_num_residuals(2);
    mutable_parameter_block_sizes()->push_back(NUM_XYZ);
    mutable_parameter_block_sizes()->push_back(2 * (m_degree + 1));

    // The frame coordinates at the sample, and the rows of the linear map
    m_init_frame = orbitFrameCoords(group, init_ecef);
    for (int col = 0; col < NUM_XYZ; col++) {
      m_jac(0, col) = group.along[col];
      m_jac(1, col) = group.across[col];
      m_jac(2, col) = group.up[col];
    }
  }

  bool Evaluate(double const* const* parameters, double* residuals,
                double** jacobians) const override {

    double const* pos = parameters[0];
    double const* coeffs = parameters[1];
    int n = m_degree + 1;

    // Frame coordinates
    vw::Vector3 dx(pos[0] - m_init_ecef[0], pos[1] - m_init_ecef[1],
                   pos[2] - m_init_ecef[2]);
    vw::Vector3 q = m_init_frame + m_jac * dx;
    double t = q[0] / m_half_len;

    // Normalized deviations from the curve
    double xa = (q[1] - orbitPoly(&coeffs[0], m_degree, t)) / m_uncertainty[0];
    double xh = (q[2] - orbitPoly(&coeffs[n], m_degree, t)) / m_uncertainty[1];
    residuals[0] = posUncResidual(xa, m_power);
    residuals[1] = posUncResidual(xh, m_power);

    if (jacobians == NULL)
      return true;

    double fa = posUncDerivative(xa, m_power) / m_uncertainty[0];
    double fh = posUncDerivative(xh, m_power) / m_uncertainty[1];
    double da = orbitPolyDeriv(&coeffs[0], m_degree, t) / m_half_len;
    double dh = orbitPolyDeriv(&coeffs[n], m_degree, t) / m_half_len;

    if (jacobians[0] != NULL) {
      for (int col = 0; col < NUM_XYZ; col++) {
        jacobians[0][0 * NUM_XYZ + col] = fa * (m_jac(1, col) - da * m_jac(0, col));
        jacobians[0][1 * NUM_XYZ + col] = fh * (m_jac(2, col) - dh * m_jac(0, col));
      }
    }

    if (jacobians[1] != NULL) {
      int len = 2 * n;
      for (int k = 0; k < len; k++) {
        jacobians[1][0 * len + k] = 0.0;
        jacobians[1][1 * len + k] = 0.0;
      }
      double tk = 1.0;
      for (int k = 0; k < n; k++) {
        jacobians[1][0 * len + k]     = -fa * tk;
        jacobians[1][1 * len + n + k] = -fh * tk;
        tk *= t;
      }
    }

    return true;
  }

private:
  int m_degree;
  double m_half_len;
  vw::Vector3 m_init_ecef, m_init_frame;
  vw::Matrix3x3 m_jac;
  vw::Vector2 m_uncertainty;
  double m_power;
};

ceres::CostFunction * createOrbitDevError(OrbitGroup const& group,
                                          vw::Vector3 const& init_ecef,
                                          vw::Vector2 const& uncertainty,
                                          double power) {
  return new OrbitDevError(group, init_ecef, uncertainty, power);
}

void addOrbitConstraint(std::vector<asp::CsmModel*> const& csm_models,
                        vw::Vector2 const& uncertainty, double power,
                        // Outputs
                        std::vector<OrbitGroup> & groups,
                        std::vector<double> & weight_per_residual,
                        ceres::Problem & problem) {

  if (uncertainty[0] <= 0 || uncertainty[1] <= 0)
    vw::vw_throw(vw::ArgumentErr() << "The orbit uncertainty must be positive.\n");

  for (size_t g = 0; g < groups.size(); g++) {
    OrbitGroup & group = groups[g];
    for (int icam: group.cams) {
      UsgsAstroLsSensorModel * ls = orbitLsModel(csm_models[icam]);
      int num = ls->m_positions.size() / NUM_XYZ;
      for (int s = 0; s < num; s++) {
        double * pos = &ls->m_positions[NUM_XYZ * s];
        vw::Vector3 init_ecef(pos[0], pos[1], pos[2]);
        ceres::CostFunction * cost
          = createOrbitDevError(group, init_ecef, uncertainty, power);
        ceres::LossFunction * loss = new ceres::TrivialLoss();
        problem.AddResidualBlock(cost, loss, pos, &group.coeffs[0]);
        for (int c = 0; c < 2; c++)
          weight_per_residual.push_back(1.0);
      }
    }
  }
}

// Keep the along-track coordinate of a position sample at its initial value a0, up
// to a camera offset and a group stretch rate: the modeled value is
// a0 * (1 + 1e-6 * rate) + offset. The rate is in parts per million, so it is of
// order 1 while a0 can be hundreds of km. The Jacobian is analytic.
class OrbitAlongError: public ceres::CostFunction {
public:
  OrbitAlongError(OrbitGroup const& group, vw::Vector3 const& init_ecef,
                  double uncertainty, double power):
    m_along(group.along), m_init_ecef(init_ecef), m_uncertainty(uncertainty),
    m_power(power) {
    set_num_residuals(1);
    mutable_parameter_block_sizes()->push_back(NUM_XYZ); // position
    mutable_parameter_block_sizes()->push_back(1);       // camera offset
    mutable_parameter_block_sizes()->push_back(1);       // group rate
    m_init_along = orbitFrameCoords(group, init_ecef)[0];
  }

  bool Evaluate(double const* const* parameters, double* residuals,
                double** jacobians) const override {

    double const* pos = parameters[0];
    double offset = parameters[1][0];
    double rate = parameters[2][0];

    double a = m_init_along;
    for (int col = 0; col < NUM_XYZ; col++)
      a += m_along[col] * (pos[col] - m_init_ecef[col]);
    double model = m_init_along * (1.0 + 1e-6 * rate) + offset;
    double x = (a - model) / m_uncertainty;
    residuals[0] = posUncResidual(x, m_power);

    if (jacobians == NULL)
      return true;

    double f = posUncDerivative(x, m_power) / m_uncertainty;
    if (jacobians[0] != NULL) {
      for (int col = 0; col < NUM_XYZ; col++)
        jacobians[0][col] = f * m_along[col];
    }
    if (jacobians[1] != NULL)
      jacobians[1][0] = -f;
    if (jacobians[2] != NULL)
      jacobians[2][0] = -f * 1e-6 * m_init_along;

    return true;
  }

private:
  vw::Vector3 m_along, m_init_ecef;
  double m_init_along, m_uncertainty, m_power;
};

// A prior keeping a camera's along-track offset near zero, so that a camera
// cannot slide along the orbit as a unit at no cost.
class OrbitOffsetPrior: public ceres::SizedCostFunction<1, 1> {
public:
  explicit OrbitOffsetPrior(double uncertainty): m_uncertainty(uncertainty) {}

  bool Evaluate(double const* const* parameters, double* residuals,
                double** jacobians) const override {
    residuals[0] = parameters[0][0] / m_uncertainty;
    if (jacobians != NULL && jacobians[0] != NULL)
      jacobians[0][0] = 1.0 / m_uncertainty;
    return true;
  }

private:
  double m_uncertainty;
};

ceres::CostFunction * createOrbitAlongError(OrbitGroup const& group,
                                            vw::Vector3 const& init_ecef,
                                            double uncertainty, double power) {
  return new OrbitAlongError(group, init_ecef, uncertainty, power);
}

void addOrbitAlongConstraint(std::vector<asp::CsmModel*> const& csm_models,
                             vw::Vector2 const& along_uncertainty, double power,
                             // Outputs
                             std::vector<OrbitGroup> & groups,
                             std::vector<double> & weight_per_residual,
                             ceres::Problem & problem) {

  if (along_uncertainty[0] <= 0 || along_uncertainty[1] <= 0)
    vw::vw_throw(vw::ArgumentErr()
                 << "The along-track orbit uncertainties must be positive.\n");

  for (size_t g = 0; g < groups.size(); g++) {
    OrbitGroup & group = groups[g];
    // Size these before adding any residual, as Ceres keeps pointers into them
    group.along_offsets.assign(group.cams.size(), 0.0);
    group.along_rate = 0.0;
    group.init_along.assign(group.cams.size(), std::vector<double>());
    for (size_t ci = 0; ci < group.cams.size(); ci++) {
      UsgsAstroLsSensorModel * ls = orbitLsModel(csm_models[group.cams[ci]]);
      int num = ls->m_positions.size() / NUM_XYZ;
      for (int s = 0; s < num; s++) {
        double * pos = &ls->m_positions[NUM_XYZ * s];
        vw::Vector3 init_ecef(pos[0], pos[1], pos[2]);
        group.init_along[ci].push_back(orbitFrameCoords(group, init_ecef)[0]);
        ceres::CostFunction * cost
          = createOrbitAlongError(group, init_ecef, along_uncertainty[0], power);
        ceres::LossFunction * loss = new ceres::TrivialLoss();
        problem.AddResidualBlock(cost, loss, pos, &group.along_offsets[ci],
                                 &group.along_rate);
        weight_per_residual.push_back(1.0);
      }
      ceres::CostFunction * prior = new OrbitOffsetPrior(along_uncertainty[1]);
      ceres::LossFunction * loss = new ceres::TrivialLoss();
      problem.AddResidualBlock(prior, loss, &group.along_offsets[ci]);
      weight_per_residual.push_back(1.0);
    }
  }
}

// Keep the orbit curve of a group near its initial shape. At the along-track
// positions t = -1, 0, 1 (the ends and the middle of the group), the change in the
// across-track offset and the height of the curve, divided by the uncertainties.
// The curve is linear in its coefficients, so this is linear too.
class OrbitCurvePrior: public ceres::CostFunction {
public:
  OrbitCurvePrior(std::vector<double> const& init_coeffs, int degree,
                  vw::Vector2 const& uncertainty):
    m_init_coeffs(init_coeffs), m_degree(degree), m_uncertainty(uncertainty) {
    set_num_residuals(2 * NUM_CURVE_PTS);
    mutable_parameter_block_sizes()->push_back(2 * (degree + 1));
  }

  bool Evaluate(double const* const* parameters, double* residuals,
                double** jacobians) const override {
    double const* coeffs = parameters[0];
    int n = m_degree + 1;
    for (int p = 0; p < NUM_CURVE_PTS; p++) {
      double t = p - 1.0; // -1, 0, 1
      double da = orbitPoly(&coeffs[0], m_degree, t)
                - orbitPoly(&m_init_coeffs[0], m_degree, t);
      double dh = orbitPoly(&coeffs[n], m_degree, t)
                - orbitPoly(&m_init_coeffs[n], m_degree, t);
      residuals[2 * p + 0] = da / m_uncertainty[0];
      residuals[2 * p + 1] = dh / m_uncertainty[1];
    }
    if (jacobians == NULL || jacobians[0] == NULL)
      return true;
    int len = 2 * n;
    for (int r = 0; r < 2 * NUM_CURVE_PTS; r++) {
      for (int k = 0; k < len; k++)
        jacobians[0][r * len + k] = 0.0;
    }
    for (int p = 0; p < NUM_CURVE_PTS; p++) {
      double t = p - 1.0;
      double tk = 1.0;
      for (int k = 0; k < n; k++) {
        jacobians[0][(2 * p + 0) * len + k]     = tk / m_uncertainty[0];
        jacobians[0][(2 * p + 1) * len + n + k] = tk / m_uncertainty[1];
        tk *= t;
      }
    }
    return true;
  }

private:
  static const int NUM_CURVE_PTS = 3;
  std::vector<double> m_init_coeffs;
  int m_degree;
  vw::Vector2 m_uncertainty;
};

ceres::CostFunction * createOrbitCurvePrior(std::vector<double> const& init_coeffs,
                                            int degree,
                                            vw::Vector2 const& uncertainty) {
  return new OrbitCurvePrior(init_coeffs, degree, uncertainty);
}

void addOrbitCurvePrior(std::vector<OrbitGroup> const& init_groups,
                        vw::Vector2 const& uncertainty,
                        // Outputs
                        std::vector<OrbitGroup> & groups,
                        std::vector<double> & weight_per_residual,
                        ceres::Problem & problem) {

  if (uncertainty[0] <= 0 || uncertainty[1] <= 0)
    vw::vw_throw(vw::ArgumentErr()
                 << "The orbit curve uncertainties must be positive.\n");
  if (init_groups.size() != groups.size())
    vw::vw_throw(vw::ArgumentErr() << "Book-keeping failure in the orbit curve "
                 << "prior.\n");

  for (size_t g = 0; g < groups.size(); g++) {
    ceres::CostFunction * cost
      = createOrbitCurvePrior(init_groups[g].coeffs, groups[g].degree, uncertainty);
    ceres::LossFunction * loss = new ceres::TrivialLoss();
    problem.AddResidualBlock(cost, loss, &groups[g].coeffs[0]);
    for (int r = 0; r < cost->num_residuals(); r++)
      weight_per_residual.push_back(1.0);
  }
}

// Defined further down
void orbitRmsMax(std::vector<double> const& vals, double & rms, double & max_abs);

// Interpolate a linescan pose at a given time from the given quaternion and position
// arrays, with the same Lagrange orders as the usgscsm model.
void orbitInterpPose(UsgsAstroLsSensorModel const* ls,
                     std::vector<double> const& quats,
                     std::vector<double> const& positions,
                     double t,
                     // Outputs
                     double q[4], double p[3]) {
  int nOrder = 8;
  if (ls->m_platformFlag == 0)
    nOrder = 4;
  int numQuat = quats.size() / NUM_QUAT_PARAMS;
  int nOrderQuat = nOrder;
  if (numQuat < 6 && nOrder == 8)
    nOrderQuat = 4;
  lagrangeInterp(numQuat, &quats[0], ls->m_t0Quat, ls->m_dtQuat, t,
                 NUM_QUAT_PARAMS, nOrderQuat, q);
  asp::interpPositions(positions, ls->m_t0Ephem, ls->m_dtEphem, ls->m_platformFlag,
                       t, p);
}

// The rotation from camera a to camera b, in the frame of camera a, as an
// axis-angle vector. Quaternions are in the CSM order x, y, z, w.
Eigen::Vector3d orbitRelRotation(double const qa[4], double const qb[4]) {
  Eigen::Quaterniond a(qa[3], qa[0], qa[1], qa[2]);
  Eigen::Quaterniond b(qb[3], qb[0], qb[1], qb[2]);
  Eigen::AngleAxisd aa(a.normalized().conjugate() * b.normalized());
  return aa.angle() * aa.axis();
}

// The time range over which both the positions and quaternions of a linescan
// camera are defined
void orbitPoseTimeRange(UsgsAstroLsSensorModel const* ls, double & beg, double & end) {
  int numPos  = ls->m_positions.size() / NUM_XYZ;
  int numQuat = ls->m_quaternions.size() / NUM_QUAT_PARAMS;
  beg = std::max(ls->m_t0Ephem, ls->m_t0Quat);
  end = std::min(ls->m_t0Ephem + (numPos - 1) * ls->m_dtEphem,
                 ls->m_t0Quat + (numQuat - 1) * ls->m_dtQuat);
}

// The time at the image center
double orbitCenterTime(UsgsAstroLsSensorModel const* ls) {
  csm::ImageCoord pix(ls->m_nLines / 2.0, ls->m_nSamples / 2.0);
  return ls->getImageTime(pix);
}

// Pairs of cameras of a group to keep in agreement. With the cameras sorted by
// image center time, each is paired with the next one whose pose time range
// overlaps its own and that points within a degree of it. A group may have
// several sensors on one orbit, such as nadir and backward looking ones, and each
// gets its own chain.
std::vector<std::pair<int, int>>
orbitContinuityPairs(OrbitGroup const& group,
                     std::vector<asp::CsmModel*> const& csm_models) {

  double max_angle = 1.0 * M_PI / 180.0;

  std::vector<std::pair<double, int>> tc;
  for (int icam: group.cams)
    tc.push_back(std::make_pair(orbitCenterTime(orbitLsModel(csm_models[icam])), icam));
  std::sort(tc.begin(), tc.end());

  std::vector<std::pair<int, int>> pairs;
  for (size_t i = 0; i < tc.size(); i++) {
    UsgsAstroLsSensorModel * a = orbitLsModel(csm_models[tc[i].second]);
    double begA = 0.0, endA = 0.0;
    orbitPoseTimeRange(a, begA, endA);
    for (size_t j = i + 1; j < tc.size(); j++) {
      UsgsAstroLsSensorModel * b = orbitLsModel(csm_models[tc[j].second]);
      double begB = 0.0, endB = 0.0;
      orbitPoseTimeRange(b, begB, endB);
      double beg = std::max(begA, begB), end = std::min(endA, endB);
      if (beg >= end)
        continue;
      double q1[4], p1[3], q2[4], p2[3];
      double t = 0.5 * (beg + end);
      orbitInterpPose(a, a->m_quaternions, a->m_positions, t, q1, p1);
      orbitInterpPose(b, b->m_quaternions, b->m_positions, t, q2, p2);
      if (orbitRelRotation(q1, q2).norm() > max_angle)
        continue;
      pairs.push_back(std::make_pair(tc[i].second, tc[j].second));
      break;
    }
  }
  return pairs;
}

// The difference in pose of two linescan cameras at one time. The residuals are
// the position difference, then the orientation difference times the height above
// the terrain, both divided by the uncertainty. The parameter blocks are the
// quaternions and positions of camera a that the interpolation at this time uses,
// then those of camera b.
struct OrbitContinuityErr {
  OrbitContinuityErr(UsgsAstroLsSensorModel const* a, UsgsAstroLsSensorModel const* b,
                     double time, double height, double uncertainty,
                     int begQuatA, int endQuatA, int begPosA, int endPosA,
                     int begQuatB, int endQuatB, int begPosB, int endPosB):
    m_a(a), m_b(b), m_time(time), m_height(height), m_uncertainty(uncertainty),
    m_begQuatA(begQuatA), m_endQuatA(endQuatA), m_begPosA(begPosA), m_endPosA(endPosA),
    m_begQuatB(begQuatB), m_endQuatB(endQuatB), m_begPosB(begPosB), m_endPosB(endPosB) {}

  bool operator()(double const* const* parameters, double* residuals) const {

    // Current samples, with the ones this time depends on taken from the parameters
    std::vector<double> qa = m_a->m_quaternions, pa = m_a->m_positions;
    std::vector<double> qb = m_b->m_quaternions, pb = m_b->m_positions;
    int k = 0;
    for (int i = m_begQuatA; i < m_endQuatA; i++) {
      std::copy(parameters[k], parameters[k] + NUM_QUAT_PARAMS, &qa[NUM_QUAT_PARAMS * i]);
      k++;
    }
    for (int i = m_begPosA; i < m_endPosA; i++) {
      std::copy(parameters[k], parameters[k] + NUM_XYZ, &pa[NUM_XYZ * i]);
      k++;
    }
    for (int i = m_begQuatB; i < m_endQuatB; i++) {
      std::copy(parameters[k], parameters[k] + NUM_QUAT_PARAMS, &qb[NUM_QUAT_PARAMS * i]);
      k++;
    }
    for (int i = m_begPosB; i < m_endPosB; i++) {
      std::copy(parameters[k], parameters[k] + NUM_XYZ, &pb[NUM_XYZ * i]);
      k++;
    }

    double q1[4], p1[3], q2[4], p2[3];
    orbitInterpPose(m_a, qa, pa, m_time, q1, p1);
    orbitInterpPose(m_b, qb, pb, m_time, q2, p2);
    Eigen::Vector3d r = orbitRelRotation(q1, q2);
    for (int c = 0; c < NUM_XYZ; c++) {
      residuals[c] = (p2[c] - p1[c]) / m_uncertainty;
      residuals[NUM_XYZ + c] = r[c] * m_height / m_uncertainty;
    }
    return true;
  }

  UsgsAstroLsSensorModel const* m_a;
  UsgsAstroLsSensorModel const* m_b;
  double m_time, m_height, m_uncertainty;
  int m_begQuatA, m_endQuatA, m_begPosA, m_endPosA;
  int m_begQuatB, m_endQuatB, m_begPosB, m_endPosB;
};

void addOrbitContinuityConstraint(std::vector<asp::CsmModel*> const& csm_models,
                                  std::vector<OrbitGroup> const& groups,
                                  double uncertainty, double mean_radius,
                                  // Outputs
                                  std::vector<double> & weight_per_residual,
                                  ceres::Problem & problem) {

  if (uncertainty <= 0)
    vw::vw_throw(vw::ArgumentErr()
                 << "The orbit continuity uncertainty must be positive.\n");

  // Samples per overlap. The overlap ends are included.
  int num_times = 5;

  for (size_t g = 0; g < groups.size(); g++) {
    std::vector<std::pair<int, int>> pairs = orbitContinuityPairs(groups[g], csm_models);
    for (auto const& pr: pairs) {
      UsgsAstroLsSensorModel * a = orbitLsModel(csm_models[pr.first]);
      UsgsAstroLsSensorModel * b = orbitLsModel(csm_models[pr.second]);
      double begA = 0.0, endA = 0.0, begB = 0.0, endB = 0.0;
      orbitPoseTimeRange(a, begA, endA);
      orbitPoseTimeRange(b, begB, endB);
      double beg = std::max(begA, begB), end = std::min(endA, endB);

      // Height above the terrain, to turn an angle into a ground displacement
      double p0[3];
      asp::interpPositions(a, 0.5 * (beg + end), p0);
      double height = Eigen::Vector3d(p0[0], p0[1], p0[2]).norm() - mean_radius;
      if (height <= 0)
        vw::vw_throw(vw::ArgumentErr() << "The orbit continuity constraint needs "
                     << "the cameras above the terrain.\n");

      int numPosA = a->m_positions.size() / NUM_XYZ;
      int numQuatA = a->m_quaternions.size() / NUM_QUAT_PARAMS;
      int numPosB = b->m_positions.size() / NUM_XYZ;
      int numQuatB = b->m_quaternions.size() / NUM_QUAT_PARAMS;
      for (int it = 0; it < num_times; it++) {
        double t = beg + (end - beg) * it / (num_times - 1.0);
        int bqa = -1, eqa = -1, bpa = -1, epa = -1;
        int bqb = -1, eqb = -1, bpb = -1, epb = -1;
        asp::calcIndexBounds(t, t, a->m_t0Quat, a->m_dtQuat, numQuatA, bqa, eqa);
        asp::calcIndexBounds(t, t, a->m_t0Ephem, a->m_dtEphem, numPosA, bpa, epa);
        asp::calcIndexBounds(t, t, b->m_t0Quat, b->m_dtQuat, numQuatB, bqb, eqb);
        asp::calcIndexBounds(t, t, b->m_t0Ephem, b->m_dtEphem, numPosB, bpb, epb);

        auto * cost = new ceres::DynamicNumericDiffCostFunction<OrbitContinuityErr>
          (new OrbitContinuityErr(a, b, t, height, uncertainty,
                                  bqa, eqa, bpa, epa, bqb, eqb, bpb, epb));
        cost->SetNumResiduals(2 * NUM_XYZ);
        std::vector<double*> vars;
        for (int i = bqa; i < eqa; i++) {
          cost->AddParameterBlock(NUM_QUAT_PARAMS);
          vars.push_back(&a->m_quaternions[NUM_QUAT_PARAMS * i]);
        }
        for (int i = bpa; i < epa; i++) {
          cost->AddParameterBlock(NUM_XYZ);
          vars.push_back(&a->m_positions[NUM_XYZ * i]);
        }
        for (int i = bqb; i < eqb; i++) {
          cost->AddParameterBlock(NUM_QUAT_PARAMS);
          vars.push_back(&b->m_quaternions[NUM_QUAT_PARAMS * i]);
        }
        for (int i = bpb; i < epb; i++) {
          cost->AddParameterBlock(NUM_XYZ);
          vars.push_back(&b->m_positions[NUM_XYZ * i]);
        }
        problem.AddResidualBlock(cost, new ceres::TrivialLoss(), vars);
        for (int c = 0; c < 2 * NUM_XYZ; c++)
          weight_per_residual.push_back(1.0);
      }
    }
  }
}

void printOrbitContinuity(std::string const& tag,
                          std::vector<OrbitGroup> const& groups,
                          std::vector<asp::CsmModel*> const& csm_models,
                          std::vector<std::string> const& image_files,
                          double mean_radius) {

  for (size_t g = 0; g < groups.size(); g++) {
    OrbitGroup const& group = groups[g];
    std::vector<std::pair<int, int>> pairs = orbitContinuityPairs(group, csm_models);
    std::vector<double> along, rot;
    for (auto const& pr: pairs) {
      UsgsAstroLsSensorModel * a = orbitLsModel(csm_models[pr.first]);
      UsgsAstroLsSensorModel * b = orbitLsModel(csm_models[pr.second]);
      double t = 0.5 * (orbitCenterTime(a) + orbitCenterTime(b));
      double q1[4], p1[3], q2[4], p2[3];
      orbitInterpPose(a, a->m_quaternions, a->m_positions, t, q1, p1);
      orbitInterpPose(b, b->m_quaternions, b->m_positions, t, q2, p2);
      vw::Vector3 d(p2[0] - p1[0], p2[1] - p1[1], p2[2] - p1[2]);
      double height = Eigen::Vector3d(p1[0], p1[1], p1[2]).norm() - mean_radius;
      double r = orbitRelRotation(q1, q2).norm() * height;
      along.push_back(vw::dot_prod(d, group.along));
      rot.push_back(r);
      vw::vw_out() << std::fixed << std::setprecision(2) << tag
                   << " orbit continuity, group " << g << ", "
                   << image_files[pr.first] << " to " << image_files[pr.second]
                   << ": position (along, across, vertical) "
                   << vw::dot_prod(d, group.along) << " "
                   << vw::dot_prod(d, group.across) << " "
                   << vw::dot_prod(d, group.up)
                   << " m, orientation " << r << " m on the ground.\n";
    }
    if (along.empty())
      continue;
    double rms = 0.0, max_abs = 0.0, rms_r = 0.0, max_r = 0.0;
    orbitRmsMax(along, rms, max_abs);
    orbitRmsMax(rot, rms_r, max_r);
    vw::vw_out() << std::fixed << std::setprecision(2) << tag
                 << " orbit continuity, group " << g << ": along-track difference rms "
                 << rms << " m, max " << max_abs << " m. Orientation rms " << rms_r
                 << " m, max " << max_r << " m on the ground.\n";
  }
}

void printOrbitCurveChange(std::vector<OrbitGroup> const& init_groups,
                           std::vector<OrbitGroup> const& groups) {
  if (init_groups.size() != groups.size())
    return;
  for (size_t g = 0; g < groups.size(); g++) {
    int d = groups[g].degree;
    int n = d + 1;
    std::ostringstream os;
    os << std::fixed << std::setprecision(2)
       << "Orbit curve change from the start, group " << g
       << " (meters, across-track and vertical, at the start, middle, end):";
    for (int p = 0; p < 3; p++) {
      double t = p - 1.0;
      double da = orbitPoly(&groups[g].coeffs[0], d, t)
                - orbitPoly(&init_groups[g].coeffs[0], d, t);
      double dh = orbitPoly(&groups[g].coeffs[n], d, t)
                - orbitPoly(&init_groups[g].coeffs[n], d, t);
      os << " " << da << " " << dh << (p < 2 ? "," : ".\n");
    }
    vw::vw_out() << os.str();
  }
}

void orbitDeviations(std::vector<OrbitGroup> const& groups,
                     std::vector<asp::CsmModel*> const& csm_models,
                     // Outputs
                     std::vector<std::vector<OrbitSampleDev>> & devs) {

  devs.clear();
  devs.resize(groups.size());
  for (size_t g = 0; g < groups.size(); g++) {
    OrbitGroup const& group = groups[g];
    bool have_along = !group.init_along.empty();
    for (size_t ci = 0; ci < group.cams.size(); ci++) {
      int icam = group.cams[ci];
      UsgsAstroLsSensorModel * ls = orbitLsModel(csm_models[icam]);
      int num = ls->m_positions.size() / NUM_XYZ;
      for (int s = 0; s < num; s++) {
        double const* pos = &ls->m_positions[NUM_XYZ * s];
        vw::Vector3 frame = orbitFrameCoords(group, vw::Vector3(pos[0], pos[1], pos[2]));
        vw::Vector2 curve = orbitCurve(group, frame[0]);
        OrbitSampleDev dev;
        dev.cam = icam;
        dev.sample = s;
        dev.along = frame[0];
        dev.across_dev = frame[1] - curve[0];
        dev.vert_dev = frame[2] - curve[1];
        if (have_along) {
          double a0 = group.init_along[ci][s];
          dev.along_shift = frame[0] - a0;
          dev.along_dev = frame[0] - (a0 * (1.0 + 1e-6 * group.along_rate)
                                      + group.along_offsets[ci]);
        }
        devs[g].push_back(dev);
      }
    }
  }
}

// Root mean square and max absolute value
void orbitRmsMax(std::vector<double> const& vals, double & rms, double & max_abs) {
  rms = 0.0;
  max_abs = 0.0;
  for (double v: vals) {
    rms += v * v;
    max_abs = std::max(max_abs, std::abs(v));
  }
  if (!vals.empty())
    rms = sqrt(rms / vals.size());
}

void printOrbitDeviations(std::string const& tag,
                          std::vector<std::vector<OrbitSampleDev>> const& devs) {
  for (size_t g = 0; g < devs.size(); g++) {
    std::vector<double> a, h;
    for (auto const& d: devs[g]) {
      a.push_back(d.across_dev);
      h.push_back(d.vert_dev);
    }
    double a_rms = 0.0, a_max = 0.0, h_rms = 0.0, h_max = 0.0;
    orbitRmsMax(a, a_rms, a_max);
    orbitRmsMax(h, h_rms, h_max);
    std::ostringstream os;
    os << std::fixed << std::setprecision(2)
       << tag << " deviation from orbit, group " << g
       << " (meters): across-track rms " << a_rms << ", max " << a_max
       << ", vertical rms " << h_rms << ", max " << h_max << ".\n";
    vw::vw_out() << os.str();
  }
}

void printOrbitAlongTrack(std::vector<OrbitGroup> const& groups,
                          std::vector<std::vector<OrbitSampleDev>> const& devs) {
  for (size_t g = 0; g < groups.size(); g++) {
    if (groups[g].init_along.empty())
      continue;
    std::vector<double> shift, dev;
    for (auto const& d: devs[g]) {
      shift.push_back(d.along_shift);
      dev.push_back(d.along_dev);
    }
    double o_rms = 0.0, o_max = 0.0, s_rms = 0.0, s_max = 0.0, d_rms = 0.0, d_max = 0.0;
    orbitRmsMax(groups[g].along_offsets, o_rms, o_max);
    orbitRmsMax(shift, s_rms, s_max);
    orbitRmsMax(dev, d_rms, d_max);
    std::ostringstream os;
    os << std::fixed << std::setprecision(2)
       << "Along-track, group " << g << ": rate " << groups[g].along_rate
       << " ppm, camera offsets rms " << o_rms << ", max " << o_max
       << " m, sample shifts rms " << s_rms << ", max " << s_max
       << " m, deviation from the model rms " << d_rms << ", max " << d_max
       << " m.\n";
    vw::vw_out() << os.str();
  }
}

void saveOrbitDeviations(std::string const& out_prefix,
                         std::vector<std::string> const& image_files,
                         std::vector<OrbitGroup> const& groups,
                         std::vector<std::vector<OrbitSampleDev>> const& init_devs,
                         std::vector<std::vector<OrbitSampleDev>> const& final_devs) {

  std::string sample_file = out_prefix + "-orbit_deviations.csv";
  std::string stats_file = out_prefix + "-orbit_deviation_stats.txt";
  vw::vw_out() << "Writing: " << sample_file << "\n";
  vw::vw_out() << "Writing: " << stats_file << "\n";

  // The along-track columns are written only when that term is on
  bool have_along = false;
  for (auto const& group: groups)
    have_along = have_along || !group.init_along.empty();

  std::ofstream ofs(sample_file.c_str());
  ofs << "# Deviation of each position sample from the orbit curve of its group, in "
      << "meters, before and after the solve. The along-track coordinate is after "
      << "the solve.";
  if (have_along)
    ofs << " The along-track shift is from the initial value, and the along-track "
        << "deviation is from the shift modeled by the camera offset and group rate.";
  ofs << "\n";
  ofs << "# group, image, sample, along_track, init_across_track, init_vertical, "
      << "final_across_track, final_vertical";
  if (have_along)
    ofs << ", final_along_shift, final_along_dev";
  ofs << "\n";
  ofs << std::fixed << std::setprecision(3);

  std::ofstream sfs(stats_file.c_str());
  sfs << "# Per camera deviation of the position samples from the orbit curve, in "
      << "meters. rms and max absolute value, before and after the solve.\n";
  sfs << "# group, image, num_samples, init_across_rms, init_vert_rms, "
      << "final_across_rms, final_across_max, final_vert_rms, final_vert_max";
  if (have_along)
    sfs << ", along_offset, final_along_dev_rms";
  sfs << "\n";
  sfs << std::fixed << std::setprecision(3);

  for (size_t g = 0; g < groups.size(); g++) {
    if (init_devs[g].size() != final_devs[g].size())
      vw::vw_throw(vw::ArgumentErr() << "Book-keeping failure in orbit deviations.\n");

    // Per camera stats
    std::map<int, std::vector<int>> cam2rows;
    for (size_t i = 0; i < final_devs[g].size(); i++) {
      OrbitSampleDev const& fd = final_devs[g][i];
      OrbitSampleDev const& id = init_devs[g][i];
      ofs << g << ", " << image_files[fd.cam] << ", " << fd.sample << ", "
          << fd.along << ", " << id.across_dev << ", " << id.vert_dev << ", "
          << fd.across_dev << ", " << fd.vert_dev;
      if (have_along)
        ofs << ", " << fd.along_shift << ", " << fd.along_dev;
      ofs << "\n";
      cam2rows[fd.cam].push_back(i);
    }

    bool group_along = !groups[g].init_along.empty();
    for (size_t ci = 0; ci < groups[g].cams.size(); ci++) {
      int icam = groups[g].cams[ci];
      std::vector<double> ia, ih, fa, fh, fd;
      for (int i: cam2rows[icam]) {
        ia.push_back(init_devs[g][i].across_dev);
        ih.push_back(init_devs[g][i].vert_dev);
        fa.push_back(final_devs[g][i].across_dev);
        fh.push_back(final_devs[g][i].vert_dev);
        fd.push_back(final_devs[g][i].along_dev);
      }
      double ia_rms = 0, ia_max = 0, ih_rms = 0, ih_max = 0;
      double fa_rms = 0, fa_max = 0, fh_rms = 0, fh_max = 0;
      orbitRmsMax(ia, ia_rms, ia_max);
      orbitRmsMax(ih, ih_rms, ih_max);
      orbitRmsMax(fa, fa_rms, fa_max);
      orbitRmsMax(fh, fh_rms, fh_max);
      sfs << g << ", " << image_files[icam] << ", " << fa.size() << ", "
          << ia_rms << ", " << ih_rms << ", " << fa_rms << ", " << fa_max << ", "
          << fh_rms << ", " << fh_max;
      if (have_along) {
        double offset = group_along ? groups[g].along_offsets[ci] : 0.0;
        double fd_rms = 0, fd_max = 0;
        orbitRmsMax(fd, fd_rms, fd_max);
        sfs << ", " << offset << ", " << fd_rms;
      }
      sfs << "\n";
    }
  }
}

} // end namespace asp
