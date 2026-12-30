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

/// \file sicd_rpc_locus.cc
///
/// Check whether the RPC in an Umbra GEC header follows the rigorous SICD
/// range-Doppler height locus. SICD pixels are projected to the ground at a
/// range of ellipsoid heights with the SICD R/Rdot model (PFA, RGAZIM grid,
/// SICD Volume 3), then each ground point is pushed through the GEC RPC. If
/// the RPC encodes the true locus, the GEC pixel is constant in height.
///
/// Also measures the curvature of the rigorous locus: the distance from the
/// R/Rdot point at height h to the straight line through the +/-50 m points.

#include <asp/Camera/RPCModel.h>
#include <asp/Core/AspProgramOptions.h>
#include <asp/Core/Macros.h>

#include <vw/Cartography/Datum.h>
#include <vw/Core/Exception.h>
#include <vw/Core/Log.h>
#include <vw/Math/Matrix.h>
#include <vw/Math/Vector.h>

#include <boost/filesystem.hpp>
#include <boost/program_options.hpp>
#include <boost/property_tree/ptree.hpp>
#include <boost/property_tree/xml_parser.hpp>

#include <gdal_alg.h>
#include <gdal_priv.h>
#include <ogr_spatialref.h>

#include <algorithm>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <fstream>
#include <limits>
#include <map>
#include <sstream>
#include <string>
#include <vector>

namespace po = boost::program_options;
namespace fs = boost::filesystem;
namespace pt = boost::property_tree;

// Meters per degree of latitude, as used for the horizontal error estimates
const double M_PER_DEG = 111320.0;

struct Options: public vw::GdalWriteOptions {
  std::string sicd_file, gec_file;
};

void handleArguments(int argc, char *argv[], Options& opt) {

  po::options_description general_options("");

  po::options_description positional("");
  positional.add_options()
    ("sicd-file", po::value(&opt.sicd_file), "The SICD NITF file.")
    ("gec-file",  po::value(&opt.gec_file),  "The GEC GeoTiff file with an RPC.");

  po::positional_options_description positional_desc;
  positional_desc.add("sicd-file", 1);
  positional_desc.add("gec-file",  1);

  std::string usage("<SICD.nitf> <GEC.tif>");
  bool allow_unregistered = false;
  std::vector<std::string> unregistered;
  po::variables_map vm =
    asp::check_command_line(argc, argv, opt, general_options, general_options,
                            positional, positional_desc, usage,
                            allow_unregistered, unregistered);

  if (opt.sicd_file.empty() || opt.gec_file.empty())
    vw::vw_throw(vw::ArgumentErr() << "Missing input files.\n"
                 << usage << general_options);
}

// printf-style formatting into a string
std::string fmt(const char* format, ...) {
  va_list args;
  va_start(args, format);
  std::vector<char> buf(1024);
  int n = vsnprintf(buf.data(), buf.size(), format, args);
  va_end(args);
  if (n >= int(buf.size())) {
    buf.resize(n + 1);
    va_start(args, format);
    vsnprintf(buf.data(), buf.size(), format, args);
    va_end(args);
  }
  return std::string(buf.data());
}

// 1D polynomial, coefficient i multiplies t^i
typedef std::vector<double> Poly1;

// 2D polynomial, coefficient [i][j] multiplies x^i y^j
typedef std::vector<std::vector<double>> Poly2;

double polyVal(Poly1 const& c, double t) {
  double v = 0.0;
  for (int i = int(c.size()) - 1; i >= 0; i--)
    v = v * t + c[i];
  return v;
}

Poly1 polyDer(Poly1 const& c) {
  if (c.size() <= 1)
    return Poly1(1, 0.0);
  Poly1 d(c.size() - 1, 0.0);
  for (size_t i = 1; i < c.size(); i++)
    d[i - 1] = i * c[i];
  return d;
}

double polyVal2d(Poly2 const& c, double x, double y) {
  double v = 0.0;
  for (int i = int(c.size()) - 1; i >= 0; i--)
    v = v * x + polyVal(c[i], y);
  return v;
}

// Find the SICD XML in the tail of the NITF file and parse it
void readSicdXml(std::string const& file, pt::ptree& tree) {
  std::ifstream fh(file, std::ios::binary);
  if (!fh)
    vw::vw_throw(vw::ArgumentErr() << "Cannot open: " << file << "\n");
  fh.seekg(0, std::ios::end);
  std::streamoff n = fh.tellg();
  std::streamoff start = std::max(std::streamoff(0), n - std::streamoff(8000000));
  fh.seekg(start, std::ios::beg);
  std::string buf(n - start, '\0');
  fh.read(&buf[0], buf.size());

  size_t i = buf.find("<SICD");
  size_t j = buf.find("</SICD>");
  if (i == std::string::npos || j == std::string::npos || j <= i)
    vw::vw_throw(vw::ArgumentErr() << "SICD XML not found in file tail: "
                 << file << "\n");

  std::istringstream is(buf.substr(i, j + 7 - i));
  pt::read_xml(is, tree);
}

Poly1 readPoly1(pt::ptree const& node) {
  Poly1 c(node.get<int>("<xmlattr>.order1") + 1, 0.0);
  for (auto const& e: node) {
    if (e.first != "Coef")
      continue;
    c.at(e.second.get<int>("<xmlattr>.exponent1")) = e.second.get_value<double>();
  }
  return c;
}

Poly2 readPoly2(pt::ptree const& node) {
  int n1 = node.get<int>("<xmlattr>.order1") + 1;
  int n2 = node.get<int>("<xmlattr>.order2") + 1;
  Poly2 c(n1, Poly1(n2, 0.0));
  for (auto const& e: node) {
    if (e.first != "Coef")
      continue;
    int i = e.second.get<int>("<xmlattr>.exponent1");
    int j = e.second.get<int>("<xmlattr>.exponent2");
    c.at(i).at(j) = e.second.get_value<double>();
  }
  return c;
}

vw::Vector3 readXyz(pt::ptree const& node) {
  return vw::Vector3(node.get<double>("X"), node.get<double>("Y"),
                     node.get<double>("Z"));
}

// Unit normal to the WGS84 ellipsoid at given geodetic lon, lat (degrees)
vw::Vector3 geodeticUp(double lon, double lat) {
  double lo = lon * M_PI / 180.0;
  double la = lat * M_PI / 180.0;
  return vw::Vector3(cos(la) * cos(lo), cos(la) * sin(lo), sin(la));
}

// SICD with PFA image formation on an RGAZIM grid
struct Sicd {
  int nrow = 0, ncol = 0, frow = 0, fcol = 0, scp_row = 0, scp_col = 0;
  double row_ss = 0.0, col_ss = 0.0, scp_hae = 0.0, graze = 0.0;
  std::string side;
  Poly2 tcoa;
  vw::Vector3 scp, scp_up;
  Poly1 arp[3], varp[3];
  Poly1 polar, dpolar, ksf, dksf;
  std::map<std::string, vw::Vector2> corners; // index -> (lat, lon)
  vw::Datum datum;

  Sicd(std::string const& file): datum("WGS84") {
    pt::ptree tree;
    readSicdXml(file, tree);
    pt::ptree const& r = tree.get_child("SICD");

    if (r.get<std::string>("Grid.Type") != "RGAZIM")
      vw::vw_throw(vw::ArgumentErr() << "Expecting Grid/Type = RGAZIM.\n");
    if (r.get<std::string>("ImageFormation.ImageFormAlgo") != "PFA")
      vw::vw_throw(vw::ArgumentErr() << "Expecting ImageFormAlgo = PFA.\n");

    pt::ptree const& im = r.get_child("ImageData");
    nrow    = im.get<int>("NumRows");
    ncol    = im.get<int>("NumCols");
    frow    = im.get<int>("FirstRow");
    fcol    = im.get<int>("FirstCol");
    scp_row = im.get<int>("SCPPixel.Row");
    scp_col = im.get<int>("SCPPixel.Col");

    pt::ptree const& g = r.get_child("Grid");
    row_ss = g.get<double>("Row.SS");
    col_ss = g.get<double>("Col.SS");
    tcoa   = readPoly2(g.get_child("TimeCOAPoly"));

    scp     = readXyz(r.get_child("GeoData.SCP.ECF"));
    scp_hae = r.get<double>("GeoData.SCP.LLH.HAE");

    const char* xyz[3] = {"X", "Y", "Z"};
    for (int k = 0; k < 3; k++) {
      arp[k]  = readPoly1(r.get_child(std::string("Position.ARPPoly.") + xyz[k]));
      varp[k] = polyDer(arp[k]);
    }
    polar  = readPoly1(r.get_child("PFA.PolarAngPoly"));
    dpolar = polyDer(polar);
    ksf    = readPoly1(r.get_child("PFA.SpatialFreqSFPoly"));
    dksf   = polyDer(ksf);

    for (auto const& e: r.get_child("GeoData.ImageCorners")) {
      if (e.first != "ICP")
        continue;
      corners[e.second.get<std::string>("<xmlattr>.index")] =
        vw::Vector2(e.second.get<double>("Lat"), e.second.get<double>("Lon"));
    }

    graze = r.get<double>("SCPCOA.GrazeAng");
    side  = r.get<std::string>("SCPCOA.SideOfTrack");

    vw::Vector3 llh = datum.cartesian_to_geodetic(scp);
    scp_up = geodeticUp(llh[0], llh[1]);
  }

  // Range and range rate at center-of-aperture for a full-image pixel
  void rRdot(double row, double col,
             // Outputs
             vw::Vector3& arp_pos, vw::Vector3& arp_vel,
             double& R, double& Rdot) const {
    double x = (row - scp_row) * row_ss;
    double y = (col - scp_col) * col_ss;
    double t = polyVal2d(tcoa, x, y);
    for (int k = 0; k < 3; k++) {
      arp_pos[k] = polyVal(arp[k], t);
      arp_vel[k] = polyVal(varp[k], t);
    }
    vw::Vector3 d = arp_pos - scp;
    double r_scp = vw::norm_2(d);
    double rdot_scp = vw::dot_prod(arp_vel, d) / r_scp;
    double th = polyVal(polar, t);
    double dth = polyVal(dpolar, t);
    double k_sf = polyVal(ksf, th);
    double dk_sf = polyVal(dksf, th);
    double dphi_ka = x * cos(th) + y * sin(th);
    double dphi_kc = -x * sin(th) + y * cos(th);
    double dr = k_sf * dphi_ka;
    double drdot = (dk_sf * dphi_ka + k_sf * dphi_kc) * dth;
    R = r_scp + dr;
    Rdot = rdot_scp + drdot;
  }

  // ECEF point on the R/Rdot contour at ellipsoid height hae. With
  // plane = true, use the plane tangent to the ellipsoid at the SCP instead
  // (hae ignored), the surface the SICD ImageCorners and the GEC use. Newton's
  // method with the analytic Jacobian. Return false on no convergence.
  bool toGround(double row, double col, double hae, vw::Vector3 const& x0,
                bool plane,
                // Outputs
                vw::Vector3& p) const {
    vw::Vector3 arp_pos, arp_vel;
    double R = 0.0, Rdot = 0.0;
    rRdot(row, col, arp_pos, arp_vel, R, Rdot);

    p = x0;
    vw::Vector3 f;
    vw::Matrix3x3 J;
    int max_iter = 100;
    for (int iter = 0; iter < max_iter; iter++) {
      vw::Vector3 d = arp_pos - p;
      double r = vw::norm_2(d);
      double vd = vw::dot_prod(arp_vel, d);
      vw::Vector3 up = scp_up;
      if (plane) {
        f[2] = vw::dot_prod(p - scp, scp_up);
      } else {
        vw::Vector3 llh = datum.cartesian_to_geodetic(p);
        f[2] = llh[2] - hae;
        // The gradient of geodetic height is the ellipsoid normal
        up = geodeticUp(llh[0], llh[1]);
      }
      f[0] = r - R;
      f[1] = vd / r - Rdot;

      vw::Vector3 dr = -d / r;
      vw::Vector3 drdot = -arp_vel / r + d * (vd / (r * r * r));
      for (int k = 0; k < 3; k++) {
        J(0, k) = dr[k];
        J(1, k) = drdot[k];
        J(2, k) = up[k];
      }

      // A singular Jacobian counts as no convergence
      vw::Vector3 step;
      try {
        step = vw::inverse(J) * f;
      } catch (...) {
        return false;
      }
      p -= step;
      if (vw::norm_2(step) <= 1e-13 * vw::norm_2(p))
        break;
    }

    // Residual at the final point
    vw::Vector3 d = arp_pos - p;
    double r = vw::norm_2(d);
    double h = plane ? vw::dot_prod(p - scp, scp_up) :
      datum.cartesian_to_geodetic(p)[2] - hae;
    double max_res = std::max(std::abs(r - R),
                              std::abs(vw::dot_prod(arp_vel, d) / r - Rdot));
    max_res = std::max(max_res, std::abs(h));
    return std::isfinite(max_res) && max_res < 1e-4;
  }

  // Same as toGround(), but throw if the solver did not converge
  vw::Vector3 toGroundOrThrow(double row, double col, double hae,
                              vw::Vector3 const& x0, bool plane) const {
    vw::Vector3 p;
    if (!toGround(row, col, hae, x0, plane, p))
      vw::vw_throw(vw::LogicErr() << "R/Rdot ground projection did not converge "
                   << "for pixel (" << row << ", " << col << ").\n");
    return p;
  }

  vw::Vector3 toLlh(vw::Vector3 const& p) const {
    return datum.cartesian_to_geodetic(p);
  }
};

// RPC forward projection. Output (line, samp).
vw::Vector2 rpcLineSamp(asp::RPCModel const& rpc, double lon, double lat, double h) {
  vw::Vector2 pix = rpc.geodetic_to_pixel(vw::Vector3(lon, lat, h));
  return vw::Vector2(pix[1], pix[0]);
}

double mean(std::vector<double> const& v) {
  double s = 0.0;
  for (double x: v)
    s += x;
  return s / v.size();
}

// Population standard deviation, as numpy's default
double stdDev(std::vector<double> const& v) {
  double m = mean(v);
  double s = 0.0;
  for (double x: v)
    s += (x - m) * (x - m);
  return sqrt(s / v.size());
}

double median(std::vector<double> v) {
  std::sort(v.begin(), v.end());
  size_t n = v.size();
  if (n % 2 == 1)
    return v[n / 2];
  return 0.5 * (v[n / 2 - 1] + v[n / 2]);
}

double maxVal(std::vector<double> const& v) {
  return *std::max_element(v.begin(), v.end());
}

void run(Options const& opt) {

  Sicd s(opt.sicd_file);

  GDALAllRegister();
  GDALDataset* ds = (GDALDataset*)GDALOpen(opt.gec_file.c_str(), GA_ReadOnly);
  if (ds == NULL)
    vw::vw_throw(vw::ArgumentErr() << "Cannot open: " << opt.gec_file << "\n");
  int nx = ds->GetRasterXSize();
  int ny = ds->GetRasterYSize();
  asp::RPCModel rpc(opt.gec_file);
  double H0 = rpc.lonlatheight_offset()[2];
  double HS = rpc.lonlatheight_scale()[2];
  double gt[6] = {0, 1, 0, 0, 0, 1};
  if (ds->GetGeoTransform(gt) != CE_None)
    vw::vw_throw(vw::ArgumentErr() << "The GEC file has no geotransform.\n");
  OGRSpatialReference const* ds_srs = ds->GetSpatialRef();
  if (ds_srs == NULL)
    vw::vw_throw(vw::ArgumentErr() << "The GEC file has no spatial reference.\n");
  double gsd = std::hypot(gt[1], gt[2]);
  if (ds_srs->IsGeographic())
    gsd *= M_PER_DEG * cos(rpc.lonlatheight_offset()[1] * M_PI / 180.0);

  vw::vw_out() << fmt("SICD %s  %dx%d  SS %.3f/%.3f m  graze %.1f  side %s  "
                      "SCP HAE %.1f\n",
                      fs::path(opt.sicd_file).filename().string().c_str(),
                      s.nrow, s.ncol, s.row_ss, s.col_ss, s.graze,
                      s.side.c_str(), s.scp_hae);
  vw::vw_out() << fmt("GEC  %s  %dx%d  GSD %.3f m  HEIGHT_OFF %.1f  "
                      "HEIGHT_SCALE %.0f\n",
                      fs::path(opt.gec_file).filename().string().c_str(),
                      ny, nx, gsd, H0, HS);

  // Gate 1: SICD corners (1:FRFC 2:FRLC 3:LRLC 4:LRFC) on the SCP tangent
  // plane vs ImageCorners
  std::vector<std::pair<std::string, vw::Vector2>> pix = {
    {"1:FRFC", vw::Vector2(0, 0)},
    {"2:FRLC", vw::Vector2(0, s.ncol - 1)},
    {"3:LRLC", vw::Vector2(s.nrow - 1, s.ncol - 1)},
    {"4:LRFC", vw::Vector2(s.nrow - 1, 0)}};
  double worst = 0.0;
  for (auto const& kv: pix) {
    vw::Vector3 p = s.toGroundOrThrow(kv.second[0] + s.frow, kv.second[1] + s.fcol,
                                      0.0, s.scp, true);
    vw::Vector3 llh = s.toLlh(p);
    auto it = s.corners.find(kv.first);
    if (it == s.corners.end())
      vw::vw_throw(vw::ArgumentErr() << "Missing image corner: " << kv.first << "\n");
    double la = it->second[0];
    double lo = it->second[1];
    double d = std::hypot((llh[1] - la) * M_PER_DEG,
                          (llh[0] - lo) * M_PER_DEG * cos(la * M_PI / 180.0));
    worst = std::max(worst, d);
  }
  vw::vw_out() << fmt("gate 1: SICD corner projection (SCP tangent plane) vs "
                      "GeoData/ImageCorners, worst %.2f m horizontal (4 corners)\n",
                      worst);
  if (worst >= 3.0)
    vw::vw_out() << "GATE 1 FAILED (continuing; gate 3 checks only the RPC + "
                 << "geotransform closure and does NOT validate the SICD pixel -> "
                 << "R/Rdot mapping; that rests on the valid-data vertices, "
                 << "review/gates_check.py)\n";

  // Gate 2: ASP RPCModel vs the GDAL RPC transformer at one off-center,
  // off-height point
  {
    double h = H0 + 200;
    vw::Vector3 llh = s.toLlh(s.toGroundOrThrow(s.scp_row + 2000, s.scp_col - 1500,
                                                h, s.scp, false));
    vw::Vector2 ls1 = rpcLineSamp(rpc, llh[0], llh[1], h);
    char** tr_opts = CSLSetNameValue(NULL, "METHOD", "RPC");
    void* tr = GDALCreateGenImgProjTransformer2(ds, NULL, tr_opts);
    CSLDestroy(tr_opts);
    if (tr == NULL)
      vw::vw_throw(vw::ArgumentErr() << "Cannot create the GDAL RPC transformer.\n");
    double x = llh[0], y = llh[1], z = h;
    int ok = 0;
    int dst_to_src = TRUE;
    GDALGenImgProjTransform(tr, dst_to_src, 1, &x, &y, &z, &ok);
    GDALDestroyGenImgProjTransformer(tr);
    double s2 = x, l2 = y;
    vw::vw_out() << fmt("gate 2: ASP RPCModel vs GDAL, d(line, samp) = "
                        "%.4f, %.4f px\n", ls1[0] - l2, ls1[1] - s2);
    // GDAL returns raster coordinates (pixel corner origin) = RPC line/sample + 0.5
    if (!ok || std::abs(ls1[0] - l2 + 0.5) >= 0.01 ||
        std::abs(ls1[1] - s2 + 0.5) >= 0.01)
      vw::vw_throw(vw::LogicErr() << "Gate 2 failed.\n");
  }

  // Gate 3: three-way closure on the GEC grid. SICD pixel -> SCP tangent plane
  // -> header RPC -> GEC pixel -> GEC geotransform -> map position, against
  // the ground point itself.
  OGRSpatialReference srs(*ds_srs);
  srs.SetAxisMappingStrategy(OAMS_TRADITIONAL_GIS_ORDER);
  OGRSpatialReference g84;
  g84.importFromEPSG(4326);
  g84.SetAxisMappingStrategy(OAMS_TRADITIONAL_GIS_ORDER);
  OGRCoordinateTransformation* ct = OGRCreateCoordinateTransformation(&srs, &g84);
  if (ct == NULL)
    vw::vw_throw(vw::ArgumentErr() << "Cannot create the GEC to WGS84 transform.\n");
  std::vector<double> dE, dN;
  std::vector<double> fr3 = {0.2, 0.5, 0.8};
  for (double a: fr3) {
    for (double b: fr3) {
      vw::Vector3 p = s.toGroundOrThrow(s.frow + a * s.nrow, s.fcol + b * s.ncol,
                                        0.0, s.scp, true);
      vw::Vector3 llh = s.toLlh(p);
      vw::Vector2 ls = rpcLineSamp(rpc, llh[0], llh[1], llh[2]);
      double l = ls[0], sm = ls[1];
      if (!(0 <= l && l < ny && 0 <= sm && sm < nx))
        continue;
      double x = gt[0] + (sm + 0.5) * gt[1] + (l + 0.5) * gt[2];
      double y = gt[3] + (sm + 0.5) * gt[4] + (l + 0.5) * gt[5];
      if (!ct->Transform(1, &x, &y))
        vw::vw_throw(vw::ArgumentErr() << "Coordinate transform failed.\n");
      dE.push_back((x - llh[0]) * M_PER_DEG * cos(llh[1] * M_PI / 180.0));
      dN.push_back((y - llh[1]) * M_PER_DEG);
    }
  }
  OGRCoordinateTransformation::DestroyCT(ct);
  if (dE.empty())
    vw::vw_throw(vw::LogicErr() << "Gate 3 failed: no points inside the GEC.\n");
  vw::vw_out() << fmt("gate 3: SICD->plane->RPC->GEC geotransform closure, n=%d, "
                      "dE %+.2f +/- %.2f, dN %+.2f +/- %.2f m; CRS %s\n",
                      int(dE.size()), mean(dE), stdDev(dE), mean(dN), stdDev(dN),
                      srs.GetName());
  double max_res = 0.0;
  for (size_t i = 0; i < dE.size(); i++)
    max_res = std::max(max_res, std::max(std::abs(dE[i]), std::abs(dN[i])));
  if (dE.size() < 3 || max_res >= 3.0)
    vw::vw_throw(vw::LogicErr() << "Gate 3 failed.\n");

  std::vector<int> dhs = {-1200, -600, -300, -100, -50, 50, 100, 300, 600, 1200};
  std::vector<double> fr = {0.1, 0.3, 0.5, 0.7, 0.9};
  // RPC pixel drift vs rigorous locus, GEC px
  std::map<int, std::vector<double>> drift;
  // Rigorous locus vs +/-50 m chord, m
  std::map<int, std::vector<double>> sag;
  int n_in = 0, n_fail = 0;
  for (double a: fr) {
    for (double b: fr) {
      double r = s.frow + a * s.nrow;
      double c = s.fcol + b * s.ncol;
      vw::Vector3 g0;
      if (!s.toGround(r, c, H0, s.scp, false, g0)) {
        n_fail++;
        continue;
      }
      vw::Vector3 llh0 = s.toLlh(g0);
      vw::Vector2 ls0 = rpcLineSamp(rpc, llh0[0], llh0[1], H0);
      if (!(0 <= ls0[0] && ls0[0] < ny && 0 <= ls0[1] && ls0[1] < nx))
        continue;
      n_in++;
      vw::Vector3 gm = s.toGroundOrThrow(r, c, H0 - 50, g0, false);
      // The RPC ray direction at this pixel, through the +/-50 m points about
      // HEIGHT_OFF (RPCModel::point_and_dir). The pixel is (samp, line).
      vw::Vector3 u = rpc.pixel_to_vector(vw::Vector2(ls0[1], ls0[0]));
      for (int d: dhs) {
        vw::Vector3 g = s.toGroundOrThrow(r, c, H0 + d, g0, false);
        vw::Vector3 llh = s.toLlh(g);
        vw::Vector2 ls = rpcLineSamp(rpc, llh[0], llh[1], llh[2]);
        drift[d].push_back(std::hypot(ls[0] - ls0[0], ls[1] - ls0[1]));
        vw::Vector3 v = g - gm;
        sag[d].push_back(vw::norm_2(v - vw::dot_prod(v, u) * u));
      }
    }
  }
  vw::vw_out() << fmt("%d of %d grid points fall inside the GEC; %d skipped "
                      "(solver did not converge)\n",
                      n_in, int(fr.size() * fr.size()), n_fail);
  if (n_in < 9)
    vw::vw_throw(vw::LogicErr() << "INSUFFICIENT coverage.\n");

  vw::vw_out() << "dh_m   RPC-vs-rigorous drift px (med / max)   = m (max)   | "
               << "rigorous locus vs 50 m chord, m (med / max)\n";
  for (int d: dhs) {
    std::vector<double> const& da = drift[d];
    std::vector<double> const& sa = sag[d];
    vw::vw_out() << fmt("%+6d   %8.3f / %8.3f            %7.2f     |   "
                        "%7.3f / %7.3f\n",
                        d, median(da), maxVal(da), maxVal(da) * gsd,
                        median(sa), maxVal(sa));
  }

  GDALClose(ds);
}

int main(int argc, char *argv[]) {

  Options opt;
  try {
    handleArguments(argc, argv, opt);
    run(opt);
  } ASP_STANDARD_CATCHES;

  return 0;
}
