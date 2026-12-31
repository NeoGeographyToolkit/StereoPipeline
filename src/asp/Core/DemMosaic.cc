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

#include <asp/Core/DemMosaic.h>
#include <asp/Core/GdalUtils.h>

#include <vw/FileIO/DiskImageView.h>
#include <vw/FileIO/DiskImageResourceGDAL.h>
#include <vw/Image/Filter.h>
#include <vw/Image/Manipulation.h>
#include <vw/Cartography/GeoReference.h>
#include <vw/Core/ProgressCallback.h>
#include <boost/math/special_functions/erf.hpp>

#include <sstream>

// Low-level functions for DEM mosaicking

namespace asp {

// Blur the weights. To try to make the weights not drop much at the
// boundary, expand the weights with zero, blur, crop back to the
// original region.
// It is highly important to note that blurring can increase the weights
// at the boundary, even with the extension done above. Erosion before
// blurring does not help with that, as for weights with complicated
// boundary erosion can wipe things in a non-uniform way leaving
// huge holes. To get smooth weights, if really desired one should
// use the weights-exponent option.
void blurWeights(vw::ImageView<double> & weights, double sigma) {

  if (sigma <= 0)
    return;

  int half_kernel = vw::compute_kernel_size(sigma)/2;
  int extra = half_kernel + 1; // to guarantee we stay zero at boundary

  int cols = weights.cols(), rows = weights.rows();

  vw::ImageView<double> extra_wts(cols + 2*extra, rows + 2*extra);
  vw::fill(extra_wts, 0);
  for (int col = 0; col < cols; col++) {
    for (int row = 0; row < rows; row++) {
      if (weights(col,row) > 0)
        extra_wts(col + extra, row + extra) = weights(col, row);
      else
        extra_wts(col + extra, row + extra) = 0;
    }
  }

  vw::ImageView<double> blurred_wts = vw::gaussian_filter(extra_wts, sigma);

  // Copy back. The weights must not grow. In particular, where the
  // original weights were zero, the new weights must also be zero, as
  // at those points there is no DEM data.
  for (int col = 0; col < cols; col++) {
    for (int row = 0; row < rows; row++) {
      if (weights(col, row) > 0) {
        weights(col, row) = blurred_wts(col + extra, row + extra);
      }
      //weights(col, row) = std::min(weights(col, row), blurred_wts(col + extra, row + extra));
    }
  }

}

void applyExternalWeights(std::string const& weight_file,
                          double min_weight, bool invert_weights,
                          vw::BBox2i const& in_box,
                          vw::ImageView<double>& local_wts) {

  vw::DiskImageResourceGDAL rsrc(weight_file);
  vw::DiskImageView<double> disk_weight(rsrc);
  vw::ImageView<double> external_weight = vw::crop(disk_weight, in_box);

  // Must have the same size as the local weights
  if (local_wts.cols() != external_weight.cols() ||
      local_wts.rows() != external_weight.rows())
    vw::vw_throw(vw::ArgumentErr() << "The external weights must have the same size as the DEM.\n");

  // Read the no-data value. Any no-data weights will be ignored.
  double weight_nodata = -std::numeric_limits<double>::max();
  if (rsrc.has_nodata_read())
    weight_nodata = rsrc.nodata_read();

  // Limit from below
  if (min_weight > 0) {
    for (int col = 0; col < external_weight.cols(); col++) {
      for (int row = 0; row < external_weight.rows(); row++) {
        bool good = (external_weight(col, row) != weight_nodata);
        if (!good)
          continue;
        external_weight(col, row)
        = std::max(external_weight(col, row), min_weight);
      }
    }
  }

  // See if to invert the weight
  if (invert_weights) {
    for (int col = 0; col < external_weight.cols(); col++) {
      for (int row = 0; row < external_weight.rows(); row++) {
        bool good = (external_weight(col, row) != weight_nodata);
        if (!good)
          continue;
        if (external_weight(col, row) > 0)
        external_weight(col, row) = 1.0 / external_weight(col, row);
      }
    }
  }

  // Multiply the local weights by the external weights
  for (int col = 0; col < local_wts.cols(); col++) {
    for (int row = 0; row < local_wts.rows(); row++) {
        bool good = (external_weight(col, row) != weight_nodata);
        if (!good)
          continue;
      local_wts(col, row) *= external_weight(col, row);
    }
  }

  return;
}

// Compute a weight that is zero, then rises, plateaus, and then falls.
// hCenterLine contains the center column at each row/col
// hMaxDistArray contains the width of the column at each row/col
// TODO(oalexan1): Move this to VW, and see about overwriting 
// the other weight functions. The other one uses normalization, which is bad.
double computePlateauedWeights(vw::Vector2 const& pix, bool horizontal,
                               std::vector<double> const& centers,
                               std::vector<double> const& widths,
                               double max_weight_val) {

  int primary_axis = 0, secondary_axis = 1; // Vertical
  if (horizontal) {
    primary_axis   = 1;
    secondary_axis = 0;
  }

  // We round below, to avoid issues when we are within numerical value
  // to an integer value for row/col.
  // To do: Need to do interpolation here.

  int pos = (int)round(pix[primary_axis]); // The row or column
  if (pos < 0 || pos >= (int)widths.size() || pos >= (int)centers.size())
    return 0;

  double max_dist = widths[pos]/2.0; // Half column width
  double center   = centers[pos];
  double dist     = fabs(pix[secondary_axis]-center); // Pixel distance from center column

  if (max_dist <= 0 || dist < 0)
    return 0;

  // We want to make sure the weight is positive (even if small) at
  // the first/last valid pixel.
  double tol = 1e-8*max_dist;

  // The weight is not normalized. This is a bugfix. Normalized weights result
  // in higher weights in narrow regions, which is not what we want.
  double weight = std::max(0.0, max_dist - dist + tol);
  weight = std::min(max_weight_val, weight);

  return weight;
}

// Compute centerline weights using plateaued weight function (not normalized,
// unlike VW's version). Distinguishes interior holes from border pixels and
// assigns them different values for DEM mosaicking.
void centerlineWeightsWithHoles(vw::ImageView<vw::PixelMask<double>> const& img,
                                vw::ImageView<double> & weights,
                                double max_weight_val) {
  
  int numRows = img.rows();
  int numCols = img.cols();

  // Arrays to be returned out of this function
  std::vector<double> hCenterLine  (numRows, 0);
  std::vector<double> hMaxDistArray(numRows, 0);
  std::vector<double> vCenterLine  (numCols, 0);
  std::vector<double> vMaxDistArray(numCols, 0);

  std::vector<int> minValInRow(numRows, 0);
  std::vector<int> maxValInRow(numRows, 0);
  std::vector<int> minValInCol(numCols, 0);
  std::vector<int> maxValInCol(numCols, 0);

  for (int k = 0; k < numRows; k++) {
    minValInRow[k] = numCols;
    maxValInRow[k] = 0;
  }
  for (int col = 0; col < numCols; col++) {
    minValInCol[col] = numRows;
    maxValInCol[col] = 0;
  }

  // Note that we do just a single pass through the image to compute
  // both the horizontal and vertical min/max values.
  for (int row = 0 ; row < numRows; row++) {
    for (int col = 0; col < numCols; col++) {

      if (!is_valid(img(col,row))) continue;

      // Record the first and last valid column in each row
      if (col < minValInRow[row]) minValInRow[row] = col;
      if (col > maxValInRow[row]) maxValInRow[row] = col;

      // Record the first and last valid row in each column
      if (row < minValInCol[col]) minValInCol[col] = row;
      if (row > maxValInCol[col]) maxValInCol[col] = row;
    }
  }

  // For each row, record central column and the column width
  for (int row = 0; row < numRows; row++) {
    hCenterLine   [row] = (minValInRow[row] + maxValInRow[row])/2.0;
    hMaxDistArray [row] =  maxValInRow[row] - minValInRow[row];
    if (hMaxDistArray[row] < 0)
      hMaxDistArray[row]=0;
  }

  // For each row, record central column and the column width
  for (int col = 0 ; col < numCols; col++) {
    vCenterLine   [col] = (minValInCol[col] + maxValInCol[col])/2.0;
    vMaxDistArray [col] =  maxValInCol[col] - minValInCol[col];
    if (vMaxDistArray[col] < 0)
      vMaxDistArray[col]=0;
  }

  // Process the entire image
  vw::BBox2i output_bbox = vw::bounding_box(img);

  // Compute the weighting for each pixel in the image
  weights.set_size(output_bbox.width(), output_bbox.height());
  vw::fill(weights, 0);

  for (int row = output_bbox.min().y(); row < output_bbox.max().y(); row++) {
    for (int col = output_bbox.min().x(); col < output_bbox.max().x(); col++) {
      bool inner_row = ((row >= minValInCol[col]) && (row <= maxValInCol[col]));
      bool inner_col = ((col >= minValInRow[row]) && (col <= maxValInRow[row]));
      bool inner_pixel = inner_row && inner_col;
      vw::Vector2 pix(col, row);
      double new_weight = 0; // Invalid pixels usually get zero weight
      if (is_valid(img(col,row))) {
        double weight_h = computePlateauedWeights(pix, true,  hCenterLine, hMaxDistArray,
                                                   max_weight_val);
        double weight_v = computePlateauedWeights(pix, false, vCenterLine, vMaxDistArray,
                                                   max_weight_val);
        new_weight = weight_h*weight_v;
      } else { 
        // Invalid pixel
        new_weight = 0;
      }
      weights(col-output_bbox.min().x(), row-output_bbox.min().y()) = new_weight;
    }
  }
}

// Smooth step function using error function. Returns 0 at x=0, M at x=M,
// with smooth S-curve transition. Higher L gives flatter ends and steeper middle.
double erfSmoothStep(double x, double M, double L) {
  if (x <= 0) return 0;
  if (x >= M) return M;
  return 0.5*M*(1 + boost::math::erf (0.5*sqrt(M_PI) * (2*x*L/M - L)));
}

// One-dimensional squared-distance transform (Felzenszwalb and Huttenlocher).
// Given f, returns d[q] = min_p ((q-p)^2 + f[p]). Linear time.
static void dt1d(std::vector<double> const& f, std::vector<double> & d) {
  int n = (int)f.size();
  d.assign(n, 0.0);
  if (n == 0)
    return;
  std::vector<int> v(n, 0);
  std::vector<double> z(n + 1, 0.0);
  int k = 0;
  v[0] = 0;
  z[0] = -1e30;
  z[1] =  1e30;
  for (int q = 1; q < n; q++) {
    double s = ((f[q] + double(q)*q) - (f[v[k]] + double(v[k])*v[k]))
               / (2.0*q - 2.0*v[k]);
    while (s <= z[k]) {
      k--;
      s = ((f[q] + double(q)*q) - (f[v[k]] + double(v[k])*v[k]))
          / (2.0*q - 2.0*v[k]);
    }
    k++;
    v[k] = q;
    z[k] = s;
    z[k + 1] = 1e30;
  }
  k = 0;
  for (int q = 0; q < n; q++) {
    while (z[k + 1] < q)
      k++;
    double dd = double(q) - v[k];
    d[q] = dd*dd + f[v[k]];
  }
}

// Exact Euclidean distance to the nearest zero pixel of mask, clamped at
// max_dist. A zero pixel is a boundary seed. Isotropic, so no Manhattan
// faceting, and linear time. If seed_borders, the array frame is also a seed,
// so pixels fade toward the frame (as for plain border blending). If not, only
// mask zeros seed, so an edge with no seed beyond it does not fade.
void boundedEuclideanDist(vw::ImageView<int> const& mask, bool seed_borders,
                          double max_dist, vw::ImageView<double> & dist) {
  int cols = mask.cols(), rows = mask.rows();
  dist.set_size(cols, rows);
  const double INF = 1e18;
  vw::ImageView<double> g(cols, rows);
  for (int c = 0; c < cols; c++)
    for (int r = 0; r < rows; r++)
      g(c, r) = (mask(c, r) == 0) ? 0.0 : INF;

  if (seed_borders) {
    for (int c = 0; c < cols; c++) { g(c, 0) = 0.0; g(c, rows - 1) = 0.0; }
    for (int r = 0; r < rows; r++) { g(0, r) = 0.0; g(cols - 1, r) = 0.0; }
  }

  std::vector<double> f, d;
  // Transform along columns, then along rows (separable).
  f.resize(rows);
  for (int c = 0; c < cols; c++) {
    for (int r = 0; r < rows; r++) f[r] = g(c, r);
    dt1d(f, d);
    for (int r = 0; r < rows; r++) g(c, r) = d[r];
  }
  f.resize(cols);
  for (int r = 0; r < rows; r++) {
    for (int c = 0; c < cols; c++) f[c] = g(c, r);
    dt1d(f, d);
    for (int c = 0; c < cols; c++) g(c, r) = d[c];
  }

  double maxsq = max_dist*max_dist;
  for (int c = 0; c < cols; c++)
    for (int r = 0; r < rows; r++)
      dist(c, r) = sqrt(std::min(g(c, r), maxsq));
}

// Smoothstep of fifth order (Perlin). Zero at t<=0, one at t>=1, with zero first
// and second derivative at both ends. Gentle near the boundary, rounded at the
// plateau, with no free parameter.
double smootherStep(double t) {
  if (t <= 0.0) return 0.0;
  if (t >= 1.0) return 1.0;
  return t*t*t*(t*(t*6.0 - 15.0) + 10.0);
}

// Smooth blending weight: Euclidean distance to the nearest no-data, normalized
// by max_dist and shaped by a smootherstep. The data is padded by one pixel of
// no-data, so the weight fades at every edge (holes and the frame, like the
// grassfire weight) yet stops honestly short of zero one pixel in, so no valid
// pixel is dropped and there is no artificial floor.
void euclideanPlateauWeights(vw::ImageView<DoubleGrayA> const& dem,
                             double nodata_value, double max_dist,
                             vw::ImageView<double> & weights) {
  int cols = dem.cols(), rows = dem.rows();
  vw::ImageView<int> mask(cols + 2, rows + 2);
  for (int c = 0; c < cols + 2; c++)
    for (int r = 0; r < rows + 2; r++)
      mask(c, r) = 0;
  for (int c = 0; c < cols; c++)
    for (int r = 0; r < rows; r++)
      mask(c + 1, r + 1) = (dem(c, r)[0] != nodata_value) ? 1 : 0;

  vw::ImageView<double> dist;
  boundedEuclideanDist(mask, false, max_dist, dist);

  weights.set_size(cols, rows);
  for (int c = 0; c < cols; c++)
    for (int r = 0; r < rows; r++)
      weights(c, r) = (max_dist > 0) ? smootherStep(dist(c + 1, r + 1)/max_dist) : 0.0;
}

// Convert a projected-space bounding box to pixel coordinates with snapping.
// Transforms all 4 corners, rounds near-integer values (within tol) to integers,
// then floors/ceils to ensure integer pixel boundaries.
vw::BBox2 pointToPixelBboxSnapped(vw::GeoReference const& georef,
                                  vw::BBox2 const& point_bbox, double tol) {

  vw::BBox2 pix_box;
  vw::Vector2 corners[] = {point_bbox.min(), point_bbox.max(),
                           vw::Vector2(point_bbox.min().x(), point_bbox.max().y()),
                           vw::Vector2(point_bbox.max().x(), point_bbox.min().y())};
  for (int i = 0; i < 4; i++)
    pix_box.grow(georef.point_to_pixel(corners[i]));

  // Round values that are likely due to numerical error
  if (norm_2(pix_box.min() - round(pix_box.min())) < tol)
    pix_box.min() = round(pix_box.min());
  if (norm_2(pix_box.max() - round(pix_box.max())) < tol)
    pix_box.max() = round(pix_box.max());

  // Grow the box until the corners are integer
  pix_box.min() = floor(pix_box.min());
  pix_box.max() = ceil (pix_box.max());

  return pix_box;
}

// Read a georeference from a file and throw if not found.
vw::GeoReference readGeorefOrThrow(std::string const& file) {
  vw::GeoReference geo;
  bool is_good = vw::read_georeference(geo, file);
  if (!is_good)
    vw::vw_throw(vw::ArgumentErr() << "No georeference found in " << file << ".\n");
  return geo;
}

// A helper function to do interpolation. Will not interpolate when
// exactly on the grid. This does not interpolate when the weight is 0,
// as that suggests the DEM is no-data there. 
// TODO(oalexan1): This is awkward. Better use a masked DEM throughout.
DoubleGrayA interpDem(double x, double y,
                      vw::ImageView<DoubleGrayA> const& dem,
                      vw::ImageViewRef<DoubleGrayA> const& interp_dem,
                      double tol,
                      bool propagate_nodata) {

  DoubleGrayA pval;

  // Round to nearest integer location
  int i0 = round(x), j0 = round(y);
  if ((fabs(x-i0) < tol) && (fabs(y-j0) < tol) &&
      ((i0 >= 0) && (i0 <= dem.cols()-1) &&
        (j0 >= 0) && (j0 <= dem.rows()-1))) {

    // A lot of care is needed here. We are at an integer
    // pixel, save for numerical error. Just borrow pixel's
    // value, and don't interpolate. Interpolation can result
    // in invalid pixels if the current pixel is valid but its
    // neighbors are not. It can also make it appear is if the
    // current indices are out of bounds while in fact they
    // are barely so.
    pval = dem(i0, j0);

  } else { // We are not right on an integer pixel and we need to interpolate

    // Below must use x <= cols()-1 as x is double
    bool is_good = ((x >= 0) && (x <= dem.cols()-1) &&
        (y >= 0) && (y <= dem.rows()-1));
    if (!is_good) {
      pval.a() = 0; // Flag as nodata
      return pval; // Outside the loaded DEM bounds, skip to the next pixel
    }

    // If we have weights of 0, that means there are invalid pixels, so skip this point.
    int i0 = (int)floor(x), j0 = (int)floor(y);
    int i1 = (int)ceil(x),  j1 = (int)ceil(y);
    bool nodata = ((dem(i0, j0).a() == 0) || (dem(i1, j0).a() == 0) ||
                   (dem(i0, j1).a() == 0) || (dem(i1, j1).a() == 0));
    bool border = ((dem(i0, j0).a() <  0) || (dem(i1, j0).a() <  0) ||
                   (dem(i0, j1).a() <  0) || (dem(i1, j1).a() <  0));

    if (nodata || border) {
      pval.v() = 0;
      pval.a() = -1; // Flag as border

      if (propagate_nodata && !border)
        pval.a() = 0; // Flag as nodata

    } else
      pval = interp_dem(x, y); // Things checked out, do the interpolation.
  }

  return pval;
}

// Pixel and weight manipulation utilities

void invalidateByThreshold(double threshold, double nodata_value,
                           vw::ImageView<DoubleGrayA> & dem) {
  for (int col = 0; col < dem.cols(); col++) {
    for (int row = 0; row < dem.rows(); row++) {
      if (dem(col, row)[0] <= threshold)
        dem(col, row)[0] = nodata_value;
    }
  }
}

void invalidateNaN(double nodata_value,
                   vw::ImageView<DoubleGrayA> & dem) {
  for (int col = 0; col < dem.cols(); col++) {
    for (int row = 0; row < dem.rows(); row++) {
      if (std::isnan(dem(col, row)[0]))
        dem(col, row)[0] = nodata_value;
    }
  }
}

void setNoDataByWeight(double out_nodata_value,
                       vw::ImageView<double> & tile,
                       vw::ImageView<double> & weight) {
  for (int col = 0; col < weight.cols(); col++) {
    for (int row = 0; row < weight.rows(); row++) {
      if (weight(col, row) <= 0)
        tile(col, row) = out_nodata_value;
    }
  }
}

// Set the weight to zero where the tile is no-data
void setZeroWeightAtNoData(double out_nodata_value,
                           vw::ImageView<double> const& tile,
                           vw::ImageView<double> & weight) {
  for (int col = 0; col < weight.cols(); col++) {
    for (int row = 0; row < weight.rows(); row++) {
      if (tile(col, row) == out_nodata_value)
        weight(col, row) = 0.0;
    }
  }
}

void clampWeights(double bias, vw::ImageView<double> & weight) {
  for (int col = 0; col < weight.cols(); col++) {
    for (int row = 0; row < weight.rows(); row++) {
      weight(col, row) = std::min(weight(col, row), double(bias));
    }
  }
}

void raiseToPower(double exponent, vw::ImageView<double> & weight) {
  for (int col = 0; col < weight.cols(); col++) {
    for (int row = 0; row < weight.rows(); row++) {
      weight(col, row) = pow(weight(col, row), exponent);
    }
  }
}

void setWeightsAsAlphaChannel(vw::ImageView<double> const& weights,
                              vw::ImageView<DoubleGrayA>& dem) {
  for (int col = 0; col < dem.cols(); col++) {
    for (int row = 0; row < dem.rows(); row++) {
      dem(col, row).a() = weights(col, row);
    }
  }
}

void divideByWeight(vw::ImageView<double> & tile,
                    vw::ImageView<double> const& weights) {
  for (int c = 0; c < tile.cols(); c++) {
    for (int r = 0; r < tile.rows(); r++) {
      if (weights(c, r) > 0)
        tile(c, r) /= weights(c, r);
    }
  }
}

void demMosaicDatumCheck(std::vector<vw::GeoReference> const& georefs,
                         vw::GeoReference const& out_georef) {
  double out_major_axis = out_georef.datum().semi_major_axis();
  double out_minor_axis = out_georef.datum().semi_minor_axis();
  for (int i = 0; i < (int)georefs.size(); i++) {
    double this_major_axis = georefs[i].datum().semi_major_axis();
    double this_minor_axis = georefs[i].datum().semi_minor_axis();
    if (std::abs(this_major_axis - out_major_axis) > 0.1 ||
        std::abs(this_minor_axis - out_minor_axis) > 0.1 ||
        georefs[i].datum().meridian_offset() != out_georef.datum().meridian_offset()) {
      vw::vw_throw(vw::NoImplErr() << "Mosaicking of DEMs with differing datum radii "
               << " or meridian offsets is not implemented. Datums encountered:\n"
               << georefs[i].datum() << "\n"
               <<  out_georef.datum() << "\n");
    }
    if (georefs[i].datum().name() != out_georef.datum().name() &&
        this_major_axis == out_major_axis &&
        this_minor_axis == out_minor_axis &&
        georefs[i].datum().meridian_offset() == out_georef.datum().meridian_offset()) {
      vw::vw_out(vw::WarningMessage)
        << "Found DEMs with the same radii and meridian offsets, "
        << "but different names: "
        << georefs[i].datum().name() << " and "
        << out_georef.datum().name() << "\n";
    }
  }
}

void accumWeightedTiles(double out_nodata_value,
                        int save_dem_weight,
                        int dem_index,
                        vw::ImageView<double> const& tile_clip,
                        vw::ImageView<double> const& weight_clip,
                        // Outputs
                        vw::ImageView<double> & tile,
                        vw::ImageView<double> & weights,
                        vw::ImageView<double> & saved_weight) {

  for (int col = 0; col < weight_clip.cols(); col++) {
    for (int row = 0; row < weight_clip.rows(); row++) {

      double wt = weight_clip(col, row);
      if (wt <= 0)
        continue; // nothing to do

      // Initialize the tile
      if (tile(col, row) == out_nodata_value)
        tile(col, row) = 0;

      tile(col, row)    += wt*tile_clip(col, row);
      weights(col, row) += wt;

      if (dem_index == save_dem_weight)
        saved_weight(col, row) = wt;
    }
  }
}

void computeWeightedAverage(int save_dem_weight,
                            vw::ImageView<double> & tile,
                            vw::ImageView<double> & weights,
                            vw::ImageView<double> & saved_weight) {

  for (int col = 0; col < tile.cols(); col++) {
    for (int row = 0; row < weights.rows(); row++) {
      if (weights(col, row) > 0)
        tile(col, row) /= weights(col, row);

      if (save_dem_weight >= 0 && weights(col, row) > 0)
        saved_weight(col, row) /= weights(col, row);
    }
  }
}

void saveTileWeight(int dem_iter, vw::BBox2i const& bbox,
                    vw::ImageView<double> const& local_wts,
                    vw::GeoReference const& georef) {

  std::ostringstream os;
  os << "weights_" << dem_iter << "_" << bbox.min().x() << "_" << bbox.min().y()
     << ".tif";
  vw::vw_out() << "Writing: " << os.str() << "\n";
  bool has_georef = true, has_nodata = true;
  vw::block_write_gdal_image(os.str(), local_wts,
             has_georef, georef,
             has_nodata, -100,
             vw::GdalWriteOptions(),
             vw::TerminalProgressCallback("asp", ""));
}

} // end namespace asp
