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


#include <test/Helpers.h>
#include <asp/Core/PointUtils.h>

#include <vw/Image/ImageView.h>
#include <vw/Core/Exception.h>

using namespace vw;

namespace asp {

TEST(PointUtils, CsvConv) {
  
  // Needed for the Lola tests below.
  vw::GeoReference geo;
  geo.set_well_known_geogcs("D_MOON");
  
  // Check format parsing
  CsvConv conv;
  conv.parse_csv_format("2:file 5:lon 6:lat 7:height_above_datum", "");
  EXPECT_TRUE(conv.is_configured());
  
  // Check line reading
  bool is_first_line = false;
  bool success = false;
  std::string line = "1, name.jpg, 3, 4, 5, 6, 7, 8, 9";
  CsvConv::CsvRecord vals = conv.parse_csv_line(is_first_line, success, line);
  EXPECT_EQ("name.jpg", conv.file_from_csv(vals));
  Vector3 point = conv.csv_to_geodetic(vals, geo);
  EXPECT_EQ(5, vals.point_data[0]);
  EXPECT_EQ(6, vals.point_data[1]);
  EXPECT_EQ(7, vals.point_data[2]);

  // Check format parsing
  conv.parse_csv_format("1:file 8:y 4:x 2:z", "");
  EXPECT_TRUE(conv.is_configured());
  
  // Check line reading
  line = "name.tif, 2, 3, 4, 5, 6, 7, 8, 9";
  vals = conv.parse_csv_line(is_first_line, success, line);
  EXPECT_EQ("name.tif", conv.file_from_csv(vals));
  point = conv.csv_to_cartesian(vals, geo);
  EXPECT_EQ(4, point[0]); // x
  EXPECT_EQ(8, point[1]); // y
  EXPECT_EQ(2, point[2]); // z
  
  // Check the unsort function
  const double mean_lon = 45; // Should not affect test
  point = conv.cartesian_to_csv(point, geo, mean_lon);
  EXPECT_EQ(2, point[0]); // z
  EXPECT_EQ(4, point[1]); // x
  EXPECT_EQ(8, point[2]); // y
  
  
  // Check format parsing
  conv.parse_csv_format("1:file 12:lat 13:lon 14:height_above_datum", "");
  EXPECT_TRUE(conv.is_configured());   
    
  // Check line reading
  line = "2009_10_20_0778        778    228373.34782  -17.79782     2782345.669     -147696.005     1521956.201       10263.249      0.441      1.973    191.403    -75.22419715    -98.31170774       10263.249 740";
  vals = conv.parse_csv_line(is_first_line, success, line);
  EXPECT_EQ("2009_10_20_0778", conv.file_from_csv(vals));
  point = conv.csv_to_geodetic(vals, geo);
  EXPECT_EQ(-98.31170774,  point[0]); // lon
  EXPECT_EQ(-75.22419715,  point[1]); // lat
  EXPECT_EQ(10263.249,     point[2]); // height
  

  // Check format parsing
  conv.parse_csv_format("1:height_above_datum 3:lon 2:lat", "");
  EXPECT_TRUE(conv.is_configured());   


  // Check line reading
  line = "658.4780	69.3737799999999964,	310.0611559999999827,	"; // Formatting is pretty bad here!
  vals = conv.parse_csv_line(is_first_line, success, line);
  EXPECT_EQ("", conv.file_from_csv(vals));
  point = conv.csv_to_geodetic(vals, geo);
  EXPECT_EQ(310.0611559999999827, point[0]); // lon
  EXPECT_EQ(69.3737799999999964,  point[1]); // lat
  EXPECT_EQ(658.4780,             point[2]); // height


  // Check format parsing
  conv.parse_csv_format("4:lat 2:lon 3:radius_km", "");
  EXPECT_TRUE(conv.is_configured());   

  // There is some loss of precision in the radius to height conversion!
  const double delta = 0.0001;

  // Check line reading
  line = "2009-09-06T05:50:31.41569740	3.7773769	1735.898125	27.4985349	"; // Formatting is pretty bad here
  vals = conv.parse_csv_line(is_first_line, success, line);
  EXPECT_EQ("", conv.file_from_csv(vals));
  point = conv.csv_to_geodetic(vals, geo);
  EXPECT_NEAR(3.77738,    point[0], delta); // lon
  EXPECT_NEAR(27.4985,    point[1], delta); // lat
  EXPECT_NEAR(-1501.8749, point[2], delta); // height



  // Check format parsing
  conv.parse_csv_format("3:lat 2:radius_m 4:lon", "");
  EXPECT_TRUE(conv.is_configured());   

  // Check line reading
  line = "2009-09-06T05:50:31.41569740	1735898.125	27.4985349	3.7773769	"; // Formatting is pretty bad here!
  vals = conv.parse_csv_line(is_first_line, success, line);
  EXPECT_EQ("", conv.file_from_csv(vals));
  point = conv.csv_to_geodetic(vals, geo);
  EXPECT_NEAR(3.77738,    point[0], delta); // lon
  EXPECT_NEAR(27.4985,    point[1], delta); // lat
  EXPECT_NEAR(-1501.8749, point[2], delta); // height
  
}

// Open up an ascii style PCD file and make sure we can read all of the values from it.
TEST(PointUtils, PcdReader) {

  asp::PcdReader reader("sample_ascii.pcd");

  std::vector<vw::Vector3> values;
  values.push_back(Vector3(17.799999, -181.40001, 584.96973));
  values.push_back(Vector3(14.56,     -145.12001, 467.97577));
  values.push_back(Vector3(15.663157, -152.7579,  492.60608));
  values.push_back(Vector3(17.882353, -170.72942, 550.55975));
  values.push_back(Vector3(18.258823, -170.72942, 550.55975));
  values.push_back(Vector3(18.635294, -170.72942, 550.55975));
  values.push_back(Vector3(23.085714, -207.3143,  668.5368));
  values.push_back(Vector3(27.466667, -241.86668, 779.95966));
  values.push_back(Vector3(18.97143,  -206.85715, 668.5368));

  for (size_t i=0; i<values.size(); ++i) {  
    EXPECT_TRUE(reader.ReadNextPoint());
    EXPECT_VECTOR_NEAR(reader.GetPoint(), values[i], 1e-16);
  }
  EXPECT_FALSE(reader.ReadNextPoint());

}

// A small cloud of ECEF points at the given height above the datum. Some
// points are left as (0, 0, 0), which means no data.
vw::ImageView<vw::Vector3> makeCloud(vw::Datum const& datum, double height) {
  vw::ImageView<vw::Vector3> cloud(40, 30);
  for (int col = 0; col < cloud.cols(); col++) {
    for (int row = 0; row < cloud.rows(); row++) {
      if (col % 7 == 0)
        continue;
      vw::Vector3 llh(-111.0 + 0.001 * col, 39.0 + 0.001 * row, height);
      cloud(col, row) = datum.geodetic_to_cartesian(llh);
    }
  }
  return cloud;
}

TEST(PointUtils, GuessDatum) {
  vw::Datum datum;
  EXPECT_TRUE(asp::guessDatum(6378137.0 + 700000.0, datum));
  EXPECT_EQ(datum.name(), vw::Datum("WGS84").name());
  EXPECT_TRUE(asp::guessDatum(3396190.0 + 300000.0, datum));
  EXPECT_EQ(datum.name(), vw::Datum("D_MARS").name());
  EXPECT_TRUE(asp::guessDatum(1737400.0 + 50000.0, datum));
  EXPECT_EQ(datum.name(), vw::Datum("D_MOON").name());
  // A camera in a local frame, or far from all three bodies
  EXPECT_FALSE(asp::guessDatum(10.0, datum));
  EXPECT_FALSE(asp::guessDatum(5.0e+6, datum));
}

TEST(PointUtils, CheckCloudDatum) {
  vw::Datum wgs84("WGS84"), nad27("NAD27"), moon("D_MOON"), mars("D_MARS");

  // Datums of the same body pass
  vw::ImageView<vw::Vector3> earth = makeCloud(wgs84, 2000.0);
  EXPECT_NO_THROW(asp::checkCloudDatum(earth, wgs84));
  EXPECT_NO_THROW(asp::checkCloudDatum(earth, nad27));
  vw::ImageView<vw::Vector3> lunar = makeCloud(moon, -3000.0);
  EXPECT_NO_THROW(asp::checkCloudDatum(lunar, moon));

  // A datum of another body fails
  EXPECT_THROW(asp::checkCloudDatum(earth, moon), vw::ArgumentErr);
  EXPECT_THROW(asp::checkCloudDatum(earth, mars), vw::ArgumentErr);
  EXPECT_THROW(asp::checkCloudDatum(lunar, wgs84), vw::ArgumentErr);

  // A cloud in a local frame, or with no valid points, is not checked
  vw::ImageView<vw::Vector3> local(10, 10);
  for (int col = 0; col < local.cols(); col++)
    for (int row = 0; row < local.rows(); row++)
      local(col, row) = vw::Vector3(col + 1.0, row, 5.0);
  EXPECT_NO_THROW(asp::checkCloudDatum(local, moon));
  vw::ImageView<vw::Vector3> empty(10, 10);
  EXPECT_NO_THROW(asp::checkCloudDatum(empty, moon));
}

TEST(PointUtils, CsvParseGeoref) {
  vw::Datum moon("D_MOON"), nad83("NAD83");

  // An srs with no datum keeps the datum the caller set
  asp::CsvConv conv;
  conv.parse_csv_format("1:easting 2:northing 3:height_above_datum",
                        "+proj=stere +lat_0=-90 +lon_0=0");
  vw::GeoReference geo;
  geo.set_datum(moon);
  EXPECT_TRUE(conv.parse_georef(geo));
  EXPECT_TRUE(geo.is_projected());
  EXPECT_NEAR(geo.datum().semi_major_axis(), 1737400.0, 1e-6);
  EXPECT_NEAR(geo.datum().semi_minor_axis(), 1737400.0, 1e-6);

  // An srs with a datum uses it
  asp::CsvConv conv2;
  conv2.parse_csv_format("1:easting 2:northing 3:height_above_datum",
                         "+proj=utm +zone=12 +datum=NAD27 +units=m");
  vw::GeoReference geo2;
  geo2.set_datum(nad83);
  EXPECT_TRUE(conv2.parse_georef(geo2));
  EXPECT_NEAR(geo2.datum().semi_major_axis(), 6378206.4, 1e-6);
  EXPECT_NEAR(geo2.datum().semi_minor_axis(), 6356583.8, 1e-6);
}

} // namespace asp
