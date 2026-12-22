#include <cstdint>
#include <cstring>
#include <limits>
#include <string>
#include <vector>

#include <gtest/gtest.h>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>

#include "mpc_controller/node/path_conversion.h"

namespace {

using sensor_msgs::msg::PointCloud2;
using sensor_msgs::msg::PointField;

PointField makeField(const std::string& name, const std::uint32_t offset,
                     const std::uint8_t datatype = PointField::FLOAT32,
                     const std::uint32_t count = 1) {
  PointField field;
  field.name = name;
  field.offset = offset;
  field.datatype = datatype;
  field.count = count;
  return field;
}

// x, y, z FLOAT32 at offsets 0, 4, 8: the layout pcl::toROSMsg writes for
// pcl::PointXYZ (point_step 16).
std::vector<PointField> xyzFields() {
  return {makeField("x", 0), makeField("y", 4), makeField("z", 8)};
}

// Cloud of the given geometry whose data (height * row_step bytes) is filled
// with 0xFF, a NaN pattern for floats.
PointCloud2 makeCloud(const std::uint32_t height, const std::uint32_t width,
                      const std::uint32_t point_step, const std::uint32_t row_step,
                      const std::vector<PointField>& fields) {
  PointCloud2 cloud;
  cloud.header.frame_id = "map";
  cloud.height = height;
  cloud.width = width;
  cloud.fields = fields;
  cloud.is_bigendian = false;
  cloud.point_step = point_step;
  cloud.row_step = row_step;
  cloud.is_dense = true;
  cloud.data.assign(static_cast<std::size_t>(height) * row_step, 0xFF);
  return cloud;
}

void setFloat(PointCloud2& cloud, const std::size_t byte_offset, const float value) {
  std::memcpy(&cloud.data[byte_offset], &value, sizeof(float));
}

// Writes (x, y, 0) at row r, column c of a cloud with the xyzFields() layout.
void setPoint(PointCloud2& cloud, const std::uint32_t r, const std::uint32_t c, const float x,
              const float y) {
  const std::size_t base = static_cast<std::size_t>(r) * cloud.row_step +
                           static_cast<std::size_t>(c) * cloud.point_step;
  setFloat(cloud, base + 0, x);
  setFloat(cloud, base + 4, y);
  setFloat(cloud, base + 8, 0.0F);
}

// 2 x 3 cloud with point (r, c) = (10 r + c + 0.5, -(10 r + c)).
PointCloud2 makeOrganizedCloud(const std::uint32_t row_step) {
  PointCloud2 cloud = makeCloud(2, 3, 16, row_step, xyzFields());
  for (std::uint32_t r = 0; r < 2; ++r) {
    for (std::uint32_t c = 0; c < 3; ++c) {
      setPoint(cloud, r, c, static_cast<float>(10 * r + c) + 0.5F,
               -static_cast<float>(10 * r + c));
    }
  }
  return cloud;
}

void expectOrganizedValues(const mpc_controller::PathParseResult& result) {
  ASSERT_TRUE(result.ok) << result.error;
  EXPECT_TRUE(result.error.empty());
  EXPECT_EQ(result.x, (std::vector<double>{0.5, 1.5, 2.5, 10.5, 11.5, 12.5}));
  EXPECT_EQ(result.y, (std::vector<double>{-0.0, -1.0, -2.0, -10.0, -11.0, -12.0}));
}

void expectRejected(const mpc_controller::PathParseResult& result, const std::string& reason) {
  EXPECT_FALSE(result.ok);
  EXPECT_TRUE(result.x.empty());
  EXPECT_TRUE(result.y.empty());
  EXPECT_NE(result.error.find(reason), std::string::npos)
      << "error '" << result.error << "' does not contain '" << reason << "'";
}

TEST(PathFromCloud, ReadsPclStylePointXyzBitExact) {
  const std::vector<float> xs = {0.1F, -2.75F, 1e-3F, 12345.678F};
  const std::vector<float> ys = {-0.3F, 7.25F, -1e5F, 0.2F};
  PointCloud2 cloud = makeCloud(1, 4, 16, 4 * 16, xyzFields());
  for (std::uint32_t c = 0; c < 4; ++c) {
    setPoint(cloud, 0, c, xs[c], ys[c]);
  }

  const mpc_controller::PathParseResult result = mpc_controller::pathFromCloud(cloud);
  ASSERT_TRUE(result.ok) << result.error;
  ASSERT_EQ(result.x.size(), 4u);
  ASSERT_EQ(result.y.size(), 4u);
  for (std::size_t i = 0; i < 4; ++i) {
    EXPECT_EQ(result.x[i], static_cast<double>(xs[i]));
    EXPECT_EQ(result.y[i], static_cast<double>(ys[i]));
  }
}

TEST(PathFromCloud, ReadsOrganizedCloudInRowMajorOrder) {
  expectOrganizedValues(mpc_controller::pathFromCloud(makeOrganizedCloud(3 * 16)));
}

TEST(PathFromCloud, SkipsRowPadding) {
  // 8 bytes of 0xFF (NaN if read as a float) after every row.
  const PointCloud2 cloud = makeOrganizedCloud(3 * 16 + 8);
  ASSERT_EQ(cloud.data.size(), 2u * 56u);
  EXPECT_EQ(cloud.data[48], 0xFF);
  expectOrganizedValues(mpc_controller::pathFromCloud(cloud));
}

TEST(PathFromCloud, AcceptsFieldCountZero) {
  PointCloud2 cloud = makeOrganizedCloud(3 * 16);
  cloud.fields[0].count = 0;
  cloud.fields[1].count = 0;
  expectOrganizedValues(mpc_controller::pathFromCloud(cloud));
}

TEST(PathFromCloud, RejectsMissingField) {
  PointCloud2 cloud = makeOrganizedCloud(3 * 16);
  cloud.fields = {makeField("x", 0), makeField("z", 8)};
  expectRejected(mpc_controller::pathFromCloud(cloud), "missing field 'y'");

  cloud.fields = {makeField("y", 4), makeField("z", 8)};
  expectRejected(mpc_controller::pathFromCloud(cloud), "missing field 'x'");
}

TEST(PathFromCloud, RejectsNonFloat32Field) {
  PointCloud2 cloud = makeOrganizedCloud(3 * 16);
  cloud.fields[0].datatype = PointField::FLOAT64;
  expectRejected(mpc_controller::pathFromCloud(cloud),
                 "field 'x' has datatype 8, expected FLOAT32 (7)");
}

TEST(PathFromCloud, RejectsFieldCountAboveOne) {
  PointCloud2 cloud = makeOrganizedCloud(3 * 16);
  cloud.fields[0].count = 3;
  expectRejected(mpc_controller::pathFromCloud(cloud), "field 'x' has count 3, expected 0 or 1");
}

TEST(PathFromCloud, RejectsFieldOutsidePointStep) {
  PointCloud2 cloud = makeOrganizedCloud(3 * 16);
  cloud.fields[0].offset = 14;
  expectRejected(mpc_controller::pathFromCloud(cloud),
                 "field 'x' at offset 14 does not fit in point_step 16");
}

TEST(PathFromCloud, RejectsRowStepSmallerThanRow) {
  PointCloud2 cloud = makeOrganizedCloud(3 * 16);
  cloud.row_step = 47;
  expectRejected(mpc_controller::pathFromCloud(cloud),
                 "row_step 47 is smaller than width * point_step = 48");
}

TEST(PathFromCloud, RejectsTruncatedData) {
  PointCloud2 cloud = makeOrganizedCloud(3 * 16);
  cloud.data.pop_back();
  ASSERT_EQ(cloud.data.size(), 95u);
  expectRejected(mpc_controller::pathFromCloud(cloud),
                 "truncated data: 95 bytes, expected at least 96");
}

TEST(PathFromCloud, RejectsNonFinitePoint) {
  PointCloud2 cloud = makeOrganizedCloud(3 * 16);
  setPoint(cloud, 1, 1, std::numeric_limits<float>::quiet_NaN(), -11.0F);
  expectRejected(mpc_controller::pathFromCloud(cloud), "non-finite point at index 4");

  cloud = makeOrganizedCloud(3 * 16);
  setPoint(cloud, 0, 2, 2.5F, std::numeric_limits<float>::infinity());
  expectRejected(mpc_controller::pathFromCloud(cloud), "non-finite point at index 2");
}

TEST(PathFromCloud, RejectsEmptyCloud) {
  // An empty cloud is reported as "empty" before any field check.
  const PointCloud2 no_fields = makeCloud(1, 0, 0, 0, {});
  const mpc_controller::PathParseResult result = mpc_controller::pathFromCloud(no_fields);
  expectRejected(result, "empty");
  EXPECT_EQ(result.error, "empty");
  EXPECT_EQ(result.error, mpc_controller::kEmptyCloudError);

  const PointCloud2 no_rows = makeCloud(0, 3, 16, 48, xyzFields());
  EXPECT_EQ(mpc_controller::pathFromCloud(no_rows).error, "empty");
  EXPECT_EQ(mpc_controller::pathFromCloud(PointCloud2()).error, "empty");
}

TEST(StripLeadingSlashes, RemovesAllLeadingSlashes) {
  EXPECT_EQ(mpc_controller::stripLeadingSlashes("/odom"), "odom");
  EXPECT_EQ(mpc_controller::stripLeadingSlashes("odom"), "odom");
  EXPECT_EQ(mpc_controller::stripLeadingSlashes("//map"), "map");
  EXPECT_EQ(mpc_controller::stripLeadingSlashes("/"), "");
  EXPECT_EQ(mpc_controller::stripLeadingSlashes(""), "");
  EXPECT_EQ(mpc_controller::stripLeadingSlashes("/a/b"), "a/b");
}

}  // namespace
