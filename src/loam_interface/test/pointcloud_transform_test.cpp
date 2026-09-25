#include "loam_interface/pointcloud_transform.hpp"

#include <cstdint>
#include <cstring>

#include "gtest/gtest.h"
#include "sensor_msgs/msg/point_cloud2.hpp"

namespace
{

void writeBigEndianFloat(uint8_t * data, float value)
{
  uint32_t bits;
  std::memcpy(&bits, &value, sizeof(bits));
  bits = loam_interface::pointcloud_transform::byteSwap32(bits);
  std::memcpy(data, &bits, sizeof(bits));
}

float readBigEndianFloat(const uint8_t * data)
{
  uint32_t bits;
  std::memcpy(&bits, data, sizeof(bits));
  bits = loam_interface::pointcloud_transform::byteSwap32(bits);
  float value;
  std::memcpy(&value, &bits, sizeof(value));
  return value;
}

TEST(PointCloudTransform, TransformsGeometryAndPreservesTrailingBytes)
{
  sensor_msgs::msg::PointCloud2 input;
  input.header.frame_id = "base";
  input.height = 1;
  input.width = 2;
  input.is_bigendian = false;
  input.point_step = 20;
  input.row_step = 40;
  sensor_msgs::msg::PointField fx, fy, fz, fdata;
  fx.name = "x";
  fx.offset = 0;
  fx.datatype = sensor_msgs::msg::PointField::FLOAT32;
  fx.count = 1;
  fy.name = "y";
  fy.offset = 4;
  fy.datatype = sensor_msgs::msg::PointField::FLOAT32;
  fy.count = 1;
  fz.name = "z";
  fz.offset = 8;
  fz.datatype = sensor_msgs::msg::PointField::FLOAT32;
  fz.count = 1;
  fdata.name = "data";
  fdata.offset = 12;
  fdata.datatype = sensor_msgs::msg::PointField::UINT32;
  fdata.count = 2;
  input.fields.push_back(fx);
  input.fields.push_back(fy);
  input.fields.push_back(fz);
  input.fields.push_back(fdata);
  input.data.resize(40);
  float p1[3] = {1.0f, 0.0f, 0.0f};
  float p2[3] = {0.0f, 1.0f, 0.0f};
  std::memcpy(&input.data[0], p1, 12);
  std::memcpy(&input.data[20], p2, 12);
  input.data[12] = 0xaa;
  input.data[13] = 0xbb;
  input.data[32] = 0xcc;
  input.data[33] = 0xdd;

  tf2::Transform transform;
  transform.setIdentity();
  transform.setOrigin(tf2::Vector3(10.0, 20.0, 30.0));
  sensor_msgs::msg::PointCloud2 output;
  ASSERT_TRUE(loam_interface::pointcloud_transform::transformPointCloudPreservingFields(
    input, "target", transform, output));
  EXPECT_EQ(output.header.frame_id, "target");
  EXPECT_EQ(output.data[12], 0xaa);
  EXPECT_EQ(output.data[13], 0xbb);
  EXPECT_EQ(output.data[32], 0xcc);
  EXPECT_EQ(output.data[33], 0xdd);
  float ox1, oy1, oz1, ox2, oy2, oz2;
  std::memcpy(&ox1, &output.data[0], 4);
  std::memcpy(&oy1, &output.data[4], 4);
  std::memcpy(&oz1, &output.data[8], 4);
  std::memcpy(&ox2, &output.data[20], 4);
  std::memcpy(&oy2, &output.data[24], 4);
  std::memcpy(&oz2, &output.data[28], 4);
  EXPECT_FLOAT_EQ(ox1, 11.0f);
  EXPECT_FLOAT_EQ(oy1, 20.0f);
  EXPECT_FLOAT_EQ(oz1, 30.0f);
  EXPECT_FLOAT_EQ(ox2, 10.0f);
  EXPECT_FLOAT_EQ(oy2, 21.0f);
  EXPECT_FLOAT_EQ(oz2, 30.0f);
}

TEST(PointCloudTransform, PreservesCustomFieldBytes)
{
  sensor_msgs::msg::PointCloud2 input;
  input.header.frame_id = "lidar_odom";
  input.height = 1;
  input.width = 1;
  input.is_bigendian = false;
  input.point_step = 16;
  input.row_step = 16;
  sensor_msgs::msg::PointField field_x;
  field_x.name = "x";
  field_x.offset = 0;
  field_x.datatype = sensor_msgs::msg::PointField::FLOAT32;
  field_x.count = 1;
  sensor_msgs::msg::PointField field_y;
  field_y.name = "y";
  field_y.offset = 4;
  field_y.datatype = sensor_msgs::msg::PointField::FLOAT32;
  field_y.count = 1;
  sensor_msgs::msg::PointField field_z;
  field_z.name = "z";
  field_z.offset = 8;
  field_z.datatype = sensor_msgs::msg::PointField::FLOAT32;
  field_z.count = 1;
  sensor_msgs::msg::PointField field_custom;
  field_custom.name = "custom_data";
  field_custom.offset = 12;
  field_custom.datatype = sensor_msgs::msg::PointField::UINT32;
  field_custom.count = 1;
  input.fields.push_back(field_x);
  input.fields.push_back(field_y);
  input.fields.push_back(field_z);
  input.fields.push_back(field_custom);
  input.data.resize(16);
  float xyz[3] = {1.0f, -2.0f, 0.5f};
  std::memcpy(input.data.data(), xyz, 12);
  uint32_t custom = 0xdeadbeef;
  std::memcpy(input.data.data() + 12, &custom, sizeof(custom));

  tf2::Transform transform;
  transform.setIdentity();
  transform.setOrigin(tf2::Vector3(1.0, -2.0, 0.5));
  sensor_msgs::msg::PointCloud2 output;
  ASSERT_TRUE(loam_interface::pointcloud_transform::transformPointCloudPreservingFields(
    input, "odom", transform, output));
  EXPECT_EQ(output.header.frame_id, "odom");
  ASSERT_EQ(output.data.size(), input.data.size());
  uint32_t output_custom;
  std::memcpy(&output_custom, output.data.data() + 12, sizeof(output_custom));
  EXPECT_EQ(output_custom, 0xdeadbeefU);
  float x, y, z;
  std::memcpy(&x, output.data.data(), sizeof(x));
  std::memcpy(&y, output.data.data() + 4, sizeof(y));
  std::memcpy(&z, output.data.data() + 8, sizeof(z));
  EXPECT_FLOAT_EQ(x, 2.0f);
  EXPECT_FLOAT_EQ(y, -4.0f);
  EXPECT_FLOAT_EQ(z, 1.0f);
}

TEST(PointCloudTransform, TransformsBigEndianGeometryWithoutTouchingCustomBytes)
{
  sensor_msgs::msg::PointCloud2 input;
  input.header.frame_id = "lidar_odom";
  input.height = 1;
  input.width = 1;
  input.is_bigendian = true;
  input.point_step = 16;
  input.row_step = 16;
  sensor_msgs::msg::PointField field_x, field_y, field_z, field_payload;
  field_x.name = "x";
  field_x.offset = 0;
  field_x.datatype = sensor_msgs::msg::PointField::FLOAT32;
  field_x.count = 1;
  field_y.name = "y";
  field_y.offset = 4;
  field_y.datatype = sensor_msgs::msg::PointField::FLOAT32;
  field_y.count = 1;
  field_z.name = "z";
  field_z.offset = 8;
  field_z.datatype = sensor_msgs::msg::PointField::FLOAT32;
  field_z.count = 1;
  field_payload.name = "payload";
  field_payload.offset = 12;
  field_payload.datatype = sensor_msgs::msg::PointField::UINT32;
  field_payload.count = 1;
  input.fields.push_back(field_x);
  input.fields.push_back(field_y);
  input.fields.push_back(field_z);
  input.fields.push_back(field_payload);
  input.data.resize(16);
  writeBigEndianFloat(input.data.data(), 1.0f);
  writeBigEndianFloat(input.data.data() + 4, 2.0f);
  writeBigEndianFloat(input.data.data() + 8, 3.0f);
  input.data[12] = 0xa1;
  input.data[13] = 0xb2;
  input.data[14] = 0xc3;
  input.data[15] = 0xd4;

  tf2::Transform transform;
  transform.setIdentity();
  transform.setOrigin(tf2::Vector3(-1.0, 0.5, 2.0));
  sensor_msgs::msg::PointCloud2 output;
  ASSERT_TRUE(loam_interface::pointcloud_transform::transformPointCloudPreservingFields(
    input, "odom", transform, output));
  EXPECT_TRUE(output.is_bigendian);
  EXPECT_EQ(output.data[12], 0xa1);
  EXPECT_EQ(output.data[13], 0xb2);
  EXPECT_EQ(output.data[14], 0xc3);
  EXPECT_EQ(output.data[15], 0xd4);
  EXPECT_FLOAT_EQ(readBigEndianFloat(output.data.data()), 0.0f);
  EXPECT_FLOAT_EQ(readBigEndianFloat(output.data.data() + 4), 2.5f);
  EXPECT_FLOAT_EQ(readBigEndianFloat(output.data.data() + 8), 5.0f);
}

TEST(PointCloudTransform, RejectsMissingOrMalformedGeometryFields)
{
  sensor_msgs::msg::PointCloud2 input;
  input.height = 1;
  input.width = 1;
  input.point_step = 12;
  input.row_step = 12;
  input.data.resize(12);
  sensor_msgs::msg::PointField field_x1, field_x2, field_z;
  field_x1.name = "x";
  field_x1.offset = 0;
  field_x1.datatype = sensor_msgs::msg::PointField::FLOAT32;
  field_x1.count = 1;
  field_x2.name = "x";
  field_x2.offset = 4;
  field_x2.datatype = sensor_msgs::msg::PointField::FLOAT32;
  field_x2.count = 1;
  field_z.name = "z";
  field_z.offset = 8;
  field_z.datatype = sensor_msgs::msg::PointField::FLOAT32;
  field_z.count = 1;
  input.fields.push_back(field_x1);
  input.fields.push_back(field_x2);
  input.fields.push_back(field_z);
  tf2::Transform transform;
  transform.setIdentity();
  sensor_msgs::msg::PointCloud2 output;
  EXPECT_FALSE(loam_interface::pointcloud_transform::transformPointCloudPreservingFields(
    input, "odom", transform, output));
}

}  // namespace
