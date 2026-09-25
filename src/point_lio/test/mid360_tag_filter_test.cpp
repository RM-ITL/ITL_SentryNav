#include <gtest/gtest.h>

#include <array>
#include <stdexcept>
#include <string>
#include <vector>

#include "preprocess.h"

namespace
{
using CustomMsg = livox_ros_driver2::msg::CustomMsg;

CustomMsg::SharedPtr make_cloud(const std::vector<std::uint8_t> & tags)
{
  auto msg = std::make_shared<CustomMsg>();
  msg->header.stamp.sec = 12;
  msg->header.frame_id = "mid360_frame";
  msg->timebase = 12000000000ULL;
  // Both existing Livox paths skip raw point zero.
  msg->points.emplace_back();
  for (const auto tag : tags) {
    livox_ros_driver2::msg::CustomPoint point;
    const auto index = msg->points.size();
    point.x = static_cast<float>(index + 1);
    point.y = 0.2F;
    point.z = -0.3F;
    point.tag = tag;
    point.line = index % 4;
    point.reflectivity = tag;
    point.offset_time = index * 1000000U;
    msg->points.push_back(point);
  }
  msg->point_num = msg->points.size();
  return msg;
}

void configure(Preprocess & filter, const std::string & policy, int stride = 1)
{
  filter.set(false, AVIA, 0.5, stride);
  filter.N_SCANS = 4;
  filter.set_mid360_tag_filter(policy);
}

void expect_original_point(const PointType & point, const CustomMsg & msg, size_t index)
{
  const auto & raw = msg.points[index];
  EXPECT_FLOAT_EQ(point.x, raw.x);
  EXPECT_FLOAT_EQ(point.y, raw.y);
  EXPECT_FLOAT_EQ(point.z, raw.z);
  EXPECT_FLOAT_EQ(point.intensity, raw.reflectivity);
  EXPECT_FLOAT_EQ(point.curvature, raw.offset_time / 1000000.0F);
}
}  // namespace

TEST(Mid360TagFilter, AllByteValuesFollowQualityGroupsInBothLivoxPaths)
{
  // The extra good point is the cut-frame path's existing discarded first point.
  std::vector<std::uint8_t> tags{0x00};
  for (int tag = 0; tag <= 255; ++tag) {tags.push_back(tag);}
  const auto msg = make_cloud(tags);
  const auto before = *msg;
  for (const std::string policy : {"legacy", "reject_adhesion", "strict"}) {
    SCOPED_TRACE(policy);
    std::vector<size_t> expected;
    for (int tag = 0; tag <= 255; ++tag) {
      // Independent interpretation: 0/1/2/3 = good/medium/poor/reserved.
      const int adhesion = tag % 4;
      const int particles = (tag / 4) % 4;
      const int other = (tag / 16) % 4;
      const bool good = policy == "strict" ?
        (adhesion == 0 && particles == 0 && other == 0) :
        (other < 2 && (policy == "legacy" || adhesion != 2));
      if (good) {expected.push_back(tag + 2);}
    }
    const size_t count = policy == "strict" ? 4U : policy == "legacy" ? 128U : 96U;
    ASSERT_EQ(expected.size(), count);

    Preprocess filter;
    configure(filter, policy);
    PointCloudXYZI::Ptr output(new PointCloudXYZI);
    filter.process(msg, output);
    ASSERT_EQ(output->size(), expected.size() + 1);
    for (size_t i = 0; i < expected.size(); ++i) {
      expect_original_point(output->points[i + 1], *msg, expected[i]);
    }

    std::deque<PointCloudXYZI::Ptr> cuts;
    std::deque<double> times;
    filter.process_cut_frame_livox(msg, cuts, times, 2, 10);
    ASSERT_EQ(cuts.size(), 2U);
    ASSERT_EQ(cuts.size(), times.size());
    size_t cursor = 0;
    for (size_t c = 0; c < cuts.size(); ++c) {
      for (const auto & point : cuts[c]->points) {
        ASSERT_LT(cursor, expected.size());
        const auto & raw = msg->points[expected[cursor++]];
        EXPECT_FLOAT_EQ(point.x, raw.x);
        EXPECT_FLOAT_EQ(point.intensity, raw.reflectivity);
        EXPECT_NEAR(times[c] + point.curvature, 12000.0 + raw.offset_time / 1e6, 1e-5);
      }
    }
    EXPECT_EQ(cursor, expected.size());
  }
  EXPECT_EQ(*msg, before);
}

TEST(Mid360TagFilter, QualityAndLineGatePrecedeStrideAndKeepMeasurementTimes)
{
  const auto msg = make_cloud({0x00, 0x02, 0x10, 0x12, 0x40, 0x01, 0x80, 0x20, 0xC0, 0x00});
  const auto before = *msg;
  const std::array<std::string, 3> policies{{"legacy", "reject_adhesion", "strict"}};
  const std::array<std::vector<size_t>, 3> expected{{{2, 4, 6, 9}, {3, 6, 9}, {5, 9}}};
  for (size_t p = 0; p < policies.size(); ++p) {
    SCOPED_TRACE(policies[p]);
    Preprocess filter;
    configure(filter, policies[p], 2);
    PointCloudXYZI::Ptr output(new PointCloudXYZI);
    filter.process(msg, output);
    ASSERT_EQ(output->size(), expected[p].size());
    for (size_t i = 0; i < output->size(); ++i) {
      expect_original_point(output->points[i], *msg, expected[p][i]);
    }
  }
  EXPECT_EQ(*msg, before);

  msg->points[5].line = 4;  // Out of the configured 4 scan lines; must not count toward stride.
  Preprocess filter;
  configure(filter, "strict", 2);
  PointCloudXYZI::Ptr output(new PointCloudXYZI);
  filter.process(msg, output);
  ASSERT_EQ(output->size(), 2U);
  expect_original_point(output->points[0], *msg, 7);
  expect_original_point(output->points[1], *msg, 10);
}

TEST(Mid360TagFilter, EmptyAndFullyRejectedScansDoNotReusePreviousPoints)
{
  Preprocess filter;
  configure(filter, "strict");
  PointCloudXYZI::Ptr output(new PointCloudXYZI);
  filter.process(make_cloud({0x00, 0x40}), output);
  ASSERT_EQ(output->size(), 2U);
  for (auto msg : {make_cloud({0x02, 0x10, 0x12}), make_cloud({})}) {
    filter.process(msg, output);
    EXPECT_TRUE(output->empty());
    std::deque<PointCloudXYZI::Ptr> cuts;
    std::deque<double> times;
    filter.process_cut_frame_livox(msg, cuts, times, 2, 10);
    EXPECT_TRUE(cuts.empty());
    EXPECT_TRUE(times.empty());
  }
}

TEST(Mid360TagFilter, DefaultAndExplicitLegacyRestoreExistingSelection)
{
  Preprocess filter;
  filter.set(false, AVIA, 0.5, 1);
  filter.N_SCANS = 4;
  const auto msg = make_cloud({0x00, 0x02, 0x10, 0x12, 0x20});
  PointCloudXYZI::Ptr baseline(new PointCloudXYZI);
  filter.process(msg, baseline);
  ASSERT_EQ(baseline->size(), 4U);
  configure(filter, "strict");
  PointCloudXYZI::Ptr output(new PointCloudXYZI);
  filter.process(msg, output);
  ASSERT_EQ(output->size(), 1U);
  EXPECT_THROW(filter.set_mid360_tag_filter("strcit"), std::invalid_argument);
  configure(filter, "legacy");
  filter.process(msg, output);
  ASSERT_EQ(output->size(), baseline->size());
  for (size_t i = 0; i < output->size(); ++i) {
    expect_original_point(output->points[i], *msg, i + 1);
  }
}
