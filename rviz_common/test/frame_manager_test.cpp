// Copyright (c) 2018, Bosch Software Innovations GmbH.
// All rights reserved.
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
//
//    * Redistributions of source code must retain the above copyright
//      notice, this list of conditions and the following disclaimer.
//
//    * Redistributions in binary form must reproduce the above copyright
//      notice, this list of conditions and the following disclaimer in the
//      documentation and/or other materials provided with the distribution.
//
//    * Neither the name of the copyright holder nor the names of its
//      contributors may be used to endorse or promote products derived from
//      this software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
// ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
// LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.


#include <gmock/gmock.h>

#include <memory>
#include <string>
#include <vector>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "rclcpp/clock.hpp"
#include "rclcpp/time.hpp"
#include "std_msgs/msg/header.hpp"

#include "../src/rviz_common/frame_manager.hpp"
#include "mock_frame_transformer.hpp"
#include "rviz_common/transformation/frame_transformer.hpp"
#include "rviz_common/transformation/tf2_helpers/tf2_conversion_helpers.hpp"

using namespace ::testing;  // NOLINT

class FrameManagerTestFixture : public testing::Test
{
public:
  FrameManagerTestFixture()
  {
    clock_ = std::make_shared<rclcpp::Clock>(RCL_ROS_TIME);
    frame_transformer_ = std::make_shared<MockFrameTransformer>();
    frame_manager_ = std::make_unique<rviz_common::FrameManager>(clock_, frame_transformer_);
  }

  std::unique_ptr<rviz_common::FrameManager> frame_manager_;
  std::shared_ptr<MockFrameTransformer> frame_transformer_;
  std::shared_ptr<rclcpp::Clock> clock_;
};


TEST_F(FrameManagerTestFixture, transform_uses_transform_of_transformer) {
  geometry_msgs::msg::PoseStamped dummy_pose;
  EXPECT_CALL(*frame_transformer_, transform(_, _)).WillOnce(Return(dummy_pose));

  geometry_msgs::msg::Pose pose;
  Ogre::Vector3 position;
  Ogre::Quaternion orientation;
  frame_manager_->transform(
    "any_frame", rclcpp::Time(0, 0, clock_->get_clock_type()), pose, position, orientation);
}

TEST_F(FrameManagerTestFixture, getTransform_preserves_full_precision_transform) {
  frame_manager_->setFixedFrame("enu");

  std_msgs::msg::Header header;
  header.frame_id = "ecef";
  header.stamp.sec = 123;
  header.stamp.nanosec = 456;

  geometry_msgs::msg::TransformStamped expected;
  expected.header.frame_id = "enu";
  expected.child_frame_id = "ecef";
  expected.transform.translation.x = 1.1641532182693481e-10;
  expected.transform.translation.y = 21056.147512342082;
  expected.transform.translation.z = -6365868.907863072;
  expected.transform.rotation.x = -0.20915804895646994;
  expected.transform.rotation.y = -0.2698286742767947;
  expected.transform.rotation.z = -0.7428707201658942;
  expected.transform.rotation.w = 0.5758372080848514;

  const auto expected_time = rclcpp::Time(header.stamp, RCL_ROS_TIME);
  EXPECT_CALL(
    *frame_transformer_,
    lookupTransform(
      std::string("enu"), std::string("ecef"),
      rviz_common::transformation::tf2_helpers::toTf2TimePoint(expected_time)))
  .WillOnce(Return(expected));
  EXPECT_CALL(*frame_transformer_, transform(_, _)).Times(0);

  geometry_msgs::msg::TransformStamped actual;
  EXPECT_TRUE(frame_manager_->getTransform(header, actual));
  EXPECT_DOUBLE_EQ(
    actual.transform.translation.x, expected.transform.translation.x);
  EXPECT_DOUBLE_EQ(
    actual.transform.translation.y, expected.transform.translation.y);
  EXPECT_DOUBLE_EQ(
    actual.transform.translation.z, expected.transform.translation.z);
  EXPECT_DOUBLE_EQ(
    actual.transform.rotation.x, expected.transform.rotation.x);
  EXPECT_DOUBLE_EQ(
    actual.transform.rotation.y, expected.transform.rotation.y);
  EXPECT_DOUBLE_EQ(
    actual.transform.rotation.z, expected.transform.rotation.z);
  EXPECT_DOUBLE_EQ(
    actual.transform.rotation.w, expected.transform.rotation.w);
}

TEST_F(FrameManagerTestFixture, getTransform_strips_leading_slashes) {
  frame_manager_->setFixedFrame("/enu");
  const auto time = rclcpp::Time(123, 456, clock_->get_clock_type());

  EXPECT_CALL(
    *frame_transformer_,
    lookupTransform(
      std::string("enu"), std::string("ecef"),
      rviz_common::transformation::tf2_helpers::toTf2TimePoint(time)))
  .WillOnce(Return(geometry_msgs::msg::TransformStamped()));

  geometry_msgs::msg::TransformStamped transform;
  EXPECT_TRUE(frame_manager_->getTransform("/ecef", time, transform));
}

TEST_F(FrameManagerTestFixture, getTransform_applies_exact_time_sync) {
  frame_manager_->setFixedFrame("enu");
  frame_manager_->setSyncMode(rviz_common::FrameManager::SyncExact);
  const auto sync_time = rclcpp::Time(789, 1011, clock_->get_clock_type());
  frame_manager_->syncTime(sync_time);
  const auto zero_time = rclcpp::Time(0, 0, clock_->get_clock_type());

  EXPECT_CALL(
    *frame_transformer_,
    lookupTransform(
      std::string("enu"), std::string("ecef"),
      rviz_common::transformation::tf2_helpers::toTf2TimePoint(sync_time)))
  .WillOnce(Return(geometry_msgs::msg::TransformStamped()));

  geometry_msgs::msg::TransformStamped transform;
  EXPECT_TRUE(frame_manager_->getTransform("ecef", zero_time, transform));
}

TEST_F(FrameManagerTestFixture, getTransform_returns_false_when_lookup_fails) {
  frame_manager_->setFixedFrame("enu");
  const auto time = rclcpp::Time(123, 456, clock_->get_clock_type());

  EXPECT_CALL(
    *frame_transformer_,
    lookupTransform(
      std::string("enu"), std::string("missing"),
      rviz_common::transformation::tf2_helpers::toTf2TimePoint(time)))
  .WillOnce(Throw(rviz_common::transformation::FrameTransformerException("missing frame")));

  geometry_msgs::msg::TransformStamped transform;
  transform.transform.translation.x = 42.0;
  EXPECT_FALSE(frame_manager_->getTransform("missing", time, transform));
  EXPECT_DOUBLE_EQ(transform.transform.translation.x, 0.0);
}

TEST_F(FrameManagerTestFixture, getTransform_returns_false_without_fixed_frame) {
  const auto time = rclcpp::Time(123, 456, clock_->get_clock_type());
  EXPECT_CALL(*frame_transformer_, lookupTransform(_, _, _)).Times(0);

  geometry_msgs::msg::TransformStamped transform;
  EXPECT_FALSE(frame_manager_->getTransform("ecef", time, transform));
}

TEST_F(FrameManagerTestFixture, lastAvailableTransform_used_when_using_sync_approx) {
  geometry_msgs::msg::PoseStamped dummy_pose;
  EXPECT_CALL(*frame_transformer_, canTransform(_, _, _, _)).WillOnce(Return(true));
  EXPECT_CALL(*frame_transformer_, transform(_, _)).WillOnce(Return(dummy_pose));  // NOLINT

  frame_manager_->setSyncMode(rviz_common::FrameManager::SyncApprox);
  geometry_msgs::msg::Pose pose;
  Ogre::Vector3 position;
  Ogre::Quaternion orientation;
  frame_manager_->transform(
    "any_frame", rclcpp::Time(0, 0, clock_->get_clock_type()), pose, position, orientation);
}

TEST_F(FrameManagerTestFixture, getAllFrameNames_uses_transformer_method) {
  std::vector<std::string> frame_names = {"test_frame"};
  EXPECT_CALL(*frame_transformer_, getAllFrameNames()).WillOnce(Return(frame_names));

  auto frames = frame_manager_->getAllFrameNames();
  ASSERT_THAT(frames, SizeIs(1));
  EXPECT_THAT(frames[0], Eq(frame_names[0]));
}

TEST_F(FrameManagerTestFixture, transformHasProblems_uses_transformer_method) {
  std::string source_frame_name = "test_frame";
  EXPECT_CALL(
    *frame_transformer_, canTransform(_, source_frame_name, _, _)).WillOnce(Return(true));

  std::string error;
  EXPECT_FALSE(
    frame_manager_->transformHasProblems(
      source_frame_name, rclcpp::Time(0, 0, clock_->get_clock_type()), error));
}

TEST_F(FrameManagerTestFixture, frameHasProblems_uses_transformer_method) {
  std::string frame_name = "test_frame";
  EXPECT_CALL(*frame_transformer_, frameHasProblems(frame_name, _)).WillOnce(Return(true));

  std::string error;
  EXPECT_TRUE(frame_manager_->frameHasProblems(frame_name, error));
}
