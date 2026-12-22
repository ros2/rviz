// Copyright (c) 2026, Open Source Robotics Foundation, Inc.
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
#include <vector>

#include <QApplication>  // NOLINT

#include "rclcpp/clock.hpp"
#include "rclcpp/utilities.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"

#include "rviz_common/ros_integration/ros_client_abstraction.hpp"
#include "rviz_common/transformation/transformation_manager.hpp"

#include "rviz_default_plugins/displays/laser_scan/laser_scan_display.hpp"

#include "../display_test_fixture.hpp"

using namespace ::testing;  // NOLINT

class LaserScanDisplayForTest : public rviz_default_plugins::displays::LaserScanDisplay
{
public:
  using LaserScanDisplay::processMessage;

  rclcpp::Duration filterTolerance() const {return filter_tolerance_;}
  bool hasTfFilter() const {return tf_filter_ != nullptr;}
};

class LaserScanDisplayTestFixture : public DisplayTestFixture
{
public:
  static void SetUpTestCase()
  {
    DisplayTestFixture::SetUpTestCase();
    ros_client_abstraction_ =
      std::make_unique<rviz_common::ros_integration::RosClientAbstraction>();
    int argc = 1;
    const auto arg0 = "laser_scan_display_test";
    char * argv0 = const_cast<char *>(arg0);
    char ** argv = &argv0;
    rviz_ros_node_ = ros_client_abstraction_->init(argc, argv, "rviz", false);
    transformation_manager_ =
      std::make_unique<rviz_common::transformation::TransformationManager>(
      rviz_ros_node_, std::make_shared<rclcpp::Clock>());
  }

  static void TearDownTestCase()
  {
    transformation_manager_.reset();
    ros_client_abstraction_.reset();
    rclcpp::shutdown();
    DisplayTestFixture::TearDownTestCase();
  }

  LaserScanDisplayTestFixture()
  {
    ON_CALL(*context_, getTransformationManager())
    .WillByDefault(Return(transformation_manager_.get()));
    ON_CALL(*context_, getRosNodeAbstraction()).WillByDefault([]() {return rviz_ros_node_;});
    ON_CALL(*frame_manager_, getTransformer())
    .WillByDefault([]() {return transformation_manager_->getCurrentTransformer();});
  }

  static rviz_common::ros_integration::RosNodeAbstractionIface::WeakPtr rviz_ros_node_;
  static std::unique_ptr<rviz_common::ros_integration::RosClientAbstractionIface>
  ros_client_abstraction_;
  static std::unique_ptr<rviz_common::transformation::TransformationManager>
  transformation_manager_;
};

rviz_common::ros_integration::RosNodeAbstractionIface::WeakPtr
LaserScanDisplayTestFixture::rviz_ros_node_;
std::unique_ptr<rviz_common::ros_integration::RosClientAbstractionIface>
LaserScanDisplayTestFixture::ros_client_abstraction_ = nullptr;
std::unique_ptr<rviz_common::transformation::TransformationManager>
LaserScanDisplayTestFixture::transformation_manager_ = nullptr;

sensor_msgs::msg::LaserScan::ConstSharedPtr createScan(size_t num_ranges, float time_increment)
{
  auto scan = std::make_shared<sensor_msgs::msg::LaserScan>();
  scan->header.frame_id = "laser";
  scan->angle_min = 0.0f;
  scan->angle_max = 1.0f;
  scan->angle_increment = 1.0f / static_cast<float>(num_ranges - 1);
  scan->time_increment = time_increment;
  scan->range_min = 0.0f;
  scan->range_max = 10.0f;
  scan->ranges = std::vector<float>(num_ranges, 1.0f);
  return scan;
}

TEST_F(LaserScanDisplayTestFixture, resubscribing_applies_the_scan_tolerance_to_the_new_tf_filter) {
  LaserScanDisplayForTest display;
  display.initialize(context_.get());
  display.setTopic("/laser_scan_display_test/scan", "sensor_msgs/msg/LaserScan");
  display.setEnabled(true);
  ASSERT_TRUE(display.hasTfFilter());

  // 5 ranges, 0.25 s apart: the tf filter needs a tolerance of 1 s for this scan.
  const auto scan = createScan(5, 0.25f);
  const rclcpp::Duration scan_tolerance = rclcpp::Duration::from_seconds(1.0);
  display.processMessage(scan);
  EXPECT_EQ(display.filterTolerance(), scan_tolerance);

  // Re-enabling the display creates a new tf filter, which starts without any tolerance.
  display.setEnabled(false);
  display.setEnabled(true);
  ASSERT_TRUE(display.hasTfFilter());
  EXPECT_EQ(display.filterTolerance(), rclcpp::Duration(0, 0));

  // The next scan must set its tolerance on the new filter again.
  display.processMessage(scan);
  EXPECT_EQ(display.filterTolerance(), scan_tolerance);
}

int main(int argc, char ** argv)
{
  QApplication app(argc, argv);
  InitGoogleMock(&argc, argv);
  return RUN_ALL_TESTS();
}
