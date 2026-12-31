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

#include <OgreEntity.h>
#include <OgreMesh.h>
#include <OgreManualObject.h>

#include "geometry_msgs/msg/pose.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "visualization_msgs/msg/marker.hpp"
#include "rclcpp/clock.hpp"

#include "rviz_rendering/objects/arrow.hpp"
#include "rviz_rendering/objects/shape.hpp"
#include "../../scene_graph_introspection.hpp"

#include "rviz_default_plugins/displays/path/path_display.hpp"

#include "../display_test_fixture.hpp"

using namespace ::testing;  // NOLINT

class PathTestFixture : public DisplayTestFixture
{
public:
  PathTestFixture()
  {
    path_display_ = std::make_shared<rviz_default_plugins::displays::PathDisplay>(context_.get());
  }

  void mockValidTransform(Ogre::Vector3 position, Ogre::Quaternion orientation)
  {
    geometry_msgs::msg::TransformStamped transform;
    transform.transform.translation.x = position.x;
    transform.transform.translation.y = position.y;
    transform.transform.translation.z = position.z;
    transform.transform.rotation.w = orientation.w;
    transform.transform.rotation.x = orientation.x;
    transform.transform.rotation.y = orientation.y;
    transform.transform.rotation.z = orientation.z;
    EXPECT_CALL(
      *frame_manager_,
      getTransform(
        An<const std::string &>(),
        A<rclcpp::Time>(),
        A<geometry_msgs::msg::TransformStamped &>()))
    .WillRepeatedly(
      DoAll(
        SetArgReferee<2>(transform),
        Return(true)));
  }

  std::shared_ptr<rviz_default_plugins::displays::PathDisplay> path_display_;
};

nav_msgs::msg::Path::ConstSharedPtr createPathMessage()
{
  auto message = std::make_shared<nav_msgs::msg::Path>();

  message->header = std_msgs::msg::Header();
  message->header.frame_id = "path_frame";
  message->header.stamp = rclcpp::Clock().now();

  auto pose = geometry_msgs::msg::PoseStamped();
  pose.pose.position.x = 1;
  pose.pose.position.y = 1;
  pose.pose.position.z = 1;

  auto orientation = Ogre::Quaternion::IDENTITY;
  pose.pose.orientation.w = orientation.w;
  pose.pose.orientation.x = orientation.x;
  pose.pose.orientation.y = orientation.y;
  pose.pose.orientation.z = orientation.z;

  auto pose2 = geometry_msgs::msg::PoseStamped();
  pose2.pose.position.x = 4;
  pose2.pose.position.y = 2;
  pose2.pose.position.z = 0;

  auto orientation2 = Ogre::Quaternion::IDENTITY;
  pose2.pose.orientation.w = orientation2.w;
  pose2.pose.orientation.x = orientation2.x;
  pose2.pose.orientation.y = orientation2.y;
  pose2.pose.orientation.z = orientation2.z;

  message->poses = std::vector<geometry_msgs::msg::PoseStamped>({pose, pose2});

  return message;
}

namespace
{
geometry_msgs::msg::TransformStamped createEcefToEnuTransform()
{
  geometry_msgs::msg::TransformStamped transform;

  transform.transform.translation.x = 1.1641532182693481e-10;
  transform.transform.translation.y = 21056.147512342082;
  transform.transform.translation.z = -6365868.907863072;
  transform.transform.rotation.x = -0.20915804895646994;
  transform.transform.rotation.y = -0.2698286742767947;
  transform.transform.rotation.z = -0.7428707201658942;
  transform.transform.rotation.w = 0.5758372080848514;

  return transform;
}

geometry_msgs::msg::Point localEnuPointToEcef(double east, double north, double up)
{
  constexpr double origin_x = 3972086.1967545976;
  constexpr double origin_y = 1022652.1455701572;
  constexpr double origin_z = 4868412.8982819645;
  constexpr double east_x = -0.24932884068353325;
  constexpr double east_y = 0.9684188810651129;
  constexpr double east_z = 0.0;
  constexpr double north_x = -0.7426715248081321;
  constexpr double north_y = -0.19120799264614233;
  constexpr double north_z = 0.6417776170819584;
  constexpr double up_x = 0.6215095618271446;
  constexpr double up_y = 0.1600136692436852;
  constexpr double up_z = 0.7668907941895008;

  geometry_msgs::msg::Point point;
  point.x = origin_x + east * east_x + north * north_x + up * up_x;
  point.y = origin_y + east * east_y + north * north_y + up * up_y;
  point.z = origin_z + east * east_z + north * north_z + up * up_z;

  return point;
}

nav_msgs::msg::Path::ConstSharedPtr createEcefPathMessage(bool rotated_poses = false)
{
  auto message = std::make_shared<nav_msgs::msg::Path>();
  message->header.frame_id = "ecef";
  message->header.stamp = rclcpp::Clock().now();

  const double local_enu_points[][3] = {
    {7.0, -8.0, 0.0},
    {10.0, 10.0, 0.0},
    {-10.0, -14.0, 0.0},
  };

  for (const auto & local_point : local_enu_points) {
    geometry_msgs::msg::PoseStamped pose;
    pose.header = message->header;
    pose.pose.position = localEnuPointToEcef(
      local_point[0], local_point[1], local_point[2]);
    pose.pose.orientation.w = rotated_poses ? 0.7071067811865476 : 1.0;
    pose.pose.orientation.z = rotated_poses ? 0.7071067811865476 : 0.0;
    message->poses.push_back(pose);
  }

  return message;
}

void mockEcefTransformExpectation(MockFrameManager & frame_manager, int expected_calls = 1)
{
  const auto transform = createEcefToEnuTransform();
  EXPECT_CALL(
    frame_manager,
    getTransform(
      An<const std::string &>(),
      A<rclcpp::Time>(),
      A<geometry_msgs::msg::TransformStamped &>()))
  .Times(expected_calls)
  .WillRepeatedly(
    DoAll(
      SetArgReferee<2>(transform),
      Return(true)));
}

Ogre::Quaternion expectedFrameOrientation()
{
  return Ogre::Quaternion(
    0.5758372080848514f,
    -0.20915804895646994f,
    -0.2698286742767947f,
    -0.7428707201658942f);
}

Ogre::Quaternion expectedComposedOrientation()
{
  return Ogre::Quaternion(
    0.9324673184705652f,
    -0.3386947600965654f,
    -0.042900610582829894f,
    -0.1181105290779105f);
}
}  // namespace

TEST_F(PathTestFixture, processMessage_adds_nothing_to_scene_if_invalid_transformation) {
  EXPECT_CALL(
    *frame_manager_,
    getTransform(
      An<const std::string &>(),
      A<rclcpp::Time>(),
      A<geometry_msgs::msg::TransformStamped &>()))
  .WillOnce(Return(false));

  path_display_->processMessage(createPathMessage());

  auto object = rviz_default_plugins::findOneManualObject(scene_manager_->getRootSceneNode());
  EXPECT_THAT(object->getSections().size(), Eq(0u));
}

TEST_F(PathTestFixture, processMessage_transforms_ecef_path_in_double_precision) {
  mockEcefTransformExpectation(*frame_manager_);

  path_display_->processMessage(createEcefPathMessage());

  auto object = rviz_default_plugins::findOneManualObject(scene_manager_->getRootSceneNode());
  ASSERT_TRUE(object);
  EXPECT_THAT(object->getSections()[0]->getRenderOperation()->vertexData->vertexCount, Eq(3u));
  EXPECT_THAT(object->getBoundingBox().getMinimum(), Vector3Eq(Ogre::Vector3(-10, -14, 0)));
  EXPECT_THAT(object->getBoundingBox().getMaximum(), Vector3Eq(Ogre::Vector3(10, 10, 0)));
}

TEST_F(PathTestFixture, processMessage_transforms_ecef_billboards_in_double_precision) {
  path_display_->findProperty("Line Style")->setValue("Billboards");
  mockEcefTransformExpectation(*frame_manager_);

  path_display_->processMessage(createEcefPathMessage());

  auto object = rviz_default_plugins::findOneBillboardChain(scene_manager_->getRootSceneNode());
  ASSERT_TRUE(object);
  ASSERT_THAT(object->getNumChainElements(0), Eq(3u));

  std::vector<Ogre::Vector3> positions;
  for (uint16_t i = 0; i < object->getNumChainElements(0); ++i) {
    positions.push_back(object->getChainElement(0, i).position);
  }
  EXPECT_THAT(
    positions,
    UnorderedElementsAre(
      Vector3Eq(Ogre::Vector3(7, -8, 0)),
      Vector3Eq(Ogre::Vector3(10, 10, 0)),
      Vector3Eq(Ogre::Vector3(-10, -14, 0))));
}

TEST_F(PathTestFixture, processMessage_transforms_ecef_axes_in_double_precision) {
  path_display_->findProperty("Pose Style")->setValue("Axes");
  mockEcefTransformExpectation(*frame_manager_);

  path_display_->processMessage(createEcefPathMessage(true));

  auto axes = rviz_default_plugins::findAllAxes(scene_manager_->getRootSceneNode());
  ASSERT_THAT(axes, SizeIs(3));
  auto positions = rviz_default_plugins::getPositionsFromNodes(axes);
  EXPECT_THAT(positions, Contains(Vector3Eq(Ogre::Vector3(7, -8, 0))));
  EXPECT_THAT(positions, Contains(Vector3Eq(Ogre::Vector3(10, 10, 0))));
  EXPECT_THAT(positions, Contains(Vector3Eq(Ogre::Vector3(-10, -14, 0))));

  auto orientations = rviz_default_plugins::getOrientationsFromNodes(axes);
  EXPECT_THAT(orientations, Each(QuaternionEq(expectedComposedOrientation())));
}

TEST_F(PathTestFixture, processMessage_transforms_ecef_arrows_in_double_precision) {
  path_display_->findProperty("Pose Style")->setValue("Arrows");
  mockEcefTransformExpectation(*frame_manager_);

  path_display_->processMessage(createEcefPathMessage(true));

  auto arrows = rviz_default_plugins::findAllArrows(scene_manager_->getRootSceneNode());
  ASSERT_THAT(arrows, SizeIs(3));
  auto positions = rviz_default_plugins::getPositionsFromNodes(arrows);
  EXPECT_THAT(positions, Contains(Vector3Eq(Ogre::Vector3(7, -8, 0))));
  EXPECT_THAT(positions, Contains(Vector3Eq(Ogre::Vector3(10, 10, 0))));
  EXPECT_THAT(positions, Contains(Vector3Eq(Ogre::Vector3(-10, -14, 0))));

  const Ogre::Quaternion pose_orientation(
    0.7071067811865476f, 0.0f, 0.0f, 0.7071067811865476f);
  const Ogre::Vector3 expected_direction =
    expectedFrameOrientation() * pose_orientation * Ogre::Vector3(1, 0, 0);
  const Ogre::Quaternion expected_arrow_orientation =
    Ogre::Vector3::NEGATIVE_UNIT_Z.getRotationTo(expected_direction) *
    Ogre::Quaternion(Ogre::Degree(-90), Ogre::Vector3::UNIT_X);
  auto orientations = rviz_default_plugins::getOrientationsFromNodes(arrows);
  EXPECT_THAT(orientations, Each(QuaternionEq(expected_arrow_orientation)));
}

TEST_F(PathTestFixture, processMessage_adds_vertices_to_scene) {
  auto position = Ogre::Vector3::ZERO;
  auto orientation = Ogre::Quaternion::IDENTITY;
  mockValidTransform(position, orientation);

  path_display_->processMessage(createPathMessage());

  auto object = rviz_default_plugins::findOneManualObject(scene_manager_->getRootSceneNode());
  EXPECT_THAT(object->getSections()[0]->getRenderOperation()->vertexData->vertexCount, Eq(2u));
}

TEST_F(PathTestFixture, reset_clears_the_scene) {
  auto position = Ogre::Vector3::ZERO;
  auto orientation = Ogre::Quaternion::IDENTITY;
  mockValidTransform(position, orientation);

  path_display_->processMessage(createPathMessage());
  path_display_->reset();

  auto object = rviz_default_plugins::findOneManualObject(scene_manager_->getRootSceneNode());
  EXPECT_THAT(object->getSections().size(), Eq(0u));
}

TEST_F(PathTestFixture, reset_is_idempotent) {
  auto position = Ogre::Vector3::ZERO;
  auto orientation = Ogre::Quaternion::IDENTITY;
  mockValidTransform(position, orientation);
  path_display_->processMessage(createPathMessage());

  path_display_->reset();
  path_display_->reset();

  ASSERT_TRUE(1);
}

TEST_F(PathTestFixture, reset_removes_all_axes) {
  path_display_->findProperty("Pose Style")->setValue("Axes");

  auto position = Ogre::Vector3::ZERO;
  auto orientation = Ogre::Quaternion::IDENTITY;
  mockValidTransform(position, orientation);

  path_display_->processMessage(createPathMessage());
  EXPECT_THAT(rviz_default_plugins::findAllAxes(scene_manager_->getRootSceneNode()), SizeIs(2));

  path_display_->reset();
  EXPECT_THAT(rviz_default_plugins::findAllAxes(scene_manager_->getRootSceneNode()), SizeIs(0));
}

TEST_F(PathTestFixture, reset_removes_all_arrows) {
  path_display_->findProperty("Pose Style")->setValue("Arrows");

  auto position = Ogre::Vector3::ZERO;
  auto orientation = Ogre::Quaternion::IDENTITY;
  mockValidTransform(position, orientation);

  path_display_->processMessage(createPathMessage());
  EXPECT_THAT(rviz_default_plugins::findAllArrows(scene_manager_->getRootSceneNode()), SizeIs(2));

  path_display_->reset();
  EXPECT_THAT(rviz_default_plugins::findAllArrows(scene_manager_->getRootSceneNode()), SizeIs(0));
}

TEST_F(PathTestFixture, processMessage_transforms_the_vertices_correctly) {
  auto position = Ogre::Vector3(1, 2, 3);
  auto orientation = Ogre::Quaternion::IDENTITY;
  mockValidTransform(position, orientation);

  path_display_->processMessage(createPathMessage());

  auto object = rviz_default_plugins::findOneManualObject(scene_manager_->getRootSceneNode());
  EXPECT_THAT(object->getSections()[0]->getRenderOperation()->vertexData->vertexCount, Eq(2u));

  // Use bounding box to indirectly assert the vertices
  EXPECT_THAT(object->getBoundingBox().getMinimum(), Vector3Eq(Ogre::Vector3(2, 3, 3)));
  EXPECT_THAT(object->getBoundingBox().getMaximum(), Vector3Eq(Ogre::Vector3(5, 4, 4)));
}

TEST_F(PathTestFixture, processMessage_adds_billboard_line_to_scene) {
  path_display_->findProperty("Line Style")->setValue("Billboards");

  auto position = Ogre::Vector3::ZERO;
  auto orientation = Ogre::Quaternion::IDENTITY;
  mockValidTransform(position, orientation);

  path_display_->processMessage(createPathMessage());

  auto object = rviz_default_plugins::findOneBillboardChain(scene_manager_->getRootSceneNode());
  EXPECT_THAT(object->getNumberOfChains(), Eq(1u));
  EXPECT_THAT(object->getNumChainElements(0), Eq(2u));

  EXPECT_THAT(object->getChainElement(0, 0).position, Vector3Eq(Ogre::Vector3(4, 2, 0)));
  EXPECT_THAT(object->getChainElement(0, 1).position, Vector3Eq(Ogre::Vector3(1, 1, 1)));
}

TEST_F(PathTestFixture, processMessage_adds_axes_to_scene) {
  path_display_->findProperty("Pose Style")->setValue("Axes");

  auto position = Ogre::Vector3::ZERO;
  auto orientation = Ogre::Quaternion::IDENTITY;
  mockValidTransform(position, orientation);

  path_display_->processMessage(createPathMessage());

  auto axes = rviz_default_plugins::findAllAxes(scene_manager_->getRootSceneNode());
  EXPECT_THAT(axes, SizeIs(2));

  auto axes_positions = rviz_default_plugins::getPositionsFromNodes(axes);
  EXPECT_THAT(axes_positions, Contains(Vector3Eq(Ogre::Vector3(4, 2, 0))));
  EXPECT_THAT(axes_positions, Contains(Vector3Eq(Ogre::Vector3(1, 1, 1))));
}

TEST_F(PathTestFixture, processMessage_adds_arrows_to_scene) {
  path_display_->findProperty("Pose Style")->setValue("Arrows");

  auto position = Ogre::Vector3::ZERO;
  auto orientation = Ogre::Quaternion::IDENTITY;
  mockValidTransform(position, orientation);

  path_display_->processMessage(createPathMessage());

  auto arrows = rviz_default_plugins::findAllArrows(scene_manager_->getRootSceneNode());
  EXPECT_THAT(arrows, SizeIs(2));

  auto arrow_positions = rviz_default_plugins::getPositionsFromNodes(arrows);
  EXPECT_THAT(arrow_positions, Contains(Vector3Eq(Ogre::Vector3(1, 1, 1))));
  EXPECT_THAT(arrow_positions, Contains(Vector3Eq(Ogre::Vector3(4, 2, 0))));

  // default orientation is set to (0.5, -0.5, -0.5, -0.5) by arrow
  auto default_orientation = Ogre::Quaternion(0.5f, -0.5f, -0.5f, -0.5f);
  auto arrow_orientations = rviz_default_plugins::getOrientationsFromNodes(arrows);
  EXPECT_THAT(arrow_orientations, Each(QuaternionEq(default_orientation)));
}
