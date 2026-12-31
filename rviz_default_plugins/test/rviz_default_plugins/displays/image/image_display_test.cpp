// Copyright (c) 2017, Bosch Software Innovations GmbH.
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
#include <utility>

#include <QApplication>  // NOLINT
#include <QKeyEvent>  // NOLINT
#include <OgreMaterialManager.h>  // NOLINT
#include <OgreRectangle2D.h>  // NOLINT

#include "../../ogre_testing_environment.hpp"

#include "rclcpp/clock.hpp"
#include "rclcpp/utilities.hpp"

#include "rviz_common/config.hpp"
#include "rviz_common/viewport_mouse_event.hpp"
#include "rviz_common/display_context.hpp"
#include "rviz_common/panel_dock_widget.hpp"
#include "rviz_common/window_manager_interface.hpp"
#include "rviz_common/transformation/transformation_manager.hpp"
#include "rviz_common/ros_integration/ros_client_abstraction.hpp"

#include "./mock_ros_image_texture.hpp"
#include "../../mock_display_context.hpp"
#include "../../mock_window_manager_interface.hpp"

#include "rviz_default_plugins/displays/image/image_display.hpp"

using namespace ::testing;  // NOLINT
using namespace rviz_default_plugins::displays;  // NOLINT

class ImageDisplayTestFixture : public Test
{
public:
  static void SetUpTestCase()
  {
    testing_environment_ = std::make_shared<rviz_default_plugins::OgreTestingEnvironment>();
    testing_environment_->setUpOgreTestEnvironment();

    ros_client_abstraction_ =
      std::make_unique<rviz_common::ros_integration::RosClientAbstraction>();
    int argc = 1;
    const auto arg0 = "image_display_test";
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
  }

  ImageDisplayTestFixture()
  {
    texture_ = std::make_unique<MockROSImageTexture>();
    EXPECT_CALL(*texture_, getName()).WillRepeatedly(Return("texture"));

    context_ = std::make_shared<NiceMock<MockDisplayContext>>();

    window_manager_ = std::make_shared<MockWindowManagerInterface>();
    ON_CALL(*context_, getWindowManager()).WillByDefault(Return(window_manager_.get()));
    ON_CALL(*context_, getTransformationManager())
    .WillByDefault(Return(transformation_manager_.get()));
    ON_CALL(*context_, getRosNodeAbstraction())
    .WillByDefault([]() {return rviz_ros_node_;});
  }

  static std::shared_ptr<rviz_default_plugins::OgreTestingEnvironment> testing_environment_;
  static rviz_common::ros_integration::RosNodeAbstractionIface::WeakPtr rviz_ros_node_;
  static std::unique_ptr<rviz_common::ros_integration::RosClientAbstractionIface>
  ros_client_abstraction_;
  static std::unique_ptr<rviz_common::transformation::TransformationManager>
  transformation_manager_;

  std::unique_ptr<MockROSImageTexture> texture_;
  std::shared_ptr<MockDisplayContext> context_;
  std::shared_ptr<MockWindowManagerInterface> window_manager_;
};

std::shared_ptr<rviz_default_plugins::OgreTestingEnvironment>
ImageDisplayTestFixture::testing_environment_ = nullptr;
rviz_common::ros_integration::RosNodeAbstractionIface::WeakPtr
ImageDisplayTestFixture::rviz_ros_node_;
std::unique_ptr<rviz_common::ros_integration::RosClientAbstractionIface>
ImageDisplayTestFixture::ros_client_abstraction_ = nullptr;
std::unique_ptr<rviz_common::transformation::TransformationManager>
ImageDisplayTestFixture::transformation_manager_ = nullptr;

TEST_F(ImageDisplayTestFixture, initialize_adds_render_panel_to_window) {
  auto panelDockWidget = new rviz_common::PanelDockWidget("panelDockWidget");
  EXPECT_CALL(*window_manager_, addPane(_, _, _, _)).WillOnce(Return(panelDockWidget));
  EXPECT_CALL(*context_, getFixedFrame()).WillOnce(Return(""));

  ImageDisplay imageDisplay(std::move(texture_));
  imageDisplay.initialize(context_.get());
}

TEST_F(ImageDisplayTestFixture, update_calls_texture_update) {
  auto panelDockWidget = new rviz_common::PanelDockWidget("panelDockWidget");
  EXPECT_CALL(*window_manager_, addPane(_, _, _, _)).WillOnce(Return(panelDockWidget));
  EXPECT_CALL(*context_, getFixedFrame()).WillOnce(Return(""));

  EXPECT_CALL(*texture_, update()).Times(1);

  ImageDisplay imageDisplay(std::move(texture_));
  imageDisplay.initialize(context_.get());
  auto zero = std::chrono::nanoseconds::zero();
  imageDisplay.update(zero, zero);
}

TEST_F(ImageDisplayTestFixture, initialize_propagates_smooth_scaling_to_texture) {
  auto panelDockWidget = new rviz_common::PanelDockWidget("panelDockWidget");
  EXPECT_CALL(*window_manager_, addPane(_, _, _, _)).WillOnce(Return(panelDockWidget));
  EXPECT_CALL(*context_, getFixedFrame()).WillOnce(Return(""));

  EXPECT_CALL(*texture_, setSmoothScaling(true)).Times(AtLeast(1));

  ImageDisplay imageDisplay(std::move(texture_));
  imageDisplay.initialize(context_.get());
}

TEST_F(ImageDisplayTestFixture, legacy_false_smooth_scaling_config_disables_mipmaps) {
  auto panelDockWidget = new rviz_common::PanelDockWidget("panelDockWidget");
  EXPECT_CALL(*window_manager_, addPane(_, _, _, _)).WillOnce(Return(panelDockWidget));
  EXPECT_CALL(*context_, getFixedFrame()).WillRepeatedly(Return(""));

  // Loading a pre-enum config with "Smooth scaling: false" must map to "Never"
  // (nearest, no mipmaps) so the image looks identical to before. The default
  // "When downscaling" enables mipmaps at init, so allow those calls too and
  // assert the migration flips the texture back off.
  EXPECT_CALL(*texture_, setSmoothScaling(_)).Times(AnyNumber());
  EXPECT_CALL(*texture_, setSmoothScaling(false)).Times(AtLeast(1));

  ImageDisplay imageDisplay(std::move(texture_));
  imageDisplay.initialize(context_.get());

  rviz_common::Config config;
  config.mapSetValue("Enabled", false);
  config.mapSetValue("Smooth scaling", "false");
  imageDisplay.load(config);
}

TEST_F(ImageDisplayTestFixture, destroying_display_releases_its_material) {
  auto panel = new rviz_common::PanelDockWidget("panelDockWidget");
  EXPECT_CALL(*window_manager_, addPane(_, _, _, _)).WillOnce(Return(panel));
  EXPECT_CALL(*context_, getFixedFrame()).WillOnce(Return(""));

  auto & materials = Ogre::MaterialManager::getSingleton();
  auto count_image_materials = [&materials]() {
      size_t count = 0;
      auto resources = materials.getResourceIterator();
      while (resources.hasMoreElements()) {
        if (resources.getNext()->getName().find("ImageDisplayObject") == 0) {
          ++count;
        }
      }
      return count;
    };
  const auto before = count_image_materials();
  {
    ImageDisplay display(std::move(texture_));
    display.initialize(context_.get());
    EXPECT_EQ(count_image_materials(), before + 1);
  }
  EXPECT_EQ(count_image_materials(), before);
}

int main(int argc, char ** argv)
{
  QApplication app(argc, argv);
  InitGoogleMock(&argc, argv);
  return RUN_ALL_TESTS();
}
