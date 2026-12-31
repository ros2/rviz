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

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>
#include <memory>
#include <vector>

#include <OgreHardwarePixelBuffer.h>  // NOLINT
#include <OgreImage.h>  // NOLINT
#include <OgrePixelFormat.h>  // NOLINT
#include <OgreResourceGroupManager.h>  // NOLINT
#include <OgreTexture.h>  // NOLINT
#include <OgreTextureManager.h>  // NOLINT
#include <OgreTextureUnitState.h>  // NOLINT

#include "sensor_msgs/image_encodings.hpp"

#include "../../ogre_testing_environment.hpp"

#include "rviz_default_plugins/displays/image/ros_image_texture.hpp"

using namespace rviz_default_plugins::displays;  // NOLINT


class RosImageTextureTestFixture : public ::testing::Test
{
protected:
  static void SetUpTestCase()
  {
    testing_environment_ = std::make_shared<rviz_default_plugins::OgreTestingEnvironment>();
    testing_environment_->setUpOgreTestEnvironment();
  }

  static std::shared_ptr<rviz_default_plugins::OgreTestingEnvironment> testing_environment_;
};

std::shared_ptr<rviz_default_plugins::OgreTestingEnvironment>
RosImageTextureTestFixture::testing_environment_ = nullptr;

TEST_F(RosImageTextureTestFixture, constructor_initializes_texture_with_default_image) {
  ROSImageTexture texture;
  Ogre::TexturePtr ogreTexture = texture.getTexture();

  Ogre::Image textureImage;
  ogreTexture->convertToImage(textureImage);

  Ogre::Image expectedImage;
  expectedImage.load("no_image.png", Ogre::ResourceGroupManager::DEFAULT_RESOURCE_GROUP_NAME);

#if OGRE_MIN_VERSION(13, 4, 3)
  ASSERT_THAT(
    std::vector<uint8_t>(textureImage.getData(), textureImage.getData() + textureImage.getSize()),
    testing::ElementsAreArray(expectedImage.getData(), expectedImage.getSize()));
#else
  // Can't compare the two images directly because the of a bug that was introduced in Ogre 1.12.10
  // and only fixed in Ogre 13.4.3
  // See https://github.com/OGRECave/ogre/pull/2519
  ASSERT_EQ(textureImage.getWidth(), expectedImage.getWidth());
  ASSERT_EQ(textureImage.getHeight(), expectedImage.getHeight());
#endif  // OGRE_MIN_VERSION(13, 4, 3)
}

TEST_F(RosImageTextureTestFixture, update_writes_new_image_to_the_texture) {
  Ogre::Image testImage;
  testImage.load("test_20x20.png", Ogre::ResourceGroupManager::DEFAULT_RESOURCE_GROUP_NAME);

  sensor_msgs::msg::Image::SharedPtr msg = std::make_shared<sensor_msgs::msg::Image>();
  msg->width = testImage.getWidth();
  msg->height = testImage.getHeight();
  msg->encoding = sensor_msgs::image_encodings::RGB8;
  msg->data = std::vector<uint8_t>(
    testImage.getData(), testImage.getData() + testImage.getSize());

  ROSImageTexture texture;
  texture.addMessage(msg);
  texture.update();

  Ogre::TexturePtr ogreTexture = texture.getTexture();
  Ogre::Image textureImage;
  ogreTexture->convertToImage(textureImage);

#if OGRE_MIN_VERSION(13, 4, 3)
  ASSERT_THAT(
    std::vector<uint8_t>(textureImage.getData(), textureImage.getData() + textureImage.getSize()),
    testing::ElementsAreArray(testImage.getData(), testImage.getSize()));
#else
  // Can't compare the two images directly because the of a bug that was introduced in Ogre 1.12.10
  // and only fixed in Ogre 13.4.3
  // See https://github.com/OGRECave/ogre/pull/2519
  ASSERT_EQ(textureImage.getWidth(), testImage.getWidth());
  ASSERT_EQ(textureImage.getHeight(), testImage.getHeight());
#endif  // OGRE_MIN_VERSION(13, 4, 3)
}

TEST_F(RosImageTextureTestFixture, update_rejects_passthrough_image_smaller_than_its_dimensions) {
  auto msg = std::make_shared<sensor_msgs::msg::Image>();
  msg->width = 64;
  msg->height = 64;
  msg->encoding = sensor_msgs::image_encodings::RGB8;
  msg->step = 64 * 3;
  msg->data.resize(12);

  ROSImageTexture texture;
  texture.addMessage(msg);
  EXPECT_FALSE(texture.update());
}

TEST_F(RosImageTextureTestFixture, update_rejects_converted_image_smaller_than_its_dimensions) {
  auto msg = std::make_shared<sensor_msgs::msg::Image>();
  msg->width = 64;
  msg->height = 64;
  msg->encoding = sensor_msgs::image_encodings::TYPE_32FC1;
  msg->step = 64 * 4;
  msg->data.resize(16);

  ROSImageTexture texture;
  texture.addMessage(msg);
  EXPECT_FALSE(texture.update());
}

TEST_F(RosImageTextureTestFixture, destructor_removes_the_texture_from_the_manager) {
  // Each ROSImageTexture instance creates a uniquely-named Ogre texture; if
  // the destructor failed to remove it, repeatedly allocating displays in a
  // session would leak GPU memory.
  std::string name;
  {
    ROSImageTexture texture;
    name = texture.getTexture()->getName();
    ASSERT_TRUE(Ogre::TextureManager::getSingleton().resourceExists(name, "rviz_rendering"));
  }
  ASSERT_FALSE(Ogre::TextureManager::getSingleton().resourceExists(name, "rviz_rendering"));
}

TEST_F(RosImageTextureTestFixture, default_construction_does_not_allocate_a_mipmap_chain) {
  ROSImageTexture texture;
  ASSERT_EQ(texture.getTexture()->getNumMipmaps(), 0u);
}

TEST_F(RosImageTextureTestFixture, enabling_smooth_scaling_allocates_a_mipmap_chain) {
  ROSImageTexture texture;
  texture.setSmoothScaling(true);

  // Ogre's GL3+ backend clamps the requested mip count to
  // floor(log2(max(w, h))) — getNumMipmaps() returns the number of levels
  // above level 0, so this is the count we expect to land on regardless of
  // what sentinel we passed in. Asserting the exact value pins behaviour
  // that a plain ASSERT_GT(..., 0u) would let drift (e.g. silently treating
  // (uint32)-1 as "all the mips").
  const auto tex = texture.getTexture();
  const auto expected_mips = static_cast<uint32_t>(
    std::floor(std::log2(std::max(tex->getWidth(), tex->getHeight()))));
  ASSERT_EQ(tex->getNumMipmaps(), expected_mips);
}

TEST_F(RosImageTextureTestFixture, toggling_smooth_scaling_preserves_the_texture_pointer) {
  // Displays bind to this texture by name; Ogre::TextureUnitState caches the
  // resolved TexturePtr after first lookup, so the pointer must be stable.
  ROSImageTexture texture;
  const auto * original = texture.getTexture().get();

  texture.setSmoothScaling(true);
  ASSERT_EQ(texture.getTexture().get(), original);

  texture.setSmoothScaling(false);
  ASSERT_EQ(texture.getTexture().get(), original);
}

TEST_F(RosImageTextureTestFixture, toggling_smooth_scaling_with_a_held_image_re_uploads_it) {
  // Regression: an earlier implementation overwrote the held frame with the
  // no_image.png placeholder on toggle, leaving the live image lost until
  // the next ROS message arrived — indefinite on latched topics.
  Ogre::Image testImage;
  testImage.load("test_20x20.png", Ogre::ResourceGroupManager::DEFAULT_RESOURCE_GROUP_NAME);

  sensor_msgs::msg::Image::SharedPtr msg = std::make_shared<sensor_msgs::msg::Image>();
  msg->width = testImage.getWidth();
  msg->height = testImage.getHeight();
  msg->encoding = sensor_msgs::image_encodings::RGB8;
  msg->data = std::vector<uint8_t>(
    testImage.getData(), testImage.getData() + testImage.getSize());

  ROSImageTexture texture;
  texture.addMessage(msg);
  ASSERT_TRUE(texture.update());

  // No further messages — toggling must arm a re-upload so the next
  // update() refreshes the texture rather than no-oping.
  texture.setSmoothScaling(true);
  ASSERT_TRUE(texture.update());

  // And the result must still match the source image, not the placeholder.
  Ogre::Image textureImage;
  texture.getTexture()->convertToImage(textureImage);
  ASSERT_EQ(textureImage.getWidth(), testImage.getWidth());
  ASSERT_EQ(textureImage.getHeight(), testImage.getHeight());

#if OGRE_MIN_VERSION(13, 4, 3)
  ASSERT_THAT(
    std::vector<uint8_t>(textureImage.getData(), textureImage.getData() + textureImage.getSize()),
    testing::ElementsAreArray(testImage.getData(), testImage.getSize()));
#endif  // OGRE_MIN_VERSION(13, 4, 3) — see update_writes_new_image_to_the_texture
}

TEST_F(RosImageTextureTestFixture, update_with_smooth_scaling_writes_new_image_to_the_texture) {
  Ogre::Image testImage;
  testImage.load("test_20x20.png", Ogre::ResourceGroupManager::DEFAULT_RESOURCE_GROUP_NAME);

  sensor_msgs::msg::Image::SharedPtr msg = std::make_shared<sensor_msgs::msg::Image>();
  msg->width = testImage.getWidth();
  msg->height = testImage.getHeight();
  msg->encoding = sensor_msgs::image_encodings::RGB8;
  msg->data = std::vector<uint8_t>(
    testImage.getData(), testImage.getData() + testImage.getSize());

  ROSImageTexture texture;
  texture.setSmoothScaling(true);
  texture.addMessage(msg);
  texture.update();

  Ogre::TexturePtr ogreTexture = texture.getTexture();
  ASSERT_GT(ogreTexture->getNumMipmaps(), 0u);

  Ogre::Image textureImage;
  ogreTexture->convertToImage(textureImage);

#if OGRE_MIN_VERSION(13, 4, 3)
  ASSERT_THAT(
    std::vector<uint8_t>(textureImage.getData(), textureImage.getData() + textureImage.getSize()),
    testing::ElementsAreArray(testImage.getData(), testImage.getSize()));
#else
  // Can't compare the two images directly because the of a bug that was introduced in Ogre 1.12.10
  // and only fixed in Ogre 13.4.3
  // See https://github.com/OGRECave/ogre/pull/2519
  ASSERT_EQ(textureImage.getWidth(), testImage.getWidth());
  ASSERT_EQ(textureImage.getHeight(), testImage.getHeight());
#endif  // OGRE_MIN_VERSION(13, 4, 3)

  // Verify mip level 1 was actually populated, not just allocated. Reading the
  // buffer back catches a TU_AUTOMIPMAP regression where the driver allocates
  // the chain but never generates content — which getNumMipmaps() alone, and
  // the convertToImage check above (level 0 only), would both miss.
  const auto & mip1 = ogreTexture->getBuffer(0, 1);
  ASSERT_EQ(mip1->getWidth(), testImage.getWidth() / 2u);
  ASSERT_EQ(mip1->getHeight(), testImage.getHeight() / 2u);
  std::vector<uint8_t> mip1_data(mip1->getWidth() * mip1->getHeight() * 3u);
  Ogre::PixelBox dst(mip1->getWidth(), mip1->getHeight(), 1, Ogre::PF_BYTE_RGB, mip1_data.data());
  mip1->blitToMemory(dst);
  ASSERT_TRUE(std::any_of(mip1_data.begin(), mip1_data.end(), [](uint8_t v) {return v != 0;}));
}

TEST_F(RosImageTextureTestFixture, non_finite_depth_values_do_not_turn_the_image_black) {
  const float inf = std::numeric_limits<float>::infinity();
  const float nan = std::numeric_limits<float>::quiet_NaN();
  const std::vector<float> depth = {1.0f, 5.0f, 10.0f, 21.0f, inf, -inf, nan, 1.0f};
  const std::vector<float> expected = {0.0f, 0.2f, 0.45f, 1.0f, 1.0f, 0.0f, 0.0f, 0.0f};

  auto msg = std::make_shared<sensor_msgs::msg::Image>();
  msg->width = 4;
  msg->height = 2;
  msg->encoding = sensor_msgs::image_encodings::TYPE_32FC1;
  msg->step = msg->width * sizeof(float);
  msg->data.resize(depth.size() * sizeof(float));
  std::memcpy(msg->data.data(), depth.data(), msg->data.size());

  ROSImageTexture texture;
  texture.setNormalizeFloatImage(true);
  texture.setMedianFrames(1);
  texture.addMessage(msg);
  ASSERT_TRUE(texture.update());

  Ogre::Image image;
  texture.getTexture()->convertToImage(image);
  for (size_t i = 0; i < expected.size(); ++i) {
    EXPECT_NEAR(image.getColourAt(i % 4, i / 4, 0).r, expected[i], 0.01) << "pixel " << i;
  }
}
