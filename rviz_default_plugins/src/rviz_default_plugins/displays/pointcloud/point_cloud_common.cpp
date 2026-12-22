// Copyright (c) 2008, Willow Garage, Inc.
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


#include "rviz_default_plugins/displays/pointcloud/point_cloud_common.hpp"

#include <algorithm>
#include <limits>
#include <functional>
#include <memory>
#include <set>
#include <string>
#include <vector>
#include <utility>

#include <OgreCamera.h>
#include <OgreFrameListener.h>
#include <OgreRoot.h>
#include <OgreSceneManager.h>
#include <OgreSceneNode.h>
#include <OgreViewport.h>
#include <OgreWireBoundingBox.h>

#include <QString>  // NOLINT: cpplint is unable to handle the include order here

#include "rclcpp/clock.hpp"
#include "rclcpp/time.hpp"

#include "rviz_default_plugins/displays/pointcloud/point_cloud_to_point_cloud2.hpp"
#include "rviz_default_plugins/displays/pointcloud/point_cloud_helpers.hpp"
#include "rviz_common/display.hpp"
#include "rviz_common/display_context.hpp"
#include "rviz_common/frame_manager_iface.hpp"
#include "rviz_common/logging.hpp"
#include "rviz_common/properties/enum_property.hpp"
#include "rviz_common/properties/float_property.hpp"
#include "rviz_common/properties/vector_property.hpp"
#include "rviz_common/uniform_string_stream.hpp"
#include "rviz_common/validate_floats.hpp"
#include "rviz_common/view_controller.hpp"
#include "rviz_common/view_manager.hpp"

namespace rviz_default_plugins
{

CloudInfo::CloudInfo()
: manager_(nullptr),
  scene_node_(nullptr),
  position_(Ogre::Vector3::ZERO)
{}

CloudInfo::~CloudInfo()
{
  clear();
}

void CloudInfo::clear()
{
  if (scene_node_) {
    manager_->destroySceneNode(scene_node_);
    scene_node_ = nullptr;
  }
}

void CloudInfo::setSelectable(
  bool selectable, float selection_box_size, rviz_common::DisplayContext * context)
{
  if (selectable) {
    selection_handler_ = rviz_common::interaction::createSelectionHandler
      <PointCloudSelectionHandler>(selection_box_size, this, context);
    cloud_->setPickColor(
      rviz_common::interaction::SelectionManager::handleToColor(
        selection_handler_->getHandle()));
  } else {
    selection_handler_.reset();
    cloud_->setPickColor(Ogre::ColourValue(0.0f, 0.0f, 0.0f, 0.0f));
  }
}

const std::string PointCloudCommon::message_status_name_ = "Message";  // NOLINT allow std::string

PointCloudCommon::PointCloudCommon(rviz_common::Display * display)
: auto_size_(false),
  new_xyz_transformer_(false),
  new_color_transformer_(false),
  needs_retransform_(false),
  transformer_factory_(std::make_unique<PointCloudTransformerFactory>()),
  display_(display)
{
  selectable_property_ = new rviz_common::properties::BoolProperty(
    "Selectable", true,
    "Whether or not the points in this point cloud are selectable.",
    display_, SLOT(updateSelectable()), this);

  style_property_ = new rviz_common::properties::EnumProperty(
    "Style", "Flat Squares",
    "Rendering mode to use, in order of computational complexity.",
    display_, SLOT(updateStyle()), this);
  style_property_->addOption("Points", rviz_rendering::PointCloud::RM_POINTS);
  style_property_->addOption("Squares", rviz_rendering::PointCloud::RM_SQUARES);
  style_property_->addOption("Flat Squares", rviz_rendering::PointCloud::RM_FLAT_SQUARES);
  style_property_->addOption("Spheres", rviz_rendering::PointCloud::RM_SPHERES);
  style_property_->addOption("Boxes", rviz_rendering::PointCloud::RM_BOXES);
  style_property_->addOption("Tiles", rviz_rendering::PointCloud::RM_TILES);

  point_world_size_property_ = new rviz_common::properties::FloatProperty(
    "Size (m)", 0.01f,
    "Point size in meters.",
    display_, SLOT(updateBillboardSize()), this);
  point_world_size_property_->setMin(0.0001f);

  point_pixel_size_property_ = new rviz_common::properties::FloatProperty(
    "Size (Pixels)", 3,
    "Point size in pixels.",
    display_, SLOT(updateBillboardSize()), this);
  point_pixel_size_property_->setMin(1);

  alpha_property_ = new rviz_common::properties::FloatProperty(
    "Alpha", 1.0f,
    "Amount of transparency to apply to the points.  Note that this is experimental "
    "and does not always look correct.",
    display_, SLOT(updateAlpha()), this);
  alpha_property_->setMin(0);
  alpha_property_->setMax(1);

  decay_time_property_ = new rviz_common::properties::FloatProperty(
    "Decay Time", 0,
    "Duration, in seconds, to keep the incoming points.  0 means only show the latest points.",
    display_, SLOT(queueRender()));
  decay_time_property_->setMin(0);

  screen_density_property_ = new rviz_common::properties::FloatProperty(
    "Max Points Per Pixel", 0.0f,
    "Level of detail: parts of the cloud that are small on screen are drawn with at most this "
    "many points per pixel they cover. Speeds up large or accumulated clouds viewed from afar. "
    "The budget is per display: two displays may each draw this many points per pixel. "
    "0 draws every point.",
    display_, SLOT(updateScreenDensity()), this);
  screen_density_property_->setMin(0);

  xyz_transformer_property_ = new rviz_common::properties::EnumProperty(
    "Position Transformer", "",
    "Set the transformer to use to set the position of the points.",
    display_, SLOT(updateXyzTransformer()), this);
  connect(
    xyz_transformer_property_, SIGNAL(
      requestOptions(
        rviz_common::properties::EnumProperty*)),
    this, SLOT(setXyzTransformerOptions(rviz_common::properties::EnumProperty*)));

  color_transformer_property_ = new rviz_common::properties::EnumProperty(
    "Color Transformer", "",
    "Set the transformer to use to set the color of the points.",
    display_, SLOT(updateColorTransformer()), this);
  connect(
    color_transformer_property_,
    SIGNAL(requestOptions(rviz_common::properties::EnumProperty*)),
    this, SLOT(setColorTransformerOptions(rviz_common::properties::EnumProperty*)));
}

namespace
{
// Runs a callback when Ogre starts a frame, i.e. after all displays and the view were updated.
class FrameStartedListener : public Ogre::FrameListener
{
public:
  explicit FrameStartedListener(std::function<void()> callback)
  : callback_(std::move(callback)) {}

  bool frameStarted(const Ogre::FrameEvent &) override
  {
    callback_();
    return true;
  }

private:
  std::function<void()> callback_;
};
}  // namespace

PointCloudCommon::~PointCloudCommon()
{
  if (level_of_detail_listener_ && Ogre::Root::getSingletonPtr()) {
    Ogre::Root::getSingletonPtr()->removeFrameListener(level_of_detail_listener_.get());
  }
  // The transformers must be destroyed before transformer_factory_, whose class loader
  // may unload the plugin library that contains their code.
  transformers_.clear();
}

void PointCloudCommon::initialize(
  rviz_common::DisplayContext * context,
  Ogre::SceneNode * scene_node)
{
  loadTransformers();

  context_ = context;
  scene_node_ = scene_node;
  clock_ = context->getClock();

  // The view is updated after the displays, so the budget is computed when the frame starts,
  // with the camera as it is drawn.
  if (Ogre::Root::getSingletonPtr()) {
    level_of_detail_listener_ = std::make_unique<FrameStartedListener>(
      [this]() {updateLevelOfDetail();});
    Ogre::Root::getSingletonPtr()->addFrameListener(level_of_detail_listener_.get());
  }

  updateStyle();
  updateBillboardSize();
  updateAlpha();
  updateSelectable();
}

void PointCloudCommon::loadTransformers()
{
  auto plugins = transformer_factory_->getDeclaredPlugins();
  for (auto const & plugin : plugins) {
    auto plugin_name_std = plugin.name.toStdString();
    if (transformers_.count(plugin_name_std) > 0) {
      RVIZ_COMMON_LOG_ERROR_STREAM("Transformer type " << plugin_name_std << " is already loaded.");
      continue;
    }

    PointCloudTransformerPtr trans(transformer_factory_->make(plugin.id));
    loadTransformer(trans, plugin_name_std, plugin.id.toStdString());
  }
}

void PointCloudCommon::loadTransformer(
  const PointCloudTransformerPtr & trans,
  const std::string & name,
  const std::string & lookup_name)
{
  trans->init();
  connect(trans.get(), SIGNAL(needRetransform()), this, SLOT(causeRetransform()));

  TransformerInfo info;
  info.transformer = trans;
  info.readable_name = name;
  info.lookup_name = lookup_name;

  info.transformer->createProperties(
    display_, PointCloudTransformer::Support_XYZ, info.xyz_props);
  setPropertiesHidden(info.xyz_props, true);

  info.transformer->createProperties(
    display_, PointCloudTransformer::Support_Color, info.color_props);
  setPropertiesHidden(info.color_props, true);

  transformers_[name] = info;
}

void PointCloudCommon::setAutoSize(bool auto_size)
{
  auto_size_ = auto_size;
  for (auto const & cloud_info : cloud_infos_) {
    cloud_info->cloud_->setAutoSize(auto_size);
  }
}

void PointCloudCommon::updateAlpha()
{
  for (auto const & cloud_info : cloud_infos_) {
    bool per_point_alpha = findChannelIndex(cloud_info->message_, "rgba") != -1;
    cloud_info->cloud_->setAlpha(alpha_property_->getFloat(), per_point_alpha);
  }
}

void PointCloudCommon::updateScreenDensity()
{
  for (auto const & cloud_info : cloud_infos_) {
    cloud_info->cloud_->setLevelOfDetail(screen_density_property_->getFloat() > 0.0f);
  }
  context_->queueRender();
}

// Approximate number of pixels covered by a box on screen, from its bounding sphere.
static double projectedArea(
  const Ogre::Camera * camera, const Ogre::AxisAlignedBox & box, double screen_area)
{
  // Pixels per world unit (at unit distance for perspective cameras), taken from the projection
  // matrix so that view controllers which set a custom projection are covered too.
  const Ogre::Real pixels_per_unit =
    camera->getProjectionMatrix()[1][1] * camera->getViewport()->getActualHeight() * 0.5f;
  const Ogre::Real radius = box.getHalfSize().length();
  Ogre::Real radius_pixels = radius * pixels_per_unit;
  if (camera->getProjectionType() == Ogre::PT_PERSPECTIVE) {
    const Ogre::Real distance = (camera->getDerivedPosition() - box.getCenter()).length();
    if (distance <= radius) {
      return screen_area;
    }
    radius_pixels /= distance;
  }
  return std::min(screen_area, static_cast<double>(Ogre::Math::PI * radius_pixels * radius_pixels));
}

void PointCloudCommon::updateLevelOfDetail()
{
  const float points_per_pixel = screen_density_property_->getFloat();
  auto view_manager = context_->getViewManager();
  auto view = view_manager ? view_manager->getCurrent() : nullptr;
  Ogre::Camera * camera = view ? view->getCamera() : nullptr;
  if (points_per_pixel <= 0.0f) {
    return;  // setLevelOfDetail(false) already removed the budget.
  }
  if (!camera || !camera->getViewport()) {
    // Do not keep a budget, or the camera it was computed for, that no view uses anymore.
    for (auto const & cloud_info : cloud_infos_) {
      cloud_info->cloud_->setPointBudget(std::numeric_limits<size_t>::max());
    }
    return;
  }
  const double screen_area = static_cast<double>(camera->getViewport()->getActualWidth()) *
    camera->getViewport()->getActualHeight();

  struct VisibleCloud
  {
    rviz_rendering::PointCloud * cloud;
    double points;
    double area;
  };
  std::vector<VisibleCloud> visible;
  double total_points = 0.0;
  for (auto const & cloud_info : cloud_infos_) {
    rviz_rendering::PointCloud * cloud = cloud_info->cloud_.get();
    const Ogre::AxisAlignedBox & box = cloud->getWorldBoundingBox(true);
    if (box.isNull() || box.isInfinite() || !camera->isVisible(box)) {
      // Culled in this view anyway; it does not take a share of the budget.
      cloud->setPointBudget(std::numeric_limits<size_t>::max(), camera);
      continue;
    }
    visible.push_back({cloud, static_cast<double>(cloud->getNumPoints()),
        std::max(1.0, projectedArea(camera, box, screen_area))});
    total_points += visible.back().points;
  }

  // Share points_per_pixel * screen_area points between the visible clouds: each cloud draws
  // min(points, level * area), with the level chosen to use up the budget ("water filling").
  // Clouds that are sparse on screen keep all their points, dense ones are thinned evenly.
  double remaining_budget = points_per_pixel * screen_area;
  double remaining_area = 0.0;
  for (auto const & entry : visible) {
    remaining_area += entry.area;
  }
  double level = std::numeric_limits<double>::max();
  if (total_points > remaining_budget) {
    std::sort(
      visible.begin(), visible.end(), [](const VisibleCloud & a, const VisibleCloud & b) {
        return a.points * b.area < b.points * a.area;
      });
    for (auto const & entry : visible) {
      level = remaining_budget / remaining_area;
      if (entry.points > level * entry.area) {
        break;
      }
      remaining_budget -= entry.points;
      remaining_area -= entry.area;
    }
  }
  // Keep a few points of every visible cloud, so that no cloud disappears entirely.
  const size_t min_points = 64;
  for (auto const & entry : visible) {
    const double points = level * entry.area;
    entry.cloud->setPointBudget(
      points < entry.points ?
      std::max(min_points, static_cast<size_t>(points)) : std::numeric_limits<size_t>::max(),
      camera);
  }
}

void PointCloudCommon::updateSelectable()
{
  bool selectable = selectable_property_->getBool();

  for (auto const & cloud_info : cloud_infos_) {
    cloud_info->setSelectable(selectable, getSelectionBoxSize(), context_);
  }
}

void PointCloudCommon::updateStyle()
{
  auto mode = static_cast<rviz_rendering::PointCloud::RenderMode>(style_property_->getOptionInt());
  if (mode == rviz_rendering::PointCloud::RM_POINTS) {
    point_world_size_property_->hide();
    point_pixel_size_property_->show();
  } else {
    point_world_size_property_->show();
    point_pixel_size_property_->hide();
  }
  for (auto const & cloud_info : cloud_infos_) {
    cloud_info->cloud_->setRenderMode(mode);
  }
  updateBillboardSize();
}

void PointCloudCommon::updateBillboardSize()
{
  auto mode = static_cast<rviz_rendering::PointCloud::RenderMode>(style_property_->getOptionInt());
  float size;
  if (mode == rviz_rendering::PointCloud::RM_POINTS) {
    size = point_pixel_size_property_->getFloat();
  } else {
    size = point_world_size_property_->getFloat();
  }
  for (auto & cloud_info : cloud_infos_) {
    cloud_info->cloud_->setDimensions(size, size, size);
    if (cloud_info->selection_handler_) {
      cloud_info->selection_handler_->setBoxSize(getSelectionBoxSize());
    }
  }
  context_->queueRender();
}

void PointCloudCommon::reset()
{
  std::unique_lock<std::mutex> lock(new_clouds_mutex_);
  cloud_infos_.clear();
  new_cloud_infos_.clear();
}

void PointCloudCommon::causeRetransform()
{
  needs_retransform_ = true;
}

void PointCloudCommon::update(std::chrono::nanoseconds wall_dt, std::chrono::nanoseconds ros_dt)
{
  (void) wall_dt;
  (void) ros_dt;

  float point_decay_time = decay_time_property_->getFloat();
  rclcpp::Time now = clock_->now();

  if (needs_retransform_) {
    retransform();
    needs_retransform_ = false;
  }

  collectObsoleteCloudInfos(point_decay_time, now);
  removeObsoleteCloudInfos();

  insertNewClouds(point_decay_time, now);

  updateTransformerProperties();
  updateStatus();
}

void PointCloudCommon::insertNewClouds(float point_decay_time, const rclcpp::Time & now)
{
  auto mode = static_cast<rviz_rendering::PointCloud::RenderMode>(style_property_->getOptionInt());

  std::unique_lock<std::mutex> lock(new_clouds_mutex_);
  if (!new_cloud_infos_.empty()) {
    float size = getSizeForRenderMode(mode);

    auto it = new_cloud_infos_.begin();
    auto end = new_cloud_infos_.end();
    for (; it != end; ++it) {
      CloudInfoPtr cloud_info = *it;

      // ignore point clouds that are too old, but keep at least one
      auto next = it; next++;
      if (next != end && cloudInfoIsDecayed(cloud_info, point_decay_time, now)) {
        continue;
      }

      bool per_point_alpha = findChannelIndex(cloud_info->message_, "rgba") != -1;

      cloud_info->cloud_.reset(new rviz_rendering::PointCloud());
      cloud_info->cloud_->setRenderMode(mode);
      cloud_info->cloud_->setLevelOfDetail(screen_density_property_->getFloat() > 0.0f);
      // The cloud takes over the points, so they are not kept twice.
      cloud_info->cloud_->addPoints(std::move(cloud_info->transformed_points_));
      cloud_info->transformed_points_.clear();
      cloud_info->cloud_->setAlpha(alpha_property_->getFloat(), per_point_alpha);
      cloud_info->cloud_->setDimensions(size, size, size);
      cloud_info->cloud_->setAutoSize(auto_size_);

      cloud_info->manager_ = context_->getSceneManager();

      cloud_info->scene_node_ = scene_node_->createChildSceneNode(
        cloud_info->position_,
        cloud_info->orientation_);

      cloud_info->scene_node_->attachObject(cloud_info->cloud_.get());

      cloud_info->setSelectable(selectable_property_->getBool(), getSelectionBoxSize(), context_);

      cloud_infos_.push_back(*it);
    }

    new_cloud_infos_.clear();
  }
}

float PointCloudCommon::getSizeForRenderMode(const rviz_rendering::PointCloud::RenderMode & mode)
{
  float size;
  if (mode == rviz_rendering::PointCloud::RM_POINTS) {
    size = point_pixel_size_property_->getFloat();
  } else {
    size = point_world_size_property_->getFloat();
  }
  return size;
}

void PointCloudCommon::updateTransformerProperties()
{
  std::unique_lock<std::mutex> lock(new_clouds_mutex_);

  if (new_xyz_transformer_ || new_color_transformer_) {
    for (auto & transformer : transformers_) {
      const std::string & name = transformer.first;
      TransformerInfo & info = transformer.second;

      setPropertiesHidden(info.xyz_props, name != xyz_transformer_property_->getStdString());
      setPropertiesHidden(
        info.color_props, name != color_transformer_property_->getStdString());

      if (name == xyz_transformer_property_->getStdString() ||
        name == color_transformer_property_->getStdString())
      {
        info.transformer->hideUnusedProperties();
      }
    }
  }

  new_xyz_transformer_ = false;
  new_color_transformer_ = false;
}

void PointCloudCommon::collectObsoleteCloudInfos(float point_decay_time, const rclcpp::Time & now)
{
  std::unique_lock<std::mutex> lock(new_clouds_mutex_);

  if (point_decay_time > 0.0 || !new_cloud_infos_.empty()) {
    while (!cloud_infos_.empty() &&
      cloudInfoIsDecayed(cloud_infos_.front(), point_decay_time, now))
    {
      cloud_infos_.front()->clear();
      obsolete_cloud_infos_.push_back(cloud_infos_.front());
      cloud_infos_.pop_front();
      context_->queueRender();
    }
  }
}

void PointCloudCommon::removeObsoleteCloudInfos()
{
  auto it = obsolete_cloud_infos_.begin();
  while (it != obsolete_cloud_infos_.end()) {
    if (!(*it)->selection_handler_.get() || !(*it)->selection_handler_->hasSelections()) {
      // erase() already returns an iterator to the next element; advancing again here would
      // skip it, so only step forward when nothing was removed.
      it = obsolete_cloud_infos_.erase(it);
    } else {
      ++it;
    }
  }
}

bool PointCloudCommon::cloudInfoIsDecayed(
  const CloudInfoPtr & cloud_info, float point_decay_time, const rclcpp::Time & now)
{
  return (now.nanoseconds() - cloud_info->receive_time_.nanoseconds()) / 1E9 >=
         point_decay_time;
}

void PointCloudCommon::setPropertiesHidden(
  const QList<rviz_common::properties::Property *> & props,
  bool hide)
{
  for (auto prop : props) {
    prop->setHidden(hide);
  }
}

void PointCloudCommon::updateTransformers(
  const sensor_msgs::msg::PointCloud2::ConstSharedPtr & cloud)
{
  std::string xyz_name = xyz_transformer_property_->getStdString();
  std::string color_name = color_transformer_property_->getStdString();

  xyz_transformer_property_->clearOptions();
  color_transformer_property_->clearOptions();

  // Get the channels that we could potentially render
  typedef std::set<std::pair<uint8_t, std::string>> S_string;
  S_string valid_xyz, valid_color;
  bool cur_xyz_valid = false;
  bool cur_color_valid = false;
  bool has_rgb_transformer = false;
  for (const auto & transformer : transformers_) {
    const std::string & name = transformer.first;
    const PointCloudTransformerPtr & trans = transformer.second.transformer;
    uint32_t mask = trans->supports(cloud);
    if (mask & PointCloudTransformer::Support_XYZ) {
      valid_xyz.insert(std::make_pair(trans->score(cloud), name));
      if (name == xyz_name) {
        cur_xyz_valid = true;
      }
      xyz_transformer_property_->addOptionStd(name);
    }

    if (mask & PointCloudTransformer::Support_Color) {
      valid_color.insert(std::make_pair(trans->score(cloud), name));
      if (name == color_name) {
        cur_color_valid = true;
      }
      if (name == "RGB8") {
        has_rgb_transformer = true;
      }
      color_transformer_property_->addOptionStd(name);
    }
  }

  if (!cur_xyz_valid) {
    if (!valid_xyz.empty()) {
      xyz_transformer_property_->setStringStd(valid_xyz.rbegin()->second);
    }
  }

  if (!cur_color_valid) {
    if (!valid_color.empty()) {
      if (has_rgb_transformer) {
        color_transformer_property_->setStringStd("RGB8");
      } else {
        color_transformer_property_->setStringStd(valid_color.rbegin()->second);
      }
    }
  }
}

void PointCloudCommon::updateStatus()
{
  std::stringstream ss;
  uint64_t total_point_count = 0;
  for (const auto & cloud_info : cloud_infos_) {
    total_point_count += cloud_info->cloud_->getNumPoints();
  }
  ss << "Showing [" << total_point_count << "] points from [" << cloud_infos_.size() <<
    "] messages";
  display_->setStatusStd(rviz_common::properties::StatusProperty::Ok, "Points", ss.str());
}

void PointCloudCommon::processMessage(const sensor_msgs::msg::PointCloud2::ConstSharedPtr cloud)
{
  CloudInfoPtr info(new CloudInfo);
  info->message_ = cloud;
  info->receive_time_ = clock_->now();

  if (transformCloud(info, true)) {
    rclcpp::Time time_stamp(cloud->header.stamp, RCL_ROS_TIME);

    std::unique_lock<std::mutex> lock(new_clouds_mutex_);
    new_cloud_infos_.push_back(info);
    display_->emitTimeSignal(time_stamp);
  }
}

void PointCloudCommon::updateXyzTransformer()
{
  std::unique_lock<std::recursive_mutex> lock(transformers_mutex_);
  if (transformers_.count(xyz_transformer_property_->getStdString()) == 0) {
    return;
  }
  new_xyz_transformer_ = true;
  causeRetransform();
}

void PointCloudCommon::updateColorTransformer()
{
  std::unique_lock<std::recursive_mutex> lock(transformers_mutex_);
  if (transformers_.count(color_transformer_property_->getStdString()) == 0) {
    return;
  }
  new_color_transformer_ = true;
  causeRetransform();
}

PointCloudTransformerPtr PointCloudCommon::getXYZTransformer(
  const sensor_msgs::msg::PointCloud2::ConstSharedPtr & cloud)
{
  std::unique_lock<std::recursive_mutex> lock(transformers_mutex_);
  auto it = transformers_.find(xyz_transformer_property_->getStdString());
  if (it != transformers_.end()) {
    const PointCloudTransformerPtr & trans = it->second.transformer;
    if (trans->supports(cloud) & PointCloudTransformer::Support_XYZ) {
      return trans;
    }
  }

  return PointCloudTransformerPtr();
}

PointCloudTransformerPtr PointCloudCommon::getColorTransformer(
  const sensor_msgs::msg::PointCloud2::ConstSharedPtr & cloud)
{
  std::unique_lock<std::recursive_mutex> lock(transformers_mutex_);
  auto it = transformers_.find(color_transformer_property_->getStdString());
  if (it != transformers_.end()) {
    const PointCloudTransformerPtr & trans = it->second.transformer;
    if (trans->supports(cloud) & PointCloudTransformer::Support_Color) {
      return trans;
    }
  }

  return PointCloudTransformerPtr();
}


void PointCloudCommon::retransform()
{
  std::unique_lock<std::recursive_mutex> lock(transformers_mutex_);

  for (auto const & cloud_info : cloud_infos_) {
    transformCloud(cloud_info, false);
    cloud_info->cloud_->clearAndRemoveAllPoints();
    cloud_info->cloud_->addPoints(std::move(cloud_info->transformed_points_));
    cloud_info->transformed_points_.clear();
  }
}

bool PointCloudCommon::transformCloud(const CloudInfoPtr & cloud_info, bool update_transformers)
{
  if (!cloud_info->scene_node_) {
    if (!context_->getFrameManager()->getTransform(
        cloud_info->message_->header,
        cloud_info->position_,
        cloud_info->orientation_))
    {
      display_->setMissingTransformToFixedFrame(cloud_info->message_->header.frame_id);
      return false;
    }
    display_->setTransformOk();
  }
  // Remove outdated error message
  display_->deleteStatusStd(message_status_name_);

  V_PointCloudPoint & cloud_points = cloud_info->transformed_points_;
  cloud_points.clear();

  size_t size = cloud_info->message_->width * cloud_info->message_->height;
  rviz_rendering::PointCloud::Point default_pt = {Ogre::Vector3::ZERO, Ogre::ColourValue(1, 1, 1)};
  cloud_points.resize(size, default_pt);

  if (!transformPoints(cloud_info, cloud_points, update_transformers)) {
    return false;
  }

  setProblematicPointsToInfinity(cloud_points);
  return true;
}

bool PointCloudCommon::transformPoints(
  const CloudInfoPtr & cloud_info, V_PointCloudPoint & cloud_points, bool update_transformers)
{
  Ogre::Matrix4 transform;
  transform.makeTransform(cloud_info->position_, Ogre::Vector3(1, 1, 1), cloud_info->orientation_);

  std::unique_lock<std::recursive_mutex> lock(transformers_mutex_);
  if (update_transformers) {
    updateTransformers(cloud_info->message_);
  }
  PointCloudTransformerPtr xyz_trans = getXYZTransformer(cloud_info->message_);
  PointCloudTransformerPtr color_trans = getColorTransformer(cloud_info->message_);

  if (cloud_info->message_->data.size() !=
    cloud_info->message_->width * cloud_info->message_->height * cloud_info->message_->point_step)
  {
    std::string status = "PointCloud contained not enough or too much data";
    display_->setStatusStd(
      rviz_common::properties::StatusProperty::Error, message_status_name_, status);
    return false;
  }

  if (!xyz_trans) {
    std::string status = "No position transformer available for cloud";
    display_->setStatusStd(
      rviz_common::properties::StatusProperty::Error, message_status_name_, status);
    return false;
  }

  if (!color_trans) {
    std::string status = "No color transformer available for cloud";
    display_->setStatusStd(
      rviz_common::properties::StatusProperty::Error, message_status_name_, status);
    return false;
  }

  xyz_trans->transform(
    cloud_info->message_, PointCloudTransformer::Support_XYZ, transform, cloud_points);
  color_trans->transform(
    cloud_info->message_, PointCloudTransformer::Support_Color, transform, cloud_points);
  return true;
}

void PointCloudCommon::setProblematicPointsToInfinity(V_PointCloudPoint & cloud_points)
{
  for (auto & cloud_point : cloud_points) {
    if (!rviz_common::validateFloats(cloud_point.position)) {
      cloud_point.position.x = rviz_rendering::PointCloud::kInvalidPointCoordinate;
      cloud_point.position.y = rviz_rendering::PointCloud::kInvalidPointCoordinate;
      cloud_point.position.z = rviz_rendering::PointCloud::kInvalidPointCoordinate;
    }
  }
}

void PointCloudCommon::addMessage(const sensor_msgs::msg::PointCloud::ConstSharedPtr cloud)
{
  addMessage(convertPointCloudToPointCloud2(cloud));
}

void PointCloudCommon::addMessage(const sensor_msgs::msg::PointCloud2::ConstSharedPtr cloud)
{
  processMessage(cloud);
}

void PointCloudCommon::setXyzTransformerOptions(rviz_common::properties::EnumProperty * prop)
{
  fillTransformerOptions(prop, PointCloudTransformer::Support_XYZ);
}

void PointCloudCommon::setColorTransformerOptions(rviz_common::properties::EnumProperty * prop)
{
  fillTransformerOptions(prop, PointCloudTransformer::Support_Color);
}

void PointCloudCommon::fillTransformerOptions(
  rviz_common::properties::EnumProperty * prop,
  uint32_t mask)
{
  prop->clearOptions();

  if (cloud_infos_.empty()) {
    return;
  }

  std::unique_lock<std::recursive_mutex> lock(transformers_mutex_);

  const sensor_msgs::msg::PointCloud2::ConstSharedPtr & msg = cloud_infos_.front()->message_;

  for (const auto & transformer : transformers_) {
    const PointCloudTransformerPtr & trans = transformer.second.transformer;
    if ((trans->supports(msg) & mask) == mask) {
      prop->addOption(QString::fromStdString(transformer.first));
    }
  }
}

void PointCloudCommon::onDisable()
{
  for (const auto & cloud_info : cloud_infos_) {
    cloud_info->selection_handler_.reset();
  }
  for (const auto & obsolete_cloud_info : obsolete_cloud_infos_) {
    obsolete_cloud_info->selection_handler_.reset();
  }
}

float PointCloudCommon::getSelectionBoxSize()
{
  return style_property_->getOptionInt() != rviz_rendering::PointCloud::RM_POINTS ?
         point_world_size_property_->getFloat() : 0.004f;
}

}  // namespace rviz_default_plugins
