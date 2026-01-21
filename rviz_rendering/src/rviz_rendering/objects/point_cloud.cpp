// Copyright (c) 2008, Willow Garage, Inc.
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


#include "rviz_rendering/objects/point_cloud.hpp"

#include <algorithm>
#include <cassert>
#include <cmath>
#include <limits>
#include <numeric>
#include <sstream>
#include <utility>
#include <vector>

#ifdef _MSC_VER
#include <intrin.h>
#endif

#include <OgreHardwareBuffer.h>
#include <OgreSceneManager.h>
#include <OgreSceneNode.h>
#include <OgreVector.h>
#include <OgreQuaternion.h>
#include <OgreManualObject.h>
#include <OgreMaterialManager.h>
#include <OgreBillboardSet.h>
#include <OgreBillboard.h>
#include <OgreTexture.h>
#include <OgreTextureManager.h>
#include <OgreSharedPtr.h>
#include <OgreTechnique.h>
#include <OgreCamera.h>

#include "rviz_rendering/custom_parameter_indices.hpp"
#include "rviz_rendering/logging.hpp"
#include "rviz_rendering/material_manager.hpp"
#include "rviz_rendering/render_system.hpp"

// TODO(greimela): Add again after clearing up the module dependencies
// #include "rviz_rendering/selection/forwards.hpp"

#define VERTEX_BUFFER_CAPACITY (36 * 1024 * 10)

namespace rviz_rendering
{

static float g_point_vertices[3] =
{
  0.0f, 0.0f, 0.0f
};

static float g_billboard_vertices[6 * 3] =
{
  -0.5f, 0.5f, 0.0f,
  -0.5f, -0.5f, 0.0f,
  0.5f, 0.5f, 0.0f,
  0.5f, 0.5f, 0.0f,
  -0.5f, -0.5f, 0.0f,
  0.5f, -0.5f, 0.0f,
};

static float g_billboard_sphere_vertices[3 * 3] =
{
  0.0f, 1.0f, 0.0f,
  -0.866025404f, -0.5f, 0.0f,
  0.866025404f, -0.5f, 0.0f,
};

static float g_box_vertices[6 * 6 * 3] =
{
  // front
  -0.5f, 0.5f, -0.5f,
  -0.5f, -0.5f, -0.5f,
  0.5f, 0.5f, -0.5f,
  0.5f, 0.5f, -0.5f,
  -0.5f, -0.5f, -0.5f,
  0.5f, -0.5f, -0.5f,

  // back
  -0.5f, 0.5f, 0.5f,
  0.5f, 0.5f, 0.5f,
  -0.5f, -0.5f, 0.5f,
  0.5f, 0.5f, 0.5f,
  0.5f, -0.5f, 0.5f,
  -0.5f, -0.5f, 0.5f,

  // right
  0.5f, 0.5f, 0.5f,
  0.5f, 0.5f, -0.5f,
  0.5f, -0.5f, 0.5f,
  0.5f, 0.5f, -0.5f,
  0.5f, -0.5f, -0.5f,
  0.5f, -0.5f, 0.5f,

  // left
  -0.5f, 0.5f, 0.5f,
  -0.5f, -0.5f, 0.5f,
  -0.5f, 0.5f, -0.5f,
  -0.5f, 0.5f, -0.5f,
  -0.5f, -0.5f, 0.5f,
  -0.5f, -0.5f, -0.5f,

  // top
  -0.5f, 0.5f, -0.5f,
  0.5f, 0.5f, -0.5f,
  -0.5f, 0.5f, 0.5f,
  0.5f, 0.5f, -0.5f,
  0.5f, 0.5f, 0.5f,
  -0.5f, 0.5f, 0.5f,

  // bottom
  -0.5f, -0.5f, -0.5f,
  -0.5f, -0.5f, 0.5f,
  0.5f, -0.5f, -0.5f,
  0.5f, -0.5f, -0.5f,
  -0.5f, -0.5f, 0.5f,
  0.5f, -0.5f, 0.5f,
};

Ogre::String PointCloud::sm_Type = "PointCloud";

uint32_t PointCloud::getVerticesPerPoint()
{
  if (current_mode_supports_geometry_shader_) {
    return 1;
  }
  switch (render_mode_) {
    case RM_POINTS:
      return 1;
    case RM_SQUARES:
      return 6;
    case RM_FLAT_SQUARES:
      return 6;
    case RM_SPHERES:
      return 3;
    case RM_TILES:
      return 6;
    case RM_BOXES:
      return 36;
    default:
      throw std::runtime_error("unexpected render_mode_");
  }
}

float * PointCloud::getVertices()
{
  if (current_mode_supports_geometry_shader_) {
    return g_point_vertices;
  }
  switch (render_mode_) {
    case RM_POINTS:
      return g_point_vertices;
    case RM_SQUARES:
      return g_billboard_vertices;
    case RM_FLAT_SQUARES:
      return g_billboard_vertices;
    case RM_SPHERES:
      return g_billboard_sphere_vertices;
    case RM_TILES:
      return g_billboard_vertices;
    case RM_BOXES:
      return g_box_vertices;
    default:
      throw std::runtime_error("unexpected render_mode_");
  }
}

Ogre::MaterialPtr PointCloud::getMaterialForRenderMode(RenderMode mode)
{
  switch (mode) {
    case RM_POINTS:
      return Ogre::MaterialPtr(point_material_);
    case RM_SQUARES:
      return Ogre::MaterialPtr(square_material_);
    case RM_FLAT_SQUARES:
      return Ogre::MaterialPtr(flat_square_material_);
    case RM_SPHERES:
      return Ogre::MaterialPtr(sphere_material_);
    case RM_TILES:
      return Ogre::MaterialPtr(tile_material_);
    case RM_BOXES:
      return Ogre::MaterialPtr(box_material_);
    default:
      throw std::runtime_error("unexpected render_mode_");
  }
}

static bool isGeometryShaderTechnique(const Ogre::Technique * technique)
{
  const std::string & name = technique->getName();
  return name == "gp" || name.rfind("gp_", 0) == 0;
}

static void removeGeometryShaderTechniques(const Ogre::MaterialPtr & material)
{
  for (auto i = material->getTechniques().size(); i-- > 0; ) {
    if (isGeometryShaderTechnique(material->getTechniques()[i])) {
      material->removeTechnique(static_cast<uint16_t>(i));
    }
  }
}

void loadPointCloudMaterial(const Ogre::MaterialPtr & material)
{
  material->load();

  const auto & techniques = material->getTechniques();
  const bool all_gp_supported = std::all_of(
    techniques.begin(), techniques.end(), [](const Ogre::Technique * technique) {
      return !isGeometryShaderTechnique(technique) || technique->isSupported();
    });
  if (!all_gp_supported) {
    removeGeometryShaderTechniques(material);
    material->compile();
  }
}

void loadPointCloudMaterial(const Ogre::MaterialPtr & material, int glsl_version)
{
  if (glsl_version < 150) {
    removeGeometryShaderTechniques(material);
  }
  loadPointCloudMaterial(material);
}

PointCloud::PointCloud()
: point_count_(0),
  common_direction_(Ogre::Vector3::NEGATIVE_UNIT_Z),
  common_up_vector_(Ogre::Vector3::UNIT_Y),
  color_by_index_(false),
  level_of_detail_(false),
  point_budget_camera_(nullptr),
  current_mode_supports_geometry_shader_(false)
{
  setAlpha(1.0f);
  setRenderMode(RM_SPHERES);
  setDimensions(0.01f, 0.01f, 0.01f);

  clear();
}

PointCloud::~PointCloud()
{
  clear();
}

const Ogre::AxisAlignedBox & PointCloud::getBoundingBox() const
{
  return bounding_box_;
}

float PointCloud::getBoundingRadius() const
{
  return bounding_box_.isNull() ?
         0.0f :
         Ogre::Math::Sqrt(
    std::max(
      bounding_box_.getMaximum().squaredLength(),
      bounding_box_.getMinimum().squaredLength()));
}

void PointCloud::getWorldTransforms(Ogre::Matrix4 * xform) const
{
  *xform = _getParentNodeFullTransform();
}

const Ogre::String & PointCloud::getMovableType() const
{
  return sm_Type;
}

uint16_t PointCloud::getNumWorldTransforms() const
{
  return 1;
}

void PointCloud::setName(const std::string & name)
{
  mName = name;
}

void PointCloud::clear()
{
  point_count_ = 0;
  bounding_box_.setNull();

  if (getParentSceneNode()) {
    getParentSceneNode()->needUpdate();
  }

  renderables_.clear();
}

void PointCloud::clearAndRemoveAllPoints()
{
  clear();
  points_.clear();
}

void PointCloud::regenerateAll()
{
  if (point_count_ == 0) {
    return;
  }

  V_Point points = getPoints();
  points_.clear();

  clear();

  addPoints(std::move(points));
}

void PointCloud::setColorByIndex(bool set)
{
  color_by_index_ = set;
  regenerateAll();
}

void PointCloud::setHighlightColor(float r, float g, float b)
{
  Ogre::Vector4 highlight(r, g, b, 0.0f);

  for (auto & renderable : renderables_) {
    renderable->setCustomParameter(RVIZ_RENDERING_HIGHLIGHT_PARAMETER, highlight);
  }
}

void PointCloud::setRenderMode(RenderMode mode)
{
  render_mode_ = mode;

  current_material_ = getMaterialForRenderMode(mode);
  current_material_->load();

  if (changingGeometrySupportIsNecessary(current_material_)) {
    renderables_.clear();
  }

  for (auto & renderable : renderables_) {
    renderable->setMaterial(current_material_);
  }

  regenerateAll();
}

bool PointCloud::changingGeometrySupportIsNecessary(Ogre::MaterialPtr const material)
{
  bool geom_support_changed = false;
  Ogre::Technique * best = material->getBestTechnique();
  if (best) {
    if (material->getBestTechnique()->getName() == "gp") {
      if (!current_mode_supports_geometry_shader_) {
        geom_support_changed = true;
      }

      current_mode_supports_geometry_shader_ = true;
    } else {
      if (current_mode_supports_geometry_shader_) {
        geom_support_changed = true;
      }

      current_mode_supports_geometry_shader_ = false;
    }
  } else {
    geom_support_changed = true;
    current_mode_supports_geometry_shader_ = false;

    RVIZ_RENDERING_LOG_ERROR_STREAM(
      "No techniques available for material [" << material->getName().c_str() << "]");
  }
  return geom_support_changed;
}

void PointCloud::setDimensions(float width, float height, float depth)
{
  point_extensions_ = Ogre::Vector4(width, height, depth, 0.0f);

  for (auto & renderable : renderables_) {
    renderable->setCustomParameter(RVIZ_RENDERING_SIZE_PARAMETER, point_extensions_);
  }
}

void PointCloud::setAutoSize(bool auto_size)
{
  for (auto & renderable : renderables_) {
    renderable->setCustomParameter(RVIZ_RENDERING_AUTO_SIZE_PARAMETER, Ogre::Vector4(auto_size));
  }
}

void PointCloud::setCommonDirection(const Ogre::Vector3 & vec)
{
  common_direction_ = vec;

  for (auto & renderable : renderables_) {
    renderable->setCustomParameter(RVIZ_RENDERING_NORMAL_PARAMETER, Ogre::Vector4(vec));
  }
}

void PointCloud::setCommonUpVector(const Ogre::Vector3 & vec)
{
  common_up_vector_ = vec;
  for (auto & renderable : renderables_) {
    renderable->setCustomParameter(RVIZ_RENDERING_UP_PARAMETER, Ogre::Vector4(vec));
  }
}

void setAlphaBlending(const Ogre::MaterialPtr & mat)
{
  if (mat->getBestTechnique()) {
    mat->getBestTechnique()->setSceneBlending(Ogre::SBT_TRANSPARENT_ALPHA);
    mat->getBestTechnique()->setDepthWriteEnabled(false);
  }
}

void setReplace(const Ogre::MaterialPtr & mat)
{
  if (mat->getBestTechnique()) {
    mat->getBestTechnique()->setSceneBlending(Ogre::SBT_REPLACE);
    mat->getBestTechnique()->setDepthWriteEnabled(true);
  }
}

// The materials of all point clouds only differ in their blending mode; everything else is set
// per renderable with custom parameters. Sharing them lets Ogre render many clouds in one pass
// instead of switching materials for every cloud. They are shared by every PointCloud, so never
// change them for a single cloud, and they live as long as the MaterialManager.
static Ogre::MaterialPtr getSharedMaterial(const std::string & base_name, bool alpha_blending)
{
  const std::string name = base_name + (alpha_blending ? "/AlphaBlended" : "/Opaque");
  auto & manager = Ogre::MaterialManager::getSingleton();
  Ogre::MaterialPtr material = manager.getByName(name);
  if (!material) {
    material = manager.getByName(base_name)->clone(name);
    loadPointCloudMaterial(material);
    if (alpha_blending) {
      setAlphaBlending(material);
    } else {
      setReplace(material);
    }
  }
  return material;
}

void PointCloud::setMaterials(bool alpha_blending)
{
  point_material_ = getSharedMaterial("rviz/PointCloudPoint", alpha_blending);
  square_material_ = getSharedMaterial("rviz/PointCloudSquare", alpha_blending);
  flat_square_material_ = getSharedMaterial("rviz/PointCloudFlatSquare", alpha_blending);
  sphere_material_ = getSharedMaterial("rviz/PointCloudSphere", alpha_blending);
  tile_material_ = getSharedMaterial("rviz/PointCloudTile", alpha_blending);
  box_material_ = getSharedMaterial("rviz/PointCloudBox", alpha_blending);

  if (current_material_) {
    current_material_ = getMaterialForRenderMode(render_mode_);
    for (auto & renderable : renderables_) {
      renderable->setMaterial(current_material_);
    }
  }
}

void PointCloud::setAlpha(float alpha, bool per_point_alpha)
{
  alpha_ = alpha;

  setMaterials(alpha < rviz_rendering::unit_alpha_threshold || per_point_alpha);

  Ogre::Vector4 alpha4(alpha_, alpha_, alpha_, alpha_);
  for (auto & renderable : renderables_) {
    renderable->setCustomParameter(RVIZ_RENDERING_ALPHA_PARAMETER, alpha4);
  }
}

void PointCloud::setColor(const Ogre::ColourValue & color)
{
  for (auto & point : points_) {
    point.color = color.getAsRGBA();
  }
  regenerateAll();
}

// Whether a point has a real position, i.e. is finite and not at kInvalidPointCoordinate.
static bool isValidPoint(const Ogre::Vector3 & position)
{
  const bool finite =
    std::isfinite(position.x) && std::isfinite(position.y) && std::isfinite(position.z);
  const bool placeholder = position.x == PointCloud::kInvalidPointCoordinate &&
    position.y == PointCloud::kInvalidPointCoordinate &&
    position.z == PointCloud::kInvalidPointCoordinate;
  return finite && !placeholder;
}

// A step through [0, n) that visits every index once and spreads consecutive visits evenly
// (golden ratio), so that any prefix of the visiting order is a uniform subset.
static uint32_t lowDiscrepancyStride(uint32_t n)
{
  if (n < 3) {
    return 1;
  }
  auto stride = static_cast<uint32_t>(n * 0.6180339887);
  while (std::gcd(stride, n) != 1) {
    ++stride;
  }
  return stride;
}

// Index of the highest set bit of v, which must not be 0.
static int highestSetBit(uint64_t v)
{
#ifdef _MSC_VER
  unsigned long index;  // NOLINT(runtime/int): _BitScanReverse64 takes an unsigned long
  _BitScanReverse64(&index, v);
  return static_cast<int>(index);
#else
  return 63 - __builtin_clzll(v);
#endif
}

// Spreads the low 21 bits of v so that there are two zero bits between each of them.
static uint64_t spreadBits(uint64_t v)
{
  v &= 0x1fffff;
  v = (v | v << 32) & 0x1f00000000ffffull;
  v = (v | v << 16) & 0x1f0000ff0000ffull;
  v = (v | v << 8) & 0x100f00f00f00f00full;
  v = (v | v << 4) & 0x10c30c30c30c30c3ull;
  v = (v | v << 2) & 0x1249249249249249ull;
  return v;
}

// Orders n points so that every prefix of the order covers the space they occupy evenly:
// first one point per coarse voxel, then one more per voxel of half that size, and so on.
// Sparse regions are therefore kept when a prefix is drawn, redundant points go last.
static std::vector<uint32_t> levelOfDetailOrder(
  std::vector<PointCloud::Point>::const_iterator first, uint32_t n)
{
  constexpr int kLevels = 12;
  // Level l has voxels with an edge of extent / 2^(l + 2), so it uses the top l + 2 bits of
  // each axis of a voxel index with kBits bits.
  constexpr int kBits = kLevels + 1;
  constexpr int kIndexBits = 25;
  static_assert(3 * kBits + kIndexBits <= 64, "voxel code and index must fit in 64 bits");
  assert(n < (1u << kIndexBits));

  // Points that are not valid are left out of the grid, which they would otherwise stretch so
  // much that all valid points fall into a few voxels; they stay at the last level.
  Ogre::AxisAlignedBox box;
  std::vector<uint32_t> valid;
  valid.reserve(n);
  for (uint32_t i = 0; i < n; ++i) {
    if (isValidPoint(first[i].position)) {
      box.merge(first[i].position);
      valid.push_back(i);
    }
  }
  const Ogre::Real extent = box.isFinite() ? box.getSize().length() : 0.0f;
  std::vector<uint8_t> level(n, kLevels);

  if (extent > 0.0f && std::isfinite(extent)) {
    // Sort the points by the Morton code of their finest voxel (index in the low bits), so the
    // voxels of every level are contiguous. A point is the first of its voxel at the coarsest
    // level at which its code differs from the previous one.
    const Ogre::Vector3 minimum = box.getMinimum();
    const Ogre::Real scale = static_cast<Ogre::Real>(1 << kBits) / extent;
    const auto quantize = [scale](Ogre::Real v) {
        return static_cast<uint64_t>(
          std::min(std::max(v * scale, 0.0f), static_cast<Ogre::Real>((1 << kBits) - 1)));
      };
    std::vector<uint64_t> codes(valid.size());
    for (size_t k = 0; k < valid.size(); ++k) {
      const uint32_t i = valid[k];
      const Ogre::Vector3 v = first[i].position - minimum;
      codes[k] = (spreadBits(quantize(v.x)) << 2 | spreadBits(quantize(v.y)) << 1 |
        spreadBits(quantize(v.z))) << kIndexBits | i;
    }
    std::vector<uint64_t> sorted(codes.size());
    for (int shift = kIndexBits; shift < 64; shift += 8) {
      uint32_t count[257] = {0};
      for (uint64_t code : codes) {
        ++count[((code >> shift) & 255) + 1];
      }
      std::partial_sum(count, count + 257, count);
      for (uint64_t code : codes) {
        sorted[count[(code >> shift) & 255]++] = code;
      }
      codes.swap(sorted);
    }
    for (size_t k = 0; k < codes.size(); ++k) {
      const auto i = static_cast<uint32_t>(codes[k] & ((1u << kIndexBits) - 1));
      const uint64_t difference = k == 0 ? ~0ull : (codes[k] ^ codes[k - 1]) >> kIndexBits;
      if (difference != 0) {
        const int highest_bit = highestSetBit(difference);
        const int depth = k == 0 ? 0 : kBits - 1 - highest_bit / 3;
        level[i] = static_cast<uint8_t>(std::min(kLevels, std::max(0, depth - 1)));
      }
    }
  }

  // Sort by level; inside a level, spread the points with a low discrepancy stride.
  std::vector<uint32_t> count(kLevels + 2, 0);
  for (uint32_t i = 0; i < n; ++i) {
    ++count[level[i] + 1];
  }
  std::partial_sum(count.begin(), count.end(), count.begin());
  std::vector<uint32_t> by_level(n);
  std::vector<uint32_t> next(count.begin(), count.end() - 1);
  for (uint32_t i = 0; i < n; ++i) {
    by_level[next[level[i]]++] = i;
  }
  std::vector<uint32_t> order(n);
  for (int l = 0; l <= kLevels; ++l) {
    const uint32_t begin = count[l];
    const uint32_t size = count[l + 1] - begin;
    const uint32_t stride = lowDiscrepancyStride(size);
    uint32_t index = 0;
    for (uint32_t k = 0; k < size; ++k) {
      order[begin + k] = by_level[begin + index];
      index += stride;
      if (index >= size) {
        index -= size;
      }
    }
  }
  return order;
}

void PointCloud::addPoints(
  std::vector<Point>::iterator start_iterator,
  std::vector<Point>::iterator stop_iterator)
{
  if (stop_iterator - start_iterator <= 0) {
    return;
  }
  auto num_points = static_cast<uint32_t>(std::distance(start_iterator, stop_iterator));
  points_.reserve(points_.size() + num_points);
  for (auto point = start_iterator; point != stop_iterator; ++point) {
    points_.push_back({point->position, point->color.getAsRGBA()});
  }
  createRenderablesForPoints(start_iterator, stop_iterator);
}

void PointCloud::addPoints(std::vector<Point> && points)
{
  addPoints(points.begin(), points.end());
  // The points are stored packed, so the buffer cannot be taken over; free it instead, as callers
  // rely on the move to release their copy.
  std::vector<Point>().swap(points);
}

void PointCloud::createRenderablesForPoints(
  std::vector<Point>::iterator start_iterator,
  std::vector<Point>::iterator stop_iterator)
{
  auto num_points = static_cast<uint32_t>(std::distance(start_iterator, stop_iterator));

  const float * vertices = getVertices();
  const uint32_t vertices_per_point = getVerticesPerPoint();

  for (auto chunk_start = start_iterator; chunk_start < stop_iterator; ) {
    RenderableInternals internals =
      createNewRenderable(static_cast<uint32_t>(stop_iterator - chunk_start));
    const uint32_t chunk_size = internals.buffer_size / vertices_per_point;
    // With level of detail, a renderable draws a prefix of its buffer, so fill it in an order
    // in which every prefix covers the whole chunk.
    const std::vector<uint32_t> order =
      level_of_detail_ ? levelOfDetailOrder(chunk_start, chunk_size) : std::vector<uint32_t>();

    for (uint32_t i = 0; i < chunk_size; ++i) {
      auto current_point = chunk_start + (order.empty() ? i : order[i]);
      if (isValidPoint(current_point->position)) {
        internals.aabb.merge(current_point->position);
      }
      addPointToHardwareBuffer(
        internals, current_point,
        static_cast<uint32_t>(current_point - start_iterator),
        vertices, vertices_per_point);
    }
    assert(internals.noBufferOverflowOccurred());

    finishRenderable(internals, internals.current_vertex_count);
    chunk_start += chunk_size;
  }

  point_count_ += num_points;

  if (getParentSceneNode()) {
    getParentSceneNode()->needUpdate();
  }
}

PointCloud::RenderableInternals
PointCloud::createNewRenderable(uint32_t number_of_points_to_be_added)
{
  RenderableInternals internals;
  // In 64 bits: a large cloud times up to 36 vertices per point overflows 32 bits.
  internals.buffer_size = static_cast<uint32_t>(
    std::min<uint64_t>(
      VERTEX_BUFFER_CAPACITY,
      static_cast<uint64_t>(number_of_points_to_be_added) * getVerticesPerPoint()));

  internals.rend = createRenderable(internals.buffer_size, getRenderOperationType());

  internals.float_buffer = reinterpret_cast<float *>(internals.rend->getBuffer()
    ->lock(Ogre::HardwareBuffer::HBL_NO_OVERWRITE));

  internals.aabb.setNull();
  return internals;
}

Ogre::RenderOperation::OperationType PointCloud::getRenderOperationType() const
{
  Ogre::RenderOperation::OperationType op_type;
  if (current_mode_supports_geometry_shader_) {
    op_type = Ogre::RenderOperation::OT_POINT_LIST;
  } else {
    if (render_mode_ == RM_POINTS) {
      op_type = Ogre::RenderOperation::OT_POINT_LIST;
    } else {
      op_type = Ogre::RenderOperation::OT_TRIANGLE_LIST;
    }
  }
  return op_type;
}

void
PointCloud::finishRenderable(
  PointCloud::RenderableInternals internals,
  uint32_t vertex_count_of_renderable)
{
  Ogre::RenderOperation * op = internals.rend->getRenderOperation();
  op->vertexData->vertexCount = vertex_count_of_renderable - op->vertexData->vertexStart;
  internals.rend->setBoundingBox(internals.aabb);
  bounding_box_.merge(internals.aabb);
  assert(
    op->vertexData->vertexCount + op->vertexData->vertexStart <=
    internals.rend->getBuffer()->getNumVertices());

  internals.rend->getBuffer()->unlock();
}

uint32_t PointCloud::getColorForPoint(
  uint32_t current_point,
  std::vector<PointCloud::Point>::iterator point) const
{
  uint32_t color;

  if (color_by_index_) {
    // convert to ColourValue, so we can then convert to the rendersystem-specific color type
    color = (current_point + point_count_ + 1);
    Ogre::ColourValue c;
    c.a = 1.0f;
    c.r = ((color >> 16) & 0xff) / 255.0f;
    c.g = ((color >> 8) & 0xff) / 255.0f;
    c.b = (color & 0xff) / 255.0f;
    color = c.getAsBYTE();
  } else {
    color = point->color.getAsBYTE();
  }
  return color;
}

void
PointCloud::addPointToHardwareBuffer(
  PointCloud::RenderableInternals & internals,
  std::vector<PointCloud::Point>::iterator point, uint32_t current_point,
  const float * vertices, uint32_t vertices_per_point)
{
  uint32_t color = getColorForPoint(current_point, point);
  float * float_buffer = internals.float_buffer;

  float x = point->position.x;
  float y = point->position.y;
  float z = point->position.z;

  for (uint32_t j = 0; j < vertices_per_point; ++j) {
    *float_buffer++ = x;
    *float_buffer++ = y;
    *float_buffer++ = z;

    if (!current_mode_supports_geometry_shader_) {
      *float_buffer++ = vertices[(j * 3)];
      *float_buffer++ = vertices[(j * 3) + 1];
      *float_buffer++ = vertices[(j * 3) + 2];
    }

    auto iptr = reinterpret_cast<uint32_t *>(float_buffer);
    *iptr = color;
    ++float_buffer;
  }
#ifndef NDEBUG
  size_t num_vertices = internals.rend->getBuffer()->getNumVertices();
  size_t vertex_size =
    internals.rend->getRenderOperation()->vertexData->vertexDeclaration->getVertexSize(0);
  assert(
    reinterpret_cast<uint8_t *>(float_buffer) <=
    reinterpret_cast<uint8_t *>(internals.float_buffer) + num_vertices * vertex_size);
#endif

  internals.float_buffer = float_buffer;
  internals.current_vertex_count += vertices_per_point;
}

PointCloud::RenderableInternals
PointCloud::addPointToHardwareBuffer(
  PointCloud::RenderableInternals internals,
  std::vector<PointCloud::Point>::iterator point, uint32_t current_point)
{
  addPointToHardwareBuffer(internals, point, current_point, getVertices(), getVerticesPerPoint());
  return internals;
}

void PointCloud::popPoints(uint32_t num_points)
{
  assert(num_points <= point_count_);

  points_.erase(points_.begin(), points_.begin() + num_points);
  point_count_ -= num_points;

  if (level_of_detail_) {
    // The oldest points are spread over the buffers in level of detail order, so rebuild all
    // buffers. This copies and re-sorts the whole cloud on every call; nothing in RViz pops
    // points from a cloud with level of detail, which only PointCloudCommon enables.
    V_Point points = getPoints();
    points_.clear();
    clear();
    addPoints(points.begin(), points.end());
    return;
  }

  uint32_t vpp = getVerticesPerPoint();
  size_t popped_count = removePointsFromRenderables(num_points, vpp);
  (void) popped_count;

  assert(popped_count == num_points * vpp);

  resetBoundingBoxForCurrentPoints();

  if (getParentSceneNode()) {
    getParentSceneNode()->needUpdate();
  }
}

std::vector<PointCloud::Point> PointCloud::getPoints()
{
  V_Point points(points_.size());
  for (size_t i = 0; i < points_.size(); ++i) {
    points[i] = getPoint(static_cast<uint32_t>(i));
  }
  return points;
}

PointCloud::Point PointCloud::getPoint(uint32_t index) const
{
  Point point;
  point.position = points_[index].position;
  point.color.setAsRGBA(points_[index].color);
  return point;
}

size_t PointCloud::removePointsFromRenderables(
  uint32_t number_of_points, uint32_t
  vertices_per_point)
{
  size_t popped_count = 0;
  while (popped_count < number_of_points * vertices_per_point) {
    PointCloudRenderablePtr rend = renderables_.front();
    Ogre::RenderOperation * op = rend->getRenderOperation();

    size_t popped_in_renderable = std::min(
      static_cast<size_t>(number_of_points * vertices_per_point - popped_count),
      static_cast<size_t>(op->vertexData->vertexCount));
    op->vertexData->vertexStart += popped_in_renderable;
    op->vertexData->vertexCount -= popped_in_renderable;

    popped_count += popped_in_renderable;

    if (op->vertexData->vertexCount == 0) {
      renderables_.pop_front();
    }
  }
  return popped_count;
}

void PointCloud::resetBoundingBoxForCurrentPoints()
{
  bounding_box_.setNull();
  for (uint32_t i = 0; i < point_count_; ++i) {
    if (isValidPoint(points_[i].position)) {
      bounding_box_.merge(points_[i].position);
    }
  }
}

void PointCloud::setLevelOfDetail(bool enabled)
{
  if (enabled != level_of_detail_) {
    level_of_detail_ = enabled;
    regenerateAll();
  }
  if (!enabled) {
    setPointBudget(std::numeric_limits<size_t>::max());
  }
}

void PointCloud::setPointBudget(size_t max_points, const Ogre::Camera * camera)
{
  point_budget_camera_ = camera;
  const double fraction = point_count_ > 0 && level_of_detail_ ?
    std::min(1.0, static_cast<double>(max_points) / point_count_) : 1.0;
  const uint32_t vertices_per_point = getVerticesPerPoint();
  for (auto & renderable : renderables_) {
    size_t limit = std::numeric_limits<size_t>::max();
    if (fraction < 1.0) {
      const size_t points = renderable->getRenderOperation()->vertexData->vertexCount /
        vertices_per_point;
      limit = static_cast<size_t>(std::ceil(fraction * points)) * vertices_per_point;
    }
    renderable->setVertexLimit(limit);
  }
}

void PointCloud::_notifyCurrentCamera(Ogre::Camera * camera)
{
  Ogre::MovableObject::_notifyCurrentCamera(camera);
  // The render queue is built and drawn for one camera at a time.
  const bool budget_applies = !point_budget_camera_ || camera == point_budget_camera_;
  for (auto & renderable : renderables_) {
    renderable->setVertexLimitEnabled(budget_applies);
  }
}

void PointCloud::_updateRenderQueue(Ogre::RenderQueue * queue)
{
  for (auto & renderable : renderables_) {
    queue->addRenderable(renderable.get());
  }
}

void PointCloud::_notifyAttached(Ogre::Node * parent, bool isTagPoint)
{
  Ogre::MovableObject::_notifyAttached(parent, isTagPoint);
}

void PointCloud::setPickColor(const Ogre::ColourValue & color)
{
  pick_color_ = color;
  Ogre::Vector4 pick_col(pick_color_.r, pick_color_.g, pick_color_.b, pick_color_.a);

  for (auto & renderable : renderables_) {
    renderable->setCustomParameter(RVIZ_RENDERING_PICK_COLOR_PARAMETER, pick_col);
  }
  // TODO(greimela): Add again after clearing up the module dependencies
//  getUserObjectBindings().setUserAny( "pick_handle", Ogre::Any(
// selection::colorToHandle( color )));
}

PointCloudRenderablePtr PointCloud::createRenderable(
  int num_points,
  Ogre::RenderOperation::OperationType operation_type)
{
  PointCloudRenderablePtr rend(new PointCloudRenderable(
      this, num_points, !current_mode_supports_geometry_shader_, operation_type));
  rend->setMaterial(current_material_);
  Ogre::Vector4 alpha(alpha_, 0.0f, 0.0f, 0.0f);
  Ogre::Vector4 highlight(0.0f, 0.0f, 0.0f, 0.0f);
  Ogre::Vector4 pick_col(pick_color_.r, pick_color_.g, pick_color_.b, pick_color_.a);
  rend->setCustomParameter(RVIZ_RENDERING_SIZE_PARAMETER, Ogre::Vector4(point_extensions_));
  rend->setCustomParameter(RVIZ_RENDERING_ALPHA_PARAMETER, alpha);
  rend->setCustomParameter(RVIZ_RENDERING_HIGHLIGHT_PARAMETER, highlight);
  rend->setCustomParameter(RVIZ_RENDERING_PICK_COLOR_PARAMETER, pick_col);
  rend->setCustomParameter(RVIZ_RENDERING_NORMAL_PARAMETER, Ogre::Vector4(common_direction_));
  rend->setCustomParameter(RVIZ_RENDERING_UP_PARAMETER, Ogre::Vector4(common_up_vector_));
  // Not attached to the scene node: _updateRenderQueue() queues the renderables, attaching them
  // as well would draw them twice.
  renderables_.push_back(rend);

  return rend;
}

PointCloudRenderableQueue PointCloud::getRenderables()
{
  return renderables_;
}

void PointCloud::visitRenderables(Ogre::Renderable::Visitor * visitor, bool debugRenderables)
{
  (void) visitor;
  (void) debugRenderables;
}

}  // namespace rviz_rendering
