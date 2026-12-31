// Copyright (c) 2023, Open Source Robotics Foundation, Inc.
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

#include <OgreEntity.h>
#include <OgreMesh.h>
#include <OgreMeshManager.h>
#include <OgreSubMesh.h>
#include <OgreRoot.h>
#include <OgreSceneNode.h>

#include <memory>
#include <string>

#include "./ogre_testing_environment.hpp"
#include "./scene_graph_introspection.hpp"
#include "rviz_rendering/objects/mesh_shape.hpp"

using namespace ::testing;  // NOLINT

class MeshShapeTestFixture : public ::testing::Test
{
protected:
  void SetUp()
  {
    testing_environment_ = std::make_shared<rviz_rendering::OgreTestingEnvironment>();
    testing_environment_->setUpOgreTestEnvironment();
  }

  std::shared_ptr<rviz_rendering::OgreTestingEnvironment> testing_environment_;
};

TEST_F(MeshShapeTestFixture, mesh_shape_test) {
  auto scene_manager = Ogre::Root::getSingletonPtr()->createSceneManager();
  auto root_node = scene_manager->getRootSceneNode();

  auto mesh_shape_visual = std::make_shared<rviz_rendering::MeshShape>(
    scene_manager, root_node);
  ASSERT_NE(nullptr, mesh_shape_visual);
  ASSERT_NE(nullptr, mesh_shape_visual->getManualObject());

  struct Triangle
  {
    unsigned v1, v2, v3;  // index for the 3 vertices that make up a triangle
  };
  std::vector<Triangle> triangles = {
    {0, 1, 2},
    {2, 3, 4}
  };
  std::vector<Ogre::Vector3> vertices = {
    {-0.5f, 0.5f, -0.5f},
    {-0.5f, -0.5f, -0.5f},
    {0.5f, 0.5f, -0.5f},
    {-0.5f, -0.5f, -0.5f},
    {0.5f, -0.5f, -0.5f}
  };

  std::vector<Ogre::Vector3> normals = {
    {0.0f, 0.0f, 1.0f},
    {0.0f, 0.0f, 1.0f},
    {0.0f, 0.0f, 1.0f},
    {0.0f, 0.0f, 1.0f},
    {0.0f, 0.0f, 1.0f}
  };

  Ogre::ManualObject * object = mesh_shape_visual->getManualObject();

  EXPECT_THROW(object->convertToMesh("mesh"), Ogre::RuntimeAssertionException);

  mesh_shape_visual->estimateVertexCount(vertices.size());
  mesh_shape_visual->beginTriangles();
  for (std::size_t i = 0; i < vertices.size(); ++i) {
    mesh_shape_visual->addVertex(vertices[i], normals[i]);
  }
  for (std::size_t i = 0; i < triangles.size(); ++i) {
    mesh_shape_visual->addTriangle(triangles[i].v1, triangles[i].v2, triangles[i].v3);
  }
  mesh_shape_visual->endTriangles();

  object = mesh_shape_visual->getManualObject();

  EXPECT_EQ(
    vertices.size(),
    object->convertToMesh("mesh")->getSubMesh(0)->vertexData->vertexCount);

  mesh_shape_visual->clear();

  // Ogre 14 converted several user-error conditions (including
  // ManualObject::convertToMesh on an empty object) from
  // InvalidParametersException to RuntimeAssertionException.
  EXPECT_THROW(object->convertToMesh("mesh"), Ogre::RuntimeAssertionException);
}

static std::unique_ptr<rviz_rendering::MeshShape> makeTriangle(
  Ogre::SceneManager * scene_manager)
{
  auto mesh_shape = std::make_unique<rviz_rendering::MeshShape>(
    scene_manager, scene_manager->getRootSceneNode());
  mesh_shape->beginTriangles();
  mesh_shape->addVertex(Ogre::Vector3(0, 0, 0));
  mesh_shape->addVertex(Ogre::Vector3(1, 0, 0));
  mesh_shape->addVertex(Ogre::Vector3(0, 1, 0));
  mesh_shape->endTriangles();
  return mesh_shape;
}

TEST_F(MeshShapeTestFixture, clear_removes_the_converted_mesh) {
  auto mesh_shape = makeTriangle(Ogre::Root::getSingletonPtr()->createSceneManager());
  ASSERT_NE(nullptr, mesh_shape->getEntity());
  const std::string mesh_name = mesh_shape->getEntity()->getMesh()->getName();
  ASSERT_TRUE(Ogre::MeshManager::getSingleton().resourceExists(mesh_name));

  mesh_shape->clear();

  EXPECT_EQ(nullptr, mesh_shape->getEntity());
  EXPECT_FALSE(Ogre::MeshManager::getSingleton().resourceExists(mesh_name));
}

// Drop the shape's mesh from the MeshManager behind its back, as the
// MeshManager::removeAll() in rviz_common::VisualizationFrame::reset() does.
static void removeMeshFromManager(rviz_rendering::MeshShape & mesh_shape)
{
  const Ogre::MeshPtr & mesh = mesh_shape.getEntity()->getMesh();
  Ogre::MeshManager::getSingleton().remove(mesh->getName(), mesh->getGroup());
}

TEST_F(MeshShapeTestFixture, clear_tolerates_a_mesh_already_removed_from_the_manager) {
  auto mesh_shape = makeTriangle(Ogre::Root::getSingletonPtr()->createSceneManager());
  ASSERT_NE(nullptr, mesh_shape->getEntity());
  removeMeshFromManager(*mesh_shape);

  EXPECT_NO_THROW(mesh_shape->clear());
  EXPECT_EQ(nullptr, mesh_shape->getEntity());
}

TEST_F(MeshShapeTestFixture, destructor_tolerates_a_mesh_already_removed_from_the_manager) {
  auto mesh_shape = makeTriangle(Ogre::Root::getSingletonPtr()->createSceneManager());
  ASSERT_NE(nullptr, mesh_shape->getEntity());
  removeMeshFromManager(*mesh_shape);

  // A throw here escapes a destructor and terminates the test binary.
  mesh_shape.reset();
}

TEST_F(MeshShapeTestFixture, clear_leaves_a_different_mesh_with_the_same_name_alone) {
  auto mesh_shape = makeTriangle(Ogre::Root::getSingletonPtr()->createSceneManager());
  ASSERT_NE(nullptr, mesh_shape->getEntity());
  const Ogre::MeshPtr own_mesh = mesh_shape->getEntity()->getMesh();
  removeMeshFromManager(*mesh_shape);

  auto & mesh_manager = Ogre::MeshManager::getSingleton();
  const Ogre::MeshPtr other_mesh =
    mesh_manager.createManual(own_mesh->getName(), own_mesh->getGroup());

  mesh_shape->clear();

  EXPECT_EQ(other_mesh, mesh_manager.getByName(own_mesh->getName(), own_mesh->getGroup()));
  mesh_manager.remove(other_mesh);
}
