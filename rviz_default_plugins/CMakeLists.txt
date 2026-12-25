cmake_minimum_required(VERSION 3.10)

project(rviz_default_plugins)

# The C++ standard (C++20) is provided by ament_cmake_ros_core via the
# ament_cmake_ros_core::ament_ros_defaults interface target, which is linked
# PUBLIC into the rviz_default_plugins target below (and thus propagated to
# consumers).

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -Wnon-virtual-dtor -Woverloaded-virtual)
endif()

# Tests currently only run on OS X @ OSRF jenkins
# Enable on Linux by providing a display, enable on Windows via EnableDisplayTests=True
option(EnableDisplayTests "EnableDisplayTests")
set(DisplayTests "False" CACHE STRING "DisplayTestsVariable")

if(DEFINED ENV{DISPLAY})
  set(DISPLAYPRESENT TRUE)
endif()

if(APPLE OR DISPLAYPRESENT OR EnableDisplayTests STREQUAL "True")
  message(STATUS "Enabling tests requiring a display")
else()
  set(SKIP_DISPLAY_TESTS "SKIP_TEST")
endif()

# options and directories for visual tests (see visual_testing_framework documentation)
option(EnableVisualTests "decides whether or not to enable the tests")

add_definitions(-D_BUILD_DIR_PATH="${CMAKE_CURRENT_BINARY_DIR}")
add_definitions(-D_SRC_DIR_PATH="${CMAKE_CURRENT_SOURCE_DIR}")

file(MAKE_DIRECTORY ${CMAKE_CURRENT_BINARY_DIR}/test_images)
file(MAKE_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/test/reference_images)

# Run visual tests only if "EnableVisualTests=True"
if(EnableVisualTests STREQUAL "True")
  message(STATUS "Enabling visual tests")
else()
  set(SKIP_VISUAL_TESTS "SKIP_TEST")
endif()

if(MSVC)
  set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} /bigobj")
endif()

# Do not relink dependent executables/libraries when a shared library they
# link against is relinked; on ELF platforms the symbols are resolved at
# runtime, so the relink is unnecessary.  This makes incremental builds much
# cheaper: editing one display no longer relinks every test executable.
set(CMAKE_LINK_DEPENDS_NO_SHARED ON)

# Precompiling the Qt6/OGRE/std headers that show up with near-identical
# parse cost in almost every translation unit here cuts a clean build of
# this package by roughly a fifth (measured with clang -ftime-trace: ~23%
# wall-clock, ~24% CPU-time on a representative build). Only verified on
# Linux so far: OGRE's own (separate) internal PCH has already broken the
# macOS build once (see https://github.com/ros2/rviz/pull/914 and
# https://github.com/ros2/rviz/issues/943), so this defaults off on Apple
# until someone confirms it's fine there.
option(RVIZ_DEFAULT_PLUGINS_ENABLE_PCH
  "Precompile common Qt6/OGRE/std headers to speed up rviz_default_plugins compilation"
  ON)
if(APPLE)
  set(RVIZ_DEFAULT_PLUGINS_ENABLE_PCH OFF)
endif()
# target_precompile_headers() requires CMake >= 3.16, newer than this
# package's own cmake_minimum_required(); guard rather than bump that, since
# nothing else here needs the newer floor.
if(CMAKE_VERSION VERSION_LESS 3.16)
  set(RVIZ_DEFAULT_PLUGINS_ENABLE_PCH OFF)
endif()

# Wraps target_precompile_headers() with the extra flag ccache needs to
# still cache compilations that consume the PCH under GCC -- without
# -fpch-preprocess, every such TU reports "Could not use precompiled
# header" and silently stops being cacheable. Clang's -include-pch path
# doesn't need this. See ccache(1), PRECOMPILED HEADERS.
function(rviz_default_plugins_target_precompile_headers target)
  target_precompile_headers(${target} PRIVATE src/rviz_default_plugins/precompile.hpp)
  if(CMAKE_COMPILER_IS_GNUCXX)
    target_compile_options(${target} PRIVATE -fpch-preprocess)
  endif()
endfunction()

# We specifically don't turn on CMAKE_AUTOMOC, since it generates one huge
# mocs_compilation.cpp file that takes a lot of memory to compile.  Instead
# we create individual moc files that can be compiled separately.

find_package(ament_cmake_ros REQUIRED)
find_package(ament_cmake_ros_core REQUIRED)

find_package(rviz_common REQUIRED)
find_package(rviz_rendering REQUIRED)
find_package(rviz_ogre_vendor REQUIRED)

find_package(Qt6 6.4 REQUIRED COMPONENTS Test Widgets)

find_package(geometry_msgs REQUIRED)

find_package(gz_math_vendor REQUIRED)
find_package(gz-math REQUIRED)

find_package(image_transport REQUIRED)
find_package(interactive_markers REQUIRED)
find_package(laser_geometry REQUIRED)
find_package(map_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(point_cloud_transport REQUIRED)
find_package(rclcpp REQUIRED)
find_package(resource_retriever REQUIRED)
find_package(resource_retriever_service_plugin REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(urdf REQUIRED)
find_package(visualization_msgs REQUIRED)

set(rviz_default_plugins_headers_to_moc
  include/rviz_default_plugins/displays/accel/accel_display.hpp
  include/rviz_default_plugins/displays/axes/axes_display.hpp
  include/rviz_default_plugins/displays/camera_info/camera_info_display.hpp
  include/rviz_default_plugins/displays/effort/effort_display.hpp
  include/rviz_default_plugins/displays/fluid_pressure/fluid_pressure_display.hpp
  include/rviz_default_plugins/displays/grid/grid_display.hpp
  include/rviz_default_plugins/displays/grid_cells/grid_cells_display.hpp
  include/rviz_default_plugins/displays/illuminance/illuminance_display.hpp
  include/rviz_default_plugins/displays/laser_scan/laser_scan_display.hpp
  include/rviz_default_plugins/displays/map/map_display.hpp
  include/rviz_default_plugins/displays/odometry/odometry_display.hpp
  include/rviz_default_plugins/transformation/transformer_guard.hpp
  include/rviz_default_plugins/displays/path/path_display.hpp
  include/rviz_default_plugins/displays/point/point_stamped_display.hpp
  include/rviz_default_plugins/displays/polygon/polygon_display.hpp
  include/rviz_default_plugins/displays/pose/pose_display.hpp
  include/rviz_default_plugins/displays/pose_array/pose_array_display.hpp
  include/rviz_default_plugins/displays/pose_covariance/pose_with_covariance_display.hpp
  include/rviz_default_plugins/displays/range/range_display.hpp
  include/rviz_default_plugins/displays/relative_humidity/relative_humidity_display.hpp
  include/rviz_default_plugins/displays/robot_model/robot_model_display.hpp
  include/rviz_default_plugins/displays/temperature/temperature_display.hpp
  include/rviz_default_plugins/displays/tf/frame_info.hpp
  include/rviz_default_plugins/displays/tf/tf_display.hpp
  include/rviz_default_plugins/displays/tf_trajectory/tf_trajectory_display.hpp
  include/rviz_default_plugins/displays/twist/twist_display.hpp
  include/rviz_default_plugins/displays/wrench/wrench_display.hpp
  include/rviz_default_plugins/robot/robot.hpp
  include/rviz_default_plugins/robot/robot_joint.hpp
  include/rviz_default_plugins/robot/robot_link.hpp
  include/rviz_default_plugins/robot/robot_element_base_class.hpp
  include/rviz_default_plugins/tools/measure/measure_tool.hpp
  include/rviz_default_plugins/tools/goal_pose/goal_tool.hpp
  include/rviz_default_plugins/tools/interaction/interaction_tool.hpp
  include/rviz_default_plugins/tools/pose_estimate/initial_pose_tool.hpp
  include/rviz_default_plugins/tools/point/point_tool.hpp
  include/rviz_default_plugins/view_controllers/frame/frame_view_controller.hpp
  include/rviz_default_plugins/view_controllers/orbit/orbit_view_controller.hpp
  include/rviz_default_plugins/view_controllers/ortho/fixed_orientation_ortho_view_controller.hpp
  include/rviz_default_plugins/view_controllers/xy_orbit/xy_orbit_view_controller.hpp
)

set(rviz_default_plugins_pointcloud_headers_to_moc
  include/rviz_default_plugins/displays/pointcloud/point_cloud_common.hpp
  include/rviz_default_plugins/displays/pointcloud/point_cloud_transformer.hpp
  include/rviz_default_plugins/displays/pointcloud/transformers/axis_color_pc_transformer.hpp
  include/rviz_default_plugins/displays/pointcloud/transformers/flat_color_pc_transformer.hpp
  include/rviz_default_plugins/displays/pointcloud/transformers/intensity_pc_transformer.hpp
)

set(rviz_default_plugins_image_headers_to_moc
  include/rviz_default_plugins/displays/camera/camera_display.hpp
  include/rviz_default_plugins/displays/depth_cloud/depth_cloud_display.hpp
  include/rviz_default_plugins/displays/image/image_display.hpp
)

set(rviz_default_plugins_marker_headers_to_moc
  include/rviz_default_plugins/displays/marker/marker_common.hpp
  include/rviz_default_plugins/displays/interactive_markers/integer_action.hpp
  include/rviz_default_plugins/displays/interactive_markers/interactive_marker.hpp
  include/rviz_default_plugins/displays/interactive_markers/interactive_marker_display.hpp
  include/rviz_default_plugins/displays/interactive_markers/interactive_marker_namespace_property.hpp
)

set(rviz_default_plugins_overlay_headers_to_moc
  include/rviz_default_plugins/displays/overlay_camera/overlay_camera_display.hpp
  include/rviz_default_plugins/displays/overlay_image/overlay_image_display.hpp
  include/rviz_default_plugins/tools/overlay_picker/overlay_picker_tool.hpp
)

foreach(header "${rviz_default_plugins_headers_to_moc}")
  qt_wrap_cpp(rviz_default_plugins_moc_files "${header}")
endforeach()

foreach(header "${rviz_default_plugins_pointcloud_headers_to_moc}")
  qt_wrap_cpp(rviz_default_plugins_pointcloud_moc_files "${header}")
endforeach()

foreach(header "${rviz_default_plugins_image_headers_to_moc}")
  qt_wrap_cpp(rviz_default_plugins_image_moc_files "${header}")
endforeach()

foreach(header "${rviz_default_plugins_marker_headers_to_moc}")
  qt_wrap_cpp(rviz_default_plugins_marker_moc_files "${header}")
endforeach()

foreach(header "${rviz_default_plugins_overlay_headers_to_moc}")
  qt_wrap_cpp(rviz_default_plugins_overlay_moc_files "${header}")
endforeach()

set(rviz_default_plugins_source_files
  src/rviz_default_plugins/displays/accel/accel_display.cpp
  src/rviz_default_plugins/displays/axes/axes_display.cpp
  src/rviz_default_plugins/displays/camera_info/camera_info_display.cpp
  src/rviz_default_plugins/displays/effort/effort_display.cpp
  src/rviz_default_plugins/displays/grid/grid_display.cpp
  src/rviz_default_plugins/displays/grid_cells/grid_cells_display.cpp
  src/rviz_default_plugins/displays/fluid_pressure/fluid_pressure_display.cpp
  src/rviz_default_plugins/displays/illuminance/illuminance_display.cpp
  src/rviz_default_plugins/displays/laser_scan/laser_scan_display.cpp
  src/rviz_default_plugins/displays/map/map_display.cpp
  src/rviz_default_plugins/displays/map/palette_builder.cpp
  src/rviz_default_plugins/displays/map/swatch.cpp
  src/rviz_default_plugins/displays/marker_array/marker_array_display.cpp
  src/rviz_default_plugins/displays/odometry/odometry_display.cpp
  src/rviz_default_plugins/displays/path/path_display.cpp
  src/rviz_default_plugins/displays/point/point_stamped_display.cpp
  src/rviz_default_plugins/displays/polygon/polygon_display.cpp
  src/rviz_default_plugins/displays/pose/pose_display.cpp
  src/rviz_default_plugins/displays/pose/pose_display_selection_handler.cpp
  src/rviz_default_plugins/displays/pose_array/pose_array_display.cpp
  src/rviz_default_plugins/displays/pose_array/flat_arrows_array.cpp
  src/rviz_default_plugins/displays/pose_covariance/pose_with_covariance_display.cpp
  src/rviz_default_plugins/displays/pose_covariance/pose_with_cov_selection_handler.cpp
  src/rviz_default_plugins/displays/range/range_display.cpp
  src/rviz_default_plugins/displays/relative_humidity/relative_humidity_display.cpp
  src/rviz_default_plugins/displays/robot_model/robot_model_display.cpp
  src/rviz_default_plugins/displays/screw/screw_display.cpp
  src/rviz_default_plugins/displays/temperature/temperature_display.cpp
  src/rviz_default_plugins/displays/tf/frame_info.cpp
  src/rviz_default_plugins/displays/tf/frame_selection_handler.cpp
  src/rviz_default_plugins/displays/tf/tf_display.cpp
  src/rviz_default_plugins/displays/tf_trajectory/tf_trajectory_display.cpp
  src/rviz_default_plugins/displays/wrench/wrench_display.cpp
  src/rviz_default_plugins/displays/twist/twist_display.cpp
  src/rviz_default_plugins/robot/robot.cpp
  src/rviz_default_plugins/robot/robot_joint.cpp
  src/rviz_default_plugins/robot/robot_link.cpp
  src/rviz_default_plugins/robot/robot_element_base_class.cpp
  src/rviz_default_plugins/robot/tf_link_updater.cpp
  src/rviz_default_plugins/tools/interaction/interaction_tool.cpp
  src/rviz_default_plugins/tools/measure/measure_tool.cpp
  src/rviz_default_plugins/tools/focus/focus_tool.cpp
  src/rviz_default_plugins/tools/move/move_tool.cpp
  src/rviz_default_plugins/tools/goal_pose/goal_tool.cpp
  src/rviz_default_plugins/tools/pose/pose_tool.cpp
  src/rviz_default_plugins/tools/pose_estimate/initial_pose_tool.cpp
  src/rviz_default_plugins/tools/point/point_tool.cpp
  src/rviz_default_plugins/tools/select/selection_tool.cpp
  src/rviz_default_plugins/transformation/tf_frame_transformer.cpp
  src/rviz_default_plugins/transformation/tf_wrapper.cpp
  src/rviz_default_plugins/transformation/transformer_guard.cpp
  src/rviz_default_plugins/view_controllers/follower/third_person_follower_view_controller.cpp
  src/rviz_default_plugins/view_controllers/fps/fps_view_controller.cpp
  src/rviz_default_plugins/view_controllers/frame/frame_view_controller.cpp
  src/rviz_default_plugins/view_controllers/orbit/orbit_view_controller.cpp
  src/rviz_default_plugins/view_controllers/ortho/fixed_orientation_ortho_view_controller.cpp
  src/rviz_default_plugins/view_controllers/xy_orbit/xy_orbit_view_controller.cpp
)

set(rviz_default_plugins_pointcloud_source_files
  src/rviz_default_plugins/displays/pointcloud/transformers/axis_color_pc_transformer.cpp
  src/rviz_default_plugins/displays/pointcloud/transformers/flat_color_pc_transformer.cpp
  src/rviz_default_plugins/displays/pointcloud/transformers/intensity_pc_transformer.cpp
  src/rviz_default_plugins/displays/pointcloud/transformers/rgb8_pc_transformer.cpp
  src/rviz_default_plugins/displays/pointcloud/transformers/rgbf32_pc_transformer.cpp
  src/rviz_default_plugins/displays/pointcloud/transformers/xyz_pc_transformer.cpp
  src/rviz_default_plugins/displays/pointcloud/get_transport_from_topic.cpp
  src/rviz_default_plugins/displays/pointcloud/point_cloud_common.cpp
  src/rviz_default_plugins/displays/pointcloud/point_cloud_to_point_cloud2.cpp
  src/rviz_default_plugins/displays/pointcloud/point_cloud_transformer.cpp
  src/rviz_default_plugins/displays/pointcloud/point_cloud_transformer_factory.cpp
  src/rviz_default_plugins/displays/pointcloud/point_cloud_selection_handler.cpp
  src/rviz_default_plugins/displays/pointcloud/point_cloud_display.cpp
  src/rviz_default_plugins/displays/pointcloud/point_cloud2_display.cpp
)

set(rviz_default_plugins_image_source_files
  src/rviz_default_plugins/displays/camera/camera_display.cpp
  src/rviz_default_plugins/displays/depth_cloud/depth_cloud_display.cpp
  src/rviz_default_plugins/displays/image/get_transport_from_topic.cpp
  src/rviz_default_plugins/displays/image/image_display.cpp
  src/rviz_default_plugins/displays/image/ros_image_texture.cpp
)

set(rviz_default_plugins_marker_source_files
  src/rviz_default_plugins/displays/interactive_markers/integer_action.cpp
  src/rviz_default_plugins/displays/interactive_markers/interactive_marker_control.cpp
  src/rviz_default_plugins/displays/interactive_markers/interactive_marker.cpp
  src/rviz_default_plugins/displays/interactive_markers/interactive_marker_display.cpp
  src/rviz_default_plugins/displays/interactive_markers/interactive_marker_namespace_property.cpp
  src/rviz_default_plugins/displays/marker/markers/arrow_marker.cpp
  src/rviz_default_plugins/displays/marker/markers/line_list_marker.cpp
  src/rviz_default_plugins/displays/marker/markers/line_marker_base.cpp
  src/rviz_default_plugins/displays/marker/markers/line_strip_marker.cpp
  src/rviz_default_plugins/displays/marker/markers/marker_base.cpp
  src/rviz_default_plugins/displays/marker/markers/marker_selection_handler.cpp
  src/rviz_default_plugins/displays/marker/markers/mesh_resource_marker.cpp
  src/rviz_default_plugins/displays/marker/markers/text_view_facing_marker.cpp
  src/rviz_default_plugins/displays/marker/markers/points_marker.cpp
  src/rviz_default_plugins/displays/marker/markers/shape_marker.cpp
  src/rviz_default_plugins/displays/marker/markers/triangle_list_marker.cpp
  src/rviz_default_plugins/displays/marker/markers/marker_factory.cpp
  src/rviz_default_plugins/displays/marker/marker_common.cpp
  src/rviz_default_plugins/displays/marker/marker_display.cpp
)

set(rviz_default_plugins_overlay_source_files
  src/rviz_default_plugins/displays/overlay/overlay_utils.cpp
  src/rviz_default_plugins/displays/overlay_camera/overlay_camera_display.cpp
  src/rviz_default_plugins/displays/overlay_image/overlay_image_display.cpp
  src/rviz_default_plugins/tools/overlay_picker/overlay_picker_tool.cpp
)

set(rviz_default_plugins_public_link_libraries
  ament_cmake_ros_core::ament_ros_defaults
  geometry_msgs::geometry_msgs
  image_transport::image_transport
  interactive_markers::interactive_markers
  laser_geometry::laser_geometry
  map_msgs::map_msgs
  nav_msgs::nav_msgs
  point_cloud_transport::point_cloud_transport
  rviz_common::rviz_common
  tf2_geometry_msgs::tf2_geometry_msgs
  urdf::urdf
  visualization_msgs::visualization_msgs
  resource_retriever::resource_retriever
  resource_retriever_service_plugin::resource_retriever_service_plugin
)

add_library(rviz_default_plugins_pointcloud SHARED
  ${rviz_default_plugins_pointcloud_moc_files}
  ${rviz_default_plugins_pointcloud_source_files}
)
target_include_directories(rviz_default_plugins_pointcloud PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)
target_link_libraries(rviz_default_plugins_pointcloud PUBLIC
  ${rviz_default_plugins_public_link_libraries}
)
target_link_libraries(rviz_default_plugins_pointcloud PRIVATE gz-math::core)
target_compile_definitions(rviz_default_plugins_pointcloud PRIVATE "RVIZ_DEFAULT_PLUGINS_POINTCLOUD_BUILDING_LIBRARY")
if(RVIZ_DEFAULT_PLUGINS_ENABLE_PCH)
  rviz_default_plugins_target_precompile_headers(rviz_default_plugins_pointcloud)
endif()

add_library(rviz_default_plugins_image SHARED
  ${rviz_default_plugins_image_moc_files}
  ${rviz_default_plugins_image_source_files}
)
target_include_directories(rviz_default_plugins_image PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)
target_link_libraries(rviz_default_plugins_image PUBLIC
  rviz_default_plugins_pointcloud
  ${rviz_default_plugins_public_link_libraries}
)
target_link_libraries(rviz_default_plugins_image PRIVATE gz-math::core)
target_compile_definitions(rviz_default_plugins_image PRIVATE "RVIZ_DEFAULT_PLUGINS_IMAGE_BUILDING_LIBRARY")
if(RVIZ_DEFAULT_PLUGINS_ENABLE_PCH)
  rviz_default_plugins_target_precompile_headers(rviz_default_plugins_image)
endif()

add_library(rviz_default_plugins_marker SHARED
  ${rviz_default_plugins_marker_moc_files}
  ${rviz_default_plugins_marker_source_files}
)
target_include_directories(rviz_default_plugins_marker PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)
target_link_libraries(rviz_default_plugins_marker PUBLIC
  ${rviz_default_plugins_public_link_libraries}
)
target_link_libraries(rviz_default_plugins_marker PRIVATE gz-math::core)
target_compile_definitions(rviz_default_plugins_marker PRIVATE "RVIZ_DEFAULT_PLUGINS_MARKER_BUILDING_LIBRARY")
if(RVIZ_DEFAULT_PLUGINS_ENABLE_PCH)
  rviz_default_plugins_target_precompile_headers(rviz_default_plugins_marker)
endif()

add_library(rviz_default_plugins_overlay SHARED
  ${rviz_default_plugins_overlay_moc_files}
  ${rviz_default_plugins_overlay_source_files}
)
target_include_directories(rviz_default_plugins_overlay PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)
# The overlay displays decode images with the image family's ROSImageTexture.
target_link_libraries(rviz_default_plugins_overlay PUBLIC
  rviz_default_plugins_image
  ${rviz_default_plugins_public_link_libraries}
)
target_compile_definitions(rviz_default_plugins_overlay PRIVATE "RVIZ_DEFAULT_PLUGINS_OVERLAY_BUILDING_LIBRARY")
if(RVIZ_DEFAULT_PLUGINS_ENABLE_PCH)
  rviz_default_plugins_target_precompile_headers(rviz_default_plugins_overlay)
endif()

add_library(rviz_default_plugins SHARED
  ${rviz_default_plugins_moc_files}
  ${rviz_default_plugins_source_files}
)

target_include_directories(rviz_default_plugins PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)

target_link_libraries(rviz_default_plugins PUBLIC
  rviz_default_plugins_pointcloud
  rviz_default_plugins_image
  rviz_default_plugins_marker
  rviz_default_plugins_overlay
  ${rviz_default_plugins_public_link_libraries}
)
# pluginlib dlopens only this library; the plugin factories of the family
# libraries register when they are loaded as its dependencies.  Keep them in
# DT_NEEDED even when no symbol of theirs is referenced directly, otherwise
# --as-needed (default on many distros) drops them and their plugins vanish.
if(UNIX AND NOT APPLE)
  target_link_options(rviz_default_plugins PRIVATE "LINKER:--no-as-needed")
endif()

target_link_libraries(rviz_default_plugins PRIVATE
  gz-math::core
)

# Causes the visibility macros to use dllexport rather than dllimport,
# which is appropriate when building the dll but not consuming it.
target_compile_definitions(rviz_default_plugins PRIVATE "RVIZ_DEFAULT_PLUGINS_BUILDING_LIBRARY")
if(RVIZ_DEFAULT_PLUGINS_ENABLE_PCH)
  rviz_default_plugins_target_precompile_headers(rviz_default_plugins)
endif()

pluginlib_export_plugin_description_file(rviz_common plugins_description.xml)

# Export modern CMake targets
ament_export_targets(rviz_default_plugins HAS_LIBRARY_TARGET)

ament_export_dependencies(
  ament_cmake_ros_core
  geometry_msgs
  image_transport
  interactive_markers
  laser_geometry
  map_msgs
  nav_msgs
  point_cloud_transport
  Qt6
  rclcpp
  rviz_common
  rviz_ogre_vendor
  rviz_rendering
  sensor_msgs
  tf2
  tf2_geometry_msgs
  tf2_ros
  urdf
  visualization_msgs
  resource_retriever
  resource_retriever_service_plugin
)

install(
  TARGETS
    rviz_default_plugins
    rviz_default_plugins_pointcloud
    rviz_default_plugins_image
    rviz_default_plugins_marker
    rviz_default_plugins_overlay
  EXPORT rviz_default_plugins
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(
  DIRECTORY include/
  DESTINATION include/${PROJECT_NAME}
)

install(
  DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/icons"
  DESTINATION "share/${PROJECT_NAME}"
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_gmock REQUIRED)
  find_package(ament_index_cpp REQUIRED)
  find_package(rviz_visual_testing_framework REQUIRED)

  install(DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/test/ogre_media_resources/test_meshes"
    DESTINATION "share/rviz_default_plugins"
    USE_SOURCE_PERMISSIONS)

  # This is needed for the fixture sources down below...
  ament_find_gmock()

  add_library(ogre_testing_environment STATIC test/rviz_default_plugins/ogre_testing_environment.cpp)
  target_link_libraries(ogre_testing_environment PRIVATE rviz_ogre_vendor::OgreMain rviz_rendering::rviz_rendering)

  # We can't compile these fixtures into a library to be used by every test because that would
  # require linking against gtest/gmock libraries, which would cause ODR violations down the line
  # with ament_add_gmock.
  #
  # There are also issues even if we manage to defer the linking, because the fixture class inherits
  # from gtest classes, which are not exported.
  #
  # However, an OBJECT library allows us to compile the sources once and reuse them.
  add_library(test_fixture_objects OBJECT
    test/rviz_default_plugins/displays/display_test_fixture.cpp
    test/rviz_default_plugins/scene_graph_introspection.cpp
  )
  target_include_directories(test_fixture_objects PRIVATE
    ${TEST_INCLUDE_DIRS}
    include
  )
  target_link_libraries(test_fixture_objects PUBLIC
    GTest::gmock
    rclcpp::rclcpp
    rviz_common::rviz_common
    rviz_ogre_vendor::OgreMain
    Qt6::Widgets
  )

  set(TEST_FIXTURE_OBJECTS $<TARGET_OBJECTS:test_fixture_objects>)

  set(TEST_FIXTURE_WITH_MOCK_LIBRARIES
    rclcpp::rclcpp
    rviz_common::rviz_common
    rviz_ogre_vendor::OgreMain
    ogre_testing_environment
  )

  ament_add_gmock_executable(viewport_coordinate_conversion_test
    test/rviz_default_plugins/viewport_coordinate_conversion_test.cpp
    ${TEST_FIXTURE_OBJECTS})
  if(TARGET viewport_coordinate_conversion_test)
    target_include_directories(viewport_coordinate_conversion_test PRIVATE ${TEST_INCLUDE_DIRS})
    target_link_libraries(viewport_coordinate_conversion_test
      ${TEST_FIXTURE_WITH_MOCK_LIBRARIES} rviz_default_plugins Qt6::Test)
    # Cocoa's viewport uses the native backing scale. At forced Qt scales,
    # exercise the focus shortcut independently of Ogre's projection size.
    foreach(scale 1 1.25 1.5 2)
      set(test_filter "*")
      if(APPLE AND NOT scale STREQUAL "1")
        set(test_filter "*focus_shortcut*")
      endif()
      set(test_name viewport_coordinate_conversion_test_${scale})
      set(result_file "${AMENT_TEST_RESULTS_DIR}/${PROJECT_NAME}/${test_name}.gtest.xml")
      ament_add_test(${test_name}
        COMMAND "$<TARGET_FILE:viewport_coordinate_conversion_test>" "--gtest_filter=${test_filter}" "--gtest_output=xml:${result_file}"
        ENV "QT_SCALE_FACTOR=${scale}"
        RESULT_FILE "${result_file}"
        ${SKIP_DISPLAY_TESTS}
      )
      set_tests_properties(${test_name} PROPERTIES LABELS "gmock")
    endforeach()
  endif()

  ament_add_gmock(fps_view_controller_test
    test/rviz_default_plugins/view_controllers/fps/fps_view_controller_test.cpp
    ${TEST_FIXTURE_OBJECTS}
    ${SKIP_DISPLAY_TESTS})
  if(TARGET fps_view_controller_test)
    target_include_directories(fps_view_controller_test PRIVATE ${TEST_INCLUDE_DIRS})
    target_link_libraries(fps_view_controller_test
      ${TEST_FIXTURE_WITH_MOCK_LIBRARIES}
      rviz_default_plugins
      Qt6::Widgets
      ogre_testing_environment
    )
  endif()

  ament_add_gmock(frame_view_controller_test
    test/rviz_default_plugins/view_controllers/frame/frame_view_controller_test.cpp
    ${TEST_FIXTURE_OBJECTS}
    ${SKIP_DISPLAY_TESTS})
  if(TARGET frame_view_controller_test)
    target_include_directories(frame_view_controller_test PRIVATE ${TEST_INCLUDE_DIRS})
    target_link_libraries(frame_view_controller_test
      ${TEST_FIXTURE_WITH_MOCK_LIBRARIES}
      rviz_default_plugins
      Qt6::Widgets
      ogre_testing_environment
    )
  endif()

  ament_add_gmock(frame_info_test
    test/rviz_default_plugins/displays/tf/frame_info_test.cpp
    ${TEST_FIXTURE_OBJECTS}
    ${SKIP_DISPLAY_TESTS})
  if(TARGET frame_info_test)
    target_include_directories(frame_info_test PRIVATE test)
    target_link_libraries(frame_info_test ${TEST_FIXTURE_WITH_MOCK_LIBRARIES} rviz_default_plugins ogre_testing_environment)
  endif()

  ament_add_gmock(get_transport_from_topic_test
    test/rviz_default_plugins/displays/image/get_transport_from_topic_test.cpp
    ${TEST_FIXTURE_OBJECTS})
  if(TARGET get_transport_from_topic_test)
    target_include_directories(get_transport_from_topic_test PRIVATE test)
    target_link_libraries(get_transport_from_topic_test ${TEST_FIXTURE_WITH_MOCK_LIBRARIES} rviz_default_plugins ogre_testing_environment)
  endif()

  ament_add_gmock(grid_cells_display_test
    test/rviz_default_plugins/displays/grid_cells/grid_cells_display_test.cpp
    ${TEST_FIXTURE_OBJECTS}
    ${SKIP_DISPLAY_TESTS})
  if(TARGET grid_cells_display_test)
    target_include_directories(grid_cells_display_test PRIVATE test)
    target_link_libraries(grid_cells_display_test ${TEST_FIXTURE_WITH_MOCK_LIBRARIES} rviz_default_plugins ogre_testing_environment)
  endif()

  ament_add_gmock(image_display_test
    test/rviz_default_plugins/displays/image/image_display_test.cpp
    ${TEST_FIXTURE_OBJECTS}
    ${SKIP_DISPLAY_TESTS})
  if(TARGET image_display_test)
    target_include_directories(image_display_test PRIVATE test)
    target_link_libraries(image_display_test
      rviz_default_plugins
      ogre_testing_environment
    )
  endif()

  ament_add_gmock(laser_scan_display_test
    test/rviz_default_plugins/displays/laser_scan/laser_scan_display_test.cpp
    ${TEST_FIXTURE_OBJECTS}
    ${SKIP_DISPLAY_TESTS})
  if(TARGET laser_scan_display_test)
    target_include_directories(laser_scan_display_test PRIVATE test)
    target_link_libraries(laser_scan_display_test
      ${TEST_FIXTURE_WITH_MOCK_LIBRARIES}
      sensor_msgs::sensor_msgs
      rviz_default_plugins
    )
  endif()

  add_library(marker_messages STATIC test/rviz_default_plugins/displays/marker/marker_messages.cpp)
  target_link_libraries(marker_messages PRIVATE
    geometry_msgs::geometry_msgs
    rclcpp::rclcpp
    visualization_msgs::visualization_msgs
    rviz_ogre_vendor::OgreMain
  )

  ament_add_gmock(marker_test
    test/rviz_default_plugins/displays/marker/markers/arrow_marker_test.cpp
    test/rviz_default_plugins/displays/marker/markers/line_marker_test.cpp
    test/rviz_default_plugins/displays/marker/markers/mesh_resource_marker_test.cpp
    test/rviz_default_plugins/displays/marker/markers/points_marker_test.cpp
    test/rviz_default_plugins/displays/marker/markers/shape_marker_test.cpp
    test/rviz_default_plugins/displays/marker/markers/text_view_facing_marker_test.cpp
    test/rviz_default_plugins/displays/marker/markers/triangle_list_marker_test.cpp
    test/rviz_default_plugins/displays/marker/markers/markers_test_fixture.cpp
    ${TEST_FIXTURE_OBJECTS}
    ${SKIP_DISPLAY_TESTS})
  if(TARGET marker_test)
    target_include_directories(marker_test PRIVATE test)
    target_link_libraries(marker_test
      ${TEST_FIXTURE_WITH_MOCK_LIBRARIES}
      rviz_default_plugins
      marker_messages
      visualization_msgs::visualization_msgs
      ogre_testing_environment
    )
  endif()

  ament_add_gmock(marker_common_test
    test/rviz_default_plugins/displays/marker/marker_common_test.cpp
    ${TEST_FIXTURE_OBJECTS}
    ${SKIP_DISPLAY_TESTS})
  if(TARGET marker_common_test)
    target_include_directories(marker_common_test PRIVATE test)
    target_link_libraries(marker_common_test
      ${TEST_FIXTURE_WITH_MOCK_LIBRARIES}
      visualization_msgs::visualization_msgs
      rviz_default_plugins
      marker_messages
      ogre_testing_environment
    )
  endif()

  ament_add_gmock(map_display_test
    ${TEST_FIXTURE_OBJECTS}
    test/rviz_default_plugins/displays/map/map_display_test.cpp
    ${SKIP_DISPLAY_TESTS})
  if(TARGET map_display_test)
    target_include_directories(map_display_test PRIVATE test)
    target_link_libraries(map_display_test ${TEST_FIXTURE_WITH_MOCK_LIBRARIES} rviz_default_plugins ogre_testing_environment)
  endif()

  ament_add_gmock(measure_tool_test
    test/rviz_default_plugins/tools/measure/measure_tool_test.cpp
    ${TEST_FIXTURE_OBJECTS}
    ${SKIP_DISPLAY_TESTS})
  if(TARGET measure_tool_test)
    target_include_directories(measure_tool_test PRIVATE test)
    target_link_libraries(measure_tool_test ${TEST_FIXTURE_WITH_MOCK_LIBRARIES} rviz_default_plugins ogre_testing_environment)
  endif()

  ament_add_gmock(odometry_display_test
    test/rviz_default_plugins/displays/odometry/odometry_display_test.cpp
    ${TEST_FIXTURE_OBJECTS}
    ${SKIP_DISPLAY_TESTS})
  if(TARGET odometry_display_test)
    target_include_directories(odometry_display_test PRIVATE test)
    target_link_libraries(odometry_display_test ${TEST_FIXTURE_WITH_MOCK_LIBRARIES} rviz_default_plugins ogre_testing_environment)
  endif()

  ament_add_gmock(odometry_ogre_helper_test
    test/rviz_default_plugins/displays/odometry/quaternion_helper_test.cpp
    ${TEST_FIXTURE_OBJECTS}
    ${SKIP_DISPLAY_TESTS})
  if(TARGET odometry_ogre_helper_test)
    target_include_directories(odometry_ogre_helper_test PRIVATE test)
    target_link_libraries(odometry_ogre_helper_test ${TEST_FIXTURE_WITH_MOCK_LIBRARIES} ogre_testing_environment)
  endif()

  ament_add_gmock(orbit_view_controller_test
    test/rviz_default_plugins/view_controllers/orbit/orbit_view_controller_test.cpp
    ${TEST_FIXTURE_OBJECTS}
    ${SKIP_DISPLAY_TESTS})
  if(TARGET orbit_view_controller_test)
    target_include_directories(orbit_view_controller_test PRIVATE test)
    target_link_libraries(orbit_view_controller_test
      ${TEST_FIXTURE_WITH_MOCK_LIBRARIES}
      Qt6::Widgets
      rviz_default_plugins
      ogre_testing_environment
    )
  endif()

  ament_add_gmock(ortho_view_controller_test
    test/rviz_default_plugins/view_controllers/ortho/ortho_view_controller_test.cpp
    ${TEST_FIXTURE_OBJECTS}
    ${SKIP_DISPLAY_TESTS})
  if(TARGET ortho_view_controller_test)
    target_include_directories(ortho_view_controller_test PRIVATE test)
    target_link_libraries(ortho_view_controller_test
      ${TEST_FIXTURE_WITH_MOCK_LIBRARIES}
      rviz_default_plugins
    )
  endif()

  ament_add_gmock(overlay_image_display_test
    test/rviz_default_plugins/displays/overlay_image/overlay_image_display_test.cpp
    ${TEST_FIXTURE_OBJECTS}
    ${SKIP_DISPLAY_TESTS})
  if(TARGET overlay_image_display_test)
    target_include_directories(overlay_image_display_test PRIVATE test)
    target_link_libraries(overlay_image_display_test
      ${TEST_FIXTURE_WITH_MOCK_LIBRARIES}
      sensor_msgs::sensor_msgs
      rviz_default_plugins
      ogre_testing_environment
    )
  endif()

  ament_add_gmock(overlay_picker_tool_test
    test/rviz_default_plugins/tools/overlay_picker/overlay_picker_tool_test.cpp)
  if(TARGET overlay_picker_tool_test)
    target_include_directories(overlay_picker_tool_test PRIVATE test)
    target_link_libraries(overlay_picker_tool_test rviz_default_plugins)
  endif()

  ament_add_gmock(palette_builder_test
    test/rviz_default_plugins/displays/map/palette_builder_test.cpp
    ${TEST_FIXTURE_OBJECTS}
    ${SKIP_DISPLAY_TESTS})
  if(TARGET palette_builder_test)
    target_include_directories(palette_builder_test PRIVATE test)
    target_link_libraries(palette_builder_test ${TEST_FIXTURE_WITH_MOCK_LIBRARIES} rviz_default_plugins ogre_testing_environment)
  endif()

  ament_add_gmock(path_display_test
    test/rviz_default_plugins/displays/path/path_display_test.cpp
    ${TEST_FIXTURE_OBJECTS}
    ${SKIP_DISPLAY_TESTS})
  if(TARGET path_display_test)
    target_include_directories(path_display_test PRIVATE test)
    target_link_libraries(path_display_test
      ${TEST_FIXTURE_WITH_MOCK_LIBRARIES}
      visualization_msgs::visualization_msgs
      rviz_default_plugins
      ogre_testing_environment
    )
  endif()

  add_library(pointcloud_messages STATIC test/rviz_default_plugins/pointcloud_messages.cpp)
  target_link_libraries(pointcloud_messages PRIVATE
    sensor_msgs::sensor_msgs
    rclcpp::rclcpp
  )

  ament_add_gmock(point_cloud2_display_test
    test/rviz_default_plugins/displays/pointcloud/point_cloud2_display_test.cpp
    ${TEST_FIXTURE_OBJECTS}
    ${SKIP_DISPLAY_TESTS})
  if(TARGET point_cloud2_display_test)
    target_include_directories(point_cloud2_display_test PRIVATE test)
    target_link_libraries(point_cloud2_display_test
      ${TEST_FIXTURE_WITH_MOCK_LIBRARIES}
      rviz_default_plugins
      pointcloud_messages
    )
  endif()

  ament_add_gmock(point_cloud_common_test
    test/rviz_default_plugins/displays/pointcloud/point_cloud_common_test.cpp
    ${TEST_FIXTURE_OBJECTS}
    ${SKIP_DISPLAY_TESTS})
  if(TARGET point_cloud_common_test)
    target_include_directories(point_cloud_common_test PRIVATE test)
    target_link_libraries(point_cloud_common_test
      ${TEST_FIXTURE_WITH_MOCK_LIBRARIES}
      rviz_default_plugins
      pointcloud_messages
    )
  endif()

  ament_add_gmock(point_cloud_scalar_display_test
    test/rviz_default_plugins/displays/pointcloud/point_cloud_scalar_display_test.cpp
    ${TEST_FIXTURE_OBJECTS}
    ${SKIP_DISPLAY_TESTS})
  if(TARGET point_cloud_scalar_display_test)
    target_include_directories(point_cloud_scalar_display_test PRIVATE test)
    target_link_libraries(point_cloud_scalar_display_test
      ${TEST_FIXTURE_WITH_MOCK_LIBRARIES}
      rviz_default_plugins
      rviz_ogre_vendor::OgreMain
    )
  endif()

  ament_add_gmock(point_cloud_helpers_test
    test/rviz_default_plugins/displays/pointcloud/point_cloud_helpers_test.cpp)
  if(TARGET point_cloud_helpers_test)
    target_link_libraries(point_cloud_helpers_test rviz_default_plugins)
  endif()

  ament_add_gmock(point_cloud_transformers_test
    test/rviz_default_plugins/displays/pointcloud/point_cloud_transformers/axis_color_pc_transformer_test.cpp
    test/rviz_default_plugins/displays/pointcloud/point_cloud_transformers/flat_color_pc_transformer_test.cpp
    test/rviz_default_plugins/displays/pointcloud/point_cloud_transformers/intensity_pc_transformer_test.cpp
    test/rviz_default_plugins/displays/pointcloud/point_cloud_transformers/rgb8_pc_transformer_test.cpp
    test/rviz_default_plugins/displays/pointcloud/point_cloud_transformers/rgbf32_pc_transformer_test.cpp
    test/rviz_default_plugins/displays/pointcloud/point_cloud_transformers/xyz_pc_transformer_test.cpp
    ${TEST_FIXTURE_OBJECTS}
    ${SKIP_DISPLAY_TESTS})
  if(TARGET point_cloud_transformers_test)
    target_include_directories(point_cloud_transformers_test PRIVATE test)
    target_link_libraries(point_cloud_transformers_test
      ${TEST_FIXTURE_WITH_MOCK_LIBRARIES}
      rviz_default_plugins
      pointcloud_messages
    )
  endif()

  ament_add_gmock(point_display_test
    test/rviz_default_plugins/displays/point/point_stamped_display_test.cpp
    ${TEST_FIXTURE_OBJECTS}
    ${SKIP_DISPLAY_TESTS})
  if(TARGET point_display_test)
    target_include_directories(point_display_test PRIVATE test)
    target_link_libraries(point_display_test
      ${TEST_FIXTURE_WITH_MOCK_LIBRARIES}
      geometry_msgs::geometry_msgs
      rviz_default_plugins
      ogre_testing_environment
    )
  endif()

  ament_add_gmock(pose_array_display_test
    test/rviz_default_plugins/displays/pose_array/pose_array_display_test.cpp
    ${TEST_FIXTURE_OBJECTS}
    ${SKIP_DISPLAY_TESTS})
  if(TARGET pose_array_display_test)
    target_include_directories(pose_array_display_test PRIVATE test)
    target_link_libraries(pose_array_display_test ${TEST_FIXTURE_WITH_MOCK_LIBRARIES} rviz_default_plugins ogre_testing_environment)
  endif()

  ament_add_gmock(pose_tool_test
    test/rviz_default_plugins/tools/pose/pose_tool_test.cpp
    ${TEST_FIXTURE_OBJECTS}
    ${SKIP_DISPLAY_TESTS})
  if(TARGET pose_tool_test)
    target_include_directories(pose_tool_test PRIVATE test)
    target_link_libraries(pose_tool_test ${TEST_FIXTURE_WITH_MOCK_LIBRARIES} rviz_default_plugins ogre_testing_environment)
  endif()

  ament_add_gmock(range_display_test
    test/rviz_default_plugins/displays/range/range_display_test.cpp
    ${TEST_FIXTURE_OBJECTS}
    ${SKIP_DISPLAY_TESTS})
  if(TARGET range_display_test)
    target_include_directories(range_display_test PRIVATE test)
    target_link_libraries(range_display_test ${TEST_FIXTURE_WITH_MOCK_LIBRARIES} rviz_default_plugins ogre_testing_environment)
  endif()

  ament_add_gmock(robot_test
    test/rviz_default_plugins/robot/robot_test.cpp
    ${TEST_FIXTURE_OBJECTS}
    ${SKIP_DISPLAY_TESTS})
  if(TARGET robot_test)
    target_include_directories(robot_test PRIVATE test)
    target_link_libraries(robot_test
      ${TEST_FIXTURE_WITH_MOCK_LIBRARIES}
      rviz_default_plugins
    )
  endif()

  ament_add_gmock(ros_image_texture_test
    test/rviz_default_plugins/displays/image/ros_image_texture_test.cpp
    ${TEST_FIXTURE_OBJECTS}
    ${SKIP_DISPLAY_TESTS})
  if(TARGET ros_image_texture_test)
    target_include_directories(ros_image_texture_test PRIVATE test)
    target_link_libraries(ros_image_texture_test
      ${TEST_FIXTURE_WITH_MOCK_LIBRARIES}
      rviz_default_plugins
    )
  endif()

  ament_add_gmock(ros_image_texture_bayer_test
    test/rviz_default_plugins/displays/image/ros_image_texture_bayer_test.cpp
    ${SKIP_DISPLAY_TESTS})
  if(TARGET ros_image_texture_bayer_test)
    target_include_directories(ros_image_texture_bayer_test PRIVATE test)
    target_link_libraries(ros_image_texture_bayer_test
      ${TEST_FIXTURE_WITH_MOCK_LIBRARIES}
      rviz_default_plugins
    )
  endif()

  ament_add_gmock(selection_tool_test
    test/rviz_default_plugins/tools/select/selection_tool_test.cpp
    ${TEST_FIXTURE_OBJECTS}
    ${SKIP_DISPLAY_TESTS})
  if(TARGET selection_tool_test)
    target_include_directories(selection_tool_test PRIVATE test)
    target_link_libraries(selection_tool_test ${TEST_FIXTURE_WITH_MOCK_LIBRARIES} rviz_default_plugins ogre_testing_environment)
  endif()

  ament_add_gmock(xy_orbit_view_controller_test
    test/rviz_default_plugins/view_controllers/xy_orbit/xy_orbit_view_controller_test.cpp
    ${TEST_FIXTURE_OBJECTS}
    ${SKIP_DISPLAY_TESTS})
  if(TARGET xy_orbit_view_controller_test)
    target_include_directories(xy_orbit_view_controller_test PRIVATE test)
    target_link_libraries(xy_orbit_view_controller_test
      ${TEST_FIXTURE_WITH_MOCK_LIBRARIES}
      rviz_default_plugins
    )
  endif()

  ament_add_gmock(frame_transformer_tf_test
    test/rviz_default_plugins/transformation/frame_transformer_tf_test.cpp
    ${TEST_FIXTURE_OBJECTS}
    ${SKIP_DISPLAY_TESTS})
  if(TARGET frame_transformer_tf_test)
    target_include_directories(frame_transformer_tf_test PRIVATE test)
    target_link_libraries(frame_transformer_tf_test
      ${TEST_FIXTURE_WITH_MOCK_LIBRARIES}
      rviz_default_plugins
    )
  endif()

  ament_add_gmock(tf_trajectory_display_test
    test/rviz_default_plugins/displays/tf_trajectory/tf_trajectory_display_test.cpp
    ${TEST_FIXTURE_OBJECTS}
    ${SKIP_DISPLAY_TESTS})
  if(TARGET tf_trajectory_display_test)
    target_include_directories(tf_trajectory_display_test PRIVATE test)
    target_link_libraries(tf_trajectory_display_test
      ${TEST_FIXTURE_WITH_MOCK_LIBRARIES}
      rviz_default_plugins
      ogre_testing_environment
    )
  endif()

  ament_add_gmock(transformer_guard_test
    test/rviz_default_plugins/transformation/transformer_guard_test.cpp
    ${TEST_FIXTURE_OBJECTS}
    ${SKIP_DISPLAY_TESTS})
  if(TARGET transformer_guard_test)
    target_include_directories(transformer_guard_test PRIVATE test)
    target_link_libraries(transformer_guard_test
      ${TEST_FIXTURE_WITH_MOCK_LIBRARIES}
      rviz_default_plugins
    )
  endif()

  ament_add_gtest(accel_display_visual_test
    test/rviz_default_plugins/displays/accel/accel_display_visual_test.cpp
    test/rviz_default_plugins/page_objects/accel_display_page_object.cpp
    ${SKIP_VISUAL_TESTS}
    TIMEOUT 180)
  if(TARGET accel_display_visual_test)
    target_include_directories(accel_display_visual_test PRIVATE test)
    target_link_libraries(accel_display_visual_test
      rviz_visual_testing_framework::rviz_visual_testing_framework
    )
  endif()

  ament_add_gtest(axes_display_visual_test
    test/rviz_default_plugins/displays/axes/axes_display_visual_test.cpp
    test/rviz_default_plugins/page_objects/axes_display_page_object.cpp
    ${SKIP_VISUAL_TESTS}
    TIMEOUT 180)
  if(TARGET axes_display_visual_test)
    target_include_directories(axes_display_visual_test PRIVATE test)
    target_link_libraries(axes_display_visual_test
      rviz_visual_testing_framework::rviz_visual_testing_framework
    )
  endif()

  ament_add_gtest(camera_info_display_visual_test
    test/rviz_default_plugins/displays/camera_info/camera_info_display_visual_test.cpp
    test/rviz_default_plugins/page_objects/camera_info_display_page_object.cpp
    ${SKIP_VISUAL_TESTS}
    TIMEOUT 180)
  if(TARGET camera_info_display_visual_test)
    target_include_directories(camera_info_display_visual_test PRIVATE test)
    target_link_libraries(camera_info_display_visual_test
      rviz_visual_testing_framework::rviz_visual_testing_framework
    )
  endif()

  add_library(point_cloud_common_page_object STATIC test/rviz_default_plugins/page_objects/point_cloud_common_page_object.cpp)
  target_link_libraries(point_cloud_common_page_object
    PRIVATE
      Qt6::Test
      rviz_visual_testing_framework::rviz_visual_testing_framework
  )

  ament_add_gtest(camera_display_visual_test
    test/rviz_default_plugins/displays/camera/camera_display_visual_test.cpp
    test/rviz_default_plugins/page_objects/camera_display_page_object.cpp
    ${SKIP_VISUAL_TESTS}
    TIMEOUT 180)
  if(TARGET camera_display_visual_test)
    target_include_directories(camera_display_visual_test PRIVATE test)
    target_link_libraries(camera_display_visual_test
      rviz_visual_testing_framework::rviz_visual_testing_framework
      point_cloud_common_page_object
    )
  endif()

  ament_add_gtest(depth_cloud_display_visual_test
    test/rviz_default_plugins/displays/depth_cloud/depth_cloud_display_visual_test.cpp
    test/rviz_default_plugins/page_objects/depth_cloud_page_object.cpp
    test/rviz_default_plugins/publishers/camera_info_publisher.hpp
    test/rviz_default_plugins/publishers/image_publisher.hpp
    ${SKIP_VISUAL_TESTS}
    TIMEOUT 180)
  if(TARGET depth_cloud_display_visual_test)
    target_include_directories(depth_cloud_display_visual_test PRIVATE test)
    target_link_libraries(depth_cloud_display_visual_test
      rviz_visual_testing_framework::rviz_visual_testing_framework
    )
  endif()

  ament_add_gtest(effort_display_visual_test
    test/rviz_default_plugins/displays/effort/effort_display_visual_test.cpp
    test/rviz_default_plugins/publishers/effort_publisher.hpp
    test/rviz_default_plugins/page_objects/effort_display_page_object.cpp
    ${SKIP_VISUAL_TESTS}
    TIMEOUT 180)
  if(TARGET effort_display_visual_test)
    target_include_directories(effort_display_visual_test PRIVATE test)
    target_link_libraries(effort_display_visual_test
      rviz_visual_testing_framework::rviz_visual_testing_framework
    )
  endif()

  ament_add_gtest(fluid_pressure_display_visual_test
    test/rviz_default_plugins/displays/fluid_pressure/fluid_pressure_display_visual_test.cpp
    ${SKIP_VISUAL_TESTS}
    TIMEOUT 180)
  if(TARGET fluid_pressure_display_visual_test)
    target_include_directories(fluid_pressure_display_visual_test PRIVATE test)
    target_link_libraries(fluid_pressure_display_visual_test
      rviz_visual_testing_framework::rviz_visual_testing_framework
      point_cloud_common_page_object
    )
  endif()

  ament_add_gtest(grid_display_visual_test
    test/rviz_default_plugins/displays/grid/grid_display_visual_test.cpp
    test/rviz_default_plugins/page_objects/grid_display_page_object.cpp
    ${SKIP_VISUAL_TESTS}
    TIMEOUT 180)
  if(TARGET grid_display_visual_test)
    target_include_directories(grid_display_visual_test PRIVATE test)
    target_link_libraries(grid_display_visual_test
      rviz_visual_testing_framework::rviz_visual_testing_framework
    )
  endif()

  ament_add_gtest(grid_cells_display_visual_test
    test/rviz_default_plugins/displays/grid_cells/grid_cells_display_visual_test.cpp
    test/rviz_default_plugins/page_objects/grid_cells_display_page_object.cpp
    ${SKIP_VISUAL_TESTS}
    TIMEOUT 180)
  if(TARGET grid_cells_display_visual_test)
    target_include_directories(grid_cells_display_visual_test PRIVATE test)
    target_link_libraries(grid_cells_display_visual_test
      rviz_visual_testing_framework::rviz_visual_testing_framework
      nav_msgs::nav_msgs
    )
  endif()

  ament_add_gtest(illuminance_display_visual_test
    test/rviz_default_plugins/displays/illuminance/illuminance_display_visual_test.cpp
    ${SKIP_VISUAL_TESTS}
    TIMEOUT 180)
  if(TARGET illuminance_display_visual_test)
    target_include_directories(illuminance_display_visual_test PRIVATE test)
    target_link_libraries(illuminance_display_visual_test
      rviz_visual_testing_framework::rviz_visual_testing_framework
      point_cloud_common_page_object
    )
  endif()

  ament_add_gtest(image_display_visual_test
    test/rviz_default_plugins/displays/image/image_display_visual_test.cpp
    test/rviz_default_plugins/page_objects/image_display_page_object.cpp
    ${SKIP_VISUAL_TESTS}
    TIMEOUT 180)
  if(TARGET image_display_visual_test)
    target_include_directories(image_display_visual_test PRIVATE test)
    target_link_libraries(image_display_visual_test
      rviz_visual_testing_framework::rviz_visual_testing_framework
    )
  endif()

  ament_add_gtest(interactive_marker_namespace_property_test
    test/rviz_default_plugins/displays/interactive_markers/interactive_marker_namespace_property_test.cpp
    ${SKIP_VISUAL_TESTS}
    TIMEOUT 180)
  if(TARGET interactive_marker_namespace_property_test)
    target_include_directories(interactive_marker_namespace_property_test PRIVATE test)
    target_link_libraries(interactive_marker_namespace_property_test
      rviz_default_plugins
    )
  endif()

  ament_add_gtest(laser_scan_display_visual_test
    test/rviz_default_plugins/displays/laser_scan/laser_scan_display_visual_test.cpp
    ${SKIP_VISUAL_TESTS}
    TIMEOUT 180)
  if(TARGET laser_scan_display_visual_test)
    target_include_directories(laser_scan_display_visual_test PRIVATE test)
    target_link_libraries(laser_scan_display_visual_test
      rviz_visual_testing_framework::rviz_visual_testing_framework
      point_cloud_common_page_object
    )
  endif()

  add_library(marker_display_page_object STATIC test/rviz_default_plugins/page_objects/marker_display_page_object.cpp)
  target_link_libraries(marker_display_page_object
    PRIVATE
      Qt6::Widgets
      rviz_visual_testing_framework::rviz_visual_testing_framework
  )

  ament_add_gtest(map_display_visual_test
    test/rviz_default_plugins/displays/map/map_display_visual_test.cpp
    test/rviz_default_plugins/page_objects/map_display_page_object.cpp
    ${SKIP_VISUAL_TESTS}
    TIMEOUT 180)
  if(TARGET map_display_visual_test)
    target_include_directories(map_display_visual_test PRIVATE test)
    target_link_libraries(map_display_visual_test
      rviz_visual_testing_framework::rviz_visual_testing_framework
      nav_msgs::nav_msgs
      visualization_msgs::visualization_msgs
      marker_display_page_object
    )
  endif()

  ament_add_gtest(marker_array_display_visual_test
    test/rviz_default_plugins/displays/marker_array/marker_array_display_visual_test.cpp
    test/rviz_default_plugins/page_objects/marker_array_display_page_object.cpp
    ${SKIP_VISUAL_TESTS}
    TIMEOUT 180)
  if(TARGET marker_array_display_visual_test)
    target_include_directories(marker_array_display_visual_test PRIVATE test)
    target_link_libraries(marker_array_display_visual_test
      rviz_visual_testing_framework::rviz_visual_testing_framework
      visualization_msgs::visualization_msgs
      marker_display_page_object
    )
  endif()

  ament_add_gtest(marker_display_visual_test
    test/rviz_default_plugins/displays/marker/marker_display_visual_test.cpp
    ${SKIP_VISUAL_TESTS}
    TIMEOUT 180)
  if(TARGET marker_display_visual_test)
    target_include_directories(marker_display_visual_test PRIVATE test)
    target_link_libraries(marker_display_visual_test
      rviz_visual_testing_framework::rviz_visual_testing_framework
      visualization_msgs::visualization_msgs
      marker_display_page_object
    )
  endif()

  ament_add_gtest(odometry_display_visual_test
    test/rviz_default_plugins/displays/odometry/odometry_display_visual_test.cpp
    test/rviz_default_plugins/page_objects/odometry_display_page_object.cpp
    ${SKIP_VISUAL_TESTS}
    TIMEOUT 180)
  if(TARGET odometry_display_visual_test)
    target_include_directories(odometry_display_visual_test PRIVATE test)
    target_link_libraries(odometry_display_visual_test
      rviz_visual_testing_framework::rviz_visual_testing_framework
      nav_msgs::nav_msgs
    )
  endif()

  ament_add_gtest(path_display_visual_test
    test/rviz_default_plugins/displays/path/path_display_visual_test.cpp
    test/rviz_default_plugins/page_objects/path_display_page_object.cpp
    ${SKIP_VISUAL_TESTS}
    TIMEOUT 180)
  if(TARGET path_display_visual_test)
    target_include_directories(path_display_visual_test PRIVATE test)
    target_link_libraries(path_display_visual_test
      rviz_visual_testing_framework::rviz_visual_testing_framework
      nav_msgs::nav_msgs
    )
  endif()

  ament_add_gtest(point_display_visual_test
    test/rviz_default_plugins/displays/point/point_stamped_display_visual_test.cpp
    test/rviz_default_plugins/page_objects/point_display_page_object.cpp
    ${SKIP_VISUAL_TESTS}
    TIMEOUT 180)
  if(TARGET point_display_visual_test)
    target_include_directories(point_display_visual_test PRIVATE test)
    target_link_libraries(point_display_visual_test
      rviz_visual_testing_framework::rviz_visual_testing_framework
    )
  endif()

  ament_add_gtest(point_cloud_display_visual_test
    test/rviz_default_plugins/displays/pointcloud/point_cloud_display_visual_test.cpp
    ${SKIP_VISUAL_TESTS}
    TIMEOUT 180)
  if(TARGET point_cloud_display_visual_test)
    target_include_directories(point_cloud_display_visual_test PRIVATE test)
    target_link_libraries(point_cloud_display_visual_test
      rviz_visual_testing_framework::rviz_visual_testing_framework
      point_cloud_common_page_object
    )
  endif()

  ament_add_gtest(point_cloud2_display_visual_test
    test/rviz_default_plugins/displays/pointcloud/point_cloud2_display_visual_test.cpp
    ${SKIP_VISUAL_TESTS}
    TIMEOUT 180)
  if(TARGET point_cloud2_display_visual_test)
    target_include_directories(point_cloud2_display_visual_test PRIVATE test)
    target_link_libraries(point_cloud2_display_visual_test
      rviz_visual_testing_framework::rviz_visual_testing_framework
      pointcloud_messages
      point_cloud_common_page_object
    )
  endif()

  add_library(pose_display_page_object STATIC test/rviz_default_plugins/page_objects/pose_display_page_object.cpp)
  target_link_libraries(pose_display_page_object
    PRIVATE
      rviz_visual_testing_framework::rviz_visual_testing_framework
  )

  ament_add_gtest(pose_array_display_visual_test
    test/rviz_default_plugins/displays/pose_array/pose_array_display_visual_test.cpp
    test/rviz_default_plugins/page_objects/pose_array_display_page_object.cpp
    ${SKIP_VISUAL_TESTS}
    TIMEOUT 180)
  if(TARGET pose_array_display_visual_test)
    target_include_directories(pose_array_display_visual_test PRIVATE test)
    target_link_libraries(pose_array_display_visual_test
      rviz_visual_testing_framework::rviz_visual_testing_framework
      pose_display_page_object
    )
  endif()

  ament_add_gtest(pose_display_visual_test
    test/rviz_default_plugins/displays/pose/pose_display_visual_test.cpp
    ${SKIP_VISUAL_TESTS}
    TIMEOUT 180)
  if(TARGET pose_display_visual_test)
    target_include_directories(pose_display_visual_test PRIVATE test)
    target_link_libraries(pose_display_visual_test
      rviz_visual_testing_framework::rviz_visual_testing_framework
      pose_display_page_object
    )
  endif()

  ament_add_gtest(pose_with_covariance_display_visual_test
    test/rviz_default_plugins/displays/pose_covariance/pose_with_covariance_display_visual_test.cpp
    test/rviz_default_plugins/page_objects/pose_with_covariance_display_page_object.cpp
    ${SKIP_VISUAL_TESTS}
    TIMEOUT 180)
  if(TARGET pose_with_covariance_display_visual_test)
    target_include_directories(pose_with_covariance_display_visual_test PRIVATE test)
    target_link_libraries(pose_with_covariance_display_visual_test
      rviz_visual_testing_framework::rviz_visual_testing_framework
    )
  endif()

  ament_add_gtest(range_display_visual_test
    test/rviz_default_plugins/displays/range/range_display_visual_test.cpp
    test/rviz_default_plugins/page_objects/range_display_page_object.cpp
    ${SKIP_VISUAL_TESTS}
    TIMEOUT 180)
  if(TARGET range_display_visual_test)
    target_include_directories(range_display_visual_test PRIVATE test)
    target_link_libraries(range_display_visual_test
      rviz_visual_testing_framework::rviz_visual_testing_framework
    )
  endif()

  ament_add_gtest(relative_humidity_display_visual_test
    test/rviz_default_plugins/displays/relative_humidity/relative_humidity_display_visual_test.cpp
    ${SKIP_VISUAL_TESTS}
    TIMEOUT 180)
  if(TARGET relative_humidity_display_visual_test)
    target_include_directories(relative_humidity_display_visual_test PRIVATE test)
    target_link_libraries(relative_humidity_display_visual_test
      rviz_visual_testing_framework::rviz_visual_testing_framework
      point_cloud_common_page_object
    )
  endif()

  ament_add_gtest(robot_model_display_visual_test
    test/rviz_default_plugins/displays/robot_model/robot_model_display_visual_test.cpp
    test/rviz_default_plugins/page_objects/robot_model_display_page_object.cpp
    ${SKIP_VISUAL_TESTS}
    TIMEOUT 180)
  if(TARGET robot_model_display_visual_test)
    target_include_directories(robot_model_display_visual_test PRIVATE test)
    target_link_libraries(robot_model_display_visual_test
      rviz_visual_testing_framework::rviz_visual_testing_framework
    )
  endif()

  ament_add_gtest(temperature_display_visual_test
    test/rviz_default_plugins/displays/temperature/temperature_display_visual_test.cpp
    ${SKIP_VISUAL_TESTS}
    TIMEOUT 180)
  if(TARGET temperature_display_visual_test)
    target_include_directories(temperature_display_visual_test PRIVATE test)
    target_link_libraries(temperature_display_visual_test
      rviz_visual_testing_framework::rviz_visual_testing_framework
      point_cloud_common_page_object
    )
  endif()

  ament_add_gtest(tf_display_visual_test
    test/rviz_default_plugins/displays/tf/tf_display_visual_test.cpp
    test/rviz_default_plugins/page_objects/tf_display_page_object.cpp
    ${SKIP_VISUAL_TESTS}
    TIMEOUT 180)
  if(TARGET tf_display_visual_test)
    target_include_directories(tf_display_visual_test PRIVATE test)
    target_link_libraries(tf_display_visual_test
      rviz_visual_testing_framework::rviz_visual_testing_framework
    )
  endif()

  ament_add_gtest(twist_display_visual_test
    test/rviz_default_plugins/displays/twist/twist_display_visual_test.cpp
    test/rviz_default_plugins/page_objects/twist_display_page_object.cpp
    ${SKIP_VISUAL_TESTS}
    TIMEOUT 180)
  if(TARGET twist_display_visual_test)
    target_include_directories(twist_display_visual_test PRIVATE test)
    target_link_libraries(twist_display_visual_test
      rviz_visual_testing_framework::rviz_visual_testing_framework
    )
  endif()

  ament_add_gtest(wrench_display_visual_test
    test/rviz_default_plugins/displays/wrench/wrench_stamped_display_visual_test.cpp
    test/rviz_default_plugins/page_objects/wrench_display_page_object.cpp
    ${SKIP_VISUAL_TESTS}
    TIMEOUT 180)
  if(TARGET wrench_display_visual_test)
    target_include_directories(wrench_display_visual_test PRIVATE test)
    target_link_libraries(wrench_display_visual_test
      rviz_visual_testing_framework::rviz_visual_testing_framework
    )
  endif()
endif()

ament_package(
  CONFIG_EXTRAS "rviz_default_plugins-extras.cmake"
)

if(TEST cpplint)
  set_tests_properties(cpplint PROPERTIES TIMEOUT 180)
endif()

if(TEST copyright)
  set_tests_properties(copyright PROPERTIES TIMEOUT 600)
endif()
