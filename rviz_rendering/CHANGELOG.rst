^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package rviz_rendering
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

17.2.0 (2026-12-23)
-------------------
* Add level of detail for large point clouds (`#1906 <https://github.com/ros2/rviz/issues/1906>`_)
  Co-authored-by: Claude Opus 5.5 <noreply@anthropic.com>
  Co-authored-by: Alejandro Hernandez Cordero <ahcorde@gmail.com>
* Hide covariance shapes for zero covariance (`#1899 <https://github.com/ros2/rviz/issues/1899>`_)
  * Hide covariance shapes for zero covariance
  * Use Eigen isZero instead of custom helper
  ---------
* Fix render surface size on scaled displays (`#1870 <https://github.com/ros2/rviz/issues/1870>`_)
  Co-authored-by: John Cameron Furey <jcameronfurey@gmail.com>
  Co-authored-by: Claude Opus 5.5 <noreply@anthropic.com>
* Use Qt macro (`#1337 <https://github.com/ros2/rviz/issues/1337>`_)
* Contributors: Akhmad, Masayoshi Dohi, Yurii Fito, taeraemon

17.1.0 (2026-12-11)
-------------------
* Fix MeshShape::clear() crash on an already-removed mesh (`#1966 <https://github.com/ros2/rviz/issues/1966>`_)
  VisualizationFrame::reset() calls Ogre::MeshManager::removeAll() before
  resetting the displays. A MeshShape that outlives that (e.g. MoveIt's
  attached-body shapes) then calls MeshManager::remove() by name on a mesh
  the manager no longer knows, which throws. Because clear() runs from
  ~MeshShape(), the exception terminates rviz:
  RuntimeAssertionException: attempting to remove unknown resource:
  ConvertedMeshShape@N in group General
  Only remove the mesh if it is still the one registered under its name
  and group.
  Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>
* Store point cloud colours packed like the hardware buffers (`#1905 <https://github.com/ros2/rviz/issues/1905>`_)
  Co-authored-by: Claude Opus 5.5 <noreply@anthropic.com>
  Co-authored-by: Alejandro Hernandez Cordero <ahcorde@gmail.com>
* Release transformed points once they are in the point cloud (`#1904 <https://github.com/ros2/rviz/issues/1904>`_)
  CloudInfo::transformed_points\_ and the rviz_rendering::PointCloud built
  from it held the same points, so every displayed point was kept in RAM
  twice (28 bytes each), on top of the message.
  Free transformed_points\_ right after the cloud is built, and read
  positions for selection and the point count for the status from the
  cloud instead (new PointCloud::getPoint() and getNumPoints()). With 1000
  accumulated KITTI scans (121M points) resident memory went from 27.4 to
  25.3 GiB.
  Co-authored-by: Claude Opus 5.5 <noreply@anthropic.com>
  Co-authored-by: Alejandro Hernandez Cordero <ahcorde@gmail.com>
* Share materials between point clouds (`#1903 <https://github.com/ros2/rviz/issues/1903>`_)
  Every PointCloud cloned six materials (one per style), only so that
  setAlpha() could switch their blending mode per cloud. Everything else
  that differs between clouds (size, alpha, highlight, pick colour) is
  already passed per renderable as custom parameters.
  Keep one shared clone per style and blending mode instead. Creating a
  cloud no longer clones and loads six materials, and Ogre can render
  renderables of many clouds in one pass instead of switching material for
  every cloud. With 4541 small accumulated clouds (KITTI 00, every 100th
  point) the median frame time went from 27.3 to 12.6 ms, and resident
  memory from 1032 to 785 MiB.
  Co-authored-by: Claude Opus 5.5 <noreply@anthropic.com>
  Co-authored-by: Alejandro Hernandez Cordero <ahcorde@gmail.com>
* Contributors: Eric Su, taeraemon

17.0.0 (2026-11-24)
-------------------
* Do not attach point cloud renderables to the scene node (`#1902 <https://github.com/ros2/rviz/issues/1902>`_)
* Expand point cloud billboards and boxes with geometry shaders (`#1901 <https://github.com/ros2/rviz/issues/1901>`_)
* Support embedded meshes in MESH_RESOURCE markers (`#1900 <https://github.com/ros2/rviz/issues/1900>`_)
* addPoints(vector&&) overload (`#1863 <https://github.com/ros2/rviz/issues/1863>`_)
* Fix index buffer overflow for meshes with more than 65535 faces and 16 bit indices (`#1914 <https://github.com/ros2/rviz/issues/1914>`_)
* Contributors: Akhmad, Alejandro Hernández Cordero, LucaKro, taeraemon

16.0.4 (2026-10-09)
-------------------
* Avoid repeated Ogre resizes on macOS expose events (`#1893 <https://github.com/ros2/rviz/issues/1893>`_)
* Reduce point cloud upload overhead (`#1883 <https://github.com/ros2/rviz/issues/1883>`_)
* Remove old CMake export calls (`#1889 <https://github.com/ros2/rviz/issues/1889>`_)
* Minor fixes (`#1864 <https://github.com/ros2/rviz/issues/1864>`_)
* Minor cleanups (`#1848 <https://github.com/ros2/rviz/issues/1848>`_)
* Contributors: Alejandro Hernández Cordero, John Cameron Furey, Maurice Alexander Purnawan, Tanish Jain

16.0.3 (2026-09-02)
-------------------
* Removed Qt5 dependency (`#1847 <https://github.com/ros2/rviz/issues/1847>`_)
* Fix memory leaks related to OdometryDisplay (`#1833 <https://github.com/ros2/rviz/issues/1833>`_)
* Cleanup headers (`#1829 <https://github.com/ros2/rviz/issues/1829>`_)
* Optimize ogre headers (`#1823 <https://github.com/ros2/rviz/issues/1823>`_)
* splitStringIntoTrimmedItems Function Handling Carriage Return and Form Feed Characters (`#1709 <https://github.com/ros2/rviz/issues/1709>`_)
* Moved implementation to cpp (`#1798 <https://github.com/ros2/rviz/issues/1798>`_)
* Support per-vertex mesh colors in the assimp loader (`#1811 <https://github.com/ros2/rviz/issues/1811>`_)
* Contributors: Alejandro Hernández Cordero, Iori Yanokura, Paul Erik Frivold

16.0.2 (2026-07-14)
-------------------
* use C++ 20 in default. (`#1810 <https://github.com/ros2/rviz/issues/1810>`_)
* Add rendering guard for width and/or height being 0 (`#1800 <https://github.com/ros2/rviz/issues/1800>`_)
* Contributors: Tomoya Fujita, Tony Najjar

16.0.1 (2026-06-11)
-------------------
* Support capsule geometry in robot links (`#1735 <https://github.com/ros2/rviz/issues/1735>`_)
* Remove no-op upper_triangle conditional in TrianglePolygon UV mapping (`#1717 <https://github.com/ros2/rviz/issues/1717>`_)
* Removed unused code in render_window.cpp (`#1722 <https://github.com/ros2/rviz/issues/1722>`_)
* Contributors: Alejandro Hernández Cordero, Yixuan Xu

16.0.0 (2026-05-06)
-------------------

15.2.2 (2026-04-24)
-------------------
* Use rosdep keys that select Qt5 or Qt6 by platform (`#1720 <https://github.com/ros2/rviz/issues/1720>`_)
* Contributors: Shane Loretz

15.2.1 (2026-04-24)
-------------------

15.2.0 (2026-05-15)
-------------------

15.1.20 (2026-04-14)
--------------------

* Fix build for Ubuntu 26 (`#1694 <https://github.com/ros2/rviz/issues/1694>`_)

* Contributors: Michael Carlstrom

15.1.19 (2026-03-24)
--------------------
* Fix Qt version resolution when both Qt5 and Qt6 are installed - CMake defaults to ascending resolution and Qt5 will be found when Qt6 is desired (Rolling, L-Turtle, and beyond). (`#1689 <https://github.com/ros2/rviz/issues/1689>`_)
* Contributors: Nathan Brooks

15.1.18 (2026-02-25)
--------------------

15.1.17 (2026-02-24)
--------------------

15.1.16 (2026-01-13)
--------------------

15.1.15 (2025-12-23)
--------------------
* Updated deprecated ament_index_cpp API (`#1647 <https://github.com/ros2/rviz/issues/1647>`_)
* Contributors: Alejandro Hernández Cordero

15.1.14 (2025-12-17)
--------------------
* Use qt6 as the default dependency from rosdep (`#1635 <https://github.com/ros2/rviz/issues/1635>`_)
* Contributors: Alejandro Hernández Cordero

15.1.13 (2025-11-28)
--------------------

15.1.12 (2025-11-07)
--------------------
* Removed unused files (`#1600 <https://github.com/ros2/rviz//issues/1600>`_)
* Contributors: mosfet80

15.1.11 (2025-10-20)
--------------------

15.1.10 (2025-09-26)
--------------------

15.1.9 (2025-09-04)
-------------------
* Removed assimp vendor package (`#1574 <https://github.com/ros2/rviz/issues/1574>`_)
* Contributors: Alejandro Hernández Cordero

15.1.8 (2025-08-22)
-------------------
* Update OGRE mesh files from ROS1 RViz (`#1536 <https://github.com/ros2/rviz//issues/1536>`_) (`#1559 <https://github.com/ros2/rviz//issues/1559>`_)
* add resourceExists check to loadEmbeddedTexture before loading texture (`#1542 <https://github.com/ros2/rviz//issues/1542>`_)
* Contributors: John TGZ, mergify[bot]

15.1.7 (2025-07-25)
-------------------

15.1.6 (2025-07-01)
-------------------

15.1.5 (2025-06-27)
-------------------
* Assign the geometry to the resource group "rviz_rendering" (`#1502 <https://github.com/ros2/rviz/issues/1502>`_)
* Removed windows warning (`#1486 <https://github.com/ros2/rviz/issues/1486>`_)
* Contributors: Alejandro Hernández Cordero, matthias88

15.1.4 (2025-06-20)
-------------------
* Handle glTF Y-Up frame convention on mesh load (`#1482 <https://github.com/ros2/rviz/issues/1482>`_)
* Contributors: Michel Hidalgo

15.1.3 (2025-05-20)
-------------------
* Removed unused headers from resouce retriever (`#1463 <https://github.com/ros2/rviz/issues/1463>`_)
* feat: support both qt5 and qt6 (`#1187 <https://github.com/ros2/rviz/issues/1187>`_)
* Contributors: Alejandro Hernández Cordero, Daisuke Nishimatsu

15.1.2 (2025-05-14)
-------------------

15.1.1 (2025-05-05)
-------------------
* WrenchVisual::setForceColor and setTorqueColor clamp values (`#1437 <https://github.com/ros2/rviz/issues/1437>`_)
* Missing Null Pointer Check in TrianglePolygon Constructor Leads to Crash (`#1434 <https://github.com/ros2/rviz/issues/1434>`_)
* Contributors: Alejandro Hernández Cordero

15.1.0 (2025-04-25)
-------------------

15.0.0 (2025-04-25)
-------------------
* BillboardLine::addPoint() does not throw an exception when exceeding max_points_per_line limit (`#1436 <https://github.com/ros2/rviz/issues/1436>`_)
* Constructor ScrewVisual::ScrewVisual does not handle null pointers, leading to crashes (`#1435 <https://github.com/ros2/rviz/issues/1435>`_)
* Removed Windows warnings (`#1413 <https://github.com/ros2/rviz/issues/1413>`_)
* Memory Access Error When Handling Empty Strings in splitStringIntoTrimmedItems Function (`#1412 <https://github.com/ros2/rviz/issues/1412>`_)
* Crash due to Unhandled Null Pointer in ParameterEventsFilter Constructor (`#1411 <https://github.com/ros2/rviz/issues/1411>`_)
* MovableText constructor does not validate invalid character height, default fallback missing (`#1398 <https://github.com/ros2/rviz/issues/1398>`_)
* Invalid Parameter Handling in CovarianceVisual::CovarianceVisual Constructor (`#1396 <https://github.com/ros2/rviz/issues/1396>`_)
* Lack of Validity Check for Invalid Parameters in EffortVisual::EffortVisual Constructor (`#1395 <https://github.com/ros2/rviz/issues/1395>`_)
* Grid Class Constructor Does Not Handle Null Pointer, Leading to Program Crash (`#1394 <https://github.com/ros2/rviz/issues/1394>`_)
* Crash in MovableText::update() when caption is an empty string due to uninitialized resource usage (`#1393 <https://github.com/ros2/rviz/issues/1393>`_)
* Work in progress using the new resource retriever apis (`#1262 <https://github.com/ros2/rviz/issues/1262>`_)
* Contributors: Alejandro Hernández Cordero, Michael Carroll

14.4.4 (2025-03-20)
-------------------

14.4.3 (2025-02-27)
-------------------
* uniform CMAKE requirement (`#1335 <https://github.com/ros2/rviz/issues/1335>`_)
* Clean ogre_render_window_impl.cpp (`#1334 <https://github.com/ros2/rviz/issues/1334>`_)
* Contributors: mosfet80

14.4.2 (2025-01-31)
-------------------

14.4.1 (2025-01-15)
-------------------

14.4.0 (2024-12-20)
-------------------

14.3.3 (2024-11-25)
-------------------

14.3.2 (2024-11-20)
-------------------
* include QString (`#1298 <https://github.com/ros2/rviz/issues/1298>`_)
* Use consistent conditionals in render_system.hpp (`#1294 <https://github.com/ros2/rviz/issues/1294>`_)
* Contributors: Matthew Foran, Scott K Logan

14.3.1 (2024-10-11)
-------------------

14.3.0 (2024-10-03)
-------------------
* Avoid redefinition of default color materials (`#1281 <https://github.com/ros2/rviz/issues/1281>`_)
* Contributors: Masayoshi Dohi

14.2.6 (2024-08-28)
-------------------

14.2.5 (2024-07-29)
-------------------
* Added more time to copyright on Windwos (`#1252 <https://github.com/ros2/rviz/issues/1252>`_)
* Contributors: Alejandro Hernández Cordero

14.2.4 (2024-07-19)
-------------------
* Fix: issue `#1220 <https://github.com/ros2/rviz/issues/1220>`_. (`#1237 <https://github.com/ros2/rviz/issues/1237>`_)
  Co-authored-by: Alejandro Hernández Cordero <ahcorde@gmail.com>
* Added common test: rviz_rendering (`#1233 <https://github.com/ros2/rviz/issues/1233>`_)
* Contributors: Alejandro Hernández Cordero, chama1176

14.2.3 (2024-06-25)
-------------------

14.2.2 (2024-06-17)
-------------------

14.2.1 (2024-05-24)
-------------------

14.2.0 (2024-04-26)
-------------------

14.1.0 (2024-04-16)
-------------------

14.0.0 (2024-04-07)
-------------------

13.4.2 (2024-03-27)
-------------------

13.4.1 (2024-03-26)
-------------------
* Added CameraInfo display (`#1166 <https://github.com/ros2/rviz/issues/1166>`_)
* Contributors: Alejandro Hernández Cordero

13.4.0 (2024-03-09)
-------------------
* Fix camera display overlay (`#1151 <https://github.com/ros2/rviz/issues/1151>`_)
* Fixes for uncrustify 0.78. (`#1155 <https://github.com/ros2/rviz/issues/1155>`_)
  Mostly what we do here is to disable the indentation on
  certain constructs that are different between 0.72 and
  0.78.  It isn't my preferred solution, but since it only
  affects a small amount of code (and most of that in macros),
  this seems acceptable to me.
* Contributors: Alejandro Hernández Cordero, Chris Lalancette

13.3.1 (2024-01-24)
-------------------
* fixed MovableText::getWorldTransforms transform (`#1118 <https://github.com/ros2/rviz/issues/1118>`_)
* Contributors: Yaswanth

13.3.0 (2023-12-26)
-------------------
* Switch to target_link_libraries. (`#1098 <https://github.com/ros2/rviz/issues/1098>`_)
* Update rviz_rendering and rviz_rendering_tests to C++17. (`#1096 <https://github.com/ros2/rviz/issues/1096>`_)
* Contributors: Chris Lalancette

13.2.0 (2023-11-06)
-------------------
* Include MeshShape class (`#1064 <https://github.com/ros2/rviz/issues/1064>`_)
* Use assimp to load stl (`#1063 <https://github.com/ros2/rviz/issues/1063>`_)
* Contributors: Alejandro Hernández Cordero

13.1.2 (2023-10-09)
-------------------
* RVIZ_RENDERING_PUBLIC to export class RenderSystem (`#1072 <https://github.com/ros2/rviz/issues/1072>`_)
* Restore the maybe-uninitialized flag in covariance_visual.hpp (`#1071 <https://github.com/ros2/rviz/issues/1071>`_)
* Fix up warnings when building with clang. (`#1070 <https://github.com/ros2/rviz/issues/1070>`_)
* Contributors: Chris Lalancette, Felix F Xu

13.1.1 (2023-10-04)
-------------------
* Use buildsystem info to get the ros_package_name (`#1062 <https://github.com/ros2/rviz/issues/1062>`_)
* Contributors: Alejandro Hernández Cordero

13.1.0 (2023-09-07)
-------------------
* make box-mode point cloud shader lighter on top than bottom (`#1058 <https://github.com/ros2/rviz/issues/1058>`_)
* Removed warning when building in release mode (`#1057 <https://github.com/ros2/rviz/issues/1057>`_)
* Fixed low FPS when sending point markers (`#1049 <https://github.com/ros2/rviz/issues/1049>`_)
* Removed unused code (`#1044 <https://github.com/ros2/rviz/issues/1044>`_)
* Contributors: Alejandro Hernández Cordero, Morgan Quigley

13.0.0 (2023-08-21)
-------------------
* Fix the flakey rviz_rendering tests (`#1026 <https://github.com/ros2/rviz/issues/1026>`_)
* Contributors: Chris Lalancette

12.8.0 (2023-08-27)
-------------------
* Added TwistStamped and AccelStamped default plugins (`#991 <https://github.com/ros2/rviz/issues/991>`_)
* Contributors: Alejandro Hernández Cordero

12.7.0 (2023-07-11)
-------------------
* Added Effort plugin (`#990 <https://github.com/ros2/rviz/issues/990>`_)
* load GLB meshes (`#1001 <https://github.com/ros2/rviz/issues/1001>`_)
* Fixed camera default plusin crash (`#999 <https://github.com/ros2/rviz/issues/999>`_)
* Contributors: Alejandro Hernández Cordero, Morgan Quigley

12.6.1 (2023-06-12)
-------------------

12.6.0 (2023-06-07)
-------------------

12.5.1 (2023-05-11)
-------------------
* Clean Code (`#975 <https://github.com/ros2/rviz/issues/975>`_)
  * Clean Code
* Contributors: mosfet80

12.5.0 (2023-04-28)
-------------------

12.4.0 (2023-04-18)
-------------------

12.3.2 (2023-04-11)
-------------------

12.3.1 (2023-03-01)
-------------------

12.3.0 (2023-02-14)
-------------------
* [rolling] Update maintainers - 2022-11-07 (`#923 <https://github.com/ros2/rviz/issues/923>`_)
* Contributors: Audrow Nash

12.2.0 (2022-11-07)
-------------------
* add test to ensure binary STL files from SOLIDWORKS get imported without a warning (`#917 <https://github.com/ros2/rviz/issues/917>`_)
* Contributors: Kenji Brameld

12.1.0 (2022-11-02)
-------------------

12.0.0 (2022-09-13)
-------------------
* Ogre 1.12.10 upgrade (`#878 <https://github.com/ros2/rviz/issues/878>`_)
* Contributors: Kenji Brameld

11.3.0 (2022-04-26)
-------------------
* Stop using glsl150 resources for now. (`#851 <https://github.com/ros2/rviz/issues/851>`_)
* Contributors: Chris Lalancette

11.2.0 (2022-04-08)
-------------------

11.1.1 (2022-03-30)
-------------------

11.1.0 (2022-03-24)
-------------------
* Make getVerticesPerPoint method public and improve tests (`#843 <https://github.com/ros2/rviz/issues/843>`_)
* Disable class-memaccess warnings for Eigen (`#838 <https://github.com/ros2/rviz/issues/838>`_)
* Contributors: Chris Lalancette, Jorge Perez

11.0.0 (2022-03-01)
-------------------
* Disable a warning when including Eigen. (`#835 <https://github.com/ros2/rviz/issues/835>`_)
* Contributors: Chris Lalancette

10.0.0 (2022-02-16)
-------------------
* Install headers to include/${PROJECT_NAME} (`#829 <https://github.com/ros2/rviz/issues/829>`_)
* Contributors: Shane Loretz

9.1.1 (2022-01-25)
------------------
* Fix support for assimp 5.1.0 (`#817 <https://github.com/ros2/rviz/issues/817>`_)
* Contributors: Silvio Traversaro

9.1.0 (2022-01-13)
------------------
* Fix cpplint errors (`#818 <https://github.com/ros2/rviz/issues/818>`_)
* Contributors: Jacob Perron

9.0.1 (2021-12-17)
------------------
* Fixes for uncrustify 0.72 (`#807 <https://github.com/ros2/rviz/issues/807>`_)
* Contributors: Chris Lalancette

9.0.0 (2021-11-18)
------------------
* Suppress assimp warnings in rviz_rendering build (`#775 <https://github.com/ros2/rviz/issues/775>`_)
* Fix for ogre failing when material already exists (`#729 <https://github.com/ros2/rviz/issues/729>`_)
* Contributors: Scott K Logan, Wolf Vollprecht

8.7.0 (2021-08-11)
------------------
* Removed some memory leaks in rviz_rendering and rviz_rendering_tests (`#710 <https://github.com/ros2/rviz/issues/710>`_)
* Contributors: Alejandro Hernández Cordero

8.6.0 (2021-05-13)
------------------
* Export Qt5 dependencies properly (`#687 <https://github.com/ros2/rviz/issues/687>`_)
* Putting glsl 1.50 resources back in RenderSystem (`#668 <https://github.com/ros2/rviz/issues/668>`_)
* Contributors: Michel Hidalgo, Piotr Jaroszek

8.5.0 (2021-04-06)
------------------

8.4.0 (2021-03-18)
------------------
* reset current line width when calculating text width (`#655 <https://github.com/ros2/rviz/issues/655>`_)
* Silence a dead store warning. (`#643 <https://github.com/ros2/rviz/issues/643>`_)
* Fix a memory leak when using the ResourceIOSystem. (`#641 <https://github.com/ros2/rviz/issues/641>`_)
* Contributors: Chris Lalancette, ipa-fez

8.3.1 (2021-01-25)
------------------
* Revert "Support loading meshes other than .mesh and .stl with package URIs (`#610 <https://github.com/ros2/rviz/issues/610>`_)" (`#638 <https://github.com/ros2/rviz/issues/638>`_)
* Contributors: Shane Loretz

8.3.0 (2020-12-08)
------------------
* Prevent rviz_rendering::AssimpLoader from loading materials twice. (`#622 <https://github.com/ros2/rviz/issues/622>`_)
* Support loading meshes other than .mesh and .stl with package URIs (`#610 <https://github.com/ros2/rviz/issues/610>`_)
* Add linters and use ament_lint_auto (`#608 <https://github.com/ros2/rviz/issues/608>`_)
* Update maintainers (`#607 <https://github.com/ros2/rviz/issues/607>`_)
* Switch to nullptr everywhere. (`#592 <https://github.com/ros2/rviz/issues/592>`_)
* Use retriever.hpp (`#589 <https://github.com/ros2/rviz/issues/589>`_)
* Avoid hidding base class getRenderOperation in PointCloudRenderable (`#586 <https://github.com/ros2/rviz/issues/586>`_)
* Contributors: Chris Lalancette, Ivan Santiago Paunovic, Jacob Perron, Michel Hidalgo, Shane Loretz

8.2.0 (2020-06-23)
------------------
* Changed to not install test header files in rviz_rendering. (`#564 <https://github.com/ros2/rviz/issues/564>`_)
* Contributors: Chris Lalancette

8.1.1 (2020-06-03)
------------------
* avoid absolute OGRE path in exported targets (`#558 <https://github.com/ros2/rviz/issues/558>`_)
* Contributors: Dirk Thomas

8.1.0 (2020-06-03)
------------------
* Added missing virtual destructors (`#553 <https://github.com/ros2/rviz/issues/553>`_)
* Contributors: Ivan Santiago Paunovic

8.0.3 (2020-06-02)
------------------

8.0.2 (2020-05-21)
------------------
* Removed automoc completely. (`#545 <https://github.com/ros2/rviz/issues/545>`_)
* Added workaround for Eigen build bug (`#546 <https://github.com/ros2/rviz/issues/546>`_)
* Contributors: Chris Lalancette

8.0.1 (2020-05-07)
------------------

8.0.0 (2020-05-01)
------------------
* Note from wjwwood: I've chosen bump the major version this time, even though the API was not broken strictly speaking, partly because of some potentially disruptive build system changes and partially in preparation for ROS Foxy, to allow for new minor/patch versions in the previous ROS release Eloquent.
* Removed duplicate include dirs and link libraries. (`#533 <https://github.com/ros2/rviz/issues/533>`_)
* Changed to use ``ament_export_targets()``. (`#525 <https://github.com/ros2/rviz/issues/525>`_)
* Made some code style changes. (`#504 <https://github.com/ros2/rviz/issues/504>`_)
* Migrated the pose with covariance display. (`#471 <https://github.com/ros2/rviz/issues/471>`_)
* Fixed the build when included as a sub-project. (`#475 <https://github.com/ros2/rviz/issues/475>`_)
* Contributors: Dan Rose, Dirk Thomas, Martin Idel

7.0.3 (2019-11-13)
------------------

7.0.2 (2019-10-23)
------------------

7.0.1 (2019-10-04)
------------------
* Migrate Axes Display (`#429 <https://github.com/ros2/rviz/issues/429>`_)
* Contributors: Martin Idel

7.0.0 (2019-09-27)
------------------
* Fix map after upgrade (`#459 <https://github.com/ros2/rviz/issues/459>`_)
* Use eigen3_cmake_module (`#441 <https://github.com/ros2/rviz/issues/441>`_)
* Upgrade from Ogre 1.10 to Ogre 1.12.1 (`#394 <https://github.com/ros2/rviz/issues/394>`_)
* Remove -Werror from defualt compiler options (`#420 <https://github.com/ros2/rviz/issues/420>`_)
* Migrate Wrench Display (`#396 <https://github.com/ros2/rviz/issues/396>`_)
* Fix STL loader (`#410 <https://github.com/ros2/rviz/issues/410>`_)
* Contributors: Hunter L. Allen, Martin Idel, Shane Loretz

6.1.1 (2019-05-29)
------------------
* Fixed the installation destination of OGRE media resources which contain a ``dirname`` (`#404 <https://github.com/ros2/rviz/issues/404>`_)
* Contributors: Dirk Thomas

6.1.0 (2019-05-20)
------------------

6.0.0 (2019-05-08)
------------------

5.1.0 (2019-01-14)
------------------
* Handle FindEigen3 module's differing definitions (`#370 <https://github.com/ros2/rviz/issues/370>`_)
* Contributors: Scott K Logan

5.0.0 (2018-12-04)
------------------
* Export libraries to trigger hooks. (`#358 <https://github.com/ros2/rviz/issues/358>`_)
* Added virtual destructors for WindowManagerInterface and ViewportProjectionFinder (`#356 <https://github.com/ros2/rviz/issues/356>`_)
* Increased visual testing stability (`#344 <https://github.com/ros2/rviz/issues/344>`_)
* Cleanup dependencies for rviz_rendering_tests (`#326 <https://github.com/ros2/rviz/issues/326>`_)
* Changed to always build all tests and skip execution if not supported (`#342 <https://github.com/ros2/rviz/issues/342>`_)
* Changed to support uncrustify 0.67 (`#333 <https://github.com/ros2/rviz/issues/333>`_)
  * fix closing block and tamplete indentation to comply with uncrustify 0.67
  * add space between reference and variable name
  * space before opening bracket
  * fix indend of inherited class
  * fix indent of code blocks
  * no space around -> operator
  * restore original spacing
* Contributors: Andreas Greimel, Kartik Mohta, Mikael Arguedas, Steven! Ragnarök, William Woodall

4.0.1 (2018-06-28)
------------------
* move find_package or test dependencies to test block (`#331 <https://github.com/ros2/rviz/issues/331>`_)
* Contributors: William Woodall

4.0.0 (2018-06-27)
------------------
* Fixed the dependecy name for ``eigen``. (`#324 <https://github.com/ros2/rviz/issues/324>`_)
* Fixed bugs causing rviz to crash on macOS. (`#319 <https://github.com/ros2/rviz/issues/319>`_)
  * Fix Ogre assertion failure on Mac on resizing an Image or Camera display render window.
  * Fix segfault on Mac when resizing window after a Camera or Image Display was removed.
* Introduced visual testing framework for rviz. (`#209 <https://github.com/ros2/rviz/issues/209>`_)
* Restored the use of icons throughout rviz. (`#235 <https://github.com/ros2/rviz/issues/235>`_)
* Migrated the Path display. (`#236 <https://github.com/ros2/rviz/issues/236>`_)
* Migrated the marker display. (`#229 <https://github.com/ros2/rviz/issues/229>`_)
* Migrated RobotModel display. (`#210 <https://github.com/ros2/rviz/issues/210>`_)
* Changed to allow Ogre to delete its own render windows. (`#195 <https://github.com/ros2/rviz/issues/195>`_)
* Fixed compilation errors and runtime issues on Windows. (`#175 <https://github.com/ros2/rviz/issues/175>`_)
* Fixed a memory leak. (`#173 <https://github.com/ros2/rviz/issues/173>`_)
  * Signed-off-by: Chris Ye <chris.ye@intel.com>
* Refactored the Grid display. (`#165 <https://github.com/ros2/rviz/issues/165>`_)
* Remove now obsolete function. (`#163 <https://github.com/ros2/rviz/issues/163>`_)
  * It was made obsolete by pr `#136 <https://github.com/ros2/rviz/issues/136>`_ which removed the memcopy.
* Contributors: Alessandro Bottero, Andreas Greimel, Andreas Holzner, Dirk Thomas, Martin Idel, Mikael Arguedas, Steven! Ragnarök, William Woodall

3.0.0 (2018-02-07)
------------------
* Numerous changes to support Windows.
* Disabled anti-aliasing on Windows. (`#199 <https://github.com/ros2/rviz/issues/199>`_)
  * This fixes rendering issues on Windows when opening two or more render windows.
* Contributors: William Woodall

2.0.0 (2017-12-08)
------------------
* First version for ROS 2.
* Contributors: Andreas Greimel, Andreas Holzner, Hunter Allen, Johannes Jeising, Martin Idel, Steven! Ragnarok, William Woodall

1.12.11 (2017-08-02)
--------------------

1.12.10 (2017-06-05 17:37)
--------------------------

1.12.9 (2017-06-05 14:23)
-------------------------

1.12.8 (2017-05-07)
-------------------

1.12.7 (2017-05-05)
-------------------

1.12.6 (2017-05-02)
-------------------

1.12.5 (2017-05-01)
-------------------

1.12.4 (2016-10-27)
-------------------

1.12.3 (2016-10-19)
-------------------

1.12.2 (2016-10-18)
-------------------

1.12.1 (2016-04-20)
-------------------

1.12.0 (2016-04-11)
-------------------

1.11.14 (2016-04-03)
--------------------

1.11.13 (2016-03-23)
--------------------

1.11.12 (2016-03-22 19:58)
--------------------------

1.11.11 (2016-03-22 18:16)
--------------------------

1.11.10 (2015-10-13)
--------------------

1.11.9 (2015-09-21)
-------------------

1.11.8 (2015-08-05)
-------------------

1.11.7 (2015-03-02)
-------------------

1.11.6 (2015-02-13)
-------------------

1.11.5 (2015-02-11)
-------------------

1.11.4 (2014-10-30)
-------------------

1.11.3 (2014-06-26)
-------------------

1.11.2 (2014-05-13)
-------------------

1.11.1 (2014-05-01)
-------------------

1.11.0 (2014-03-04 21:40)
-------------------------

1.10.14 (2014-03-04 21:35)
--------------------------

1.10.13 (2014-02-26)
--------------------

1.10.12 (2014-02-25)
--------------------

1.10.11 (2014-01-26)
--------------------

1.10.10 (2013-12-22)
--------------------

1.10.9 (2013-10-15)
-------------------

1.10.7 (2013-09-16)
-------------------

1.10.6 (2013-09-03)
-------------------

1.10.5 (2013-08-28 03:50)
-------------------------

1.10.4 (2013-08-28 03:13)
-------------------------

1.10.3 (2013-08-14)
-------------------

1.10.2 (2013-07-26)
-------------------

1.10.1 (2013-07-16)
-------------------

1.10.0 (2013-06-27)
-------------------

1.9.30 (2013-05-30)
-------------------

1.9.29 (2013-04-15)
-------------------

1.9.27 (2013-03-15 13:23)
-------------------------

1.9.26 (2013-03-15 10:38)
-------------------------

1.9.25 (2013-03-07)
-------------------

1.9.24 (2013-02-16)
-------------------

1.9.23 (2013-02-13)
-------------------

1.9.22 (2013-02-12 16:30)
-------------------------

1.9.21 (2013-02-12 14:00)
-------------------------

1.9.20 (2013-01-21)
-------------------

1.9.19 (2013-01-13)
-------------------

1.9.18 (2012-12-18)
-------------------

1.9.17 (2012-12-14)
-------------------

1.9.16 (2012-11-14 15:49)
-------------------------

1.9.15 (2012-11-13)
-------------------

1.9.14 (2012-11-14 02:20)
-------------------------

1.9.13 (2012-11-14 00:58)
-------------------------

1.9.12 (2012-11-06)
-------------------

1.9.11 (2012-11-02)
-------------------

1.9.10 (2012-11-01 11:10)
-------------------------

1.9.9 (2012-11-01 11:01)
------------------------

1.9.8 (2012-11-01 10:52)
------------------------

1.9.7 (2012-11-01 10:40)
------------------------

1.9.6 (2012-10-31)
------------------

1.9.5 (2012-10-19)
------------------

1.9.4 (2012-10-15 15:00)
------------------------

1.9.3 (2012-10-15 10:41)
------------------------

1.9.2 (2012-10-12 13:38)
------------------------

1.9.1 (2012-10-12 11:57)
------------------------

1.9.0 (2012-10-10)
------------------
