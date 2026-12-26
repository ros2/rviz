^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package rviz_rendering_tests
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

17.2.0 (2026-12-23)
-------------------

17.1.0 (2026-12-11)
-------------------
* Avoid -Warray-bounds warning in createPaddedTriangle (GCC 15) (`#1938 <https://github.com/ros2/rviz/issues/1938>`_)
  Allocate the full padded size up front and copy the triangle in, instead
  of constructing from the triangle and resizing, which GCC 15 flags as an
  out-of-bounds memset.
* Contributors: Michael Carroll

17.0.0 (2026-11-24)
-------------------
* Support embedded meshes in MESH_RESOURCE markers (`#1900 <https://github.com/ros2/rviz/issues/1900>`_)
* Fix index buffer overflow for meshes with more than 65535 faces and 16 bit indices (`#1914 <https://github.com/ros2/rviz/issues/1914>`_)
* Contributors: Akhmad, LucaKro

16.0.4 (2026-10-09)
-------------------

16.0.3 (2026-09-02)
-------------------
* Removed Qt5 dependency (`#1847 <https://github.com/ros2/rviz/issues/1847>`_)
* Support per-vertex mesh colors in the assimp loader (`#1811 <https://github.com/ros2/rviz/issues/1811>`_)
* Contributors: Alejandro Hernández Cordero, Iori Yanokura

16.0.2 (2026-07-14)
-------------------
* use C++ 20 in default. (`#1810 <https://github.com/ros2/rviz/issues/1810>`_)
* Contributors: Tomoya Fujita

16.0.1 (2026-06-11)
-------------------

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

15.1.11 (2025-10-20)
--------------------

15.1.10 (2025-09-26)
--------------------

15.1.9 (2025-09-04)
-------------------

15.1.8 (2025-08-22)
-------------------

15.1.7 (2025-07-25)
-------------------

15.1.6 (2025-07-01)
-------------------

15.1.5 (2025-06-27)
-------------------

15.1.4 (2025-06-20)
-------------------

15.1.3 (2025-05-20)
-------------------
* feat: support both qt5 and qt6 (`#1187 <https://github.com/ros2/rviz/issues/1187>`_)
* Contributors: Daisuke Nishimatsu

15.1.2 (2025-05-14)
-------------------

15.1.1 (2025-05-05)
-------------------

15.1.0 (2025-04-25)
-------------------

15.0.0 (2025-04-25)
-------------------
* Work in progress using the new resource retriever apis (`#1262 <https://github.com/ros2/rviz/issues/1262>`_)
* Contributors: Michael Carroll

14.4.4 (2025-03-20)
-------------------

14.4.3 (2025-02-27)
-------------------
* uniform CMAKE requirement (`#1335 <https://github.com/ros2/rviz/issues/1335>`_)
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

14.3.1 (2024-10-11)
-------------------

14.3.0 (2024-10-03)
-------------------

14.2.6 (2024-08-28)
-------------------

14.2.5 (2024-07-29)
-------------------

14.2.4 (2024-07-19)
-------------------
* Added common test to rviz_rendering_tests (`#1234 <https://github.com/ros2/rviz/issues/1234>`_)
* Contributors: Alejandro Hernández Cordero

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

13.4.0 (2024-03-09)
-------------------

13.3.1 (2024-01-24)
-------------------
* Remove the loading_ascii_stl_files_fail (`#1125 <https://github.com/ros2/rviz/issues/1125>`_)
* Contributors: Chris Lalancette

13.3.0 (2023-12-26)
-------------------
* Update rviz_rendering and rviz_rendering_tests to C++17. (`#1096 <https://github.com/ros2/rviz/issues/1096>`_)
* Contributors: Chris Lalancette

13.2.0 (2023-11-06)
-------------------
* Use assimp to load stl (`#1063 <https://github.com/ros2/rviz/issues/1063>`_)
* Contributors: Alejandro Hernández Cordero

13.1.2 (2023-10-09)
-------------------

13.1.1 (2023-10-04)
-------------------

13.1.0 (2023-09-07)
-------------------

13.0.0 (2023-08-21)
-------------------

12.8.0 (2023-08-27)
-------------------

12.7.0 (2023-07-11)
-------------------

12.6.1 (2023-06-12)
-------------------

12.6.0 (2023-06-07)
-------------------

12.5.1 (2023-05-11)
-------------------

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

11.3.0 (2022-04-26)
-------------------

11.2.0 (2022-04-08)
-------------------

11.1.1 (2022-03-30)
-------------------

11.1.0 (2022-03-24)
-------------------

11.0.0 (2022-03-01)
-------------------

10.0.0 (2022-02-16)
-------------------

9.1.1 (2022-01-25)
------------------

9.1.0 (2022-01-13)
------------------

9.0.1 (2021-12-17)
------------------

9.0.0 (2021-11-18)
------------------

8.7.0 (2021-08-11)
------------------
* Removed some memory leaks in rviz_rendering and rviz_rendering_tests (`#710 <https://github.com/ros2/rviz/issues/710>`_)
* Contributors: Alejandro Hernández Cordero

8.6.0 (2021-05-13)
------------------

8.5.0 (2021-04-06)
------------------

8.4.0 (2021-03-18)
------------------

8.3.1 (2021-01-25)
------------------

8.3.0 (2020-12-08)
------------------
* Add linters and use ament_lint_auto (`#608 <https://github.com/ros2/rviz/issues/608>`_)
* Update maintainers (`#607 <https://github.com/ros2/rviz/issues/607>`_)
* Use retriever.hpp (`#589 <https://github.com/ros2/rviz/issues/589>`_)
* Contributors: Jacob Perron, Shane Loretz

8.2.0 (2020-06-23)
------------------
* Changed to not install test header files in rviz_rendering. (`#564 <https://github.com/ros2/rviz/issues/564>`_)
* Contributors: Chris Lalancette

8.1.1 (2020-06-03)
------------------

8.1.0 (2020-06-03)
------------------
* Added missing virtual destructors (`#553 <https://github.com/ros2/rviz/issues/553>`_)
* Contributors: Ivan Santiago Paunovic

8.0.3 (2020-06-02)
------------------

8.0.2 (2020-05-21)
------------------
* Removed automoc completely. (`#545 <https://github.com/ros2/rviz/issues/545>`_)
* Contributors: Chris Lalancette

8.0.1 (2020-05-07)
------------------

8.0.0 (2020-05-01)
------------------
* Note from wjwwood: I've chosen bump the major version this time, even though the API was not broken strictly speaking, partly because of some potentially disruptive build system changes and partially in preparation for ROS Foxy, to allow for new minor/patch versions in the previous ROS release Eloquent.
* Made some code style changes. (`#504 <https://github.com/ros2/rviz/issues/504>`_)
* Fixed the build when included as a sub-project. (`#475 <https://github.com/ros2/rviz/issues/475>`_)
* Contributors: Dan Rose, Dirk Thomas

7.0.3 (2019-11-13)
------------------

7.0.2 (2019-10-23)
------------------

7.0.1 (2019-10-04)
------------------

7.0.0 (2019-09-27)
------------------
* Fix assert in mesh_loader_test (`#446 <https://github.com/ros2/rviz/issues/446>`_)
* Remove non-package from ament_target_dependencies() (`#428 <https://github.com/ros2/rviz/issues/428>`_)
* Remove -Werror from defualt compiler options (`#420 <https://github.com/ros2/rviz/issues/420>`_)
* Fix STL loader (`#410 <https://github.com/ros2/rviz/issues/410>`_)
* Contributors: Hunter L. Allen, Martin Idel, Shane Loretz, Zachary Michaels

6.1.1 (2019-05-29)
------------------
* Updated test to match changes from `#404 <https://github.com/ros2/rviz/issues/404>`_
* Contributors: Dirk Thomas

6.1.0 (2019-05-20)
------------------

6.0.0 (2019-05-08)
------------------

5.1.0 (2019-01-14)
------------------

5.0.0 (2018-12-04)
------------------
* Changed to always build all tests and skip execution if not supported (`#342 <https://github.com/ros2/rviz/issues/342>`_)
* Contributors: Andreas Greimel

4.0.1 (2018-06-28)
------------------
* Add Qt dependency to testing packages. (`#330 <https://github.com/ros2/rviz/issues/330>`_)
* Contributors: Steven! Ragnarök

4.0.0 (2018-06-27)
------------------
* Added tests for various displays and other features.
* Contributors: Alessandro Bottero, Martin Idel, Steven! Ragnarök

3.0.0 (2018-02-07)
------------------

2.0.0 (2017-12-08)
------------------
* First version for ROS 2.
* Contributors: Martin Idel, Steven! Ragnarok, William Woodall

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
