^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package rviz_common
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

17.2.0 (2026-12-23)
-------------------
* Fix render surface size on scaled displays (`#1870 <https://github.com/ros2/rviz/issues/1870>`_)
  Co-authored-by: John Cameron Furey <jcameronfurey@gmail.com>
  Co-authored-by: Claude Opus 5.5 <noreply@anthropic.com>
* Use Qt macro (`#1337 <https://github.com/ros2/rviz/issues/1337>`_)
* Release Image and Camera resources when displays are removed (`#1885 <https://github.com/ros2/rviz/issues/1885>`_)
  * Remove materials and nodes when Image and Camera displays are destroyed
  Generated-by: OpenAI Codex (GPT-6), Claude Opus 5.5
  * Release cameras when render panels are destroyed
  Generated-by: OpenAI Codex (GPT-6), Claude Opus 5.5
  * Name the render panel camera node once
  Build the node name next to the camera name and use that one variable
  for both creation and cleanup, so the two cannot drift apart.
  Co-Authored-By: Claude Fable 5.2 <noreply@anthropic.com>
  ---------
  Co-authored-by: Claude Fable 5.2 <noreply@anthropic.com>
* Only add to display dialog if publisher > 0 (`#1701 <https://github.com/ros2/rviz/issues/1701>`_)
  Skip topics without publishers in the Add Display dialog's topic list, using
  get_raw_node()->count_publishers() so RosNodeAbstractionIface is unchanged.
* Contributors: John Cameron Furey, Masayoshi Dohi, Maurice Alexander Purnawan, Yurii Fito

17.1.0 (2026-12-11)
-------------------
* Stop running moc against ros_adapter_display.hpp (`#1965 <https://github.com/ros2/rviz/issues/1965>`_)
  It doesn't have any Q_OBJECT in it, so running the moc
  generated against it was a no-op and printed a warning.
* Remove ROS 1 remnants (`#1964 <https://github.com/ros2/rviz/issues/1964>`_)
  Remove the leftovers from the ROS 1 to ROS 2 transition:
  - The rviz1_to_rviz2.py config conversion script, its test, and the
  test configs that only fed that test.
  - The send_lots_of_points_node test tool, which nothing uses.
  - The ROS 1 to ROS 2 plugin migration guide.
  - The rviz2 dependencies that were only needed by the above.
  - ROS 1 wording in a TODO and commented-out ROS 1 includes in
  rviz_common.
  Co-authored-by: Claude Fable 5.2 <noreply@anthropic.com>
* Fix out-of-bounds reads in DepthCloud display (`#1942 <https://github.com/ros2/rviz/issues/1942>`_)
* Remove commented-out tf2_ros/message_filter.h include (`#1944 <https://github.com/ros2/rviz/issues/1944>`_)
  This include and its TODO have been commented out since rviz was
  ported to ROS 2 in 2017. `message_filters` has long been ported, and
  nothing in this header uses `tf2_ros::MessageFilter`. The `.h` header
  itself is also being removed in
  https://github.com/ros2/geometry2/pull/1022.
* Contributors: Chris Lalancette, Christophe Bedard

17.0.0 (2026-11-24)
-------------------
* Remove ROS 1 leftovers (`#1930 <https://github.com/ros2/rviz/issues/1930>`_)
* Fix use-after-free when removing displays (emit displayRemoved before beginRemove) (`#1925 <https://github.com/ros2/rviz/issues/1925>`_)
* Fix out of bounds write in MockSelectionRenderer and add selection tests (`#1928 <https://github.com/ros2/rviz/issues/1928>`_)
* Add -fpch-preprocess for GCC so ccache can cache PCH-using compiles (`#1911 <https://github.com/ros2/rviz/issues/1911>`_)
* Fix update timer thresholds in VisualizationManager::onUpdate (`#1897 <https://github.com/ros2/rviz/issues/1897>`_)
* Precompile common Qt6/std headers in rviz_common (`#1908 <https://github.com/ros2/rviz/issues/1908>`_)
* Folloup imcompatible QoS (`#1894 <https://github.com/ros2/rviz/issues/1894>`_)
* Contributors: Akhmad, Alejandro Hernández Cordero, Michael Carroll, Tony Najjar

16.0.4 (2026-10-09)
-------------------
* Report incompatible QoS in message filter displays (`#1837 <https://github.com/ros2/rviz/issues/1837>`_)
* Fix Invoke deprecation (`#1892 <https://github.com/ros2/rviz/issues/1892>`_)
* Restore keyboard shortcuts after camera interaction (`#1891 <https://github.com/ros2/rviz/issues/1891>`_)
* Remove old CMake export calls (`#1889 <https://github.com/ros2/rviz/issues/1889>`_)
* Removed _buf_cpu topic from Image display selection (`#1820 <https://github.com/ros2/rviz/issues/1820>`_)
* perf: use EventsCBGExecutor in visualization manager (`#1874 <https://github.com/ros2/rviz/issues/1874>`_)
* Granular includes and include what you use (`#1854 <https://github.com/ros2/rviz/issues/1854>`_)
* Remove unused point_idx variable (`#1856 <https://github.com/ros2/rviz/issues/1856>`_)
* Minor cleanups (`#1848 <https://github.com/ros2/rviz/issues/1848>`_)
* Contributors: Alejandro Hernández Cordero, Dylan Gallagher, Miko Parkkinen, Skyler Medeiros, Tanish Jain, mosfet80

16.0.3 (2026-09-02)
-------------------
* Removed Qt5 dependency (`#1847 <https://github.com/ros2/rviz/issues/1847>`_)
* Fix implicit narrowing in tf2 time conversion (`#1834 <https://github.com/ros2/rviz/issues/1834>`_)
* Cleanup headers (`#1829 <https://github.com/ros2/rviz/issues/1829>`_)
* Optimize rclcpp headers (`#1824 <https://github.com/ros2/rviz/issues/1824>`_)
* Fix tinyxml link error (`#1817 <https://github.com/ros2/rviz/issues/1817>`_)
* Removed windows warning (`#1819 <https://github.com/ros2/rviz/issues/1819>`_)
* Optimize include headers (`#1799 <https://github.com/ros2/rviz/issues/1799>`_)
* Moved implementation to cpp (`#1798 <https://github.com/ros2/rviz/issues/1798>`_)
* Contributors: Alejandro Hernández Cordero, ktyang512

16.0.2 (2026-07-14)
-------------------
* SelectionHandler::registerHandle() handle null pointer (`#1710 <https://github.com/ros2/rviz/issues/1710>`_)
* Modernize rviz_common to C++20 (`#1787 <https://github.com/ros2/rviz/issues/1787>`_)
* Refactor panel deletion logic in VisualizationFrame to prevent issues during bulk-clearing (`#1789 <https://github.com/ros2/rviz/issues/1789>`_)
* Contributors: Alejandro Hernández Cordero, Tony Najjar

16.0.1 (2026-06-11)
-------------------
* Fix disabled displays (addresses `#1773 <https://github.com/ros2/rviz/issues/1773>`_) (`#1774 <https://github.com/ros2/rviz/issues/1774>`_)
* QosProfileProperty Destructor (`#1715 <https://github.com/ros2/rviz/issues/1715>`_)
* SelectionManager::select Function Not Returning Empty Selection Result for Invalid Coordinates (`#1713 <https://github.com/ros2/rviz/issues/1713>`_)
* Removed deprecated API (`#1731 <https://github.com/ros2/rviz/issues/1731>`_)
* Removed unused code in render_window.cpp (`#1722 <https://github.com/ros2/rviz/issues/1722>`_)
* Removed URDF dependency in rviz_common (`#1723 <https://github.com/ros2/rviz/issues/1723>`_)
* Fixed Qcolor deprecation (`#1725 <https://github.com/ros2/rviz/issues/1725>`_)
* Contributors: Alejandro Hernández Cordero, Tom Moore

16.0.0 (2026-05-06)
-------------------

15.2.2 (2026-04-24)
-------------------
* Use rosdep keys that select Qt5 or Qt6 by platform (`#1720 <https://github.com/ros2/rviz/issues/1720>`_)
* Contributors: Shane Loretz

15.2.1 (2026-04-24)
-------------------
* Compressed Image Display (`#1288 <https://github.com/ros2/rviz//issues/1288>`_)
* fix: Fixed compilation on MSVC 2022 (`#1706 <https://github.com/ros2/rviz//issues/1706>`_)
* Contributors: Janosch Machowinski, Matthew Foran

15.2.0 (2026-05-15)
-------------------
* Removed Qt6 warnings (`#1704 <https://github.com/ros2/rviz/issues/1704>`_)
* Fixed regresion is RHEL (`#1703 <https://github.com/ros2/rviz/issues/1703>`_)
* Contributors: Alejandro Hernández Cordero

15.1.20 (2026-04-14)
--------------------

* Remove warnings (`#1693 <https://github.com/ros2/rviz/issues/1693>`_)
* Link against ``GTest::gmock`` target (`#1699 <https://github.com/ros2/rviz/issues/1699>`_)
* Reduce ``QFile`` dependency (`#1652 <https://github.com/ros2/rviz/issues/1652>`_)

* Contributors: Alejandro Hernández Cordero, Shane Loretz

15.1.19 (2026-03-24)
--------------------
* Use new ROSIDL aggregate CMake target (`#1688 <https://github.com/ros2/rviz/issues/1688>`_)
* Fix Qt version resolution when both Qt5 and Qt6 are installed - CMake defaults to ascending resolution and Qt5 will be found when Qt6 is desired (Rolling, L-Turtle, and beyond). (`#1689 <https://github.com/ros2/rviz/issues/1689>`_)
* Cleanups in rviz_common (`#1686 <https://github.com/ros2/rviz/issues/1686>`_)
* Add tests for shallow and deep copy in Config (`#1682 <https://github.com/ros2/rviz/issues/1682>`_)
* Build performance optimizations for rviz_common (`#1677 <https://github.com/ros2/rviz/issues/1677>`_)
* Contributors: Alejandro Hernández Cordero, Emerson Knapp, Michael Carroll, Nathan Brooks, Oscmoar07

15.1.18 (2026-02-25)
--------------------
* Use get_package_share_path (`#1671 <https://github.com/ros2/rviz/issues/1671>`_)
* Contributors: Alejandro Hernández Cordero

15.1.17 (2026-02-24)
--------------------
* Fix setHidden regression in PropertyTreeWidget (`#1667 <https://github.com/ros2/rviz/issues/1667>`_)
* Add topic name filtering when adding new visualizations (`#1662 <https://github.com/ros2/rviz/issues/1662>`_)
* use QPointer in QTimer::singleShot to prevent use-after-free (`#1657 <https://github.com/ros2/rviz/issues/1657>`_)
* Contributors: Mateusz Żak, Matteo Princisgh, t0k0shi

15.1.16 (2026-01-13)
--------------------
* Fix Not loading plugins due to incorrect package path (`#1651 <https://github.com/ros2/rviz/issues/1651>`_)
* Contributors: Alejandro Hernández Cordero

15.1.15 (2025-12-23)
--------------------
* Updated deprecated ament_index_cpp API (`#1647 <https://github.com/ros2/rviz/issues/1647>`_)
* Contributors: Alejandro Hernández Cordero

15.1.14 (2025-12-17)
--------------------
* Fix crash with no tools (`#1639 <https://github.com/ros2/rviz/issues/1639>`_)
* Use qt6 as the default dependency from rosdep (`#1635 <https://github.com/ros2/rviz/issues/1635>`_)
* Pointcloud2 display set QoS to best effort (`#1621 <https://github.com/ros2/rviz/issues/1621>`_)
* Contributors: Alejandro Hernández Cordero, David V. Lu!!

15.1.13 (2025-11-28)
--------------------

15.1.12 (2025-11-07)
--------------------
* Cleanup deprecated code (`#1619 <https://github.com/ros2/rviz//issues/1619>`_)
* Removed support for yaml-cpp lower than 0.5 (`#1605 <https://github.com/ros2/rviz//issues/1605>`_)
* Removed duplicated forward class declaration (`#1602 <https://github.com/ros2/rviz//issues/1602>`_)
* resolved TODO in visualization manager (`#1603 <https://github.com/ros2/rviz//issues/1603>`_)
* Contributors: Alejandro Hernández Cordero, mini-1235

15.1.11 (2025-10-20)
--------------------
* Fix incorrect Qt signal connection in combo box (`#1596 <https://github.com/ros2/rviz/issues/1596>`_)
* Removed tinyxml2_vendor dependency (`#1591 <https://github.com/ros2/rviz/issues/1591>`_)
* Replace QRegExp with QRegularExpression to support Qt6 (`#1592 <https://github.com/ros2/rviz/issues/1592>`_)
* Contributors: Alejandro Hernández Cordero, mini-1235

15.1.10 (2025-09-26)
--------------------
* fix crash (`#1587 <https://github.com/ros2/rviz/issues/1587>`_)
* added option to change filemode (`#1537 <https://github.com/ros2/rviz/issues/1537>`_)
* Removed deprecation warning in tf2 (`#1585 <https://github.com/ros2/rviz/issues/1585>`_)
* Std chrono update in default plugins (`#1579 <https://github.com/ros2/rviz/issues/1579>`_)
* Contributors: Alejandro Hernández Cordero, Joshua Supratman, Mark Johnson, nelson

15.1.9 (2025-09-04)
-------------------
* Removed deprecations (`#1556 <https://github.com/ros2/rviz/issues/1556>`_)
* rviz common ros service property (`#1548 <https://github.com/ros2/rviz/issues/1548>`_)
* add ros action property (`#1549 <https://github.com/ros2/rviz/issues/1549>`_)
* Contributors: Alejandro Hernández Cordero, Joshua Supratman

15.1.8 (2025-08-22)
-------------------
* Deprecates update(float, float) methods and provides update(std::chrono::duration, std::chrono::duration) replacements. (`#1533 <https://github.com/ros2/rviz//issues/1533>`_)
* Contributors: Mark Johnson

15.1.7 (2025-07-25)
-------------------
* Replace deprecated tf2_ros headers (`#1529 <https://github.com/ros2/rviz/issues/1529>`_)
* Postpone hiding of properties until insertion into model is finished (`#1508 <https://github.com/ros2/rviz/issues/1508>`_)
* Contributors: Alejandro Hernández Cordero

15.1.6 (2025-07-01)
-------------------
* Don't hide rows of properties not within the model (`#1507 <https://github.com/ros2/rviz/issues/1507>`_)
* Remove redundant check (`#1506 <https://github.com/ros2/rviz/issues/1506>`_)
* Fix panel deletion (`#1037 <https://github.com/ros2/rviz/issues/1037>`_)
* Contributors: Alejandro Hernández Cordero

15.1.5 (2025-06-27)
-------------------

15.1.4 (2025-06-20)
-------------------
* Config::mapGetBool causes segmentation fault when value_out is nullptr (`#1471 <https://github.com/ros2/rviz/issues/1471>`_)
* Contributors: Alejandro Hernández Cordero

15.1.3 (2025-05-20)
-------------------
* feat: support both qt5 and qt6 (`#1187 <https://github.com/ros2/rviz/issues/1187>`_)
* Contributors: Daisuke Nishimatsu

15.1.2 (2025-05-14)
-------------------

15.1.1 (2025-05-05)
-------------------
* Fixed crash when a resource is not available (`#1455 <https://github.com/ros2/rviz/issues/1455>`_)
* Contributors: Alejandro Hernández Cordero

15.1.0 (2025-04-25)
-------------------

15.0.0 (2025-04-25)
-------------------
* Work in progress using the new resource retriever apis (`#1262 <https://github.com/ros2/rviz/issues/1262>`_)
* addTrackedObject Function Fails to Handle Null Pointer, Causing Crash When nullptr is Passed (`#1375 <https://github.com/ros2/rviz/issues/1375>`_)
* Add test to check mapGetString when key is missing (`#1361 <https://github.com/ros2/rviz/issues/1361>`_)
* UniformStringStream::parseFloat Fails to Handle Invalid Float Formats Correctly (`#1360 <https://github.com/ros2/rviz/issues/1360>`_)
* Fix Potential Null Pointer Dereference in VisualizerApp::getRenderWindow() to Prevent Crashes (`#1359 <https://github.com/ros2/rviz/issues/1359>`_)
* Extend support for type adaptation (REP 2007) in rviz_common for TF-filtered displays (`#1346 <https://github.com/ros2/rviz/issues/1346>`_)
* Contributors: Alejandro Hernández Cordero, Michael Carroll, Patrick Roncagliolo

14.4.4 (2025-03-20)
-------------------
* Expose the possibility to create ROS node with custom `NodeOptions` (`#1347 <https://github.com/ros2/rviz/issues/1347>`_)
* Contributors: Patrick Roncagliolo

14.4.3 (2025-02-27)
-------------------
* uniform CMAKE requirement (`#1335 <https://github.com/ros2/rviz/issues/1335>`_)
* Contributors: mosfet80

14.4.2 (2025-01-31)
-------------------
* Add basic support for type adaptation (REP 2007) in `rviz_common` for displays (`#1331 <https://github.com/ros2/rviz/issues/1331>`_)
* Contributors: Patrick Roncagliolo

14.4.1 (2025-01-15)
-------------------
* Fix preferred tools loading names (`#1321 <https://github.com/ros2/rviz/issues/1321>`_)
* Add RVIZ_COMMON_PUBLIC macro to ToolManager (`#1323 <https://github.com/ros2/rviz/issues/1323>`_)
* Clean visualization_manager.cpp (`#1317 <https://github.com/ros2/rviz/issues/1317>`_)
* Contributors: RaduPopescu, Silvio Traversaro, mosfet80

14.4.0 (2024-12-20)
-------------------
* Fix Deprecated tf2 headers (`#1289 <https://github.com/ros2/rviz/issues/1289>`_)
* Contributors: Lucas Wendland

14.3.3 (2024-11-25)
-------------------

14.3.2 (2024-11-20)
-------------------
* include QString (`#1298 <https://github.com/ros2/rviz/issues/1298>`_)
* Contributors: Matthew Foran

14.3.1 (2024-10-11)
-------------------
* Handle time source exception (`#1285 <https://github.com/ros2/rviz/issues/1285>`_)
* Contributors: Matthew Foran

14.3.0 (2024-10-03)
-------------------

14.2.6 (2024-08-28)
-------------------
* Fully handle `Tool::processKeyEvent` return value (`#1270 <https://github.com/ros2/rviz/issues/1270>`_)
* Handle `Tool::Finished` returned by `processKeyEvent` (`#1257 <https://github.com/ros2/rviz/issues/1257>`_)
* Contributors: Patrick Roncagliolo

14.2.5 (2024-07-29)
-------------------
* Added more time to copyright on Windwos (`#1252 <https://github.com/ros2/rviz/issues/1252>`_)
* Added common test for rviz_common (`#1232 <https://github.com/ros2/rviz/issues/1232>`_)
* Set ContentsMargins for RenderPanel to 0 to avoid borders in fullscreen mode. Fixes `#1024 <https://github.com/ros2/rviz/issues/1024>`_ (`#1228 <https://github.com/ros2/rviz/issues/1228>`_)
* Contributors: Alejandro Hernández Cordero, Bo Chen

14.2.4 (2024-07-19)
-------------------
* Updated deprecated message filter headers (`#1239 <https://github.com/ros2/rviz/issues/1239>`_)
* Correclty load icons of panels with whitespaces in their name (`#1241 <https://github.com/ros2/rviz/issues/1241>`_)
* Contributors: Alejandro Hernández Cordero, Patrick Roncagliolo

14.2.3 (2024-06-25)
-------------------

14.2.2 (2024-06-17)
-------------------
* Prepping for qos deprecation (`#1214 <https://github.com/ros2/rviz/issues/1214>`_)
* Replace ESC shortcut for exiting full screen with solution from https://github.com/ros-visualization/rviz/pull/1416 (`#1205 <https://github.com/ros2/rviz/issues/1205>`_)
* Contributors: Lucas Wendland, Michael Ripperger

14.2.1 (2024-05-24)
-------------------

14.2.0 (2024-04-26)
-------------------

14.1.0 (2024-04-16)
-------------------
* Update to yaml-cpp 0.8.0 (`#1183 <https://github.com/ros2/rviz/issues/1183>`_)
  yaml-cpp 0.8.0 has a proper CMake target, i.e. yaml-cpp::yaml-cpp.
  Use that here.
* Contributors: Chris Lalancette

14.0.0 (2024-04-07)
-------------------

13.4.2 (2024-03-27)
-------------------

13.4.1 (2024-03-26)
-------------------
* Remove regex_filter_property.hpp from the moc lines. (`#1172 <https://github.com/ros2/rviz/issues/1172>`_)
  Since it has no SLOTS or SIGNALS, we don't need to run
  MOC on it.  That will both speed up the compilation and
  remove a warning when building.
* Added regex filter field for TF display (`#1032 <https://github.com/ros2/rviz/issues/1032>`_)
* Contributors: Alejandro Hernández Cordero, Chris Lalancette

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
* Append measured subscription frequency to topic status (`#1113 <https://github.com/ros2/rviz/issues/1113>`_)
* Contributors: Yadu

13.3.0 (2023-12-26)
-------------------
* Implement reset time service (`#1109 <https://github.com/ros2/rviz/issues/1109>`_)
* Add "R" key as shortcut for resetTime (`#1088 <https://github.com/ros2/rviz/issues/1088>`_)
* Add fullscreen startup option (`#1097 <https://github.com/ros2/rviz/issues/1097>`_)
* Switch to target_link_libraries. (`#1098 <https://github.com/ros2/rviz/issues/1098>`_)
* Initialize more of the visualization_manager members. (`#1090 <https://github.com/ros2/rviz/issues/1090>`_)
* Explicit time conversions and comparisons (`#1087 <https://github.com/ros2/rviz/issues/1087>`_)
* Rolling namespace in title (`#1074 <https://github.com/ros2/rviz/issues/1074>`_)
* Contributors: AiVerisimilitude, Chris Lalancette, Hyunseok, Markus Bader, Paul Erik Frivold

13.2.0 (2023-11-06)
-------------------

13.1.2 (2023-10-09)
-------------------

13.1.1 (2023-10-04)
-------------------

13.1.0 (2023-09-07)
-------------------
* Removed unused code (`#1044 <https://github.com/ros2/rviz/issues/1044>`_)
* Contributors: Alejandro Hernández Cordero

13.0.0 (2023-08-21)
-------------------
* Remove unused LineEditWithButton::simulateReturnPressed() (`#1040 <https://github.com/ros2/rviz/issues/1040>`_)
* Contributors: Alejandro Hernández Cordero

12.8.0 (2023-08-27)
-------------------
* Remove warning in depth_cloud_mld.cpp (`#1021 <https://github.com/ros2/rviz/issues/1021>`_)
* Added DepthCloud default plugin (`#996 <https://github.com/ros2/rviz/issues/996>`_)
* Stop inheriting from std::iterator. (`#1013 <https://github.com/ros2/rviz/issues/1013>`_)
  In C++17, inheriting from std::iterator has been
  deprecated: https://www.fluentcpp.com/2018/05/08/std-iterator-deprecated/
  Here, switch away from inheriting and just define the
  interface ourselves (which is the current recommended best practice).
  This removes some warnings when building with gcc 13.1.1
* Contributors: Alejandro Hernández Cordero, Chris Lalancette

12.7.0 (2023-07-11)
-------------------
* use static QCoreApplication::processEvents() function without a QApplication instance (`#924 <https://github.com/ros2/rviz/issues/924>`_)
* Re-implemented setName for tools (`#989 <https://github.com/ros2/rviz/issues/989>`_)
* Contributors: Felix Exner (fexner), Yannis Gerlach

12.6.1 (2023-06-12)
-------------------
* Add a libqt5-svg dependency to rviz_common. (`#992 <https://github.com/ros2/rviz/issues/992>`_)
* Contributors: Chris Lalancette

12.6.0 (2023-06-07)
-------------------
* Remove onHelpWiki. (`#985 <https://github.com/ros2/rviz/issues/985>`_)
* Contributors: Chris Lalancette

12.5.1 (2023-05-11)
-------------------
* Clean Code (`#975 <https://github.com/ros2/rviz/issues/975>`_)
* Contributors: mosfet80

12.5.0 (2023-04-28)
-------------------

12.4.0 (2023-04-18)
-------------------

12.3.2 (2023-04-11)
-------------------
* Update Frame shortcut (`#958 <https://github.com/ros2/rviz/issues/958>`_)
  * Update Frame shortcut
* Contributors: David V. Lu!!

12.3.1 (2023-03-01)
-------------------

12.3.0 (2023-02-14)
-------------------
* Update rviz to C++17. (`#939 <https://github.com/ros2/rviz/issues/939>`_)
* [rolling] Update maintainers - 2022-11-07 (`#923 <https://github.com/ros2/rviz/issues/923>`_)
* Contributors: Audrow Nash, Chris Lalancette

12.2.0 (2022-11-07)
-------------------

12.1.0 (2022-11-02)
-------------------
* Remove YAML_CPP_DLL define (`#831 <https://github.com/ros2/rviz/issues/831>`_)
* Contributors: Akash

12.0.0 (2022-09-13)
-------------------
* Document getTransform() time behavior (`#893 <https://github.com/ros2/rviz/issues/893>`_)
* Ogre 1.12.10 upgrade (`#878 <https://github.com/ros2/rviz/issues/878>`_)
* Add RVIZ_COMMON_PUBLIC macro (`#865 <https://github.com/ros2/rviz/issues/865>`_)
* Contributors: Kenji Brameld, Shane Loretz, juchajam

11.3.0 (2022-04-26)
-------------------
* Add time jump handler (`#752 <https://github.com/ros2/rviz/issues/752>`_) (`#791 <https://github.com/ros2/rviz/issues/791>`_)
* Make sure not to dereference a null Renderable pointer. (`#850 <https://github.com/ros2/rviz/issues/850>`_)
* Contributors: Chris Lalancette, Marcel Zeilinger

11.2.0 (2022-04-08)
-------------------

11.1.1 (2022-03-30)
-------------------

11.1.0 (2022-03-24)
-------------------

11.0.0 (2022-03-01)
-------------------
* Add implementation for cancel interface (`#809 <https://github.com/ros2/rviz/issues/809>`_)
* Contributors: Chen Lihui

10.0.0 (2022-02-16)
-------------------
* Install headers to include/${PROJECT_NAME} (`#829 <https://github.com/ros2/rviz/issues/829>`_)
* Remove definition of PLUGINLIB_DISABLE_BOOST. (`#821 <https://github.com/ros2/rviz/issues/821>`_)
* Contributors: Chris Lalancette, Shane Loretz

9.1.1 (2022-01-25)
------------------
* Fix support for assimp 5.1.0 (`#817 <https://github.com/ros2/rviz/issues/817>`_)
* Contributors: Silvio Traversaro

9.1.0 (2022-01-13)
------------------
* Fix cpplint errors (`#818 <https://github.com/ros2/rviz/issues/818>`_)
* Set message type for ros topic display (`#800 <https://github.com/ros2/rviz/issues/800>`_)
* Contributors: Daisuke Nishimatsu, Jacob Perron

9.0.1 (2021-12-17)
------------------
* Fixes for uncrustify 0.72 (`#807 <https://github.com/ros2/rviz/issues/807>`_)
* Do not block visualization manager updates when opening the display panel dialog (`#795 <https://github.com/ros2/rviz/issues/795>`_)
* Contributors: Chris Lalancette, Ivan Santiago Paunovic

9.0.0 (2021-11-18)
------------------
* Switch to using Qt::MiddleButton for RViz. (`#802 <https://github.com/ros2/rviz/issues/802>`_)
* Removed traces in renderPanel (`#777 <https://github.com/ros2/rviz/issues/777>`_)
* move yaml_config_writer.hpp to public includes (`#764 <https://github.com/ros2/rviz/issues/764>`_)
* Update displays_panel.cpp (`#745 <https://github.com/ros2/rviz/issues/745>`_)
* Robot: Report mesh loading issues (`#744 <https://github.com/ros2/rviz/issues/744>`_)
* Exposed tool_manager header file. (`#767 <https://github.com/ros2/rviz/issues/767>`_)
* refactor: make const getter methods const (`#756 <https://github.com/ros2/rviz/issues/756>`_)
* Efficiently handle 3-bytes pixel formats (`#743 <https://github.com/ros2/rviz/issues/743>`_)
* Report sample lost events (`#686 <https://github.com/ros2/rviz/issues/686>`_)
* Contributors: ANDOU Tetsuo, Alejandro Hernández Cordero, Chris Lalancette, Gonzo, Joseph Schornak, davidorchansky

8.7.0 (2021-08-11)
------------------
* Update window close icon (`#734 <https://github.com/ros2/rviz/issues/734>`_)
* Fix missing "X" icon in panel close button (`#731 <https://github.com/ros2/rviz/issues/731>`_)
* Add rviz_rendering dependency to rviz_common (`#727 <https://github.com/ros2/rviz/issues/727>`_)
* Remove the word "Alpha" from the splash screen. (`#696 <https://github.com/ros2/rviz/issues/696>`_)
* Removed some memory leaks in rviz_rendering and rviz_rendering_tests (`#710 <https://github.com/ros2/rviz/issues/710>`_)
* Contributors: Alejandro Hernández Cordero, Chris Lalancette, Rebecca Butler

8.6.0 (2021-05-13)
------------------

8.5.0 (2021-04-06)
------------------
* Add visualization_frame to the public API (`#660 <https://github.com/ros2/rviz/issues/660>`_)
* Contributors: Jafar Abdi

8.4.0 (2021-03-18)
------------------
* Add ViewPicker::get3DPatch to the public API (`#657 <https://github.com/ros2/rviz/issues/657>`_)
* Fix byte indexing for depth patch pixels (`#661 <https://github.com/ros2/rviz/issues/661>`_)
* fix toolbar vanishing when pressing escape (`#656 <https://github.com/ros2/rviz/issues/656>`_)
* Expose VisualizationManager and YamlConfigReader to the public API (`#649 <https://github.com/ros2/rviz/issues/649>`_)
* Use the stack for the classes in the property test. (`#644 <https://github.com/ros2/rviz/issues/644>`_)
* Contributors: Chris Lalancette, Joseph Schornak, ipa-fez

8.3.1 (2021-01-25)
------------------
* Check that the views_man\_ and views_man\_->getCurrent() are not nullptr. (`#634 <https://github.com/ros2/rviz/issues/634>`_)
* Contributors: Chris Lalancette

8.3.0 (2020-12-08)
------------------
* Fix for mousewheel to zoom in/out (`#623 <https://github.com/ros2/rviz/issues/623>`_)
* Ensure rviz_common::MessageFilterDisplay processes messages in the main thread (`#620 <https://github.com/ros2/rviz/issues/620>`_)
* Fix render window disppearing after saving image (`#611 <https://github.com/ros2/rviz/issues/611>`_)
* Add linters and use ament_lint_auto (`#608 <https://github.com/ros2/rviz/issues/608>`_)
* Update maintainers (`#607 <https://github.com/ros2/rviz/issues/607>`_)
* TimePanel port (`#599 <https://github.com/ros2/rviz/issues/599>`_)
* Upgrade to tinyxml2 for rviz (`#418 <https://github.com/ros2/rviz/issues/418>`_)
* Fix segfault on changing filter size for non-existent topic (`#597 <https://github.com/ros2/rviz/issues/597>`_)
* improve color support for themes (`#590 <https://github.com/ros2/rviz/issues/590>`_)
* Fix topic IntProperty number ranges (`#596 <https://github.com/ros2/rviz/issues/596>`_)
* Switch to nullptr everywhere. (`#592 <https://github.com/ros2/rviz/issues/592>`_)
* Expose MessageFilterDisplay's queue size (`#593 <https://github.com/ros2/rviz/issues/593>`_)
* Filter topics in drop down menu (`#591 <https://github.com/ros2/rviz/issues/591>`_)
* rviz_common: Remove variadic macro warning check (`#421 <https://github.com/ros2/rviz/issues/421>`_)
* Use retriever.hpp (`#589 <https://github.com/ros2/rviz/issues/589>`_)
* Fix the order of destructors (`#572 <https://github.com/ros2/rviz/issues/572>`_)
* Contributors: Audrow Nash, Chen Lihui, Chris Lalancette, Jacob Perron, Martin Idel, Michael Ferguson, Michael Jeronimo, Michel Hidalgo, Nico Neumann, Rich Mattes, Shane Loretz, spiralray

8.2.0 (2020-06-23)
------------------
* Changed to not install test header files in rviz_rendering. (`#564 <https://github.com/ros2/rviz/issues/564>`_)
* Fixed alphabetical include order (`#563 <https://github.com/ros2/rviz/issues/563>`_)
* Changed to avoid trying to moc generate ``env_config.hpp`` file. (`#550 <https://github.com/ros2/rviz/issues/550>`_)
* Contributors: Chris Lalancette, Karsten Knese

8.1.1 (2020-06-03)
------------------

8.1.0 (2020-06-03)
------------------

8.0.3 (2020-06-02)
------------------
* Fixed deprecated Qt usage. (`#555 <https://github.com/ros2/rviz/issues/555>`_)
* Contributors: Jacob Perron

8.0.2 (2020-05-21)
------------------
* Changed to use modern cmake style with pluginlib (`#542 <https://github.com/ros2/rviz/issues/542>`_)
* Removed automoc completely. (`#545 <https://github.com/ros2/rviz/issues/545>`_)
* Contributors: Chris Lalancette, Karsten Knese

8.0.1 (2020-05-07)
------------------

8.0.0 (2020-05-01)
------------------
* Note from wjwwood: I've chosen bump the major version this time, even though the API was not broken strictly speaking, partly because of some potentially disruptive build system changes and partially in preparation for ROS Foxy, to allow for new minor/patch versions in the previous ROS release Eloquent.
* Removed duplicate include dirs and link libraries. (`#533 <https://github.com/ros2/rviz/issues/533>`_)
* Added missing export of urdf. (`#529 <https://github.com/ros2/rviz/issues/529>`_)
* Made changes to avoid newly deprecated functions in rclcpp. (`#528 <https://github.com/ros2/rviz/issues/528>`_)
* Changed to use ``ament_export_targets()``. (`#525 <https://github.com/ros2/rviz/issues/525>`_)
* Updated deprecated enums in rviz_common. (`#510 <https://github.com/ros2/rviz/issues/510>`_)
* Solved a compiler warning in Ubuntu Focal. (`#503 <https://github.com/ros2/rviz/issues/503>`_)
* Removed an uncessary call to render scene. (`#490 <https://github.com/ros2/rviz/issues/490>`_)
* Made some code style changes. (`#504 <https://github.com/ros2/rviz/issues/504>`_)
* Fixed a bug encountered when included as a sub-project. (`#475 <https://github.com/ros2/rviz/issues/475>`_)
* Contributors: Dan Rose, Dirk Thomas, Ivan Santiago Paunovic, Jacob Perron, William Woodall, brawner

7.0.3 (2019-11-13)
------------------

7.0.2 (2019-10-23)
------------------

7.0.1 (2019-10-04)
------------------

7.0.0 (2019-09-27)
------------------
* Introduce QoS property (`#409 <https://github.com/ros2/rviz/issues/409>`_)
  A container of properties related to QoS settings. Replaces queue size and unreliable properties.
* Migrate InteractiveMarkerDisplay (`#457 <https://github.com/ros2/rviz/issues/457>`_)
* Rename 2d Nav Goal to 2d Goal Pose (`#455 <https://github.com/ros2/rviz/issues/455>`_)
    * Rename nav pose tool to goal pose tool
    * Rename topic for goal pose tool from "move_base_simple/goal" to "goal_pose"
* Do not select interactive markers when mousing over them (`#451 <https://github.com/ros2/rviz/issues/451>`_)
* Migrate Interaction Tool (`#423 <https://github.com/ros2/rviz/issues/423>`_)
* Upgrade from Ogre 1.10 to Ogre 1.12.1 (`#394 <https://github.com/ros2/rviz/issues/394>`_)
* Re-enable use of tf message filter (`#375 <https://github.com/ros2/rviz/issues/375>`_)
* Static analysis cleanup for rviz_common (`#431 <https://github.com/ros2/rviz/issues/431>`_)
* Fix deprecation warnings with new Qt (`#435 <https://github.com/ros2/rviz/issues/435>`_)
* FrameTransformer implements tf2::BufferCoreInterface and tf2_ros::AsyncBufferInterface (`#422 <https://github.com/ros2/rviz/issues/422>`_)
* Use geometry_msgs types instead of custom types (`#426 <https://github.com/ros2/rviz/issues/426>`_)
* Remove -Werror from defualt compiler options (`#420 <https://github.com/ros2/rviz/issues/420>`_)
* Use node to create clock used to stamp publications (`#407 <https://github.com/ros2/rviz/issues/407>`_)
* Remove blank lines that latest uncrustify doesn't like (`#411 <https://github.com/ros2/rviz/issues/411>`_)
* Contributors: Emerson Knapp, Hunter L. Allen, Jacob Perron, Martin Idel, Scott K Logan, Shivesh Khaitan, Steven Macenski, William Woodall

6.1.1 (2019-05-29)
------------------

6.1.0 (2019-05-20)
------------------
* Updated to use the new specification for types from the ROS node graph API. (`#387 <https://github.com/ros2/rviz/issues/387>`_)
* Contributors: Jacob Perron

6.0.0 (2019-05-08)
------------------
* Made changes to avoid newly deprecated API's related to publishers and subscriptions. (`#399 <https://github.com/ros2/rviz/issues/399>`_)
* Updated to be compatible with new QoS settings.  (`#392 <https://github.com/ros2/rviz/issues/392>`_)
* Fixed a crash on shutdown by properly freeing the ``transformation_manager``. (`#386 <https://github.com/ros2/rviz/issues/386>`_)
* Contributors: M. M, Michael Jeronimo, William Woodall

5.1.0 (2019-01-14)
------------------
* Fix errors from uncrustify v0.68 (`#366 <https://github.com/ros2/rviz/issues/366>`_)
* Contributors: Jacob Perron, William Woodall

5.0.0 (2018-12-04)
------------------
* Moved rviz_yaml_cpp_vendor into it's own repo (`#361 <https://github.com/ros2/rviz/issues/361>`_)
* Exported libraries to trigger hooks. (`#358 <https://github.com/ros2/rviz/issues/358>`_)
* Added virtual destructors for WindowManagerInterface and ViewportProjectionFinder (`#356 <https://github.com/ros2/rviz/issues/356>`_)
* Changed to use spin_some with max_duration (`#354 <https://github.com/ros2/rviz/issues/354>`_)
  * spin_once() limits the number of callbacks that can be called based on how quickly the gui updates.
  * This results in lag when displaying tf frames.
  * Use spin_some(max_duration) to execute all of the work available.
* Made the transformation framework used by rviz pluggable. (`#346 <https://github.com/ros2/rviz/issues/346>`_)
* Fixed wrong name of InitialPose plugin in default config (`#352 <https://github.com/ros2/rviz/issues/352>`_)
* Added hotkeys (also to help) (`#312 <https://github.com/ros2/rviz/issues/312>`_)
* Migrated pose estimate tool (`#329 <https://github.com/ros2/rviz/issues/329>`_)
* Changed to now pass clock to tf2_ros::buffer (`#340 <https://github.com/ros2/rviz/issues/340>`_)
* Changted to always build all tests and skip execution if not supported (`#342 <https://github.com/ros2/rviz/issues/342>`_)
* Reverted workaround for identity transform after geometry2 fix (`#343 <https://github.com/ros2/rviz/issues/343>`_)
* Reverted "Add simple mechanism to automatically convert old configs" (`#337 <https://github.com/ros2/rviz/issues/337>`_)
  * No longer necessary for C-Turtle
* Minor cleanup and fixes (`#336 <https://github.com/ros2/rviz/issues/336>`_)
  * Fix environment for colcon builds (no appends necessary)
  * Fix warning in visual_test_fixture.cpp and add -Werror option in CMakeLists.txt
  * Fix Qt moc warning for virtual signal
* Fixed missing status in laser scan display (`#335 <https://github.com/ros2/rviz/issues/335>`_)
  * Show status error when transform failed
  * Modify logging behaviour
* Updates due to uncrustify 0.67 (`#333 <https://github.com/ros2/rviz/issues/333>`_)
  * fix closing block and tamplete indentation to comply with uncrustify 0.67
  * add space between reference and variable name
  * space before opening bracket
  * fix indend of inherited class
  * fix indent of code blocks
  * no space around -> operator
  * restore original spacing
* Contributors: Andreas Greimel, Kartik Mohta, Martin Idel, Michael Carroll, Mikael Arguedas, Shane Loretz, Steven! Ragnarök

4.0.1 (2018-06-28)
------------------

4.0.0 (2018-06-27)
------------------
* Polished selection behavior. (`#315 <https://github.com/ros2/rviz/issues/315>`_)
* Fixed invalid color profile in PNGs. (`#306 <https://github.com/ros2/rviz/issues/306>`_)
* Updated use of tf2 so that it reused the rviz node. (`#290 <https://github.com/ros2/rviz/issues/290>`_)
* Made the display status not editable. (`#316 <https://github.com/ros2/rviz/issues/316>`_)
* Fixed some bugs causing RViz to crash on macOS. (`#319 <https://github.com/ros2/rviz/issues/319>`_)
* Fixed a segfault that could occur on empty frames. (`#313 <https://github.com/ros2/rviz/issues/313>`_)
* Moved the selection icon to ``rviz_common``. (`#314 <https://github.com/ros2/rviz/issues/314>`_)
* Polished more tests and migrate or delete old tests. (`#289 <https://github.com/ros2/rviz/issues/289>`_)
* Migrated the map display. (`#267 <https://github.com/ros2/rviz/issues/267>`_)
* Migrated Marker Array Display. (`#296 <https://github.com/ros2/rviz/issues/296>`_)
* Migrated 2D Nav Goal tool. (`#294 <https://github.com/ros2/rviz/issues/294>`_)
* Fixed a memory leak in shutdown of ros client abstraction. (`#301 <https://github.com/ros2/rviz/issues/301>`_)
* Implemented a workaround for the missing identity transform when transforming from a frame to itself. (`#298 <https://github.com/ros2/rviz/issues/298>`_)
* Fixed the splash screen and help panel. (`#277 <https://github.com/ros2/rviz/issues/277>`_)
* Migrated the Odometry display. (`#275 <https://github.com/ros2/rviz/issues/275>`_)
* Homogenized behavior of rviz when a tf transform fails. (`#292 <https://github.com/ros2/rviz/issues/292>`_)
* Changed rviz so that only a single ros node is used. (`#197 <https://github.com/ros2/rviz/issues/197>`_)
* Migrated the XYOrbit View Controller. (`#282 <https://github.com/ros2/rviz/issues/282>`_)
* Fixed select and measure tool behavior on macOS Retina displays. (`#283 <https://github.com/ros2/rviz/issues/283>`_)
* Fixed a segfault in the selection manager tests. (`#284 <https://github.com/ros2/rviz/issues/284>`_)
* Fixed rviz application so it shows an icon on macOS's toolbar when running. (`#272 <https://github.com/ros2/rviz/issues/272>`_)
* Moved the ``rviz_common::Panel`` into a public header. (`#265 <https://github.com/ros2/rviz/issues/265>`_)
* Migrated the orthographic view controller. (`#270 <https://github.com/ros2/rviz/issues/270>`_)
* Restored most of the command line options for rviz. (`#255 <https://github.com/ros2/rviz/issues/255>`_)
* Migrated tool properties panel. (`#251 <https://github.com/ros2/rviz/issues/251>`_)
* Finished point cloud refactoring and testing. (`#250 <https://github.com/ros2/rviz/issues/250>`_)
* Migrated the select tool. (`#256 <https://github.com/ros2/rviz/issues/256>`_)
* Introduced visual testing framework for rviz. (`#209 <https://github.com/ros2/rviz/issues/209>`_)
* Fixed "display" tests and enable when the test environment allows. (`#186 <https://github.com/ros2/rviz/issues/186>`_)
* Restored use of icons throughout rviz. (`#235 <https://github.com/ros2/rviz/issues/235>`_)
* Migrated marker display. (`#229 <https://github.com/ros2/rviz/issues/229>`_)
* Changed the default position of the camera in RenderPanel. (`#205 <https://github.com/ros2/rviz/issues/205>`_)
* Migrated RobotModelDisplay. (`#210 <https://github.com/ros2/rviz/issues/210>`_)
* Fixed a possible null pointer is dereference. (`#178 <https://github.com/ros2/rviz/issues/178>`_)
  * Signed-off-by: Chris Ye <chris.ye@intel.com>
* Migrated camera display (`#183 <https://github.com/ros2/rviz/issues/183>`_)
* Updated Ogre to 1.10.11 (`#181 <https://github.com/ros2/rviz/issues/181>`_)
* Migrated TF Display. (`#182 <https://github.com/ros2/rviz/issues/182>`_)
* Migrated ImageDisplay. (`#164 <https://github.com/ros2/rviz/issues/164>`_)
* Introduced ROS interface abstraction to improve testability. (`#156 <https://github.com/ros2/rviz/issues/156>`_)
* Re-enabled and fixed rviz configuration file loading. (`#167 <https://github.com/ros2/rviz/issues/167>`_)
* Fixed a bug caused by a missing break in switch statement. (`#158 <https://github.com/ros2/rviz/issues/158>`_)
* Migrated code for point cloud displays to ``rviz_default_plugins``. (`#153 <https://github.com/ros2/rviz/issues/153>`_)
* Contributors: Alessandro Bottero, Andreas Greimel, Andreas Holzner, Chris Ye, Dirk Thomas, Martin Idel, Mikael Arguedas, Steven! Ragnarök, Tim Rakowski, William Woodall

3.0.0 (2018-02-07)
------------------
* Fixed compilation errors and runtime issues on Windows. (`#175 <https://github.com/ros2/rviz/issues/175>`_)
* Fixed an issue with docking windows initially.
* Fixed a potential memory leak.
* Fixed a bug which caused rviz to crash when removing a display. (`#191 <https://github.com/ros2/rviz/issues/191>`_)
  * The crash occurred when adding a camera display and then deleting any display that was created before adding the camera display.
* Contributors: Andreas Greimel, Andreas Holzner, Johannes Jeising, Martin Idel, Steven! Ragnarok, William Woodall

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
