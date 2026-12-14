cmake_minimum_required(VERSION 3.8)
project(tukamukai)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(angles REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(visualization_msgs REQUIRED)

# ソルバー（ROS に依存しないライブラリ）
add_library(tukamukai_solver src/solver.cpp src/place_order.cpp)
target_include_directories(tukamukai_solver PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)

# マスの座標をケース座標・ロボット座標に直す、手の向きを決める（ROS に依存しないライブラリ、#31・#27）
add_library(tukamukai_geometry
  src/board_geometry.cpp src/grasp_yaw.cpp src/piece_assignment.cpp src/tray_layout.cpp)
target_include_directories(tukamukai_geometry PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(tukamukai_geometry tukamukai_solver)

# ピースの向きを画像から求める（ROS に依存しないライブラリ。色の切り出しは認識のコードで行う）
find_package(OpenCV REQUIRED COMPONENTS core imgproc)
add_library(tukamukai_angle src/piece_angle.cpp)
target_include_directories(tukamukai_angle PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(tukamukai_angle tukamukai_solver opencv_core opencv_imgproc)

# 実行ファイル。ノードを作ったらここに add_executable を追加し、install(TARGETS) にも足す
add_executable(solver_demo src/solver_demo.cpp)
target_link_libraries(solver_demo tukamukai_solver)

# ソルバーの解を RViz に表示する
add_executable(solver_viz src/solver_viz.cpp)
target_link_libraries(solver_viz tukamukai_geometry)
ament_target_dependencies(solver_viz rclcpp geometry_msgs std_msgs visualization_msgs)

# 置く・つかむ動作の確認用ノード（MoveIt）
add_executable(pick_place_node src/pick_place_node.cpp)
ament_target_dependencies(pick_place_node
  angles
  geometry_msgs
  moveit_ros_planning_interface
  rclcpp
  std_msgs
  tf2_geometry_msgs
  tf2_ros
)
target_link_libraries(pick_place_node tukamukai_geometry)

install(TARGETS tukamukai_solver tukamukai_geometry tukamukai_angle
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib)
install(TARGETS solver_demo solver_viz pick_place_node
  DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/
  DESTINATION include)
# Python のノード（ros2 run tukamukai piece_tf_node.py）
install(PROGRAMS src/piece_tf_node.py src/piece_detect.py src/case_dots.py src/case_rim.py src/camera_calib.py
  src/camera_calib_math.py src/demo_view.py src/demo_board.py
  DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  find_package(ament_cmake_gtest REQUIRED)
  # 著作権表示と cpplint の著作権チェックは、全ファイルの先頭に著作権表示を入れるまでスキップする
  # （ライセンスは GPL-3.0-or-later。LICENSE を見る）
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  # perception/ は認識の試作の置き場なので、書き方のチェックの対象から外す（perception/README.md）
  # （uncrustify はファイルのパターンで指定する必要があるので、深さごとに並べる）
  set(AMENT_LINT_AUTO_FILE_EXCLUDE
    perception perception/* perception/*/* perception/*/*/* perception/*/*/*/*)
  # pep257 は除外の設定が効かないので自動では動かさず、launch/ と test/ だけを調べる
  list(APPEND AMENT_LINT_AUTO_EXCLUDE ament_cmake_pep257)
  ament_lint_auto_find_test_dependencies()
  find_package(ament_cmake_pep257 REQUIRED)
  ament_pep257(launch test)

  ament_add_gtest(test_solver test/test_solver.cpp)
  target_link_libraries(test_solver tukamukai_solver)

  ament_add_gtest(test_board_geometry test/test_board_geometry.cpp)
  target_link_libraries(test_board_geometry tukamukai_geometry)

  ament_add_gtest(test_grasp_yaw test/test_grasp_yaw.cpp)
  target_link_libraries(test_grasp_yaw tukamukai_geometry)

  ament_add_gtest(test_piece_assignment test/test_piece_assignment.cpp)
  target_link_libraries(test_piece_assignment tukamukai_geometry)

  ament_add_gtest(test_piece_angle test/test_piece_angle.cpp)
  target_link_libraries(test_piece_angle tukamukai_angle)

  ament_add_gtest(test_tray_layout test/test_tray_layout.cpp)
  target_link_libraries(test_tray_layout tukamukai_geometry)

  ament_add_gtest(test_planar_ik test/test_planar_ik.cpp)
  target_link_libraries(test_planar_ik tukamukai_geometry)

  # Python の処理（ケースの黒い円の並び、src/case_dots.py）
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_case_dots test/test_case_dots.py)
  ament_add_pytest_test(test_case_rim test/test_case_rim.py)
  ament_add_pytest_test(test_piece_detect test/test_piece_detect.py)
  ament_add_pytest_test(test_camera_calib_math test/test_camera_calib_math.py)
  ament_add_pytest_test(test_demo_board test/test_demo_board.py)
  ament_add_gtest(test_place_order test/test_place_order.cpp)
  target_link_libraries(test_place_order tukamukai_solver)
endif()

ament_package()
