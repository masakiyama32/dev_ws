cmake_minimum_required(VERSION 3.8)
project(xarm7_practice)

# コンパイラ警告の設定
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# ========================================
# 依存パッケージの検索
# ========================================
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(moveit_visual_tools REQUIRED)
find_package(moveit_core REQUIRED)
find_package(moveit_ros_planning REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(shape_msgs REQUIRED)
find_package(xarm_moveit_config REQUIRED)

# ========================================
# 実行ファイルの追加
# ========================================
add_executable(practice_node src/practice_node.cpp)

# インクルードディレクトリの設定
target_include_directories(practice_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)

# C++17を使用
target_compile_features(practice_node PUBLIC c_std_99 cxx_std_17)

# 依存関係の設定
ament_target_dependencies(practice_node
  rclcpp
  moveit_ros_planning_interface
  moveit_visual_tools
  moveit_core
  moveit_ros_planning
  moveit_msgs
  geometry_msgs
  shape_msgs
  xarm_moveit_config
)

# ========================================
# インストール設定
# ========================================
# 実行ファイルのインストール
install(TARGETS practice_node
  DESTINATION lib/${PROJECT_NAME})

# launchファイルのインストール
install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME})

# configファイルがある場合（オプション）
# install(DIRECTORY config
#   DESTINATION share/${PROJECT_NAME})

# ========================================
# テスト設定
# ========================================
if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # コピーライトとcpplintのチェックをスキップ
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

# ========================================
# パッケージのエクスポート
# ========================================
ament_package()
