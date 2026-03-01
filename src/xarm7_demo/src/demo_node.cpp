#include <rclcpp/rclcpp.hpp>
#include <moveit/move_group_interface/move_group_interface.hpp>
#include <moveit_visual_tools/moveit_visual_tools.h>
#include <geometry_msgs/msg/pose.hpp>
#include <thread>
#include <chrono>

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  
  // ノードの設定：パラメータの自動宣言を有効化
  rclcpp::NodeOptions node_options;
  node_options.automatically_declare_parameters_from_overrides(true);
  auto node = std::make_shared<rclcpp::Node>("xarm7_demo_node", node_options);

  // MoveGroupInterfaceとの通信のためにノードを別スレッドでスピンさせる
  std::thread spin_thread([node]() { rclcpp::spin(node); });

  // xarm7グループ用のインターフェースを作成
  moveit::planning_interface::MoveGroupInterface move_group(node, "xarm7");

  // 可視化ツールの設定（xarm_ros2の標準的な固定フレームである "link_base" を使用）
  moveit_visual_tools::MoveItVisualTools visual_tools(node, "link_base", 
    "xarm7_demo_markers", move_group.getRobotModel());
  
  visual_tools.deleteAllMarkers();
  visual_tools.loadRemoteControl(); // RvizのNextボタンなどのUIを有効化
  visual_tools.trigger();

  RCLCPP_INFO(node->get_logger(), "Starting xArm7 Demo...");

  // --- 目標姿勢の設定 ---
  // アームが届きやすく、かつ初期姿勢から変化がある座標を指定
  geometry_msgs::msg::Pose target_pose;
  target_pose.orientation.w = 1.0;
  target_pose.position.x = 0.3;
  target_pose.position.y = 0.0;
  target_pose.position.z = 0.3;
  move_group.setPoseTarget(target_pose);

  // --- 計画（Planning） ---
  moveit::planning_interface::MoveGroupInterface::Plan plan;
  bool success = (move_group.plan(plan) == moveit::core::MoveItErrorCode::SUCCESS);

  if (success) {
    RCLCPP_INFO(node->get_logger(), "Plan found! Visualizing trajectory line in Rviz.");
    
    // Rviz上に計算された軌道のラインを表示
    visual_tools.publishTrajectoryLine(plan.trajectory,
      move_group.getRobotModel()->getJointModelGroup("xarm7"));
    visual_tools.trigger();

    // 【重要】Rvizの「Next」ボタンが押されるまでここで待機
    // これがないと実行結果を確認する前にプログラムが終了してしまいます
    visual_tools.prompt("Press 'Next' in the RvizVisualToolsGui panel to EXECUTE the movement");

    // --- 実行（Execution） ---
    RCLCPP_INFO(node->get_logger(), "Executing movement...");
    move_group.execute(plan);

    RCLCPP_INFO(node->get_logger(), "Movement completed.");
  } else {
    RCLCPP_ERROR(node->get_logger(), "Planning failed! Check if the target pose is reachable.");
  }

  // プログラムがすぐに終了して通信が切れないよう、少し待機してからシャットダウン
  rclcpp::sleep_for(std::chrono::seconds(2));
  
  rclcpp::shutdown();
  if (spin_thread.joinable()) {
    spin_thread.join();
  }
  
  return 0;
}