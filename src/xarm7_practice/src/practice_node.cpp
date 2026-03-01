#include <rclcpp/rclcpp.hpp>
#include <moveit/move_group_interface/move_group_interface.hpp>
#include <moveit/planning_scene_interface/planning_scene_interface.hpp>
#include <moveit_visual_tools/moveit_visual_tools.h>
#include <geometry_msgs/msg/pose.hpp>
#include <moveit_msgs/msg/collision_object.hpp>
#include <shape_msgs/msg/solid_primitive.hpp>
#include <thread>
#include <chrono>
#include <cmath>

class XArm7Practice
{
public:
  XArm7Practice(const rclcpp::Node::SharedPtr& node)
    : node_(node),
      move_group_(node, "xarm7"),
      visual_tools_(node, "link_base", "practice_markers", move_group_.getRobotModel()),
      planning_scene_interface_()
  {
    visual_tools_.deleteAllMarkers();
    visual_tools_.loadRemoteControl();
    visual_tools_.trigger();

    move_group_.setMaxVelocityScalingFactor(0.3);
    move_group_.setMaxAccelerationScalingFactor(0.3);
    move_group_.setPlanningTime(10.0);

    RCLCPP_INFO(node_->get_logger(), "=== XArm7 Practice Node Initialized ===");
  }

  // 1. ホームポジション
  bool moveToHome() {
    std::vector<double> joints = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
    return moveToJointTarget(joints, "Home Position");
  }

  // 2. 準備姿勢
  bool moveToReadyPose() {
    std::vector<double> joints = {0.0, -0.5, 0.0, 0.5, 0.0, 0.0, 0.0};
    return moveToJointTarget(joints, "Ready Pose");
  }

  // 3. カルテシアン目標移動
  bool moveToPose(double x, double y, double z) {
    geometry_msgs::msg::Pose pose;
    pose.position.x = x; pose.position.y = y; pose.position.z = z;
    pose.orientation.w = 1.0;
    return moveToPoseTarget(pose, "Cartesian Target");
  }

  // 4. ウェイポイント移動
  bool moveAlongWaypoints() {
    auto start_pose = move_group_.getCurrentPose().pose;
    std::vector<geometry_msgs::msg::Pose> waypoints;
    
    auto wp1 = start_pose; wp1.position.z += 0.1; waypoints.push_back(wp1);
    auto wp2 = wp1; wp2.position.y += 0.15; waypoints.push_back(wp2);
    return executeCartesianPath(waypoints, 0.01, 0.1);
  }

  // 5. 円形軌道 (半径8cm)
  bool drawCircle(double radius = 0.08, int num_points = 20) {
    auto center = move_group_.getCurrentPose().pose;
    std::vector<geometry_msgs::msg::Pose> waypoints;
    for (int i = 0; i <= num_points; ++i) {
      double angle = 2.0 * M_PI * i / num_points;
      auto wp = center;
      wp.position.y = center.position.y + radius * cos(angle);
      wp.position.z = center.position.z + radius * sin(angle);
      waypoints.push_back(wp);
    }
    return executeCartesianPath(waypoints, 0.005, 0.1);
  }

  // 6. テーブル追加 (修正ポイント)
  void addTable() {
    moveit_msgs::msg::CollisionObject table;
    table.header.frame_id = move_group_.getPlanningFrame();
    table.id = "table";

    shape_msgs::msg::SolidPrimitive box;
    box.type = box.BOX;
    box.dimensions = {0.8, 1.0, 0.02};

    geometry_msgs::msg::Pose pose;
    pose.position.x = 0.4; pose.position.y = 0.0; pose.position.z = -0.01;
    pose.orientation.w = 1.0;

    table.primitives.push_back(box);
    table.primitive_poses.push_back(pose);
    table.operation = table.ADD;

    planning_scene_interface_.applyCollisionObject(table);

    // 修正: publishCollisionBlockの代わりに publishCuboid を使用 (長方形対応)
    visual_tools_.publishCuboid(pose, box.dimensions[0], box.dimensions[1], box.dimensions[2], rviz_visual_tools::GREY);
    visual_tools_.trigger();
  }

  // 7. 複数障害物
  void addMultipleObstacles() {
    std::vector<moveit_msgs::msg::CollisionObject> objs;
    // Box
    moveit_msgs::msg::CollisionObject b; b.id = "box_right"; b.header.frame_id = "link_base";
    shape_msgs::msg::SolidPrimitive sp; sp.type = sp.BOX; sp.dimensions = {0.1, 0.1, 0.3};
    geometry_msgs::msg::Pose p; p.position.x = 0.3; p.position.y = 0.2; p.position.z = 0.15; p.orientation.w = 1.0;
    b.primitives.push_back(sp); b.primitive_poses.push_back(p); b.operation = b.ADD;
    objs.push_back(b);
    planning_scene_interface_.applyCollisionObjects(objs);
  }

  // 8. 回避動作
  bool moveWithObstacleAvoidance() {
    return moveToPose(0.4, 0.0, 0.3);
  }

  // 9. ジョイント表示
  void printJointValues() {
    auto joints = move_group_.getCurrentJointValues();
    for (size_t i = 0; i < joints.size(); ++i) 
      RCLCPP_INFO(node_->get_logger(), "Joint %zu: %.3f", i+1, joints[i]);
  }

  // 10. 姿勢表示
  void printCurrentPose() {
    auto p = move_group_.getCurrentPose().pose;
    RCLCPP_INFO(node_->get_logger(), "Pos: [%.2f, %.2f, %.2f]", p.position.x, p.position.y, p.position.z);
  }

private:
  bool moveToJointTarget(const std::vector<double>& joints, const std::string& msg) {
    move_group_.setJointValueTarget(joints);
    moveit::planning_interface::MoveGroupInterface::Plan plan;
    if (move_group_.plan(plan) == moveit::core::MoveItErrorCode::SUCCESS) {
      visual_tools_.publishTrajectoryLine(plan.trajectory, move_group_.getRobotModel()->getJointModelGroup("xarm7"));
      visual_tools_.trigger();
      visual_tools_.prompt("Next: " + msg);
      move_group_.execute(plan);
      return true;
    }
    return false;
  }

  bool moveToPoseTarget(const geometry_msgs::msg::Pose& pose, const std::string& msg) {
    move_group_.setPoseTarget(pose);
    moveit::planning_interface::MoveGroupInterface::Plan plan;
    if (move_group_.plan(plan) == moveit::core::MoveItErrorCode::SUCCESS) {
      visual_tools_.publishAxisLabeled(pose, "goal");
      visual_tools_.trigger();
      visual_tools_.prompt("Next: " + msg);
      move_group_.execute(plan);
      return true;
    }
    return false;
  }

  bool executeCartesianPath(const std::vector<geometry_msgs::msg::Pose>& wps, double step, double vel) {
    moveit_msgs::msg::RobotTrajectory traj;
    // 第3引数を 0.0 (jump_threshold) に明示
    double fraction = move_group_.computeCartesianPath(wps, step, 0.0, traj);
    if (fraction > 0.9) {
      visual_tools_.prompt("Execute Cartesian Path");
      move_group_.setMaxVelocityScalingFactor(vel);
      moveit::planning_interface::MoveGroupInterface::Plan plan;
      plan.trajectory = traj;
      move_group_.execute(plan);
      move_group_.setMaxVelocityScalingFactor(0.3);
      return true;
    }
    return false;
  }

  rclcpp::Node::SharedPtr node_;
  moveit::planning_interface::MoveGroupInterface move_group_;
  moveit_visual_tools::MoveItVisualTools visual_tools_;
  moveit::planning_interface::PlanningSceneInterface planning_scene_interface_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::NodeOptions opt; opt.automatically_declare_parameters_from_overrides(true);
  auto node = std::make_shared<rclcpp::Node>("practice_node", opt);
  std::thread t([node]() { rclcpp::spin(node); });

  XArm7Practice practice(node);
  practice.moveToHome();
  practice.moveToReadyPose();
  practice.moveToPose(0.3, 0.1, 0.3);
  practice.moveAlongWaypoints();
  practice.drawCircle(0.08);
  practice.addTable();
  practice.addMultipleObstacles();
  practice.moveWithObstacleAvoidance();
  practice.printJointValues();
  practice.printCurrentPose();
  practice.moveToHome();

  rclcpp::shutdown();
  t.join();
  return 0;
}