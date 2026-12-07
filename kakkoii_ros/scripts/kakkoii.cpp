#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <string>
#include <thread>

#include "angles/angles.h"
#include "geometry_msgs/msg/point.hpp"
#include "geometry_msgs/msg/pose.hpp"
#include "moveit/move_group_interface/move_group_interface.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/int32.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

using MoveGroupInterface = moveit::planning_interface::MoveGroupInterface;

class PickAndPlace
{
public:
  // グリッパの開閉角度
  inline static const double GRIPPER_OPEN = angles::from_degrees(60.0);
  inline static const double GRIPPER_GRASP = angles::from_degrees(20.0);
  inline static const double GRIPPER_CLOSE = 0.0;

  explicit PickAndPlace(rclcpp::Node::SharedPtr node)
  : node_(node), received_x_(0.0), received_y_(0.0), command_received_(false), mode_(0)
  {
    move_group_arm_ = std::make_shared<MoveGroupInterface>(node_, "arm");
    move_group_arm_->setMaxVelocityScalingFactor(1.0);
    move_group_arm_->setMaxAccelerationScalingFactor(1.0);

    move_group_gripper_ = std::make_shared<MoveGroupInterface>(node_, "gripper");

    // 1. 指の座標 (/target_point) を受信するサブスクライバー
    point_sub_ = node_->create_subscription<geometry_msgs::msg::Point>(
      "/target_point", 10,
      std::bind(&PickAndPlace::command_callback, this, std::placeholders::_1));

    // 2. キーボード入力 (/t_point) を受信するサブスクライバー（0: 逃げる, 1: 追いかける）
    mode_sub_ = node_->create_subscription<std_msgs::msg::Int32>(
      "/t_point", 10,
      std::bind(&PickAndPlace::mode_callback, this, std::placeholders::_1));

    RCLCPP_INFO(node_->get_logger(), "Ready! Default Mode: 0 (Escape). Waiting for /target_point and /t_point...");
  }

  void move_arm_to_pose(const geometry_msgs::msg::Pose & pose)
  {
    move_group_arm_->setPoseTarget(pose);
    move_group_arm_->move();
  }

  void control_arm(
    const double x, const double y, const double z,
    const double roll, const double pitch, const double yaw)
  {
    geometry_msgs::msg::Pose target_pose;
    tf2::Quaternion q;
    target_pose.position.x = x;
    target_pose.position.y = y;
    target_pose.position.z = z;
    q.setRPY(angles::from_degrees(roll), angles::from_degrees(pitch), angles::from_degrees(yaw));
    target_pose.orientation = tf2::toMsg(q);
    move_arm_to_pose(target_pose);
  }

  void move_arm_to_named_pose(const std::string & name)
  {
    move_group_arm_->setNamedTarget(name);
    move_group_arm_->move();
  }

  void move_gripper_angle(const double angle)
  {
    auto joint_values = move_group_gripper_->getCurrentJointValues();
    joint_values[0] = angle;
    move_group_gripper_->setJointValueTarget(joint_values);
    move_group_gripper_->move();
  }

  void set_constraints()
  {
    moveit_msgs::msg::Constraints constraints;
    constraints.name = "arm_constraints";

    moveit_msgs::msg::JointConstraint joint_constraint;
    joint_constraint.joint_name = "crane_x7_lower_arm_fixed_part_joint";
    joint_constraint.position = 0.0;
    joint_constraint.tolerance_above = angles::from_degrees(30);
    joint_constraint.tolerance_below = angles::from_degrees(30);
    joint_constraint.weight = 1.0;
    constraints.joint_constraints.push_back(joint_constraint);

    joint_constraint.joint_name = "crane_x7_upper_arm_revolute_part_twist_joint";
    joint_constraint.position = 0.0;
    joint_constraint.tolerance_above = angles::from_degrees(30);
    joint_constraint.tolerance_below = angles::from_degrees(30);
    joint_constraint.weight = 0.8;
    constraints.joint_constraints.push_back(joint_constraint);

    move_group_arm_->setPathConstraints(constraints);
  }

  void clear_constraints()
  {
    move_group_arm_->clearPathConstraints();
  }

  bool is_command_received() const { return command_received_; }
  double get_received_x() const { return received_x_; }
  double get_received_y() const { return received_y_; }
  int get_mode() const { return mode_; }
  void reset_command() { command_received_ = false; }

  // 座標番号を指定して移動する（mode に応じてYaw角も切り替え）
  void move_place(int xi, int yi, int h, int mode)
  {
    double x = 0.25;
    double y = 0.0;
    if (xi == 0 && yi == 0) {          // 真ん中
      x = 0.25; y = 0.0;
    } else if (xi == 0 && yi == 1) {   // 上
      x = 0.35; y = 0.0;
    } else if (xi == 1 && yi == 1) {   // 右上
      x = 0.35; y = -0.13;
    } else if (xi == 1 && yi == 0) {   // 右
      x = 0.25; y = -0.13;
    } else if (xi == 1 && yi == -1) {  // 右下
      x = 0.15; y = -0.13;
    } else if (xi == 0 && yi == -1) {  // 下
      x = 0.15; y = 0.0;
    } else if (xi == -1 && yi == -1) { // 左下
      x = 0.15; y = 0.13;
    } else if (xi == -1 && yi == 0) {  // 左
      x = 0.25; y = 0.13;
    } else if (xi == -1 && yi == 1) {  // 左上
      x = 0.35; y = 0.13;
    }

    // モード0（逃げる）は -90.0、モード1（追う）は 90.0
    double yaw = (mode == 1) ? 90.0 : -90.0;
    double z = (h == 0) ? 0.30 : 0.12;
    control_arm(x, y, z, -180.0, 0.0, yaw);
  }

private:
  void command_callback(const geometry_msgs::msg::Point::SharedPtr msg)
  {
    received_x_ = msg->x;
    received_y_ = msg->y;
    command_received_ = true;
  }

  void mode_callback(const std_msgs::msg::Int32::SharedPtr msg)
  {
    if (msg->data == 0 || msg->data == 1) {
      if (mode_ != msg->data) {
        mode_ = msg->data;
        RCLCPP_WARN(
          node_->get_logger(),
          "=== モード切替: %d (%s) ===",
          mode_.load(), (mode_ == 1) ? "追いかけるモード" : "逃げるモード");
      }
    }
  }

  rclcpp::Node::SharedPtr node_;
  std::shared_ptr<MoveGroupInterface> move_group_arm_;
  std::shared_ptr<MoveGroupInterface> move_group_gripper_;
  rclcpp::Subscription<geometry_msgs::msg::Point>::SharedPtr point_sub_;
  rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr mode_sub_;

  std::atomic<double> received_x_;
  std::atomic<double> received_y_;
  std::atomic<bool> command_received_;
  std::atomic<int> mode_;
};

// 検知した座標によって番号を返す関数（真ん中上から時計回りに 1〜8）
int fing_place(double x, double y)
{
  double nx = x - 0.5;
  double ny = -(y - 0.5);
  double deg = std::atan2(ny, nx) * 180.0 / M_PI;

  if (67.5 <= deg && deg < 112.5) {
    return 1;  // 上
  } else if (22.5 <= deg && deg < 67.5) {
    return 2;  // 右上
  } else if (-22.5 <= deg && deg < 22.5) {
    return 3;  // 右
  } else if (-67.5 <= deg && deg < -22.5) {
    return 4;  // 右下
  } else if (-112.5 <= deg && deg < -67.5) {
    return 5;  // 下
  } else if (-157.5 <= deg && deg < -112.5) {
    return 6;  // 左下
  } else if (112.5 <= deg && deg < 157.5) {
    return 8;  // 左上
  } else {
    return 7;  // 左
  }
}

const double DEAD_ZONE = 0.1;
bool is_hand_centered(double x, double y)
{
  double nx = x - 0.5;
  double ny = y - 0.5;
  return std::sqrt(nx * nx + ny * ny) < DEAD_ZONE;
}

bool is_hand_detected(double x, double y)
{
  return x > 0 || y > 0;
}

bool wait_new_data(PickAndPlace & controller)
{
  controller.reset_command();
  while (rclcpp::ok() && !controller.is_command_received()) {
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
  }
  return rclcpp::ok();
}

bool wait_for_hand(PickAndPlace & controller, rclcpp::Node::SharedPtr node)
{
  RCLCPP_INFO(node->get_logger(), "Waiting for hand... (現在モード: %d)", controller.get_mode());
  while (wait_new_data(controller)) {
    if (is_hand_detected(controller.get_received_x(), controller.get_received_y())) {
      return true;
    }
  }
  return false;
}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::NodeOptions node_options;
  node_options.automatically_declare_parameters_from_overrides(true);
  auto node = rclcpp::Node::make_shared("pick_and_place_combined", node_options);

  std::thread spin_thread([node]() { rclcpp::spin(node); });
  PickAndPlace controller(node);

  const double LIFTING_HEIGHT = 0.3;
  const double PICK_X = 0.25;
  const double PICK_Y = 0.0;
  const double PICK_ROLL = -180.0;
  const double PICK_PITCH = 0.0;
  const double PICK_YAW = -90.0;

  int mx = 0, my = 0;
  double x_value = 0.0, y_value = 0.0;

  // 初期化動作
  controller.move_arm_to_named_pose("home");
  controller.move_gripper_angle(PickAndPlace::GRIPPER_OPEN);
  controller.set_constraints();
  controller.control_arm(PICK_X, PICK_Y, LIFTING_HEIGHT, PICK_ROLL, PICK_PITCH, PICK_YAW);

  // 最初の手を待って、真ん中のブロックを掴む
  if (wait_for_hand(controller, node)) {
    int current_mode = controller.get_mode();
    controller.move_place(mx, my, 1, current_mode);
    controller.move_gripper_angle(PickAndPlace::GRIPPER_GRASP);
    controller.move_place(mx, my, 0, current_mode);
  }

  // メインループ
  while (rclcpp::ok()) {
    if (!wait_for_hand(controller, node)) {
      break;
    }

    x_value = controller.get_received_x();
    y_value = controller.get_received_y();
    int current_mode = controller.get_mode();

    // ====================================================
    //  キーボード入力 (/t_point) に応じた分岐処理
    // ====================================================
    if (current_mode == 1) {
      // 【モード1：追いかけるプログラム】
      if (is_hand_centered(x_value, y_value)) {
        RCLCPP_INFO(node->get_logger(), "[追う] 手の真上（その場で待機）");
      } else {
        switch (fing_place(x_value, y_value)) {
          case 1: mx += 0;  my += 1;  RCLCPP_INFO(node->get_logger(), "[追う] 上へ追う");   break;
          case 2: mx += 1;  my += 1;  RCLCPP_INFO(node->get_logger(), "[追う] 右上へ追う"); break;
          case 3: mx += 1;  my += 0;  RCLCPP_INFO(node->get_logger(), "[追う] 右へ追う");   break;
          case 4: mx += 1;  my += -1; RCLCPP_INFO(node->get_logger(), "[追う] 右下へ追う"); break;
          case 5: mx += 0;  my += -1; RCLCPP_INFO(node->get_logger(), "[追う] 下へ追う");   break;
          case 6: mx += -1; my += -1; RCLCPP_INFO(node->get_logger(), "[追う] 左下へ追う"); break;
          case 7: mx += -1; my += 0;  RCLCPP_INFO(node->get_logger(), "[追う] 左へ追う");   break;
          case 8: mx += -1; my += 1;  RCLCPP_INFO(node->get_logger(), "[追う] 左上へ追う"); break;
        }
        mx = std::clamp(mx, -1, 1);
        my = std::clamp(my, -1, 1);
      }

      controller.move_place(mx, my, 0, current_mode);

      if (!wait_new_data(controller)) {
        break;
      }
      x_value = controller.get_received_x();
      y_value = controller.get_received_y();
      if (is_hand_detected(x_value, y_value)) {
        continue;
      }

      // 手がいなくなったら置いて、次の手で再把持
      controller.move_place(mx, my, 1, current_mode);
      controller.move_gripper_angle(PickAndPlace::GRIPPER_OPEN);
      controller.move_place(mx, my, 0, current_mode);

      if (!wait_for_hand(controller, node)) {
        break;
      }
      current_mode = controller.get_mode();
      controller.move_place(mx, my, 1, current_mode);
      controller.move_gripper_angle(PickAndPlace::GRIPPER_GRASP);
      controller.move_place(mx, my, 0, current_mode);

    } else {
      // 【モード0：逃げるプログラム（デフォルト）】
      switch (fing_place(x_value, y_value)) {
        case 1: mx += 0;  my += -1; RCLCPP_INFO(node->get_logger(), "[逃げる] 上検知 -> 下へ逃げる");   break;
        case 2: mx += -1; my += -1; RCLCPP_INFO(node->get_logger(), "[逃げる] 右上検知 -> 左下へ逃げる"); break;
        case 3: mx += -1; my += 0;  RCLCPP_INFO(node->get_logger(), "[逃げる] 右検知 -> 左へ逃げる");   break;
        case 4: mx += -1; my += 1;  RCLCPP_INFO(node->get_logger(), "[逃げる] 右下検知 -> 左上へ逃げる"); break;
        case 5: mx += 0;  my += 1;  RCLCPP_INFO(node->get_logger(), "[逃げる] 下検知 -> 上へ逃げる");   break;
        case 6: mx += 1;  my += 1;  RCLCPP_INFO(node->get_logger(), "[逃げる] 左下検知 -> 右上へ逃げる"); break;
        case 7: mx += 1;  my += 0;  RCLCPP_INFO(node->get_logger(), "[逃げる] 左検知 -> 右へ逃げる");   break;
        case 8: mx += 1;  my += -1; RCLCPP_INFO(node->get_logger(), "[逃げる] 左上検知 -> 右下へ逃げる"); break;
      }
      mx = std::clamp(mx, -1, 1);
      my = std::clamp(my, -1, 1);

      controller.move_place(mx, my, 0, current_mode);

      // 3秒間、新しい手の座標が来るか監視
      const rclcpp::Time start_time = node->now();
      bool hand_detected_again = false;

      while (rclcpp::ok() && (node->now() - start_time).seconds() < 3.0) {
        if (!wait_new_data(controller)) {
          break;
        }
        x_value = controller.get_received_x();
        y_value = controller.get_received_y();
        if (is_hand_detected(x_value, y_value)) {
          hand_detected_again = true;
          break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
      }

      if (hand_detected_again) {
        continue;
      }

      // 3秒間手が検出されなければブロックを置き、次の手で再把持
      controller.move_place(mx, my, 1, current_mode);
      controller.move_gripper_angle(PickAndPlace::GRIPPER_OPEN);
      controller.move_place(mx, my, 0, current_mode);

      if (!wait_for_hand(controller, node)) {
        break;
      }
      current_mode = controller.get_mode();
      controller.move_place(mx, my, 1, current_mode);
      controller.move_gripper_angle(PickAndPlace::GRIPPER_GRASP);
      controller.move_place(mx, my, 0, current_mode);
    }
  }

  controller.clear_constraints();
  rclcpp::shutdown();
  spin_thread.join();
  return 0;
}