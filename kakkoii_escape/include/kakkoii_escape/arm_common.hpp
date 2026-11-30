// Copyright 2020 RT Corporation
// Copyright 2026 TN-kakkoii (竹口昊汰, 山崎大成, 米澤慧師, 渡辺蓮)
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.
//
// escape（逃げる）と chase（追いかける）で共通の、ROS / MoveIt まわりの部品。
//  - param()            : yaml のパラメータを既定値つきで読む
//  - load_candidates()  : 移動先候補を yaml から読む（なければ範囲から格子状に作る）
//  - CandidateSet       : 候補ごとに IK を解いて関節角を覚えておく
//  - ArmMover           : アームを別スレッドで動かし、途中で止めて行き先を変えられる
//  - HandInput          : /hand_state を受け取り、ロボット座標に直してフィルタにかける

#ifndef KAKKOII_ESCAPE__ARM_COMMON_HPP_
#define KAKKOII_ESCAPE__ARM_COMMON_HPP_

#include <algorithm>
#include <atomic>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "angles/angles.h"
#include "geometry_msgs/msg/point.hpp"
#include "geometry_msgs/msg/pose.hpp"
#include "kakkoii_escape/escape_planner.hpp"
#include "moveit/move_group_interface/move_group_interface.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace kakkoii_escape
{

using MoveGroupInterface = moveit::planning_interface::MoveGroupInterface;

// パラメータを読む（yaml で上書きされていればその値、なければ既定値）
template<typename T>
T param(rclcpp::Node::SharedPtr node, const std::string & name, const T & def)
{
  T v = def;
  try {
    node->get_parameter_or(name, v, def);
  } catch (const std::exception & e) {
    RCLCPP_ERROR(
      node->get_logger(), "パラメータ %s の型が違います（小数は 0.0 のように書く）: %s",
      name.c_str(), e.what());
  }
  return v;
}

// 候補 [x, y, z, ...] を yaml から読む。なければ workspace の範囲から格子状に作る
inline std::vector<Candidate> load_candidates(rclcpp::Node::SharedPtr node, int default_grid)
{
  std::vector<Candidate> out;
  const std::vector<double> flat = param(node, "candidates", std::vector<double>{});
  if (flat.size() >= 3) {
    for (size_t i = 0; i + 2 < flat.size(); i += 3) {
      out.push_back({flat[i], flat[i + 1], flat[i + 2]});
    }
    return out;
  }
  const double x_min = param(node, "workspace.x_min", 0.15);
  const double x_max = param(node, "workspace.x_max", 0.35);
  const double y_min = param(node, "workspace.y_min", -0.13);
  const double y_max = param(node, "workspace.y_max", 0.13);
  const double z = param(node, "workspace.z", 0.30);
  const int nx = static_cast<int>(
    std::max<int64_t>(2, param<int64_t>(node, "workspace.grid_nx", default_grid)));
  const int ny = static_cast<int>(
    std::max<int64_t>(2, param<int64_t>(node, "workspace.grid_ny", default_grid)));
  for (int ix = 0; ix < nx; ++ix) {
    for (int iy = 0; iy < ny; ++iy) {
      out.push_back({
          x_min + (x_max - x_min) * ix / (nx - 1),
          y_min + (y_max - y_min) * iy / (ny - 1), z});
    }
  }
  return out;
}

// 候補ごとに IK を解いて関節角を覚えておく。
//  → 実行中は関節角を指定するだけなので計画が速く、IK 失敗で固まらない
//  → 届かない候補は起動時に警告を出して除く
struct CandidateSet
{
  std::vector<Candidate> cands;
  std::vector<std::vector<double>> joints;
  int rest_index{-1};

  // rest_requested: 待機位置にしたい候補の番号（-1 なら中央に近い候補）
  bool solve(
    rclcpp::Node::SharedPtr node, MoveGroupInterface & arm,
    const std::vector<Candidate> & requested, int rest_requested,
    double roll, double pitch, double yaw)
  {
    auto log = node->get_logger();
    cands.clear();
    joints.clear();
    rest_index = -1;
    if (requested.empty()) {
      RCLCPP_FATAL(log, "移動先候補がありません。candidates か workspace を設定してください");
      return false;
    }

    auto make_pose = [&](const Candidate & c) {
        geometry_msgs::msg::Pose pose;
        tf2::Quaternion q;
        pose.position.x = c.x;
        pose.position.y = c.y;
        pose.position.z = c.z;
        q.setRPY(
          angles::from_degrees(roll), angles::from_degrees(pitch), angles::from_degrees(yaw));
        pose.orientation = tf2::toMsg(q);
        return pose;
      };

    // 待機位置（なければ中央に近い候補）を最初に解き、その結果を種にして他を解く
    // （腕の形がそろうので、候補間の移動が小さくなる）
    int seed_index = rest_requested;
    if (seed_index < 0 || seed_index >= static_cast<int>(requested.size())) {
      Vec2 center{0.0, 0.0};
      for (const auto & c : requested) {
        center = center + c.xy() * (1.0 / static_cast<double>(requested.size()));
      }
      double best = 1e9;
      for (int i = 0; i < static_cast<int>(requested.size()); ++i) {
        const double d = distance(requested[i].xy(), center);
        if (d < best) {
          best = d;
          seed_index = i;
        }
      }
    }

    std::vector<double> seed = arm.getCurrentJointValues();
    std::vector<int> order{seed_index};
    for (int i = 0; i < static_cast<int>(requested.size()); ++i) {
      if (i != seed_index) {
        order.push_back(i);
      }
    }
    for (const int i : order) {
      arm.setJointValueTarget(seed);
      if (!arm.setJointValueTarget(make_pose(requested[i]))) {
        RCLCPP_WARN(
          log, "候補 %d (%.3f, %.3f, %.3f) は IK が解けないので使いません", i,
          requested[i].x, requested[i].y, requested[i].z);
        continue;
      }
      std::vector<double> j;
      arm.getJointValueTarget(j);
      if (i == seed_index) {
        seed = j;
        rest_index = static_cast<int>(cands.size());
      }
      cands.push_back(requested[i]);
      joints.push_back(j);
    }
    if (cands.empty()) {
      RCLCPP_FATAL(log, "使える移動先候補がありません。candidates を見直してください");
      return false;
    }
    if (rest_index < 0) {
      rest_index = 0;
    }
    RCLCPP_INFO(
      log, "移動先候補 %zu 個（待機位置: %.3f, %.3f, %.3f）", cands.size(),
      cands[rest_index].x, cands[rest_index].y, cands[rest_index].z);
    return true;
  }
};

// アームを別スレッドで動かし、途中で止めて行き先を変えられるようにするクラス
class ArmMover
{
public:
  explicit ArmMover(std::shared_ptr<MoveGroupInterface> arm) : arm_(arm) {}
  ~ArmMover() {stop();}

  // joints へ動き始める（すぐ戻る）。動いていたら止めてから
  void start(const std::vector<double> & joints, double velocity_scale)
  {
    stop();
    arm_->setMaxVelocityScalingFactor(velocity_scale);
    arm_->setMaxAccelerationScalingFactor(velocity_scale);
    arm_->setJointValueTarget(joints);
    moving_ = true;
    succeeded_ = false;
    worker_ = std::thread([this]() {
        const bool ok = static_cast<bool>(arm_->move());
        succeeded_ = ok;
        moving_ = false;
      });
  }

  // 動き終わるまで待つ
  void wait()
  {
    if (worker_.joinable()) {
      worker_.join();
    }
  }

  // 動いていれば止める
  void stop()
  {
    if (worker_.joinable()) {
      if (moving_) {
        arm_->stop();
      }
      worker_.join();
    }
  }

  bool moving() const {return moving_;}
  bool succeeded() const {return succeeded_;}

private:
  std::shared_ptr<MoveGroupInterface> arm_;
  std::thread worker_;
  std::atomic<bool> moving_{false};
  std::atomic<bool> succeeded_{false};
};

// /hand_state を受け取り、ロボット座標に直してフィルタにかける
class HandInput
{
public:
  explicit HandInput(rclcpp::Node::SharedPtr node)
  : node_(node)
  {
    use_scale_ = param(node, "use_scale", true);
    scale_far_ = param(node, "scale_far", 0.10);
    scale_near_ = param(node, "scale_near", 0.30);
    to_robot_.x_at_top = param(node, "image.x_at_top", to_robot_.x_at_top);
    to_robot_.x_at_bottom = param(node, "image.x_at_bottom", to_robot_.x_at_bottom);
    to_robot_.y_at_left = param(node, "image.y_at_left", to_robot_.y_at_left);
    to_robot_.y_at_right = param(node, "image.y_at_right", to_robot_.y_at_right);
    topic_ = param<std::string>(node, "input_topic", "/hand_state");

    sub_ = node->create_subscription<geometry_msgs::msg::Point>(
      topic_, 10, [this](const geometry_msgs::msg::Point::SharedPtr msg) {
        const Vec2 p = to_robot_(msg->x, msg->y);
        double closeness = 0.0;
        if (use_scale_ && scale_near_ > scale_far_) {
          closeness = std::clamp((msg->z - scale_far_) / (scale_near_ - scale_far_), 0.0, 1.0);
        }
        std::lock_guard<std::mutex> lock(mutex_);
        filter_.update(p, closeness, now());
      });
  }

  double now() const {return node_->get_clock()->now().seconds();}
  const std::string & topic() const {return topic_;}

  HandEstimate estimate(double timeout) const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return filter_.estimate(now(), timeout);
  }

private:
  rclcpp::Node::SharedPtr node_;
  rclcpp::Subscription<geometry_msgs::msg::Point>::SharedPtr sub_;
  mutable std::mutex mutex_;
  HandFilter filter_;
  ImageToRobot to_robot_;
  bool use_scale_{true};
  double scale_far_{0.10};
  double scale_near_{0.30};
  std::string topic_;
};

}  // namespace kakkoii_escape

#endif  // KAKKOII_ESCAPE__ARM_COMMON_HPP_
