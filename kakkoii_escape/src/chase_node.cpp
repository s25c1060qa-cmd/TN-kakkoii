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
// 手を追いかけて、手の真上へアームを動かし続けるノード（escape の逆）。
// crane_x7_examples / kakkoii_arm の MoveGroupInterface の使い方を元にしている。
//
// 入力: /hand_state (geometry_msgs/Point)
//         x, y = 手のひら中心の画像正規化座標（0.0〜1.0、左上が原点）
//         z    = 手の大きさ（画像の高さに対する手首〜中指付け根の長さ）
// 動作: あらかじめ決めた「移動先候補」（範囲内の格子点）の中から、
//       少し先の手の位置に一番近い候補へ移動する。移動中に手が動いたら行き先を変える。
//       手が範囲の外に出たら、範囲の端（手に一番近い点）で待つ。

#include <chrono>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "kakkoii_escape/arm_common.hpp"
#include "kakkoii_escape/escape_planner.hpp"
#include "rclcpp/rclcpp.hpp"

using kakkoii_escape::ArmMover;
using kakkoii_escape::CandidateSet;
using kakkoii_escape::ChaseParams;
using kakkoii_escape::ChasePlanner;
using kakkoii_escape::HandEstimate;
using kakkoii_escape::HandInput;
using kakkoii_escape::MoveGroupInterface;
using kakkoii_escape::Vec2;
using kakkoii_escape::param;

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::NodeOptions node_options;
  node_options.automatically_declare_parameters_from_overrides(true);
  auto node = rclcpp::Node::make_shared("chase", node_options);
  auto log = node->get_logger();

  // MoveGroupInterface のデッドロックを防ぐため、spin を別スレッドで回す
  std::thread spin_thread([node]() {rclcpp::spin(node);});

  // ---------------------------------------------------------------- パラメータ
  const double loop_rate = param(node, "loop_rate", 20.0);
  const double hand_timeout = param(node, "hand_timeout", 0.4);
  const double idle_timeout = param(node, "idle_timeout", 3.0);
  const double min_command_interval = param(node, "min_command_interval", 0.5);
  const double planning_time = param(node, "planning_time", 0.5);
  const double velocity_min = param(node, "velocity_min", 0.2);
  const double velocity_max = param(node, "velocity_max", 0.6);
  const double velocity_idle = param(node, "velocity_idle", 0.2);
  const double roll = param(node, "roll", -180.0);
  const double pitch = param(node, "pitch", 0.0);
  const double yaw = param(node, "yaw", -90.0);

  ChaseParams cp;
  cp.lookahead = param(node, "chase.lookahead", cp.lookahead);
  cp.switch_margin = param(node, "chase.switch_margin", cp.switch_margin);
  cp.full_speed_distance = param(node, "chase.full_speed_distance", cp.full_speed_distance);
  const ChasePlanner planner(cp);

  // ---------------------------------------------------------------- MoveIt と候補
  auto arm = std::make_shared<MoveGroupInterface>(node, "arm");
  arm->setPlanningTime(planning_time);
  arm->setMaxVelocityScalingFactor(velocity_idle);
  arm->setMaxAccelerationScalingFactor(velocity_idle);
  arm->setNamedTarget("home");
  arm->move();

  CandidateSet set;
  if (!set.solve(
      node, *arm, kakkoii_escape::load_candidates(node, 5),
      static_cast<int>(param<int64_t>(node, "rest_index", -1)), roll, pitch, yaw))
  {
    rclcpp::shutdown();
    spin_thread.join();
    return 1;
  }
  const auto & cands = set.cands;

  // 待機位置へ
  ArmMover mover(arm);
  mover.start(set.joints[set.rest_index], velocity_idle);
  mover.wait();
  int current_index = mover.succeeded() ? set.rest_index : -1;
  int goal_index = -1;

  HandInput hand(node);
  RCLCPP_INFO(log, "Ready! %s を待っています。手を見せると追いかけます", hand.topic().c_str());

  // ---------------------------------------------------------------- メインループ
  double last_command = -1e9;
  double last_seen = hand.now();
  auto command = [&](int index, double velocity, const char * why) {
      RCLCPP_INFO(
        log, "%s → 候補 %d (%.3f, %.3f) 速度 %.2f", why, index,
        cands[index].x, cands[index].y, velocity);
      mover.start(set.joints[index], velocity);
      goal_index = index;
      current_index = -1;
      last_command = hand.now();
    };

  rclcpp::WallRate rate(loop_rate);
  while (rclcpp::ok()) {
    const double now = hand.now();
    const HandEstimate h = hand.estimate(hand_timeout);

    // 動き終わったら、着いた候補を「今いる場所」にする
    if (!mover.moving() && goal_index >= 0) {
      current_index = mover.succeeded() ? goal_index : -1;
      goal_index = -1;
    }

    // 今のアームの位置（手先の x, y）
    Vec2 arm_xy;
    if (current_index >= 0) {
      arm_xy = cands[current_index].xy();
    } else {
      const auto pose = arm->getCurrentPose().pose.position;
      arm_xy = {pose.x, pose.y};
    }

    const bool can_command = now - last_command > min_command_interval;

    if (h.valid) {
      last_seen = now;
      const double vel =
        velocity_min + (velocity_max - velocity_min) * planner.urgency(h, arm_xy);

      // 移動中なら今の行き先、止まっていれば今いる候補を基準に、乗り換えるか決める
      const int base = mover.moving() ? goal_index : current_index;
      const int next = planner.choose(cands, h, base);
      if (next != base && can_command) {
        command(next, vel, mover.moving() ? "手が動いたので行き先変更" : "手を追いかける");
      }
    } else if (!mover.moving() && current_index != set.rest_index &&
      now - last_seen > idle_timeout && can_command)
    {
      // しばらく手が見えなければ待機位置へゆっくり戻る
      command(set.rest_index, velocity_idle, "手がいないので待機位置へ");
    }

    rate.sleep();
  }

  mover.stop();
  rclcpp::shutdown();
  spin_thread.join();
  return 0;
}
