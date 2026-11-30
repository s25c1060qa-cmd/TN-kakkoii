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
// 手がアームに近づいてきたら、できるだけ遠くへ逃げ回るノード。
// crane_x7_examples / kakkoii_arm の MoveGroupInterface の使い方を元にしている。
//
// 入力: /hand_state (geometry_msgs/Point)
//         x, y = 手のひら中心の画像正規化座標（0.0〜1.0、左上が原点）
//         z    = 手の大きさ（画像の高さに対する手首〜中指付け根の長さ）
// 動作: あらかじめ決めた「逃げ先候補」の中から、手から遠く・すぐ行ける・
//       手の横を通らない候補を選んで移動する。移動中に手が先回りしたら止めて行き先を変える。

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
using kakkoii_escape::EscapePlanner;
using kakkoii_escape::HandEstimate;
using kakkoii_escape::HandInput;
using kakkoii_escape::MoveGroupInterface;
using kakkoii_escape::PlannerParams;
using kakkoii_escape::Vec2;
using kakkoii_escape::param;

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::NodeOptions node_options;
  node_options.automatically_declare_parameters_from_overrides(true);
  auto node = rclcpp::Node::make_shared("escape", node_options);
  auto log = node->get_logger();

  // MoveGroupInterface のデッドロックを防ぐため、spin を別スレッドで回す
  std::thread spin_thread([node]() {rclcpp::spin(node);});

  // ---------------------------------------------------------------- パラメータ
  const double loop_rate = param(node, "loop_rate", 20.0);
  const double hand_timeout = param(node, "hand_timeout", 0.4);
  const double idle_timeout = param(node, "idle_timeout", 3.0);
  const double min_command_interval = param(node, "min_command_interval", 0.3);
  const double planning_time = param(node, "planning_time", 0.5);
  const double velocity_min = param(node, "velocity_min", 0.3);
  const double velocity_max = param(node, "velocity_max", 0.8);
  const double velocity_idle = param(node, "velocity_idle", 0.2);
  const double roll = param(node, "roll", -180.0);
  const double pitch = param(node, "pitch", 0.0);
  const double yaw = param(node, "yaw", -90.0);

  PlannerParams pp;
  pp.danger_radius = param(node, "planner.danger_radius", pp.danger_radius);
  pp.alert_radius = param(node, "planner.alert_radius", pp.alert_radius);
  pp.approach_speed_threshold =
    param(node, "planner.approach_speed_threshold", pp.approach_speed_threshold);
  pp.closeness_threshold = param(node, "planner.closeness_threshold", pp.closeness_threshold);
  pp.lookahead = param(node, "planner.lookahead", pp.lookahead);
  pp.away_cap = param(node, "planner.away_cap", pp.away_cap);
  pp.w_away = param(node, "planner.w_away", pp.w_away);
  pp.w_travel = param(node, "planner.w_travel", pp.w_travel);
  pp.w_cross = param(node, "planner.w_cross", pp.w_cross);
  pp.switch_margin = param(node, "planner.switch_margin", pp.switch_margin);
  const EscapePlanner planner(pp);

  // ---------------------------------------------------------------- MoveIt と候補
  auto arm = std::make_shared<MoveGroupInterface>(node, "arm");
  arm->setPlanningTime(planning_time);
  arm->setMaxVelocityScalingFactor(velocity_idle);
  arm->setMaxAccelerationScalingFactor(velocity_idle);
  arm->setNamedTarget("home");
  arm->move();

  CandidateSet set;
  if (!set.solve(
      node, *arm, kakkoii_escape::load_candidates(node, 3),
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
  RCLCPP_INFO(log, "Ready! %s を待っています。手を近づけると逃げます", hand.topic().c_str());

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

      if (mover.moving()) {
        // 移動中：行き先に手が先回りしてきたら行き先を変える
        if (can_command && goal_index >= 0 && planner.goal_compromised(cands[goal_index], h)) {
          const int next = planner.choose(cands, h, arm_xy, -1);
          if (next != goal_index) {
            command(next, vel, "先回りされた");
          }
        }
      } else if (can_command && planner.is_threat(h, arm_xy)) {
        // 止まっている：手が迫ってきたら逃げる
        const int next = planner.choose(cands, h, arm_xy, current_index);
        if (next != current_index) {
          command(next, vel, "手が接近");
        }
      }
    } else if (!mover.moving() && current_index != set.rest_index &&
      now - last_seen > idle_timeout && can_command)
    {
      // しばらく手がいなければ待機位置へゆっくり戻る
      command(set.rest_index, velocity_idle, "手がいないので待機位置へ");
    }

    rate.sleep();
  }

  mover.stop();
  rclcpp::shutdown();
  spin_thread.join();
  return 0;
}
