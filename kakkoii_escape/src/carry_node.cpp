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
// 統合ノード carry：ブロックの色によって、手が近づいてきたときの動きを変える。
//   赤ブロック（危険物）  → つかんだまま手から逃げる（escape と同じ判断）
//   青ブロック（必要なもの）→ つかんだまま手を追いかける（chase と同じ判断）
// 手が引っ込んだら、その場所にブロックを置いて、ピック位置へ戻る。
//
// 入力: /hand_state  (geometry_msgs/Point) kakkoii_hand_detector が配信。x, y = 手のひら中心, z = 手の大きさ
//       /block_color (geometry_msgs/Point) kakkoii_vision の color_mediapipe_publisher_realsense を
//                                          リマップしたもの。x, y = ブロックの画像座標, z = 1.0 赤 / 2.0 青
//
// 流れ: [1] ピック位置の上で待つ（人がブロックを置いて手を引っ込める＆色が決まるまで）
//       [2] ブロックをつかんで持ち上げる
//       [3] 赤なら逃げる / 青なら追いかける（手が見えている間ずっと）
//       [4] 手が place_delay 秒見えなくなったら、その場に置いて [1] へ

#include <atomic>
#include <chrono>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "geometry_msgs/msg/point.hpp"
#include "kakkoii_escape/arm_common.hpp"
#include "kakkoii_escape/carry_logic.hpp"
#include "kakkoii_escape/escape_planner.hpp"
#include "rclcpp/rclcpp.hpp"

using kakkoii_escape::ArmMover;
using kakkoii_escape::BlockColor;
using kakkoii_escape::Candidate;
using kakkoii_escape::CandidateSet;
using kakkoii_escape::ChaseParams;
using kakkoii_escape::ChasePlanner;
using kakkoii_escape::ColorVote;
using kakkoii_escape::EscapePlanner;
using kakkoii_escape::HandEstimate;
using kakkoii_escape::HandInput;
using kakkoii_escape::ImageRoi;
using kakkoii_escape::MoveGroupInterface;
using kakkoii_escape::PlaceParams;
using kakkoii_escape::PlaceTimer;
using kakkoii_escape::PlannerParams;
using kakkoii_escape::Vec2;
using kakkoii_escape::param;

namespace
{

// kakkoii_arm と同じグリッパの角度
const double GRIPPER_OPEN = angles::from_degrees(60.0);
const double GRIPPER_GRASP = angles::from_degrees(20.0);

// 手先を下向きにして (x, y, z) へ動く（終わるまで待つ）。
// 今の関節角を IK の種にするので、腕の形が急に変わりにくい
bool move_to_xyz(
  MoveGroupInterface & arm, double x, double y, double z,
  double roll, double pitch, double yaw, double velocity)
{
  geometry_msgs::msg::Pose pose;
  tf2::Quaternion q;
  pose.position.x = x;
  pose.position.y = y;
  pose.position.z = z;
  q.setRPY(angles::from_degrees(roll), angles::from_degrees(pitch), angles::from_degrees(yaw));
  pose.orientation = tf2::toMsg(q);

  arm.setMaxVelocityScalingFactor(velocity);
  arm.setMaxAccelerationScalingFactor(velocity);
  arm.setJointValueTarget(arm.getCurrentJointValues());
  if (!arm.setJointValueTarget(pose)) {
    return false;
  }
  return static_cast<bool>(arm.move());
}

bool move_gripper(MoveGroupInterface & gripper, double angle)
{
  auto joints = gripper.getCurrentJointValues();
  if (joints.empty()) {
    return false;
  }
  joints[0] = angle;
  gripper.setJointValueTarget(joints);
  return static_cast<bool>(gripper.move());
}

// workspace の範囲に n×n の格子状の候補を作る（高さは workspace.z）
std::vector<Candidate> make_grid(rclcpp::Node::SharedPtr node, int n)
{
  const double x_min = param(node, "workspace.x_min", 0.15);
  const double x_max = param(node, "workspace.x_max", 0.35);
  const double y_min = param(node, "workspace.y_min", -0.13);
  const double y_max = param(node, "workspace.y_max", 0.13);
  const double z = param(node, "workspace.z", 0.30);
  n = std::max(2, n);
  std::vector<Candidate> out;
  for (int ix = 0; ix < n; ++ix) {
    for (int iy = 0; iy < n; ++iy) {
      out.push_back({
          x_min + (x_max - x_min) * ix / (n - 1),
          y_min + (y_max - y_min) * iy / (n - 1), z});
    }
  }
  return out;
}

int nearest_index(const std::vector<Candidate> & cands, Vec2 p)
{
  int best = 0;
  double best_d = 1e9;
  for (int i = 0; i < static_cast<int>(cands.size()); ++i) {
    const double d = kakkoii_escape::distance(cands[i].xy(), p);
    if (d < best_d) {
      best_d = d;
      best = i;
    }
  }
  return best;
}

}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::NodeOptions node_options;
  node_options.automatically_declare_parameters_from_overrides(true);
  auto node = rclcpp::Node::make_shared("carry", node_options);
  auto log = node->get_logger();

  // MoveGroupInterface のデッドロックを防ぐため、spin を別スレッドで回す
  std::thread spin_thread([node]() {rclcpp::spin(node);});

  // ---------------------------------------------------------------- パラメータ
  const double loop_rate = param(node, "loop_rate", 20.0);
  const double hand_timeout = param(node, "hand_timeout", 0.4);
  const double min_command_interval = param(node, "min_command_interval", 0.4);
  const double planning_time = param(node, "planning_time", 0.5);
  const double velocity_min = param(node, "velocity_min", 0.2);
  const double velocity_max = param(node, "velocity_max", 0.6);
  const double velocity_idle = param(node, "velocity_idle", 0.2);
  const double roll = param(node, "roll", -180.0);
  const double pitch = param(node, "pitch", 0.0);
  const double yaw = param(node, "yaw", -90.0);

  // ピック・プレース（kakkoii_arm と同じ値）
  const double pick_x = param(node, "pick_x", 0.25);
  const double pick_y = param(node, "pick_y", 0.0);
  const double pick_z = param(node, "pick_z", 0.12);
  const double place_z = param(node, "place_z", 0.13);
  const double carry_z = param(node, "workspace.z", 0.30);
  const double clear_time = param(node, "clear_time", 1.0);
  const bool require_hand_before_pick = param(node, "require_hand_before_pick", true);

  // 色の決め方
  const std::string color_topic = param<std::string>(node, "color_topic", "/block_color");
  const std::vector<double> roi_v =
    param(node, "color.roi", std::vector<double>{0.0, 1.0, 0.0, 1.0});
  ImageRoi roi;
  if (roi_v.size() == 4) {
    roi = {roi_v[0], roi_v[1], roi_v[2], roi_v[3]};
  } else {
    RCLCPP_WARN(log, "color.roi は [u_min, u_max, v_min, v_max] の 4 つで書いてください。画像全体を使います");
  }
  ColorVote vote(
    param(node, "color.window", 1.0),
    static_cast<int>(param<int64_t>(node, "color.min_count", 10)),
    param(node, "color.min_ratio", 0.8));

  PlaceParams place_p;
  place_p.place_delay = param(node, "place.delay", place_p.place_delay);
  place_p.no_hand_timeout = param(node, "place.no_hand_timeout", place_p.no_hand_timeout);

  // 赤：逃げ方（escape.yaml の planner.* と同じ意味）
  PlannerParams pp;
  pp.danger_radius = param(node, "escape.danger_radius", pp.danger_radius);
  pp.alert_radius = param(node, "escape.alert_radius", pp.alert_radius);
  pp.approach_speed_threshold =
    param(node, "escape.approach_speed_threshold", pp.approach_speed_threshold);
  pp.closeness_threshold = param(node, "escape.closeness_threshold", pp.closeness_threshold);
  pp.lookahead = param(node, "escape.lookahead", pp.lookahead);
  pp.away_cap = param(node, "escape.away_cap", pp.away_cap);
  pp.w_away = param(node, "escape.w_away", pp.w_away);
  pp.w_travel = param(node, "escape.w_travel", pp.w_travel);
  pp.w_cross = param(node, "escape.w_cross", pp.w_cross);
  pp.switch_margin = param(node, "escape.switch_margin", pp.switch_margin);
  const EscapePlanner escape_planner(pp);
  const int escape_grid = static_cast<int>(param<int64_t>(node, "escape.grid", 3));

  // 青：追いかけ方（chase.yaml の chase.* と同じ意味）
  ChaseParams cp;
  cp.lookahead = param(node, "chase.lookahead", cp.lookahead);
  cp.switch_margin = param(node, "chase.switch_margin", cp.switch_margin);
  cp.full_speed_distance = param(node, "chase.full_speed_distance", cp.full_speed_distance);
  const ChasePlanner chase_planner(cp);
  const int chase_grid = static_cast<int>(param<int64_t>(node, "chase.grid", 5));

  // ---------------------------------------------------------------- MoveIt と候補
  auto arm = std::make_shared<MoveGroupInterface>(node, "arm");
  auto gripper = std::make_shared<MoveGroupInterface>(node, "gripper");
  arm->setPlanningTime(planning_time);
  arm->setMaxVelocityScalingFactor(velocity_idle);
  arm->setMaxAccelerationScalingFactor(velocity_idle);
  arm->setNamedTarget("home");
  arm->move();
  move_gripper(*gripper, GRIPPER_OPEN);

  // 赤用（3×3：四隅へ大きく逃げる）と青用（5×5：細かく付いていく）の候補を、起動時に IK を解いておく
  CandidateSet escape_set;
  CandidateSet chase_set;
  if (!escape_set.solve(node, *arm, make_grid(node, escape_grid), -1, roll, pitch, yaw) ||
    !chase_set.solve(node, *arm, make_grid(node, chase_grid), -1, roll, pitch, yaw))
  {
    rclcpp::shutdown();
    spin_thread.join();
    return 1;
  }

  // ---------------------------------------------------------------- 入力
  HandInput hand(node);

  // 受信件数（届いているかの確認用。待機中のログに出す）
  std::atomic<int> hand_msgs{0};
  std::atomic<int> color_msgs{0};
  std::atomic<int> color_msgs_in_roi{0};
  std::atomic<double> last_color_id{-1.0};
  auto hand_count_sub = node->create_subscription<geometry_msgs::msg::Point>(
    hand.topic(), 10, [&](const geometry_msgs::msg::Point::SharedPtr) {++hand_msgs;});

  std::mutex vote_mutex;
  auto color_sub = node->create_subscription<geometry_msgs::msg::Point>(
    color_topic, 10, [&](const geometry_msgs::msg::Point::SharedPtr msg) {
      ++color_msgs;
      last_color_id = msg->z;
      if (!roi.contains(msg->x, msg->y)) {
        return;  // ピック位置以外に映ったブロック（置いたブロックなど）は数えない
      }
      ++color_msgs_in_roi;
      std::lock_guard<std::mutex> lock(vote_mutex);
      vote.add(kakkoii_escape::color_from_id(msg->z), hand.now());
    });

  ArmMover mover(arm);
  rclcpp::WallRate rate(loop_rate);
  RCLCPP_INFO(
    log, "Ready! %s と %s を使います。赤は手から逃げ、青は手を追いかけます",
    hand.topic().c_str(), color_topic.c_str());

  while (rclcpp::ok()) {
    // ============================================================ [1] ブロックを待つ
    mover.stop();
    if (!move_to_xyz(*arm, pick_x, pick_y, carry_z, roll, pitch, yaw, velocity_idle)) {
      RCLCPP_WARN(log, "ピック位置の上へ動けませんでした。1 秒後にやり直します");
      std::this_thread::sleep_for(std::chrono::seconds(1));
      continue;
    }
    move_gripper(*gripper, GRIPPER_OPEN);
    {
      std::lock_guard<std::mutex> lock(vote_mutex);
      vote.reset();
    }
    RCLCPP_INFO(log, "[1] ピック位置にブロックを置いて、手を引っ込めてください");

    bool hand_came = !require_hand_before_pick;  // 人がブロックを置きに来たか
    double last_hand = hand.now();
    double last_log = hand.now();
    BlockColor color = BlockColor::kNone;
    while (rclcpp::ok()) {
      const double now = hand.now();
      if (hand.estimate(hand_timeout).valid) {
        hand_came = true;
        last_hand = now;
      }
      {
        std::lock_guard<std::mutex> lock(vote_mutex);
        color = vote.decide(now);
      }
      if (color != BlockColor::kNone && hand_came && now - last_hand > clear_time) {
        break;
      }
      if (now - last_log > 3.0) {
        // 直近 3 秒に届いた件数も出す（0 件ならトピックが carry まで来ていない）
        const int nh = hand_msgs.exchange(0);
        const int nc = color_msgs.exchange(0);
        const int nr = color_msgs_in_roi.exchange(0);
        RCLCPP_INFO(
          log, "    待機中（色: %s, 手が来た: %s）｜直近3秒の受信 手 %d 件, 色 %d 件（範囲内 %d 件）, 最後の色番号 %.1f",
          kakkoii_escape::color_name(color), hand_came ? "はい" : "まだ", nh, nc, nr,
          last_color_id.load());
        if (nh == 0) {
          RCLCPP_WARN(log, "    %s が届いていません（手の認識ノードが動いているか、手が映っているか確認）",
            hand.topic().c_str());
        }
        if (nc == 0) {
          RCLCPP_WARN(log, "    %s が届いていません（色の認識ノードが /block_color に出しているか確認）",
            color_topic.c_str());
        } else if (nr > 0 && color == BlockColor::kNone) {
          RCLCPP_WARN(log, "    色は届いていますが、1 秒に %ld 件未満か、赤と青が混ざっていて決まりません",
            static_cast<long>(param<int64_t>(node, "color.min_count", 10)));
        }
        last_log = now;
      }
      rate.sleep();
    }
    if (!rclcpp::ok()) {
      break;
    }

    // ============================================================ [2] つかむ
    RCLCPP_INFO(log, "[2] %sブロックをつかみます", kakkoii_escape::color_name(color));
    if (!move_to_xyz(*arm, pick_x, pick_y, pick_z, roll, pitch, yaw, velocity_idle)) {
      RCLCPP_WARN(log, "ピック位置へ下ろせませんでした。待機からやり直します");
      continue;
    }
    move_gripper(*gripper, GRIPPER_GRASP);
    move_to_xyz(*arm, pick_x, pick_y, carry_z, roll, pitch, yaw, velocity_idle);

    // ============================================================ [3] 運ぶ
    const bool is_red = (color == BlockColor::kRed);
    const CandidateSet & set = is_red ? escape_set : chase_set;
    const auto & cands = set.cands;
    RCLCPP_INFO(
      log, "[3] %s：手が近づいたら%s", kakkoii_escape::color_name(color),
      is_red ? "逃げます" : "追いかけます");

    int current_index = nearest_index(cands, {pick_x, pick_y});
    int goal_index = -1;
    double last_command = -1e9;
    PlaceTimer timer(place_p);
    timer.start(hand.now());

    auto command = [&](int index, double velocity, const char * why) {
        RCLCPP_INFO(
          log, "    %s → 候補 %d (%.3f, %.3f) 速度 %.2f", why, index,
          cands[index].x, cands[index].y, velocity);
        mover.start(set.joints[index], velocity);
        goal_index = index;
        current_index = -1;
        last_command = hand.now();
      };

    while (rclcpp::ok()) {
      const double now = hand.now();
      const HandEstimate h = hand.estimate(hand_timeout);
      timer.update(h.valid, now);

      // 動き終わったら、着いた候補を「今いる場所」にする
      if (!mover.moving() && goal_index >= 0) {
        current_index = mover.succeeded() ? goal_index : -1;
        goal_index = -1;
      }

      // 止まっていて、手が引っ込んでから時間がたったら置く
      if (!mover.moving() && timer.should_place(now)) {
        break;
      }

      Vec2 arm_xy;
      if (current_index >= 0) {
        arm_xy = cands[current_index].xy();
      } else {
        const auto pose = arm->getCurrentPose().pose.position;
        arm_xy = {pose.x, pose.y};
      }
      const bool can_command = now - last_command > min_command_interval;

      if (h.valid && is_red) {
        // ---- 赤：escape_node と同じ判断で逃げる
        const double vel =
          velocity_min + (velocity_max - velocity_min) * escape_planner.urgency(h, arm_xy);
        if (mover.moving()) {
          if (can_command && goal_index >= 0 &&
            escape_planner.goal_compromised(cands[goal_index], h))
          {
            const int next = escape_planner.choose(cands, h, arm_xy, -1);
            if (next != goal_index) {
              command(next, vel, "先回りされた");
            }
          }
        } else if (can_command && escape_planner.is_threat(h, arm_xy)) {
          const int next = escape_planner.choose(cands, h, arm_xy, current_index);
          if (next != current_index) {
            command(next, vel, "手が接近、逃げる");
          }
        }
      } else if (h.valid) {
        // ---- 青：chase_node と同じ判断で追いかける
        const double vel =
          velocity_min + (velocity_max - velocity_min) * chase_planner.urgency(h, arm_xy);
        const int base = mover.moving() ? goal_index : current_index;
        const int next = chase_planner.choose(cands, h, base);
        if (next != base && can_command) {
          command(next, vel, mover.moving() ? "手が動いたので行き先変更" : "手を追いかける");
        }
      }

      rate.sleep();
    }
    if (!rclcpp::ok()) {
      break;
    }

    // ============================================================ [4] 置く
    mover.stop();
    Vec2 place_xy;
    if (current_index >= 0) {
      place_xy = cands[current_index].xy();
    } else {
      const auto pose = arm->getCurrentPose().pose.position;
      place_xy = {pose.x, pose.y};
    }
    RCLCPP_INFO(
      log, "[4] %s（%.3f, %.3f）に置きます",
      timer.hand_seen() ? "手が引っ込んだので" : "手が来ないので", place_xy.x, place_xy.y);
    if (move_to_xyz(*arm, place_xy.x, place_xy.y, place_z, roll, pitch, yaw, velocity_idle)) {
      move_gripper(*gripper, GRIPPER_OPEN);
    } else {
      RCLCPP_WARN(log, "下ろせなかったので、ピック位置に戻して置きます");
      move_to_xyz(*arm, pick_x, pick_y, carry_z, roll, pitch, yaw, velocity_idle);
      move_to_xyz(*arm, pick_x, pick_y, place_z, roll, pitch, yaw, velocity_idle);
      move_gripper(*gripper, GRIPPER_OPEN);
      place_xy = {pick_x, pick_y};
    }
    move_to_xyz(*arm, place_xy.x, place_xy.y, carry_z, roll, pitch, yaw, velocity_idle);
  }

  mover.stop();
  rclcpp::shutdown();
  spin_thread.join();
  return 0;
}
