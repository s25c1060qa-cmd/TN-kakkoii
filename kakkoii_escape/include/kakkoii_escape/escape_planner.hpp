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
// 「手からどこへ逃げるか」を決める計算部分。
// ROS にも MoveIt にも依存しないので、単体テストやシミュレーションでそのまま試せる。
// 座標はすべてロボット基準（base_link）の x, y [m]。

#ifndef KAKKOII_ESCAPE__ESCAPE_PLANNER_HPP_
#define KAKKOII_ESCAPE__ESCAPE_PLANNER_HPP_

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

namespace kakkoii_escape
{

// ---------------------------------------------------------------- 2次元ベクトル
struct Vec2
{
  double x{0.0};
  double y{0.0};
};

inline Vec2 operator+(Vec2 a, Vec2 b) {return {a.x + b.x, a.y + b.y};}
inline Vec2 operator-(Vec2 a, Vec2 b) {return {a.x - b.x, a.y - b.y};}
inline Vec2 operator*(Vec2 a, double k) {return {a.x * k, a.y * k};}
inline double dot(Vec2 a, Vec2 b) {return a.x * b.x + a.y * b.y;}
inline double norm(Vec2 a) {return std::hypot(a.x, a.y);}
inline double distance(Vec2 a, Vec2 b) {return norm(a - b);}

// 点 p と線分 ab の最短距離（アームの移動経路が手のそばを通るかを調べる）
inline double point_segment_distance(Vec2 p, Vec2 a, Vec2 b)
{
  const Vec2 ab = b - a;
  const double len2 = dot(ab, ab);
  if (len2 < 1e-12) {
    return distance(p, a);
  }
  const double t = std::clamp(dot(p - a, ab) / len2, 0.0, 1.0);
  return distance(p, a + ab * t);
}

// ---------------------------------------------------------------- 逃げ先の候補
struct Candidate
{
  double x{0.0};
  double y{0.0};
  double z{0.0};
  Vec2 xy() const {return {x, y};}
};

// ---------------------------------------------------------------- 手の状態
struct HandEstimate
{
  bool valid{false};     // 最近手が見えているか
  Vec2 pos;              // 手の位置 [m]
  Vec2 vel;              // 手の速度 [m/s]
  double closeness{0.0}; // 手の大きさから見た近さ 0.0(遠い)〜1.0(近い)
};

// カメラから来る手の位置はガタつくので、ローパスフィルタで滑らかにし、速度も出す
class HandFilter
{
public:
  HandFilter(double pos_alpha = 0.5, double vel_alpha = 0.3, double max_speed = 1.5)
  : pos_alpha_(pos_alpha), vel_alpha_(vel_alpha), max_speed_(max_speed) {}

  void reset() {initialized_ = false;}

  // p: 手の位置 [m], closeness: 0〜1, t: 時刻 [s]
  void update(Vec2 p, double closeness, double t)
  {
    if (!initialized_ || t - last_t_ > 0.5) {
      // 初回 or しばらく見えていなかった → 速度 0 からやり直す
      pos_ = p;
      vel_ = {0.0, 0.0};
      closeness_ = closeness;
      last_t_ = t;
      initialized_ = true;
      return;
    }
    const double dt = t - last_t_;
    if (dt <= 1e-4) {
      return;
    }
    const Vec2 new_pos = pos_ * (1.0 - pos_alpha_) + p * pos_alpha_;
    Vec2 raw_vel = (new_pos - pos_) * (1.0 / dt);
    const double speed = norm(raw_vel);
    if (speed > max_speed_) {
      raw_vel = raw_vel * (max_speed_ / speed);  // 誤検出で吹っ飛んだ値を抑える
    }
    vel_ = vel_ * (1.0 - vel_alpha_) + raw_vel * vel_alpha_;
    pos_ = new_pos;
    closeness_ = closeness_ * (1.0 - pos_alpha_) + closeness * pos_alpha_;
    last_t_ = t;
  }

  // timeout [s] より長く更新がなければ「手はいない」とみなす
  HandEstimate estimate(double now, double timeout) const
  {
    HandEstimate h;
    h.valid = initialized_ && (now - last_t_) < timeout;
    h.pos = pos_;
    h.vel = vel_;
    h.closeness = closeness_;
    return h;
  }

private:
  double pos_alpha_;
  double vel_alpha_;
  double max_speed_;
  bool initialized_{false};
  double last_t_{0.0};
  Vec2 pos_;
  Vec2 vel_;
  double closeness_{0.0};
};

// ---------------------------------------------------------------- 逃げ先の決め方
struct PlannerParams
{
  double danger_radius{0.12};             // [m] 手がこれより近ければ即逃げる
  double alert_radius{0.22};              // [m] この中で手が迫ってきたら逃げる
  double approach_speed_threshold{0.05};  // [m/s] アームに向かう手の速さがこれ以上なら「迫ってきた」
  double closeness_threshold{0.7};        // 手の大きさ由来の近さがこれ以上なら「迫ってきた」
  double lookahead{0.4};                  // [s] 何秒先の手の位置を予測するか
  double away_cap{0.35};                  // [m] これ以上離れても点数は増やさない
  double w_away{1.0};                     // 手から離れているほど高得点
  double w_travel{0.3};                   // 移動距離が長いほど減点（すばやく逃げたい）
  double w_cross{1.5};                    // 手のそばを横切る経路を減点
  double switch_margin{0.03};             // 今の目標よりこれ以上良くないと乗り換えない（ふらつき防止）
};

class EscapePlanner
{
public:
  explicit EscapePlanner(PlannerParams p = PlannerParams()) : p_(p) {}

  const PlannerParams & params() const {return p_;}

  // lookahead 秒後の手の位置
  Vec2 predict(const HandEstimate & h) const {return h.pos + h.vel * p_.lookahead;}

  // 点 q と手の距離（今の位置と予測位置の近い方）
  double hand_distance(const HandEstimate & h, Vec2 q) const
  {
    return std::min(distance(h.pos, q), distance(predict(h), q));
  }

  // 手がアームに向かってくる速さ [m/s]（遠ざかっているときは負）
  double approach_speed(const HandEstimate & h, Vec2 arm) const
  {
    const Vec2 d = arm - h.pos;
    const double n = norm(d);
    if (n < 1e-6) {
      return norm(h.vel);
    }
    return dot(h.vel, d * (1.0 / n));
  }

  // 逃げるべき状況か
  bool is_threat(const HandEstimate & h, Vec2 arm) const
  {
    if (!h.valid) {
      return false;
    }
    const double d = hand_distance(h, arm);
    if (d < p_.danger_radius) {
      return true;
    }
    if (d < p_.alert_radius) {
      if (approach_speed(h, arm) > p_.approach_speed_threshold) {
        return true;
      }
      if (h.closeness > p_.closeness_threshold) {
        return true;
      }
    }
    return false;
  }

  // どれくらい急ぐか 0.0〜1.0（手が近いほど 1 に近づく）
  double urgency(const HandEstimate & h, Vec2 arm) const
  {
    if (!h.valid) {
      return 0.0;
    }
    const double d = hand_distance(h, arm);
    const double near = p_.danger_radius * 0.5;
    const double u = 1.0 - (d - near) / std::max(p_.alert_radius - near, 1e-6);
    return std::clamp(u, 0.0, 1.0);
  }

  // 候補 c の点数（from: 今のアームの位置）
  double score(const Candidate & c, const HandEstimate & h, Vec2 from) const
  {
    const Vec2 q = c.xy();
    const double away = std::min(hand_distance(h, q), p_.away_cap);
    const double travel = distance(from, q);

    // 経路が「今いる場所より手に近づく」ほど減点（手の横をすり抜ける動きを避ける）
    const double d_now = std::min(hand_distance(h, from), p_.danger_radius);
    const double d_path = std::min(
      point_segment_distance(h.pos, from, q),
      point_segment_distance(predict(h), from, q));
    const double cross = std::max(0.0, d_now - d_path) / p_.danger_radius;

    return p_.w_away * away - p_.w_travel * travel - p_.w_cross * cross;
  }

  // 一番良い候補の番号を返す。current（今の目標, なければ -1）より十分良くなければ current のまま
  int choose(
    const std::vector<Candidate> & cands, const HandEstimate & h, Vec2 from,
    int current = -1) const
  {
    int best = -1;
    double best_score = -std::numeric_limits<double>::infinity();
    for (int i = 0; i < static_cast<int>(cands.size()); ++i) {
      const double s = score(cands[i], h, from);
      if (s > best_score) {
        best_score = s;
        best = i;
      }
    }
    if (current >= 0 && current < static_cast<int>(cands.size()) && best != current) {
      if (best_score < score(cands[current], h, from) + p_.switch_margin) {
        return current;
      }
    }
    return best;
  }

  // 向かっている目標に手が先回りしてきたか（移動中に目標を変えるかの判断）
  bool goal_compromised(const Candidate & goal, const HandEstimate & h) const
  {
    return h.valid && hand_distance(h, goal.xy()) < p_.danger_radius;
  }

private:
  PlannerParams p_;
};

// ---------------------------------------------------------------- 追いかけ先の決め方
struct ChaseParams
{
  double lookahead{0.3};    // [s] 何秒先の手の位置を狙うか（先回り）
  double switch_margin{0.03};  // [m] 今の目標よりこれ以上手に近い候補でないと乗り換えない
  double full_speed_distance{0.20};  // [m] 手との距離がこれ以上なら最高速
};

class ChasePlanner
{
public:
  explicit ChasePlanner(ChaseParams p = ChaseParams()) : p_(p) {}

  const ChaseParams & params() const {return p_;}

  // 狙う位置（lookahead 秒後の手の位置）
  Vec2 aim(const HandEstimate & h) const {return h.pos + h.vel * p_.lookahead;}

  // 狙う位置に一番近い候補の番号。current（今の目標, なければ -1）より十分近くなければ current のまま
  // 手が範囲の外にいても、範囲内で一番近い候補（＝範囲の端）が選ばれる
  int choose(const std::vector<Candidate> & cands, const HandEstimate & h, int current = -1) const
  {
    const Vec2 target = aim(h);
    int best = -1;
    double best_d = std::numeric_limits<double>::infinity();
    for (int i = 0; i < static_cast<int>(cands.size()); ++i) {
      const double d = distance(cands[i].xy(), target);
      if (d < best_d) {
        best_d = d;
        best = i;
      }
    }
    if (current >= 0 && current < static_cast<int>(cands.size()) && best != current) {
      if (distance(cands[current].xy(), target) < best_d + p_.switch_margin) {
        return current;
      }
    }
    return best;
  }

  // どれくらい急ぐか 0.0〜1.0（手が遠いほど速く追いつきに行く）
  double urgency(const HandEstimate & h, Vec2 arm) const
  {
    return std::clamp(distance(aim(h), arm) / std::max(p_.full_speed_distance, 1e-6), 0.0, 1.0);
  }

private:
  ChaseParams p_;
};

// ---------------------------------------------------------------- 画像 → ロボット座標
// 画像の正規化座標 (u, v)（0〜1、左上が原点）を、ロボット基準の x, y [m] に直線で対応させる。
// 画像の上端が x_at_top、下端が x_at_bottom、左端が y_at_left、右端が y_at_right。
struct ImageToRobot
{
  double x_at_top{0.45};
  double x_at_bottom{0.10};
  double y_at_left{0.25};
  double y_at_right{-0.25};

  Vec2 operator()(double u, double v) const
  {
    return {
      x_at_top + (x_at_bottom - x_at_top) * v,
      y_at_left + (y_at_right - y_at_left) * u};
  }
};

}  // namespace kakkoii_escape

#endif  // KAKKOII_ESCAPE__ESCAPE_PLANNER_HPP_
