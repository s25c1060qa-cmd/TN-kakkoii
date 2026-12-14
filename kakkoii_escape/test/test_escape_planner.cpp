// SPDX-FileCopyrightText: 2026 Keishi Yonezawa
// SPDX-License-Identifier: Apache-2.0

// 逃げ先の決め方の単体テスト（colcon test --packages-select kakkoii_escape）

#include <gtest/gtest.h>

#include <vector>

#include "kakkoii_escape/escape_planner.hpp"

using kakkoii_escape::Candidate;
using kakkoii_escape::EscapePlanner;
using kakkoii_escape::HandEstimate;
using kakkoii_escape::HandFilter;
using kakkoii_escape::ImageToRobot;
using kakkoii_escape::Vec2;

namespace
{
// 3x3 の候補（kakkoii_arm の置き位置と同じ範囲）
std::vector<Candidate> grid()
{
  std::vector<Candidate> c;
  for (double x : {0.15, 0.25, 0.35}) {
    for (double y : {-0.13, 0.0, 0.13}) {
      c.push_back({x, y, 0.25});
    }
  }
  return c;
}

HandEstimate hand(double x, double y, double vx = 0.0, double vy = 0.0)
{
  HandEstimate h;
  h.valid = true;
  h.pos = {x, y};
  h.vel = {vx, vy};
  return h;
}
}  // namespace

TEST(EscapePlanner, NoHandNoThreat)
{
  EscapePlanner p;
  HandEstimate h;  // valid = false
  EXPECT_FALSE(p.is_threat(h, {0.25, 0.0}));
}

TEST(EscapePlanner, CloseHandIsThreat)
{
  EscapePlanner p;
  EXPECT_TRUE(p.is_threat(hand(0.30, 0.0), {0.25, 0.0}));
  EXPECT_FALSE(p.is_threat(hand(0.60, 0.40), {0.25, 0.0}));
}

TEST(EscapePlanner, ApproachingHandIsThreat)
{
  EscapePlanner p;
  // 0.18 m 先で止まっている手は無視、こちらへ向かってくる手には反応
  EXPECT_FALSE(p.is_threat(hand(0.25, 0.18), {0.25, 0.0}));
  EXPECT_TRUE(p.is_threat(hand(0.25, 0.20, 0.0, -0.15), {0.25, 0.0}));
  // 遠ざかっていく手には反応しない
  EXPECT_FALSE(p.is_threat(hand(0.25, 0.20, 0.0, 0.3), {0.25, 0.0}));
}

TEST(EscapePlanner, EscapesToOppositeSide)
{
  EscapePlanner p;
  const auto c = grid();
  // 中央にいて、手が +y 側（画像の左）から来たら -y 側へ逃げる
  const int i = p.choose(c, hand(0.25, 0.12), {0.25, 0.0});
  EXPECT_LT(c[i].y, 0.0);
  // 手が奥（x 大）から来たら手前へ
  const int j = p.choose(c, hand(0.38, 0.0), {0.25, 0.0});
  EXPECT_LT(c[j].x, 0.25);
}

TEST(EscapePlanner, DoesNotCrossThroughHand)
{
  EscapePlanner p;
  const auto c = grid();
  // 右手前の角 (0.15, -0.13) にいて、手が中央 (0.25, -0.05) にいる。
  // 一番遠いのは反対の角 (0.35, 0.13) だが、手の真横を通るので選ばない
  const int i = p.choose(c, hand(0.25, -0.05), {0.15, -0.13});
  EXPECT_FALSE(c[i].x == 0.35 && c[i].y == 0.13);
}

TEST(EscapePlanner, Hysteresis)
{
  EscapePlanner p;
  const auto c = grid();
  const Vec2 from{0.25, 0.0};
  const auto h = hand(0.25, 0.12);
  const int best = p.choose(c, h, from);
  // 今の目標が best とほぼ同点なら乗り換えない
  EXPECT_EQ(p.choose(c, h, from, best), best);
}

TEST(EscapePlanner, Prediction)
{
  EscapePlanner p;
  // 手は (0.25, 0.30) にいるが、速く -y へ動いているので予測位置はアームのすぐそば
  EXPECT_TRUE(p.is_threat(hand(0.25, 0.30, 0.0, -0.6), {0.25, 0.0}));
}

TEST(HandFilter, VelocityFromMotion)
{
  HandFilter f(1.0, 1.0);  // フィルタなし
  f.update({0.25, 0.20}, 0.0, 0.0);
  f.update({0.25, 0.18}, 0.0, 0.1);
  const auto h = f.estimate(0.1, 0.4);
  EXPECT_TRUE(h.valid);
  EXPECT_NEAR(h.vel.y, -0.2, 1e-9);
  EXPECT_FALSE(f.estimate(1.0, 0.4).valid);
}

TEST(ImageToRobot, Corners)
{
  ImageToRobot m;
  const Vec2 top_left = m(0.0, 0.0);
  EXPECT_DOUBLE_EQ(top_left.x, m.x_at_top);
  EXPECT_DOUBLE_EQ(top_left.y, m.y_at_left);
  const Vec2 bottom_right = m(1.0, 1.0);
  EXPECT_DOUBLE_EQ(bottom_right.x, m.x_at_bottom);
  EXPECT_DOUBLE_EQ(bottom_right.y, m.y_at_right);
}

// ---------------------------------------------------------------- 追いかける
using kakkoii_escape::ChasePlanner;

TEST(ChasePlanner, GoesToNearestCandidate)
{
  ChasePlanner p;
  const auto c = grid();
  const int i = p.choose(c, hand(0.34, 0.12));
  EXPECT_DOUBLE_EQ(c[i].x, 0.35);
  EXPECT_DOUBLE_EQ(c[i].y, 0.13);
}

TEST(ChasePlanner, StaysInsideWorkspace)
{
  ChasePlanner p;
  const auto c = grid();
  // 手が範囲の外（遠く左奥）にいても、範囲の端の角で待つ
  const int i = p.choose(c, hand(0.80, 0.60));
  EXPECT_DOUBLE_EQ(c[i].x, 0.35);
  EXPECT_DOUBLE_EQ(c[i].y, 0.13);
}

TEST(ChasePlanner, LeadsMovingHand)
{
  ChasePlanner p;
  const auto c = grid();
  // 手は中央だが +y へ速く動いている → 先回りして +y 側へ
  const int i = p.choose(c, hand(0.25, 0.05, 0.0, 0.4));
  EXPECT_DOUBLE_EQ(c[i].y, 0.13);
}

TEST(ChasePlanner, Hysteresis)
{
  ChasePlanner p;
  const auto c = grid();
  // 中央 (index 4) を目指している途中、手がわずかにずれただけなら乗り換えない
  EXPECT_EQ(p.choose(c, hand(0.25, 0.07), 4), 4);  // 0.13 側の方が 1cm 近いが乗り換えない
}

TEST(ChasePlanner, FasterWhenFar)
{
  ChasePlanner p;
  EXPECT_LT(p.urgency(hand(0.26, 0.0), {0.25, 0.0}), p.urgency(hand(0.35, 0.13), {0.15, -0.13}));
}
