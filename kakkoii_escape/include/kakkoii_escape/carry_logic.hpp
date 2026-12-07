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
// carry（ブロックを持って、赤は手から逃げる・青は手を追いかける）の判断部分。
// ROS にも MoveIt にも依存しないので、単体テストでそのまま試せる。
//  - BlockColor / color_from_id : 色検出ノードの番号（1 = 赤, 2 = 青）を色に直す
//  - ImageRoi                   : 画像のどの範囲に映ったブロックを「ピック位置のブロック」とみなすか
//  - ColorVote                  : 直近の検出結果を多数決して、色を 1 つに決める（ちらつき対策）
//  - PlaceTimer                 : 持っているブロックをいつ置くか決める

#ifndef KAKKOII_ESCAPE__CARRY_LOGIC_HPP_
#define KAKKOII_ESCAPE__CARRY_LOGIC_HPP_

#include <cmath>
#include <deque>
#include <utility>

namespace kakkoii_escape
{

// ---------------------------------------------------------------- ブロックの色
enum class BlockColor
{
  kNone = 0,
  kRed = 1,
  kBlue = 2,
};

// color_mediapipe_publisher_realsense が z に入れる番号（1.0 = 赤, 2.0 = 青）を色に直す
inline BlockColor color_from_id(double id)
{
  const long n = std::lround(id);
  if (n == 1) {
    return BlockColor::kRed;
  }
  if (n == 2) {
    return BlockColor::kBlue;
  }
  return BlockColor::kNone;
}

inline const char * color_name(BlockColor c)
{
  switch (c) {
    case BlockColor::kRed: return "赤";
    case BlockColor::kBlue: return "青";
    default: return "なし";
  }
}

// ---------------------------------------------------------------- 画像上の範囲
// 画像の正規化座標（0.0〜1.0、左上が原点）で、ピック位置のあたりを囲む四角形。
// 置いたあとのブロックや、つかんでいるブロックの色を拾わないようにするために使う。
struct ImageRoi
{
  double u_min{0.0};
  double u_max{1.0};
  double v_min{0.0};
  double v_max{1.0};

  bool contains(double u, double v) const
  {
    return u_min <= u && u <= u_max && v_min <= v && v <= v_max;
  }
};

// ---------------------------------------------------------------- 色の多数決
// 直近 window 秒の検出のうち、同じ色が min_ratio 以上で、検出が min_count 回以上あれば、その色に決める
class ColorVote
{
public:
  ColorVote(double window = 1.0, int min_count = 10, double min_ratio = 0.8)
  : window_(window), min_count_(min_count), min_ratio_(min_ratio) {}

  void reset() {samples_.clear();}

  void add(BlockColor c, double t)
  {
    if (c == BlockColor::kNone) {
      return;
    }
    samples_.emplace_back(t, c);
    trim(t);
  }

  BlockColor decide(double now)
  {
    trim(now);
    int red = 0;
    int blue = 0;
    for (const auto & s : samples_) {
      if (s.second == BlockColor::kRed) {
        ++red;
      } else if (s.second == BlockColor::kBlue) {
        ++blue;
      }
    }
    const int total = red + blue;
    if (total < min_count_) {
      return BlockColor::kNone;
    }
    if (red >= min_ratio_ * total) {
      return BlockColor::kRed;
    }
    if (blue >= min_ratio_ * total) {
      return BlockColor::kBlue;
    }
    return BlockColor::kNone;  // 赤と青が混ざっている → まだ決めない
  }

  int count() const {return static_cast<int>(samples_.size());}

private:
  void trim(double now)
  {
    while (!samples_.empty() && now - samples_.front().first > window_) {
      samples_.pop_front();
    }
  }

  double window_;
  int min_count_;
  double min_ratio_;
  std::deque<std::pair<double, BlockColor>> samples_;
};

// ---------------------------------------------------------------- いつ置くか
// 運んでいる途中で手が一度見えて、そのあと手が place_delay 秒見えなければ置く
// （赤：手が去った＝逃げ切った場所に置く / 青：手が引っ込んだ＝手のあった場所に置く）。
// 手が一度も来ないまま no_hand_timeout 秒たったら、その場に置く。
struct PlaceParams
{
  double place_delay{3.0};
  double no_hand_timeout{20.0};
};

class PlaceTimer
{
public:
  explicit PlaceTimer(PlaceParams p = PlaceParams()) : p_(p) {}

  void start(double t)
  {
    start_ = t;
    last_seen_ = t;
    seen_ = false;
  }

  void update(bool hand_valid, double t)
  {
    if (hand_valid) {
      seen_ = true;
      last_seen_ = t;
    }
  }

  bool should_place(double t) const
  {
    if (seen_) {
      return t - last_seen_ >= p_.place_delay;
    }
    return t - start_ >= p_.no_hand_timeout;
  }

  bool hand_seen() const {return seen_;}

private:
  PlaceParams p_;
  double start_{0.0};
  double last_seen_{0.0};
  bool seen_{false};
};

}  // namespace kakkoii_escape

#endif  // KAKKOII_ESCAPE__CARRY_LOGIC_HPP_
