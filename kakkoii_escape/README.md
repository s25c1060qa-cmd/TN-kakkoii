# kakkoii_escape

手の動きに合わせて CRANE-X7 を動かすノードが 2 つ入っています。

| ノード | 動き | 設定 | 起動 |
|---|---|---|---|
| `escape` | 手が近づいてくると、**できるだけ遠くへ逃げ回る** | `config/escape.yaml` | `ros2 launch kakkoii_escape escape.launch.py` |
| `chase` | 手を**追いかけて、手の真上へ動き続ける** | `config/chase.yaml` | `ros2 launch kakkoii_escape chase.launch.py` |

どちらも範囲は x 0.15〜0.35, y −0.13〜0.13、高さ 0.30、初期位置は (0.25, 0.00) です。
同時に 2 つ起動するとアームの取り合いになるので、どちらか片方だけ起動してください。
アームの動かし方は `kakkoii_arm`（crane_x7_examples の pick_and_place が元）と同じく MoveGroupInterface を使っています。

## しくみ

```
カメラ ─▶ kakkoii_hand_detector ─ /hand_state ─▶ kakkoii_escape ─▶ MoveIt 2 ─▶ CRANE-X7
                                 (手の中心・大きさ)   どこへ逃げるか決めて動く
```

1. **手の位置をロボット座標に直す**：画像の正規化座標を、yaml の `image.*` で直線的に x, y [m] へ対応させる
2. **手の動きを予測する**：位置をローパスフィルタで滑らかにし、速度を出して `lookahead` 秒先の位置を予測
3. **逃げるか決める**（どれか 1 つでも当てはまれば逃げる）
   - 手（今の位置か予測位置）が `danger_radius` より近い
   - `alert_radius` の中で、手がアームに向かって `approach_speed_threshold` 以上の速さで来ている
   - `alert_radius` の中で、手が大きく映っている（カメラ＝アームに近い）
4. **逃げ先を選ぶ**：yaml の逃げ先候補それぞれに点数を付け、一番高い候補へ移動する
   - 手から遠いほど ＋（`w_away`）
   - 移動距離が長いほど −（`w_travel`、すばやく逃げるため）
   - 移動経路が手の横をすり抜けるほど −（`w_cross`）
   - 今の目標より `switch_margin` 以上良くなければ乗り換えない（ふらつき防止）
5. **移動中も見張る**：手が行き先に先回りしたら、その場で止めて別の候補へ向かう
6. **手が近いほど速く**動く（`velocity_min`〜`velocity_max`）。`idle_timeout` 秒手がいなければ待機位置へゆっくり戻る

逃げ先候補は起動時に全部 IK（逆運動学）を解いて関節角を覚えておきます。
実行中は関節角を指定するだけなので計画が速く、届かない候補は起動時に警告が出て使われません。

## chase（追いかける）のしくみ

1. 手の位置・速度を escape と同じ方法で求め、`chase.lookahead` 秒先の位置を狙う（先回り）
2. 範囲内の 5×5 の格子点（約 5cm 間隔）のうち、狙う位置に一番近い点へ移動する
   - 手が範囲の外に出たら、範囲の端（手に一番近い点）で待つ
   - 今の目標より `chase.switch_margin` 以上近い点でなければ乗り換えない（ふらつき防止）
3. 移動中に手が動いたら行き先を変える。ただし `min_command_interval` 秒に 1 回まで（止まっては動くのを繰り返さないため）
4. 手から離れているほど速く動く（`velocity_min`〜`velocity_max`）。手がいなくなったら待機位置へ戻る

escape は 3×3、chase は 5×5 にしているのは、シミュレーションで比べた結果です。
逃げるときは四隅へ大きく跳ぶ方が距離を保てて、追いかけるときは細かい方がぴったり付いていけました（平均のずれ 4.3cm → 2.5cm）。

## 入出力トピック

| 種類 | トピック名 | 型 | 内容 |
|---|---|---|---|
| Subscribe | `/hand_state` | `geometry_msgs/msg/Point` | `x`, `y` = 手のひらの中心（画像の正規化座標 0.0〜1.0、左上が原点）、`z` = 手の大きさ |

`/hand_state` は `kakkoii_hand_detector` が `/target_point` と一緒に配信します。

## 主なパラメータ（`config/escape.yaml`）

| 名前 | 既定値 | 内容 |
|---|---|---|
| `candidates` | x 0.15〜0.35, y −0.13〜0.13, 高さ 0.30 の 3×3 | 逃げ先候補 `[x, y, z, x, y, z, ...]` [m]。**無理なく動ける座標をここに並べる** |
| `rest_index` | `4` | 初期位置・手がいないときに戻る候補の番号（4 = x 0.25, y 0.0） |
| `image.x_at_top` など | － | 画像の上下左右の端がロボットの何 m に当たるか（要キャリブレーション） |
| `scale_far` / `scale_near` | `0.10` / `0.30` | 手の大きさ → 近さの変換 |
| `planner.danger_radius` | `0.12` | 手がこれより近いと即逃げる [m] |
| `planner.alert_radius` | `0.22` | この中で手が迫ってきたら逃げる [m] |
| `velocity_min` / `velocity_max` | `0.3` / `0.8` | 逃げる速さ（MoveIt の速度スケール） |

小数のパラメータは `0.0` のように**必ず小数点を付けて**書いてください（付けないと整数扱いになり型エラー）。

## 起動例

Gazebo の場合：

```bash
# ターミナル1
ros2 launch crane_x7_gazebo crane_x7_with_table.launch.py
# ターミナル2
ros2 launch kakkoii_escape escape.launch.py use_sim_time:=true
# ターミナル3
ros2 run kakkoii_hand_detector hand_detector
```

追いかける方は `ros2 launch kakkoii_escape chase.launch.py use_sim_time:=true` に替えるだけです。

カメラなしで試す（アームの正面中央あたりに手を出したことにする）：

```bash
ros2 topic pub -r 20 /hand_state geometry_msgs/msg/Point "{x: 0.5, y: 0.45, z: 0.2}"
```

## キャリブレーション

1. `ros2 topic echo /hand_state` を表示したまま、ロボットの手先の真下（例：x=0.25, y=0.0）に手を置いて `x`, `y` を読む
2. 別の点（例：x=0.35, y=0.13）でも同じように読む
3. 2 点から、画像の端が何 m に当たるかを計算して `image.*` に書く
4. 手を遠く・近くにかざして `z` を読み、`scale_far` / `scale_near` を決める

## テスト

逃げ先・追いかけ先の決め方（ROS 非依存の `include/kakkoii_escape/escape_planner.hpp`）は単体テストがあります。共通の ROS / MoveIt 部品は `arm_common.hpp` にまとめています。

```bash
colcon build --packages-select kakkoii_escape
colcon test --packages-select kakkoii_escape --event-handlers console_direct+
```

## 注意

- chase は手の真上（高さ 0.30）へ来るので、手を持ち上げるとアームに当たります。手は机の上を動かしてください

- 実機では最初は `velocity_max` を低め（0.3〜0.5）にし、手を素早く入れすぎないでください
- 手は画像上の 2 次元位置で判断しているので、カメラの真上からの映像のほうが距離の判断が正確になります

## ライセンス

© 2026 米澤慧師

このパッケージは [Apache License 2.0](./LICENSE) のもとで公開されています。

本パッケージは、RT Corporation が公開する [crane_x7_ros](https://github.com/rt-net/crane_x7_ros/tree/ros2) の [pick_and_place.cpp](https://github.com/rt-net/crane_x7_ros/blob/ros2/crane_x7_examples/src/pick_and_place.cpp)（`src/`、`include/kakkoii_escape/arm_common.hpp`）と [example.launch.py](https://github.com/rt-net/crane_x7_ros/blob/ros2/crane_x7_examples/launch/example.launch.py)（`launch/`） を改変したコードを含みます（Copyright 2020 RT Corporation, Apache License 2.0）。
