# Nav2 パラメータ 変更メモ

対象ファイル：`src/navigation2/nav2_bringup/params/nav2_params.yaml`（ROS 2 Humble）
確認日：2026-12-16（12/15 23:31 時点のファイルの内容をもとに確認）

見つかった問題と、直し方の方針をまとめる。
1〜4 は「調整」ではなく「設定ミスの修正」なので、まとめて直してよい。
5 以降の細かい調整は、1つずつ変えて試す。

---

## 1. local_costmap の `plugins` が2行ある

```yaml
local_costmap:
  local_costmap:
    ros__parameters:
      plugins: ["voxel_layer", "inflation_layer"]
      plugins: ["static_layer"]
```

- 同じキーが2回あると、片方しか使われない（普通は後の行が有効）。
- **方針：上の行（voxel_layer, inflation_layer）をコメントアウトする。**
  ローカルコストマップは static_layer だけを使う自作の設定とのこと（12/16 確認）。

```yaml
      # plugins: ["voxel_layer", "inflation_layer"]
      plugins: ["static_layer"]
```

- 注意：この設定だと、ローカルコストマップには
  - LiDAR で見た「その場の障害物」（voxel_layer）が入らない
  - 壁のまわりの「危ない範囲」（inflation_layer）も入らない
  RPP の衝突判定（`use_collision_detection`）はローカルコストマップを見るので、
  地図にない障害物（置いたゴミ、人など）は避けられない。
  必要になったら inflation_layer だけ足すことを検討する。

## 2. global_costmap のロボットの大きさが 0.01 m

| パラメータ | 今の値 | 直す値（目安） |
| --- | --- | --- |
| `robot_radius` | 0.01 | 0.18（local_costmap とそろえる） |
| `inflation_layer.inflation_radius` | 0.1 | 0.3〜0.5 |
| `inflation_layer.cost_scaling_factor` | 3.0 | 2〜3 |

- 0.01 だとロボットを「ほぼ点」として道を計画するので、壁ぎりぎりの道が引かれる。
  「obstacle に沿って走る」原因はほぼこれ。
- 12/15 のメモでは 0.18 / 0.5 / 2 に変える予定だったが、ファイルには反映されていなかった。
- `cost_scaling_factor`：壁から離れるにつれて「危なさ」が減る速さ。
  小さいほど危ない範囲が広がり、道がフィールドの真ん中寄りになる。

## 3. velocity_smoother の加速が極端に遅い

| パラメータ | 今の値 | 直す値（目安） |
| --- | --- | --- |
| `max_accel` | [0.03, 0.0, 0.05] | [0.3, 0.0, 1.0] |
| `max_decel` | [-20.0, 0.0, -20.0] | [-0.5, 0.0, -1.5] |

- 今の値だと、前進 0.1 m/s に約3秒、その場旋回 0.8 rad/s に約16秒かかる。
- 減速 -20 は「一瞬で止まる」なので、ガクッと止まる。

## 4. progress_checker が厳しい

| パラメータ | 今の値 | 直す値（目安） |
| --- | --- | --- |
| `required_movement_radius` | 0.5 | 0.2〜0.25 |
| `movement_time_allowance` | 10.0 | 10.0（そのまま） |

- 「10秒で 0.5 m 動けなければ失敗」という意味。
  速度 0.1 m/s で加速も遅いと、旋回中などにすぐ失敗扱いになり、リカバリ動作が始まる。

## 5. 細かいミス・調整

- `lookahed_dist: 0.55` → **綴りミス**。正しくは `lookahead_dist`。今は無視されて初期値が使われている。
- `xy_goal_tolerance: 0.05` → 5 cm 以内でないと「到着」にならない。自己位置の揺れでゴール付近をうろうろする原因。まず 0.1 を試す。
- `controller_frequency: 5.0` → 1秒に5回しか速度を計算しないので動きがカクつきやすい（初期値は 20）。Jetson の負荷を見ながら 10〜20 を試す。
- `use_fixed_curvature_lookahead`、`curvature_lookahead_dist` → 新しいバージョンの Nav2 の設定で、Humble にはない可能性が高い（その場合は無視される）。Humble ブランチの公式ドキュメントで確認する。

## 6. 直したのに効かないとき

- このファイルは `src` 側。起動時に読まれるのはたいてい `install` 側のコピーなので、
  **編集したら `colcon build` し直す**（`--symlink-install` でビルドしている場合を除く）。
- 実際に効いている値は、Nav2 を起動した状態でこう確かめる：

```
ros2 param get /global_costmap/global_costmap robot_radius
ros2 param get /local_costmap/local_costmap plugins
```

## 7. 確認のしかた

- 直したら一度走らせて、RViz でコストマップの色（壁のまわりの帯）と、引かれた道の位置を見る。
- 変えた値と結果は、このメモに追記していく。

| 日付 | 変えたパラメータ | 変更前 → 変更後 | 結果 |
| --- | --- | --- | --- |
| | | | |
