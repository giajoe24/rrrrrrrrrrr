# 課題A メモ：カメラ画像を OpenCV で表示する

コードは `cam_test.py`。ここには、作る前に説明してもらった考え方をまとめておく。

## 0. 参考にしたソース（RealSense 公式の2つ）

| 役割 | ソース | 使った所 |
| --- | --- | --- |
| 表示（左右に並べる） | librealsense `wrappers/python/examples/opencv_viewer_example.py` | 深度の色づけ、解像度合わせ、`np.hstack`、`imshow` / `waitKey`（51〜67行目） |
| 受け取り（Subscribe） | realsense-ros `realsense2_camera/scripts/show_center_depth.py`（ros2-master） | `ImageListener` の作り、`create_subscription`、cv_bridge の変換（17〜40行目） |

- `opencv_viewer_example.py` は課題の表示の仕様（カラーと深度を左右に並べる）とほぼ同じ。
  ただしプログラムの中でカメラを直接起動している（`pipeline.start`）ので、
  課題の注意「Python ノード内でカメラの起動命令を出さない」に合わせて、
  その部分を ROS のトピックから受け取る形（`show_center_depth.py` の書き方）に置き換えた。
- 最初の版は汎用の ROS 2 チュートリアルから組み立てていたが、
  「もっと近いソースがある」と指摘を受けて、公式の2つをつぎはぎする形に作り直した。

## 1. 根本：受け取る側（Subscriber）

課題①は **送る側（Publisher）**。タイマーで自分から 50回/秒 送っていた。
今回は **受け取る側（Subscriber）**。

```
RealSense（0.sensor.sh で起動）
  │ 画像を 30回/秒 トピックに流す
  ▼
自分のノード
  「届いたら呼んで」と登録しておく
  → 届くたびに callback が呼ばれる
```

- 新聞の定期購読と同じ。自分で取りに行かなくても、届くたびに callback が呼ばれる。
- だから課題①の `select`（来ているか確認する処理）はいらない。

## 2. 翻訳係：cv_bridge

- トピックで届く画像は ROS 2 の形式（`sensor_msgs/msg/Image`）。OpenCV はこのままでは読めない。
- **cv_bridge** が、ROS の画像を OpenCV の画像（numpy の配列）に翻訳してくれる。
  課題の注意「OpenCV で扱える形に変換すること」はこれのこと。

```python
img = self.bridge.imgmsg_to_cv2(msg, 'bgr8')          # カラー
depth = self.bridge.imgmsg_to_cv2(msg, 'passthrough') # 深度（そのまま）
```

## 3. 深度画像のクセ

- 深度画像の中身は「色」ではなく「距離（mm）」の数字（16ビット整数）。
- そのまま `imshow` すると、ほぼ真っ黒に見える。
- だから **見える色に塗り直す**（`opencv_viewer_example.py` 52行目そのまま）：
  1. `convertScaleAbs(depth, alpha=0.03)` で 8ビット（0〜255）に縮める（約 8.5 m で 255）
  2. `applyColorMap(..., COLORMAP_JET)` で 近い＝青、遠い＝赤 に塗る
- 4m×2m のフィールドで色の差が小さく見えたら、`alpha` を大きくする（例 0.08 → 約 3 m で 255）。

## 4. 受け取る係と表示する係を分けた理由

- カラーと深度は **別々のトピック** で、**別々のタイミング** で届く。
- そこで：
  - 受け取る係（callback）：届いたら「最新の1枚」を `self.color` / `self.depth` に覚えるだけ
  - 表示する係（タイマー 50Hz）：覚えている2枚を並べて表示
- `self.〇〇` に覚えるのは、課題①の `self.key` と同じ考え方。
- タイマーで表示するのも、課題①の「送るのはタイマーの仕事」と同じ考え方。

## 5. 左右に並べる（hconcat）の条件

- 2枚の **高さ** と **色の数（3チャンネル）** がそろっている必要がある。
- RealSense はカラーと深度の解像度が違うことがある → カラーを深度の大きさに合わせてから並べる
  （公式 `opencv_viewer_example.py` と同じ向き）。
- 深度は色を塗った時点で3チャンネルになっている。

## 6. `cv2.waitKey(1)` が必要な理由

- `imshow` は「表示してね」と頼むだけ。実際に画面を描き直すのは `waitKey` のとき。
- `waitKey(1)` は 1ミリ秒だけキー入力を待つ。これがないとウィンドウが更新されない（真っ白・固まる）。
- ついでに q キーで終了できるようにしている。

## 7. QoS（通信の約束）

- カメラは「多少落ちてもいいから最新が欲しい」データ → `qos_profile_sensor_data`（best effort）で受け取る。
- 送る側が reliable、受け取る側が best effort → **つながる**。
- 送る側が best effort、受け取る側が reliable → **つながらない**（何も届かない）。

## 8. 30Hz 以上の確かめ方

- ノードが 1秒ごとに `表示 50.0 Hz` のようにログを出す。
- カメラ自体が何回送っているかは別のターミナルで：
  ```
  ros2 topic hz /camera/camera/color/image_raw
  ```
  （トピック名は自分の環境に合わせる）
- 表示はタイマーで 50回/秒 だが、新しい画像はカメラの速さ（ふつう 30回/秒）で届く。
  同じ画像を2回表示する回もある。

## 9. よくあるトラブル

| 症状 | 原因と対処 |
| --- | --- |
| 「画像が届くのを待っています」のまま | トピック名が違う → `ros2 topic list` で確認し、`-p color_topic:=...` で指定。ノードしか見つからないときは `ros2 node list` → `ros2 node info <ノード名>` の `Publishers:` を見る |
| 何も届かない（トピック名は合っている） | QoS が合っていない、カメラが起動していない（`ros2 topic hz` で確認） |
| ウィンドウが出ない / `cannot open display` | SSH だけで実行している → Jetson に画面をつなぐか、画面のある環境で |
| 深度の色の差が小さい / 真っ赤 | `alpha=0.03` が合っていない → 大きくすると近い範囲がはっきりする |
| `hconcat` でエラー | 高さかチャンネル数が違う（コードでは深度をカラーに合わせている） |
| `ModuleNotFoundError: cv_bridge` | `sudo apt install ros-humble-cv-bridge`、package.xml の依存を確認 |

## 10. 物体認識（Must）へのつながり

- この課題で「カメラの画像を OpenCV の形で受け取る」ところまでできる。
- 次は：
  1. カラー画像でゴミを見つける（色なら OpenCV、種類なら YOLO）
  2. 見つけた点の距離を深度画像から読む
  3. カメラの内部パラメータ（`camera_info` トピック）で3次元座標にする
  4. tf でアームの `base_link` から見た座標に変換 → MoveIt2 へ
- 2 のためには、深度をカラーに位置合わせした画像（`aligned_depth_to_color`）を使うと楽。
  RealSense の起動設定 `align_depth.enable:=true` で出せる（0.sensor.sh の中身を確認）。
