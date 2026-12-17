# 課題A メモ：カメラ画像を OpenCV で表示する

コードは `cam_test.py`（最低限版）。ここには考え方をまとめておく。

## 0. 作り方の方針

**公式のプログラムをできるだけ残し、足りない所だけ別の公式サンプルから切り貼りする。**

| 役割 | ソース | 使い方 |
| --- | --- | --- |
| 土台（表示） | librealsense `wrappers/python/examples/opencv_viewer_example.py` | ほぼそのまま。英語のコメントも残した |
| 差し替え（受け取り） | realsense-ros `realsense2_camera/scripts/show_center_depth.py`（ros2-master） | `ImageListener` クラスを短くして使った |

- `opencv_viewer_example.py` は、課題の表示の仕様（カラーと深度を左右に並べる）とほぼ同じ。
- ただし、プログラムの中でカメラを起動している（`pipeline.start`）。
  課題の注意「Python ノード内でカメラの起動命令を出さない」に反するので、
  そこだけ ROS のトピックから受け取る形（`show_center_depth.py` の書き方）に差し替えた。
- 公式から変えた行は、元の行をコメントで残してある（`[変更]` の印）。

### 公式から変えた所（3か所だけ）

| 公式 | 差し替え後 | 理由 |
| --- | --- | --- |
| 12〜35行目：カメラの設定と起動 | `rclpy.init()` と `ImageListener()` | カメラは 0.sensor.sh が起動する |
| 41〜49行目：`pipeline.wait_for_frames()` → numpy に変換 | `rclpy.spin_once(node)` → `node.depth_image` / `node.color_image` | 画像はトピックで届く。変換は cv_bridge が済ませている |
| 72行目：`pipeline.stop()` | `node.destroy_node()` と `rclpy.try_shutdown()` | カメラを起動していないので止めない |

## 1. 根本：受け取る側（Subscriber）

- 課題①は **送る側（Publisher）**。今回は **受け取る側（Subscriber）**。
- 新聞の定期購読と同じ。届くたびに callback（`imageColorCallback` / `imageDepthCallback`）が呼ばれる。
- callback では「最新の1枚」を `node.color_image` / `node.depth_image` に覚えるだけ。

## 2. 公式の while ループと ROS をつなぐ：`rclpy.spin_once`

- 公式は `while True:` の中で `pipeline.wait_for_frames()`（カメラから次の画像が来るまで待つ）。
- ROS では `rclpy.spin_once(node)` が「何か1つ届くまで待って、その callback を呼ぶ」。
- つまり `wait_for_frames()` を `spin_once()` に置き換えるだけで、公式のループの形をそのまま使える。
- 課題①②では `rclpy.spin()`（ずっと回す）やタイマーを使ったが、
  今回は公式のループを残したかったので `spin_once` を使った。

## 3. 翻訳係：cv_bridge

- トピックで届く画像は ROS 2 の形式（`sensor_msgs/msg/Image`）。OpenCV はこのままでは読めない。
- **cv_bridge** が、ROS の画像を OpenCV の画像（numpy の配列）に翻訳する。
  課題の注意「OpenCV で扱える形に変換すること」はこれのこと。

```python
self.bridge.imgmsg_to_cv2(data, 'bgr8')           # カラー
self.bridge.imgmsg_to_cv2(data, data.encoding)    # 深度（届いた形のまま）
```

## 4. 深度画像のクセ（公式 51〜52行目）

- 深度画像の中身は「色」ではなく「距離（mm）」の数字（16ビット整数）。そのまま表示すると真っ黒。
- `convertScaleAbs(depth, alpha=0.03)` で 8ビット（0〜255）に縮める（約 8.5 m で 255）。
- `applyColorMap(..., COLORMAP_JET)` で 近い＝青、遠い＝赤 に塗る。
- 4m×2m のフィールドで色の差が小さく見えたら、`alpha` を大きくする（例 0.08 → 約 3 m で 255）。

## 5. 左右に並べる（公式 54〜62行目）

- `np.hstack` で並べるには、2枚の **高さ** と **色の数（3チャンネル）** がそろっている必要がある。
- 解像度が違うときは、カラーを深度の大きさに合わせてから並べる（公式のまま）。

## 6. `cv2.waitKey(1)` が必要な理由（公式 67行目）

- `imshow` は「表示してね」と頼むだけ。実際に画面を描き直すのは `waitKey` のとき。
- これがないとウィンドウが更新されない（真っ白・固まる）。

## 7. 30Hz 以上の確かめ方

- `spin_once` はカラーか深度のどちらかが届くたびに戻ってくるので、
  カメラが 30回/秒 ずつ送っていれば、表示は 30回/秒 以上になる。
- カメラが何回送っているかは別のターミナルで：
  ```
  ros2 topic hz /camera/camera/color/image_raw
  ros2 topic hz /camera/camera/depth/image_rect_raw
  ```
  （トピック名は自分の環境に合わせる）

## 8. よくあるトラブル

| 症状 | 原因と対処 |
| --- | --- |
| ウィンドウが出ないまま止まっている | 画像が届いていない → トピック名を確認（`ros2 node list` → `ros2 node info <ノード名>` の `Publishers:`）。`COLOR_TOPIC` / `DEPTH_TOPIC` を書き換える |
| トピック名は合っているのに届かない | QoS が合っていない → `create_subscription` の最後の `1` を `qos_profile_sensor_data` に変える（`from rclpy.qos import qos_profile_sensor_data`） |
| `cannot open display` | SSH だけで実行している → Jetson に画面をつなぐ |
| 深度の色の差が小さい | `alpha=0.03` を大きくする |
| `ModuleNotFoundError: cv_bridge` | `sudo apt install ros-humble-cv-bridge`、package.xml の依存を確認 |
| 終了するとき赤いエラーが出る | Ctrl+C で止めたときの表示。最低限版なので気にしなくてよい |

## 9. 使い方

```
# パッケージを作る（garbage_collection_robot/src/tutorials で）
ros2 pkg create cam_test --build-type ament_python \
  --dependencies rclpy sensor_msgs cv_bridge
# cam_test.py を cam_test/cam_test/ に置き、setup.py の console_scripts に
#   'cam_test = cam_test.cam_test:main',
# を足す
colcon build --packages-select cam_test
source install/setup.bash
ros2 run cam_test cam_test
```

先に `0.sensor.sh` でカメラを起動しておく。

## 10. 物体認識（Must）へのつながり

1. カラー画像でゴミを見つける（色なら OpenCV、種類なら YOLO）
2. 見つけた点の距離を深度画像から読む
3. カメラの内部パラメータ（`camera_info`）で3次元座標にする
   → `show_center_depth.py` の `imageDepthInfoCallback` と `rs2_deproject_pixel_to_point` がまさにこれ
4. tf でアームの `base_link` から見た座標に変換 → MoveIt2 へ

- 2 のためには、深度をカラーに位置合わせした画像（`aligned_depth_to_color`）を使うと楽。
  RealSense の起動設定 `align_depth.enable:=true` で出せる（0.sensor.sh の中身を確認）。
