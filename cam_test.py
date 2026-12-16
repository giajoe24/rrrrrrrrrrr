# Copyright 2016 Open Source Robotics Foundation, Inc.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

# =====================================================================
# 課題A：カメラ画像を OpenCV で表示する (Python)
#
# 仕様
#   - RealSense カメラのデータを受け取り、OpenCV で表示（imshow）する
#   - データはカラー画像と深度画像の2つ
#   - 2つの画像は、左右に並べて1つの画像として表示する
#   - 周期は 30Hz 以上
# 注意
#   - カメラは garbage_collection_robot/0.sensor.sh で起動する
#     （このノードの中ではカメラを起動しない）
#   - カメラのデータを Subscribe して、OpenCV で扱える形に変換する
#
# 考え方は cam_test_memo.md にまとめた。
#
# ---------------------------------------------------------------------
# このファイルの元になったもの
#   [土台] ROS 2 公式チュートリアル
#          「Writing a simple publisher and subscriber (Python)」の
#          subscriber_member_function.py (MinimalSubscriber)
#          https://docs.ros.org/en/humble/Tutorials/Beginner-Client-Libraries/
#            Writing-A-Simple-Py-Publisher-And-Subscriber.html
#   [参考] cv_bridge（ROS の画像 ⇔ OpenCV の画像の変換）
#          https://github.com/ros-perception/vision_opencv/tree/humble/cv_bridge
#          imgmsg_to_cv2(msg, 'bgr8') / imgmsg_to_cv2(msg, 'passthrough')
#   [参考] 課題①（keyboard_pub.py）のタイマー
#          「受け取る係」と「表示する係」を分けるのに使った
#   [参考] OpenCV の applyColorMap / hconcat / imshow / waitKey
#          https://docs.opencv.org/4.x/
#
# 自分で決めたこと
#   - トピック名は ROS のパラメータにした（RealSense のバージョンや
#     0.sensor.sh の設定で名前が変わるため。コードを直さずに変えられる）
#   - QoS は qos_profile_sensor_data（センサー用の設定）にした
#   - 受け取りと表示を分けた：
#       カラーと深度は別々のトピックで、別々のタイミングで届く。
#       届いたら「最新の1枚」を self に覚えておき、表示はタイマーで行う。
#   - 深度画像は距離（mm）の数字なので、色を塗り直してから表示する
#   - 1秒ごとに実際の表示回数（FPS）をログに出す（30Hz 以上の確認用）
#
# ---------------------------------------------------------------------
# 使い方
#   1. パッケージを作る（garbage_collection_robot/src/tutorials で）
#        ros2 pkg create cam_test --build-type ament_python \
#          --dependencies rclpy sensor_msgs cv_bridge
#   2. このファイルを cam_test/cam_test/cam_test.py に置く
#   3. cam_test/setup.py の console_scripts に1行足す
#        'cam_test = cam_test.cam_test:main',
#   4. ワークスペースの一番上でビルドして実行
#        colcon build --packages-select cam_test
#        source install/setup.bash
#        ros2 run cam_test cam_test
#   5. トピック名が違うときは、実行時に指定する
#        ros2 run cam_test cam_test --ros-args \
#          -p color_topic:=/camera/color/image_raw \
#          -p depth_topic:=/camera/depth/image_rect_raw
#      （トピック名の調べ方：ros2 topic list | grep -i -e color -e depth）
#   ※ 先に 0.sensor.sh でカメラを起動しておくこと
#   ※ 画面のある環境で動かすこと（SSH だけだとウィンドウが出せない）
#   ※ 終了は、画像のウィンドウを選んで q キー、またはターミナルで Ctrl+C
# =====================================================================

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image


DISPLAY_HZ = 50.0        # 表示の周期。仕様は 30Hz 以上なので余裕をもって 50Hz
DEPTH_MAX_MM = 3000      # 深度の色づけの範囲（0〜3 m を青〜赤に塗る）
WINDOW_NAME = 'cam_test  color | depth'


class CamTest(Node):

    def __init__(self):
        # [チュートリアルから] ノード名を変更
        super().__init__('cam_test')

        # [自分で追加] トピック名をパラメータにする（初期値は RealSense の標準）
        #   realsense2_camera 4.54 以降は /camera/camera/...、
        #   それより前は /camera/... になることが多い
        color_topic = self.declare_parameter(
            'color_topic', '/camera/camera/color/image_raw').value
        depth_topic = self.declare_parameter(
            'depth_topic', '/camera/camera/depth/image_rect_raw').value

        # [チュートリアルの create_subscription と同じ形]
        #   型・トピック名・届いたら呼ぶ関数・QoS を指定する。
        #   チュートリアルは QoS に 10 を渡していたが、カメラの画像は
        #   「多少落ちても最新が欲しい」データなので、センサー用の設定にした。
        #   （送る側が reliable でも、受け取る側が best effort なら
        #     つながる。逆だとつながらない）
        self.color_sub = self.create_subscription(
            Image, color_topic, self.color_callback, qos_profile_sensor_data)
        self.depth_sub = self.create_subscription(
            Image, depth_topic, self.depth_callback, qos_profile_sensor_data)

        # [cv_bridge] ROS の画像 → OpenCV の画像に変換する「翻訳係」
        self.bridge = CvBridge()

        # [自分で追加] 最新の1枚を覚えておくメモ（課題①の self.key と同じ考え方）
        self.color = None
        self.depth = None

        # [課題①のタイマーと同じ] 表示は一定の周期で行う
        self.timer = self.create_timer(1.0 / DISPLAY_HZ, self.timer_callback)

        # [自分で追加] 表示回数を数えて、1秒ごとにFPSを出す
        self.frame_count = 0
        self.last_report = self.get_clock().now()

        self.get_logger().info(f'カラー：{color_topic}')
        self.get_logger().info(f'深度　：{depth_topic}')
        self.get_logger().info('画像が届くのを待っています…（q で終了）')

    # -----------------------------------------------------------------
    # 受け取る係：届くたびに呼ばれる（チュートリアルの listener_callback）
    # -----------------------------------------------------------------
    def color_callback(self, msg):
        # 'bgr8'：OpenCV が普通に使う「青・緑・赤 各8ビット」の形に変換
        self.color = self.bridge.imgmsg_to_cv2(msg, 'bgr8')

    def depth_callback(self, msg):
        # 'passthrough'：中身をそのまま受け取る（深度は色ではなく距離の数字）
        #   RealSense の深度は普通 16UC1（16ビットの整数、単位 mm）
        depth = self.bridge.imgmsg_to_cv2(msg, 'passthrough')
        # 32FC1（小数、単位 m）で届く設定の場合は mm にそろえる
        if depth.dtype != np.uint16:
            depth = np.nan_to_num(depth * 1000.0).astype(np.uint16)
        self.depth = depth

    # -----------------------------------------------------------------
    # 表示する係：タイマーで 50回/秒
    # -----------------------------------------------------------------
    def timer_callback(self):
        # まだ両方そろっていなければ何もしない
        if self.color is None or self.depth is None:
            return

        depth_color = self.colorize_depth(self.depth)

        # 左右に並べるには、高さと色の数（3チャンネル）がそろっている必要がある。
        # RealSense はカラーと深度の解像度が違うことがあるので、深度をカラーに合わせる。
        h, w = self.color.shape[:2]
        if depth_color.shape[:2] != (h, w):
            depth_color = cv2.resize(depth_color, (w, h),
                                     interpolation=cv2.INTER_NEAREST)

        combined = cv2.hconcat([self.color, depth_color])   # 左：カラー、右：深度
        cv2.imshow(WINDOW_NAME, combined)

        # waitKey は「画面を描き直す」役もある。これがないとウィンドウが更新されない。
        # 1ミリ秒だけ待つので、タイマーの周期はほとんど遅れない。
        key = cv2.waitKey(1) & 0xFF
        if key == ord('q'):
            self.get_logger().info('q が押されたので終了します')
            raise SystemExit

        self.report_fps()

    def colorize_depth(self, depth):
        """距離（mm）の画像を、見える色の画像に変える"""
        # 0〜DEPTH_MAX_MM を 0〜255 に縮める（8ビットにする）
        scaled = cv2.convertScaleAbs(depth, alpha=255.0 / DEPTH_MAX_MM)
        # 近い = 青、遠い = 赤 の色を塗る
        colored = cv2.applyColorMap(scaled, cv2.COLORMAP_JET)
        # 距離 0 は「測れなかった点」なので黒にする
        colored[depth == 0] = (0, 0, 0)
        return colored

    def report_fps(self):
        """1秒ごとに、実際に表示した回数（FPS）をログに出す"""
        self.frame_count += 1
        now = self.get_clock().now()
        elapsed = (now - self.last_report).nanoseconds / 1e9
        if elapsed >= 1.0:
            fps = self.frame_count / elapsed
            self.get_logger().info(f'表示 {fps:.1f} Hz')
            self.frame_count = 0
            self.last_report = now


def main(args=None):
    # [チュートリアルとほぼ同じ]
    rclpy.init(args=args)
    cam_test = CamTest()
    try:
        rclpy.spin(cam_test)
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        # [自分で追加] ウィンドウを閉じる
        cv2.destroyAllWindows()
        cam_test.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
