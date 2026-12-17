# Copyright 2023 RealSense, Inc. All Rights Reserved.
# Copyright(c) 2015-2017 RealSense, Inc. All Rights Reserved.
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
# このファイルの元になったもの（RealSense 公式の2つのサンプルをつぎはぎ）
#
#   [表示の部分] RealSense 公式 librealsense の Python サンプル
#          opencv_viewer_example.py
#          https://github.com/IntelRealSense/librealsense/blob/master/
#            wrappers/python/examples/opencv_viewer_example.py
#          → カラーと深度を「左右に並べて」OpenCV で表示するサンプル。
#            課題の表示の仕様とほぼ同じ。
#          ただし、このサンプルはプログラムの中でカメラを直接起動している
#          （12〜35行目の pipeline / config / pipeline.start）。
#          課題の注意「Python ノード内でカメラの起動命令を出さない」に
#          反するので、その部分は使わず、ROS のトピックから受け取る形に
#          置き換えた。表示の部分（51〜67行目）はほぼそのまま使った。
#
#   [受け取る部分] RealSense 公式 realsense-ros の ROS 2 サンプル
#          realsense2_camera/scripts/show_center_depth.py
#          https://github.com/IntelRealSense/realsense-ros/blob/ros2-master/
#            realsense2_camera/scripts/show_center_depth.py
#          → 深度のトピックを Subscribe して、cv_bridge で変換するサンプル。
#            ImageListener クラスの作り（27〜40行目）を土台にした。
#            このサンプルが使っている pyrealsense2（3次元座標の計算）は
#            課題Aでは使わないので入れていない。
#
#   [参考] 課題①（keyboard_pub.py）のタイマー
#          「受け取る係」と「表示する係」を分けるのに使った
#
# 自分で決めたこと
#   - カラーも受け取るので、Subscription を2つにした（公式は深度だけ）
#   - トピック名は ROS のパラメータにした（コードを直さずに変えられる）
#   - QoS は qos_profile_sensor_data にした（公式は 1。下のコメント参照）
#   - 表示はタイマーで行う（公式 opencv_viewer_example は while True の中。
#     ROS では rclpy.spin がループ役なので、課題①と同じくタイマーにした）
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
#          -p color_topic:=/xxx/color/image_raw \
#          -p depth_topic:=/xxx/depth/image_rect_raw
#      トピック名の調べ方（カメラを起動した状態で）：
#        ros2 topic list | grep -i -e color -e depth
#        ros2 node list                 ← カメラのノード名を調べる
#        ros2 node info <ノード名>       ← Publishers: の下がトピック名
#   ※ 先に 0.sensor.sh でカメラを起動しておくこと
#   ※ 画面のある環境で動かすこと（SSH だけだとウィンドウが出せない）
#   ※ 終了は、画像のウィンドウを選んで q キー、またはターミナルで Ctrl+C
# =====================================================================

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge, CvBridgeError      # [show_center_depth.py 19行目]
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image as msg_Image      # [show_center_depth.py 17行目]


DISPLAY_HZ = 50.0        # 表示の周期。仕様は 30Hz 以上なので余裕をもって 50Hz
WINDOW_NAME = 'RealSense'   # [opencv_viewer_example.py 65行目と同じ名前]


class ImageListener(Node):
    # [show_center_depth.py 27〜36行目がベース]

    def __init__(self):
        # [変更] 公式はファイル名からノード名を作っていた。課題に合わせて固定にした
        super().__init__('cam_test')
        self.bridge = CvBridge()

        # [自分で追加] トピック名をパラメータにする
        #   初期値は realsense-ros の標準（camera_namespace=camera, camera_name=camera）。
        #   公式 show_center_depth.py は '/camera/depth/image_rect_raw'（古い名前）。
        color_topic = self.declare_parameter(
            'color_topic', '/camera/camera/color/image_raw').value
        depth_topic = self.declare_parameter(
            'depth_topic', '/camera/camera/depth/image_rect_raw').value

        # [show_center_depth.py 32行目] create_subscription で受け取りを登録する
        #   [変更] 公式は QoS に 1 を渡している（reliable、最新1つだけ保持）。
        #   ここでは qos_profile_sensor_data（best effort）にした。
        #   送る側が reliable でも best effort でもつながるので、
        #   0.sensor.sh の設定がどちらでも受け取れる。
        #   [自分で追加] 公式は深度だけ。課題はカラーも必要なので2つにした。
        self.sub_color = self.create_subscription(
            msg_Image, color_topic, self.imageColorCallback, qos_profile_sensor_data)
        self.sub_depth = self.create_subscription(
            msg_Image, depth_topic, self.imageDepthCallback, qos_profile_sensor_data)

        # [自分で追加] 最新の1枚を覚えておくメモ（課題①の self.key と同じ考え方）
        self.color_image = None
        self.depth_image = None

        # [自分で追加] 表示はタイマーで行う（課題①と同じ）
        self.timer = self.create_timer(1.0 / DISPLAY_HZ, self.timer_callback)

        # [自分で追加] 表示回数を数えて、1秒ごとに FPS を出す
        self.frame_count = 0
        self.last_report = self.get_clock().now()

        self.get_logger().info(f'カラー：{color_topic}')
        self.get_logger().info(f'深度　：{depth_topic}')
        self.get_logger().info('画像が届くのを待っています…（q で終了）')

    # -----------------------------------------------------------------
    # 受け取る係：届くたびに呼ばれる
    # -----------------------------------------------------------------
    def imageColorCallback(self, data):
        # [show_center_depth.py 38〜40、57〜59行目の形] cv_bridge で変換する
        #   'bgr8'：OpenCV がふつうに使う「青・緑・赤」の形にそろえる
        try:
            self.color_image = self.bridge.imgmsg_to_cv2(data, 'bgr8')
        except CvBridgeError as e:
            self.get_logger().error(str(e))

    def imageDepthCallback(self, data):
        # [show_center_depth.py 40行目そのまま] data.encoding = 届いた形のまま変換
        #   RealSense の深度は 16UC1（16ビット整数、単位 mm）
        try:
            self.depth_image = self.bridge.imgmsg_to_cv2(data, data.encoding)
        except CvBridgeError as e:
            self.get_logger().error(str(e))

    # -----------------------------------------------------------------
    # 表示する係：タイマーで 50回/秒
    # -----------------------------------------------------------------
    def timer_callback(self):
        # [opencv_viewer_example.py 44〜45行目の考え方]
        #   両方そろっていなければ表示しない
        if self.color_image is None or self.depth_image is None:
            return

        color_image = self.color_image
        depth_image = self.depth_image

        # [opencv_viewer_example.py 51〜52行目そのまま]
        #   深度は距離（mm）の数字なので、そのままだと真っ黒に見える。
        #   8ビットに縮めて（alpha=0.03 → 約 8.5 m で 255）、色を塗る
        #   （近い＝青、遠い＝赤）
        depth_colormap = cv2.applyColorMap(
            cv2.convertScaleAbs(depth_image, alpha=0.03), cv2.COLORMAP_JET)

        # [opencv_viewer_example.py 54〜62行目そのまま]
        #   解像度が違うときは、カラーを深度の大きさに合わせてから並べる
        depth_colormap_dim = depth_colormap.shape
        color_colormap_dim = color_image.shape
        if depth_colormap_dim != color_colormap_dim:
            resized_color_image = cv2.resize(
                color_image, dsize=(depth_colormap_dim[1], depth_colormap_dim[0]),
                interpolation=cv2.INTER_AREA)
            images = np.hstack((resized_color_image, depth_colormap))
        else:
            images = np.hstack((color_image, depth_colormap))

        # [opencv_viewer_example.py 64〜67行目そのまま] 表示する
        #   waitKey(1) は画面を描き直す役もある（これがないと更新されない）
        cv2.namedWindow(WINDOW_NAME, cv2.WINDOW_AUTOSIZE)
        cv2.imshow(WINDOW_NAME, images)
        key = cv2.waitKey(1) & 0xFF

        # [自分で追加] q キーで終了
        if key == ord('q'):
            self.get_logger().info('q が押されたので終了します')
            raise SystemExit

        self.report_fps()

    def report_fps(self):
        """[自分で追加] 1秒ごとに、実際に表示した回数（FPS）をログに出す"""
        self.frame_count += 1
        now = self.get_clock().now()
        elapsed = (now - self.last_report).nanoseconds / 1e9
        if elapsed >= 1.0:
            self.get_logger().info(f'表示 {self.frame_count / elapsed:.1f} Hz')
            self.frame_count = 0
            self.last_report = now


def main(args=None):
    # [show_center_depth.py 98〜104行目とほぼ同じ]
    rclpy.init(args=args)
    listener = ImageListener()
    try:
        rclpy.spin(listener)
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        # [opencv_viewer_example.py 69〜72行目の finally にあたる部分]
        #   公式は pipeline.stop()（カメラを止める）。このノードはカメラを
        #   起動していないので止めない。代わりにウィンドウを閉じる。
        cv2.destroyAllWindows()
        listener.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
