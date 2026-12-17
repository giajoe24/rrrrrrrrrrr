## License: Apache 2.0. See LICENSE file in root directory.
## Copyright(c) 2015-2017 RealSense, Inc. All Rights Reserved.

###############################################
##      Open CV and Numpy integration        ##
###############################################

# =====================================================================
# 課題A：カメラ画像を OpenCV で表示する（最低限版）
#
# 土台：RealSense 公式 librealsense の opencv_viewer_example.py
#   https://github.com/IntelRealSense/librealsense/blob/master/
#     wrappers/python/examples/opencv_viewer_example.py
#   カラーと深度を左右に並べて表示する公式サンプル。課題の仕様とほぼ同じ。
#   公式のコードは、英語のコメントも含めてできるだけそのまま残した。
#
# 公式から変えたのは「カメラから直接もらう」部分だけ：
#   公式はプログラムの中でカメラを起動している（pipeline.start）。
#   課題は「Python ノード内でカメラの起動命令を出さない」なので、
#   その部分を ROS のトピックから受け取る形に差し替えた。
#   差し替えに使ったのは、RealSense 公式 realsense-ros の ROS 2 サンプル
#     realsense2_camera/scripts/show_center_depth.py
#     https://github.com/IntelRealSense/realsense-ros/blob/ros2-master/
#       realsense2_camera/scripts/show_center_depth.py
#   の ImageListener クラス（27〜40行目）。
#
# 印の意味
#   [公式]       opencv_viewer_example.py のまま
#   [ROS公式]    show_center_depth.py から持ってきた
#   [変更]       公式の行を差し替えた（元の行はコメントで残した）
#   [追加]       自分で足した
# =====================================================================

import rclpy                                        # [ROS公式] 15行目
from rclpy.node import Node                         # [ROS公式] 16行目
from sensor_msgs.msg import Image as msg_Image      # [ROS公式] 17行目
from cv_bridge import CvBridge                      # [ROS公式] 19行目
# import pyrealsense2 as rs                         # [変更] カメラを直接使わないので不要
import numpy as np                                  # [公式]
import cv2                                          # [公式]


# [追加] トピック名。違っていたらここを書き換える
#   調べ方：ros2 node list → ros2 node info <カメラのノード名> の Publishers:
COLOR_TOPIC = '/camera/camera/color/image_raw'
DEPTH_TOPIC = '/camera/camera/depth/image_rect_raw'


class ImageListener(Node):                          # [ROS公式] 27〜40行目を短くした
    def __init__(self):
        super().__init__('cam_test')
        self.bridge = CvBridge()
        # [ROS公式] 32行目。公式は深度だけなので、カラーの分を1行足した
        #   QoS は公式と同じ 1。何も届かないときは
        #   rclpy.qos の qos_profile_sensor_data に変える
        self.create_subscription(msg_Image, COLOR_TOPIC, self.imageColorCallback, 1)
        self.create_subscription(msg_Image, DEPTH_TOPIC, self.imageDepthCallback, 1)
        # [追加] 届いた最新の1枚を覚えておく
        self.color_image = None
        self.depth_image = None

    def imageColorCallback(self, data):
        # [ROS公式] 40行目の形。カラーは OpenCV ふつうの 'bgr8' にそろえる
        self.color_image = self.bridge.imgmsg_to_cv2(data, 'bgr8')

    def imageDepthCallback(self, data):
        # [ROS公式] 40行目そのまま（深度は 16ビット・mm のまま受け取る）
        self.depth_image = self.bridge.imgmsg_to_cv2(data, data.encoding)


def main():                                         # [追加] ros2 run で呼ぶ入口
    # # Configure depth and color streams           # [変更] 公式 12〜35行目
    # pipeline = rs.pipeline()                      #   （カメラの設定と起動）は
    # config = rs.config()                          #   使わない。代わりに
    # ...                                           #   ROS のノードを作る
    # pipeline.start(config)
    rclpy.init()
    node = ImageListener()

    try:
        while True:

            # Wait for a coherent pair of frames: depth and color
            # frames = pipeline.wait_for_frames()   # [変更] ↓ に差し替え
            rclpy.spin_once(node)                   # 画像が1つ届くまで待つ
            depth_image = node.depth_image          # [変更] 公式 42〜49行目
            color_image = node.color_image          #   （frame → numpy）は
            if depth_image is None or color_image is None:   # cv_bridge が
                continue                            #   済ませているので短くなった

            # Apply colormap on depth image (image must be converted to 8-bit per pixel first)
            depth_colormap = cv2.applyColorMap(cv2.convertScaleAbs(depth_image, alpha=0.03), cv2.COLORMAP_JET)

            depth_colormap_dim = depth_colormap.shape
            color_colormap_dim = color_image.shape

            # If depth and color resolutions are different, resize color image to match depth image for display
            if depth_colormap_dim != color_colormap_dim:
                resized_color_image = cv2.resize(color_image, dsize=(depth_colormap_dim[1], depth_colormap_dim[0]), interpolation=cv2.INTER_AREA)
                images = np.hstack((resized_color_image, depth_colormap))
            else:
                images = np.hstack((color_image, depth_colormap))

            # Show images
            cv2.namedWindow('RealSense', cv2.WINDOW_AUTOSIZE)
            cv2.imshow('RealSense', images)
            cv2.waitKey(1)

    finally:

        # Stop streaming
        # pipeline.stop()                           # [変更] カメラは起動していないので止めない
        node.destroy_node()                         # [ROS公式] 100〜101行目
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
