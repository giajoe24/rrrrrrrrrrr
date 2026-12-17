## License: Apache 2.0. See LICENSE file in root directory.
## Copyright(c) 2015-2017 RealSense, Inc. All Rights Reserved.

# =====================================================================
# 次の課題：黄色い円筒（5本）を見つけて、距離を出す (Python)
#
# 何をするか
#   1. RealSense のカラー画像と深度画像をトピックで受け取る
#   2. カラー画像から「黄色の部分」だけを取り出す（色）
#   3. 黄色のかたまりの輪郭を探し、大きい順に最大5つを筒とみなす
#   4. それぞれの中心の距離（mm）を深度画像から読む
#   5. 画面に「番号・距離・輪郭・中心」を描き、横に黄色マスクを並べて表示する
#   6. （任意）エッジで丸を探す HoughCircles で、丸の形の確認もできる
#
# ---------------------------------------------------------------------
# このファイルの元になったもの（つぎはぎ）
#   [土台] 課題Aの cam_test.py
#          = librealsense の opencv_viewer_example.py（表示）
#          + realsense-ros の show_center_depth.py（受け取り）
#          受け取りと while ループ、左右に並べて表示する部分をそのまま使った。
#   [色]   OpenCV 公式チュートリアル「Changing Colorspaces」
#          https://docs.opencv.org/4.x/df/d9d/tutorial_py_colorspaces.html
#          青い物を HSV + inRange で追いかける例。値を黄色に変えた。
#   [輪郭] OpenCV 公式チュートリアル「Contours : Getting Started」
#          「Contour Features」（moments で重心、contourArea で面積）
#          https://docs.opencv.org/4.x/d4/d73/tutorial_py_contours_begin.html
#          https://docs.opencv.org/4.x/dd/d49/tutorial_py_contour_features.html
#   [丸]   OpenCV 公式サンプル hough_circle.py
#          https://github.com/opencv/opencv/blob/4.x/samples/python/
#            tutorial_code/ImgTrans/HoughCircle/hough_circle.py
#          グレー化 → medianBlur → HoughCircles → 円を描く、をそのまま使った。
#   [調整] OpenCV 公式チュートリアル「Trackbar as the Color Palette」
#          https://docs.opencv.org/4.x/d9/dc8/tutorial_py_trackbar.html
#          スライダーで HSV の範囲を変えながら、その場で確かめるため。
#   [距離] realsense-ros の show_center_depth.py
#          深度画像の値（mm）をそのまま距離として読む部分。
#
# 自分で決めたこと
#   - 見つける主役は「色 → 輪郭」にした。
#       斜めから見ると筒の口は楕円になり、HoughCircles（真円を探す）では
#       見つけにくい。色と輪郭なら、どの向きから見ても場所はわかる。
#       HoughCircles は USE_HOUGH = True のときだけ、確認用に使う。
#   - 距離は中心の1点ではなく、中心まわりの小さな四角の中央値にした。
#       深度画像は「測れなかった点（0）」が混ざるので、1点だと 0 になりやすい。
#   - 番号は画面の左から順に付ける（毎回同じ筒が同じ番号になりやすいように）。
#
# ---------------------------------------------------------------------
# 合わせ方（くわしくは yellow_detect_memo.md）
#   1. 起動すると「tuning」ウィンドウにスライダーが出る。
#   2. 右側の白黒画像（マスク）を見ながら、
#        筒が白く、背景が黒くなるように H / S / V の min・max を動かす。
#        - 筒の影の部分が黒く抜ける      → V min を下げる、H min を少し下げる
#        - 床や机など黄色っぽい物が白い  → S min を上げる
#        - 白い点々（ノイズ）が多い       → min area を上げる
#   3. 良い値が見つかったら、ターミナルに出る値を、
#      下の H_MIN 〜 MIN_AREA に書き写す（次回からその値で始まる）。
#
# ---------------------------------------------------------------------
# 使い方（課題Aの cam_test パッケージに足す場合）
#   1. このファイルを cam_test/cam_test/yellow_detect.py に置く
#   2. cam_test/setup.py の console_scripts に1行足す
#        'yellow_detect = cam_test.yellow_detect:main',
#   3. ワークスペースの一番上でビルドして実行
#        colcon build --packages-select cam_test
#        source install/setup.bash
#        ros2 run cam_test yellow_detect
#   ※ 先に 0.sensor.sh でカメラを起動しておくこと
#   ※ 画面のある環境で動かすこと（SSH だけだとウィンドウが出せない）
#   ※ __init__.py には何も書かないこと（コードは yellow_detect.py に書く）
# =====================================================================

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image as msg_Image
from cv_bridge import CvBridge
import numpy as np
import cv2


# ---------------------------------------------------------------------
# トピック名
#   深度は「カラーに位置合わせした深度」を使う。
#   そうしないと、カラー画像の点と深度画像の点がずれて、違う所の距離を読んでしまう。
#   ros2 topic list に aligned_depth_to_color が出ないときは、
#   0.sensor.sh の RealSense の起動設定に align_depth.enable:=true が必要。
#   とりあえず動かすだけなら、課題Aと同じ
#   '/camera/camera/depth/image_rect_raw' でも動く（距離は少しずれる）。
# ---------------------------------------------------------------------
COLOR_TOPIC = '/camera/camera/color/image_raw'
DEPTH_TOPIC = '/camera/camera/aligned_depth_to_color/image_raw'

# ---------------------------------------------------------------------
# 黄色の範囲（HSV）。OpenCV では H は 0〜179、S と V は 0〜255。
#   昼休みの暗い部屋で撮った写真で測った値：
#     明るい側面 H 20〜24 / 影の側面 H 17〜19 / V は 120〜210
#   影も拾えるように H は 15 から、V は 80 からにしてある。
# ---------------------------------------------------------------------
H_MIN, H_MAX = 15, 35
S_MIN, S_MAX = 100, 255
V_MIN, V_MAX = 80, 255

MIN_AREA = 1500        # これより小さい黄色のかたまりは無視する（ノイズ対策）[画素]
MAX_OBJECTS = 5        # 見つける筒の数の上限
DEPTH_WINDOW = 5       # 距離を読む四角の半分の幅 [画素]（5 なら 11×11 の四角）

USE_HOUGH = False      # True にすると、エッジで丸も探して確認用に描く
TUNING = True          # True のとき、スライダーで値を変えられる


class ImageListener(Node):
    # [課題Aの cam_test.py そのまま]
    def __init__(self):
        super().__init__('yellow_detect')
        self.bridge = CvBridge()
        self.create_subscription(msg_Image, COLOR_TOPIC, self.imageColorCallback, 1)
        self.create_subscription(msg_Image, DEPTH_TOPIC, self.imageDepthCallback, 1)
        self.color_image = None
        self.depth_image = None

    def imageColorCallback(self, data):
        self.color_image = self.bridge.imgmsg_to_cv2(data, 'bgr8')

    def imageDepthCallback(self, data):
        self.depth_image = self.bridge.imgmsg_to_cv2(data, data.encoding)


# =====================================================================
# 合わせ方のためのスライダー
#   [OpenCV「Trackbar as the Color Palette」の形]
#   cv2.createTrackbar(名前, ウィンドウ, 初期値, 最大値, 呼ぶ関数)
#   値は getTrackbarPos で毎回読むので、呼ぶ関数は何もしない関数でよい。
# =====================================================================
def nothing(x):
    pass


def create_tuning_window():
    cv2.namedWindow('tuning', cv2.WINDOW_NORMAL)
    cv2.createTrackbar('H min', 'tuning', H_MIN, 179, nothing)
    cv2.createTrackbar('H max', 'tuning', H_MAX, 179, nothing)
    cv2.createTrackbar('S min', 'tuning', S_MIN, 255, nothing)
    cv2.createTrackbar('S max', 'tuning', S_MAX, 255, nothing)
    cv2.createTrackbar('V min', 'tuning', V_MIN, 255, nothing)
    cv2.createTrackbar('V max', 'tuning', V_MAX, 255, nothing)
    cv2.createTrackbar('min area', 'tuning', MIN_AREA, 20000, nothing)


def read_tuning():
    """スライダーの今の値を読む。TUNING = False のときは上の定数を使う"""
    if not TUNING:
        return (H_MIN, S_MIN, V_MIN), (H_MAX, S_MAX, V_MAX), MIN_AREA
    lower = (cv2.getTrackbarPos('H min', 'tuning'),
             cv2.getTrackbarPos('S min', 'tuning'),
             cv2.getTrackbarPos('V min', 'tuning'))
    upper = (cv2.getTrackbarPos('H max', 'tuning'),
             cv2.getTrackbarPos('S max', 'tuning'),
             cv2.getTrackbarPos('V max', 'tuning'))
    min_area = cv2.getTrackbarPos('min area', 'tuning')
    return lower, upper, min_area


# =====================================================================
# 色：黄色だけ白、それ以外を黒にした画像（マスク）を作る
#   [OpenCV「Changing Colorspaces」の Object Tracking の部分]
# =====================================================================
def yellow_mask(color_image, lower, upper):
    # BGR → HSV。HSV なら「色の種類（H）」だけで黄色を指定できる。
    #   BGR だと、明るさが変わるだけで3つの数字が全部変わってしまう。
    hsv = cv2.cvtColor(color_image, cv2.COLOR_BGR2HSV)
    # 範囲内の画素を 255（白）、範囲外を 0（黒）にする
    mask = cv2.inRange(hsv, np.array(lower), np.array(upper))
    # [自分で追加] 小さな白い点（ノイズ）を消す「オープニング」
    #   いったん細らせて（erode）、また太らせる（dilate）と、小さな点だけ消える
    kernel = np.ones((5, 5), np.uint8)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
    return mask


# =====================================================================
# 距離：中心まわりの小さな四角の中央値を読む
#   [show_center_depth.py の「深度画像の値（mm）を読む」考え方]
# =====================================================================
def read_distance(depth_image, color_shape, cx, cy):
    # [自分で追加] カラーと深度の大きさが違うとき（位置合わせしていない深度など）は、
    #   座標を深度画像の大きさに合わせて縮める。おおよその値になる。
    dh, dw = depth_image.shape[:2]
    ch, cw = color_shape[:2]
    x = int(cx * dw / cw)
    y = int(cy * dh / ch)
    r = DEPTH_WINDOW
    patch = depth_image[max(y - r, 0):y + r + 1, max(x - r, 0):x + r + 1]
    # 0 は「測れなかった点」なので除く。全部 0 なら距離なし（None）
    valid = patch[patch > 0]
    if valid.size == 0:
        return None
    return float(np.median(valid))     # 単位 mm（RealSense の 16UC1 の場合）


# =====================================================================
# 見つける本体：色 → 輪郭 → 大きい順に最大5つ → 中心と距離
# =====================================================================
def detect(color_image, depth_image, lower, upper, min_area):
    mask = yellow_mask(color_image, lower, upper)

    # [OpenCV「Contours : Getting Started」]
    #   白いかたまりの「外側の輪郭」だけを探す（RETR_EXTERNAL）。
    #   筒の口の内側の輪郭などは要らないので外側だけにした。
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

    # [自分で追加] 小さすぎるかたまりを捨て、大きい順に最大5つ残す
    contours = [c for c in contours if cv2.contourArea(c) >= min_area]
    contours = sorted(contours, key=cv2.contourArea, reverse=True)[:MAX_OBJECTS]

    objects = []
    for c in contours:
        # [OpenCV「Contour Features」] moments から重心（中心）を求める
        #   cx = m10 / m00、cy = m01 / m00（m00 は面積）
        M = cv2.moments(c)
        if M['m00'] == 0:
            continue
        cx = int(M['m10'] / M['m00'])
        cy = int(M['m01'] / M['m00'])
        distance = read_distance(depth_image, color_image.shape, cx, cy)
        objects.append({'contour': c, 'center': (cx, cy), 'distance': distance})

    # [自分で追加] 左から順に番号を付ける
    objects.sort(key=lambda o: o['center'][0])
    return objects, mask


# =====================================================================
# 丸（任意）：エッジで丸を探す
#   [OpenCV 公式サンプル hough_circle.py の 21〜48行目をほぼそのまま]
#   HoughCircles は中で Canny（エッジ検出）を使っている。
#     param1：Canny のしきい値（大きいほど、くっきりしたエッジだけ使う）
#     param2：丸の判定の厳しさ（小さいほど、たくさん丸を見つける＝誤検知も増える）
#   真上から見ないと口が楕円になり、見つけにくいので注意。
# =====================================================================
def draw_hough_circles(color_image, mask, out):
    gray = cv2.cvtColor(color_image, cv2.COLOR_BGR2GRAY)
    gray = cv2.medianBlur(gray, 5)
    rows = gray.shape[0]
    circles = cv2.HoughCircles(gray, cv2.HOUGH_GRADIENT, 1, rows / 8,
                               param1=100, param2=30,
                               minRadius=10, maxRadius=200)
    if circles is not None:
        circles = np.uint16(np.around(circles))
        for i in circles[0, :]:
            center = (int(i[0]), int(i[1]))
            # [自分で追加] 中心が黄色の上にある丸だけ描く（色と形の両方そろったもの）
            if mask[center[1], center[0]] == 0:
                continue
            cv2.circle(out, center, int(i[2]), (255, 0, 255), 2)


# =====================================================================
# 描く：番号・距離・輪郭・中心
# =====================================================================
def draw_objects(out, objects):
    for n, o in enumerate(objects, start=1):
        cx, cy = o['center']
        cv2.drawContours(out, [o['contour']], -1, (0, 255, 0), 2)   # 輪郭：緑
        cv2.circle(out, (cx, cy), 4, (0, 0, 255), -1)               # 中心：赤
        text = f'{n}: ' + (f'{o["distance"]:.0f} mm' if o['distance'] else '---')
        cv2.putText(out, text, (cx - 40, cy - 12),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 4)      # 縁取り
        cv2.putText(out, text, (cx - 40, cy - 12),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)


def main():
    rclpy.init()
    node = ImageListener()
    if TUNING:
        create_tuning_window()
    last_print = 0.0

    try:
        while True:
            # [課題Aの cam_test.py そのまま] 画像が1つ届くまで待つ
            rclpy.spin_once(node)
            depth_image = node.depth_image
            color_image = node.color_image
            if depth_image is None or color_image is None:
                continue

            lower, upper, min_area = read_tuning()
            objects, mask = detect(color_image, depth_image, lower, upper, min_area)

            out = color_image.copy()
            draw_objects(out, objects)
            if USE_HOUGH:
                draw_hough_circles(color_image, mask, out)

            # [課題Aの cam_test.py と同じ形] 左に結果、右にマスクを並べて表示する
            mask_bgr = cv2.cvtColor(mask, cv2.COLOR_GRAY2BGR)
            images = np.hstack((out, mask_bgr))
            cv2.namedWindow('yellow_detect', cv2.WINDOW_AUTOSIZE)
            cv2.imshow('yellow_detect', images)
            cv2.waitKey(1)

            # [自分で追加] 1秒に1回、見つけた筒の距離と今の調整値をターミナルに出す
            now = node.get_clock().now().nanoseconds / 1e9
            if now - last_print >= 1.0:
                last_print = now
                dists = [f'{o["distance"]:.0f}' if o['distance'] else '---' for o in objects]
                node.get_logger().info(
                    f'{len(objects)}個  距離[mm] {dists}  '
                    f'H {lower[0]}-{upper[0]} S {lower[1]}-{upper[1]} '
                    f'V {lower[2]}-{upper[2]} area {min_area}')

    finally:
        node.destroy_node()
        rclpy.try_shutdown()
        cv2.destroyAllWindows()


if __name__ == '__main__':
    main()
