#! /usr/bin/env python3
# Copyright 2021 Samsung Research America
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
# 課題2：Nav2 で目標座標を指定してロボットを移動させる (Python)
#
# 仕様（Node 起動後、以下を1度だけ行う）
#   ① ホームエリアから地点Aに移動し、3秒間待機
#   ② 地点Aから地点Bに移動し、3秒間待機
#   ③ 地点Bからホームエリアに移動
#
# 座標（資料の値。単位は mm と度）
#   ホーム (1000, 400, 0) / 地点A (500, 400, 270) / 地点B (3500, 1600, 90)
#   向きは x 方向が 0°、y 方向が 90°（反時計回りが正）。ROS の標準と同じ。
#
# ---------------------------------------------------------------------
# このファイルの元になったもの
#   [土台] Nav2 公式サンプル example_nav_to_pose.py
#          https://github.com/ros-navigation/navigation2/blob/jazzy/
#            nav2_simple_commander/nav2_simple_commander/example_nav_to_pose.py
#          （1つのゴールへ移動するデモ。Apache License 2.0）
#   [参考] Nav2 Simple Commander API の説明
#          https://docs.nav2.org/commander_api/index.html
#   [参考] ROS 2 公式チュートリアル「Quaternion fundamentals」
#          https://docs.ros.org/en/jazzy/Tutorials/Intermediate/Tf2/
#            Quaternion-Fundamentals.html
#          （角度からクォータニオンへの変換の考え方）
#
# 公式サンプルから使わなかったもの（と理由）
#   - 600秒でキャンセル、18秒で目標を変更する処理（93〜100行目）：
#       キャンセルや目標変更のデモ用。課題では使わない。
#   - lifecycleStartup()、changeMap()、clearAllCostmaps()、getPath()：
#       サンプルでもコメントアウトされている任意の機能。課題では使わない。
#   - lifecycleShutdown()（113行目）：
#       Nav2 そのものを停止させてしまう。実機では Nav2 を動かしたまま
#       次の課題でも使うので、このノードだけ終わるように rclpy.shutdown()
#       に変えた。
#
# 自分で足したもの
#   - make_pose()：資料の mm・度の値を、そのまま渡せるようにする関数
#   - go_to()：サンプルの「送る → 終わるまで待つ → 結果を見る」を関数にして、
#             3地点で使い回せるようにした
#   - time.sleep(3)：仕様の「3秒間待機」
#
# ---------------------------------------------------------------------
# 使い方
#   1. パッケージを作る（garbage_collection_robot/src/tutorials で）
#        ros2 pkg create robot_test --build-type ament_python \
#          --dependencies rclpy geometry_msgs nav2_simple_commander
#   2. このファイルを robot_test/robot_test/navigation_test.py に置く
#   3. robot_test/setup.py の console_scripts に1行足す
#        'navigation_test = robot_test.navigation_test:main',
#   4. ワークスペースの一番上でビルドして実行
#        colcon build --packages-select robot_test
#        source install/setup.bash
#        ros2 run robot_test navigation_test
#   ※ 実行前に Nav2（地図と自己位置推定を含む）を起動しておくこと
#   ※ ロボットをホームエリアに置いてから実行すること
#      （setInitialPose でホームにいると Nav2 に教えるため）
# =====================================================================

import math   # [自分で追加] 度 → ラジアン、sin / cos に使う
import time   # [自分で追加] 3秒待つ time.sleep() に使う

# [公式サンプル 16〜19行目そのまま]
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
import rclpy
from rclpy.duration import Duration


def make_pose(navigator, x_mm, y_mm, yaw_deg):
    """資料の (x[mm], y[mm], 向き[度]) から、Nav2 に渡す目標地点を作る"""
    # [公式サンプル 32〜38行目、58〜64行目の書き方を関数にしたもの]
    #   サンプルは初期位置とゴールで同じ書き方を2回くり返していた。
    #   このノードは4回（初期位置＋3地点）使うので、関数にまとめた。
    pose = PoseStamped()
    # どの座標系の値か。'map' は地図の原点が基準（サンプルと同じ）
    pose.header.frame_id = 'map'
    # いつの値か。今の時刻を入れる（サンプルと同じ）
    pose.header.stamp = navigator.get_clock().now().to_msg()

    # [自分で追加] 単位の変換：ROS 2 は長さをメートルで扱う
    pose.pose.position.x = x_mm / 1000.0
    pose.pose.position.y = y_mm / 1000.0

    # [自分で追加] 向きの変換：ROS 2 は向きをクォータニオンで扱う
    #   床の上で回るだけ（z 軸まわりの回転 yaw）のとき、
    #     z = sin(yaw / 2)、w = cos(yaw / 2)、x = y = 0
    #   になる（参考：Quaternion fundamentals）。
    #   サンプルの orientation.z = 0.0, w = 1.0 は yaw = 0° の場合。
    #   270° は -90° と同じ向きなので、そのまま計算して問題ない。
    yaw = math.radians(yaw_deg)
    pose.pose.orientation.z = math.sin(yaw / 2.0)
    pose.pose.orientation.w = math.cos(yaw / 2.0)
    return pose


def go_to(navigator, pose, name):
    """目標地点へ移動し、着くまで待つ。成功したら True を返す"""
    print(f'{name} へ移動します')
    # [公式サンプル 69行目] 目標を送る（ここではまだ待たない）
    navigator.goToPose(pose)

    # [公式サンプル 71〜90行目を簡単にしたもの]
    #   移動が終わるまで、途中経過（フィードバック）を見ながら待つ
    i = 0
    while not navigator.isTaskComplete():
        i = i + 1
        feedback = navigator.getFeedback()
        # 5回に1回、到着までの予想時間を表示（サンプルと同じ）
        if feedback and i % 5 == 0:
            remaining = Duration.from_msg(
                feedback.estimated_time_remaining).nanoseconds / 1e9
            print(f'  到着まであと約 {remaining:.0f} 秒')

    # [公式サンプル 103〜111行目] 結果を確認する
    result = navigator.getResult()
    if result == TaskResult.SUCCEEDED:
        print(f'{name} に到着しました')
        return True
    elif result == TaskResult.CANCELED:
        print(f'{name} への移動がキャンセルされました')
    elif result == TaskResult.FAILED:
        print(f'{name} への移動に失敗しました')
    else:
        print('結果が不正です')
    return False


def main():
    # [公式サンプル 27〜29行目そのまま]
    rclpy.init()
    navigator = BasicNavigator()

    # [自分で追加] 資料の座標（mm、度）をそのまま書く
    home = make_pose(navigator, 1000, 400, 0)
    point_a = make_pose(navigator, 500, 400, 270)
    point_b = make_pose(navigator, 3500, 1600, 90)

    # [公式サンプル 39行目] 初期位置を Nav2 に教える
    #   サンプルは地図の原点 (0, 0) だったが、課題はホームから出発するので
    #   ホームの座標を使う。RViz の「2D Pose Estimate」で設定するのと同じ。
    navigator.setInitialPose(home)

    # [公式サンプル 47行目] Nav2 の準備が整うまで待つ
    #   自己位置推定に amcl 以外（slam_toolbox など）を使っている場合は
    #   waitUntilNav2Active(localizer='...') の指定が必要になることがある
    navigator.waitUntilNav2Active()

    # [自分で追加] 仕様の ①〜③ を順番に1度だけ行う
    #   途中で失敗したら、そこで止める（失敗したまま次へ進まないため）
    if go_to(navigator, point_a, '地点A'):        # ① ホーム → A
        time.sleep(3)                             #    3秒待機
        if go_to(navigator, point_b, '地点B'):    # ② A → B
            time.sleep(3)                         #    3秒待機
            go_to(navigator, home, 'ホーム')      # ③ B → ホーム

    # [公式サンプル 113行目の lifecycleShutdown() の代わり]
    #   Nav2 は止めずに、このノードだけ終了する
    rclpy.shutdown()


if __name__ == '__main__':
    main()
