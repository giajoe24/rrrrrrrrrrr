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
# 課題1：キーボード入力で /cmd_vel に速度を出すノード (Python)
#
# 仕様
#   - メッセージ型：geometry_msgs/msg/Twist
#   - トピック名：/cmd_vel
#   - 周期：30Hz以上（このノードは50Hz）
#   - W: linear.x = 0.5   S: linear.x = -0.5
#     A: angular.z = 0.5  D: angular.z = -0.5
#   - キーと対応する値以外はすべて 0.0
#
# このファイルの元になったもの
#   [土台] ROS 2 公式チュートリアル
#          「Writing a simple publisher and subscriber (Python)」の
#          publisher_member_function.py (MinimalPublisher)
#   [参考] ROS 2 版 teleop_twist_keyboard
#          https://github.com/ros2/teleop_twist_keyboard
#          (teleop_twist_keyboard.py, BSD License)
#   [参考] ROS 1 版 teleop_twist_keyboard
#          https://github.com/ros-teleop/teleop_twist_keyboard
#          (teleop_twist_keyboard.py, BSD License)
#
# 公式 teleop (ROS 2 版) から使わなかったもの
#   - speedBindings (q/z/w/x/e/c で速度を変える機能)：課題で使わない
#   - パラメータ (speed, turn, stamped, frame_id)：課題で使わない
#   - TwistStamped 対応：課題は Twist のみ
#   - 説明文 msg の表示と vels()：課題で使わない
#   - Windows 用の分岐 (sys.platform == 'win32', msvcrt)：Linux のみで使う
#   - spin 用のスレッド (threading.Thread)：
#       公式は main のループでキーを「待つ」ので、spin を別スレッドで
#       回す必要があった。このノードはタイマーの中でキーを「待たずに」
#       読むので、スレッドはいらない。
#   - Ctrl+C ('\x03') の判定：
#       公式はずっと setraw モードで待つため Ctrl+C が文字として届いた。
#       このノードは setraw を一瞬だけ使ってすぐ戻すので、Ctrl+C は
#       普通に効き、rclpy が終了してくれる。
# =====================================================================

import sys
import rclpy
import termios
import tty
import select   # [ROS 1 版 14行目 `from select import select` と同じ役割]
                # [ROS 2 版にはない] キーが来ているかを待たずに調べるため

from rclpy.node import Node

from geometry_msgs.msg import Twist


# [自分で追加] キーを離したときの動きの切り替え
#   True ：押している間だけ動く（キー入力が RELEASE_COUNT 回続けて
#          来なければ「離した」とみなして止める）
#   False：次のキーが押されるまで、最後の命令を保持して送り続ける
#          （公式 teleop と同じ動き）
#   仕様に明記がないので、アドバイザーに確認して切り替える。
STOP_ON_RELEASE = True

# [自分で追加] 「離した」とみなすまでの回数。50Hz なので 25回 = 0.5秒。
#   ターミナルは「キーを離した」ことを教えてくれない。キーを押し続けると
#   PC が同じ文字を連打してくれる（WWWW…）ので、その連打が途切れたら
#   離したと判断する。
#   押し始めにカクつくなら増やす（35 = 0.7秒 など）。押し始めから連打が
#   始まるまでの待ち時間は、PC の設定で 0.25〜0.7秒くらい違うため。
RELEASE_COUNT = 25


def getKey(settings):
    # [ROS 2 版 106〜115行目 getKey() がベース]
    # ターミナルを「Enter不要」モードにする（ROS 2 版 111行目と同じ）
    tty.setraw(sys.stdin.fileno())

    # [ROS 1 版 177行目から]
    #   ROS 1 版：select([sys.stdin], [], [], timeout) で最大 timeout 秒待つ
    #   このノード：待ち時間を 0 にして「来ているか見るだけ」にした
    #   （タイマーの中で待つと、そのあいだ送信が止まってしまうため）
    #   戻り値は3つ（読める相手, 書ける相手, 異常のある相手）。
    #   使うのは1つ目だけなので、残りは _ で捨てる。
    rlist, _, _ = select.select([sys.stdin], [], [], 0)

    # [ROS 1 版 178〜181行目を1行にまとめたもの]
    #   キーが来ていれば1文字読む、来ていなければ '' を返す
    #   （ROS 2 版 113行目の sys.stdin.read(1) は、キーが押されるまで
    #     止まって待つので、そのままでは使えない）
    key = sys.stdin.read(1) if rlist else ''

    # 元のモードに戻す（ROS 2 版 114行目と同じ）
    termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
    return key


class MinimalPublisher(Node):

    def __init__(self):
        super().__init__('minimal_publisher')
        # [チュートリアルから] String → Twist、'topic' → 'cmd_vel' に変更
        self.publisher_ = self.create_publisher(Twist, 'cmd_vel', 10)
        # [チュートリアルから] 0.5秒 → 1/50秒（50Hz、仕様は30Hz以上）に変更
        #   [公式 teleop にはない] 公式はキーを押したときだけ送る。
        #   課題は「送り続ける」なので、タイマーで送る形にした。
        timer_period = 1/50  # seconds
        self.timer = self.create_timer(timer_period, self.timer_callback)
        # [チュートリアルの self.i と同じ考え方] 最後に押したキーを覚えるメモ
        #   timer_callback は毎回終わるので、self. で次の回まで残す
        self.key = ''
        # [ROS 2 版 118〜121行目 saveTerminalSettings() と同じ役割]
        #   ターミナルの元の設定を保存しておく（getKey で毎回戻すのに使う）
        self.settings = termios.tcgetattr(sys.stdin)
        # [自分で追加] キーが続けて来なかった回数（STOP_ON_RELEASE 用）
        self.count = 0

    def timer_callback(self):
        # 1秒に50回呼ばれる。中身は「1回分の仕事」だけ書く。
        # （繰り返しはタイマーがやるので while True: は書かない）

        # 1. キーを読む
        key = getKey(self.settings)
        # [ROS 1 版 249行目に近い考え方]
        #   何も押されていない回 ('') はメモを書き換えず、前のキーを覚えておく
        if key != '':
            self.key = key
            self.count = 0          # キーが来たので数え直し
        else:
            self.count += 1         # キーが来なかったので1足す
            # [自分で追加] 押している間だけ動かすモードのとき：
            #   RELEASE_COUNT 回続けてキーが来なければ、離したとみなして止める
            #   （self.key が '' になると、下の if のどれにも当てはまらず 0.0）
            if STOP_ON_RELEASE and self.count > RELEASE_COUNT:
                self.key = ''

        # 2. メモ (self.key) に合わせて速度を決める
        #   [公式 teleop の moveBindings (対応表) の代わりに if で直接書いた]
        #   課題の表と1対1で見比べやすくするため。動きは同じ。
        #   Twist() は最初から全部 0.0 なので、W/A/S/D 以外のキーなら
        #   何も入れずに送る＝止まる（公式 194〜198行目の else と同じ動き）
        msg = Twist()
        if self.key == 'w':
            msg.linear.x = 0.5
        elif self.key == 's':
            msg.linear.x = -0.5
        elif self.key == 'a':
            msg.angular.z = 0.5
        elif self.key == 'd':
            msg.angular.z = -0.5

        # 3. 送る
        self.publisher_.publish(msg)


def main(args=None):
    # [チュートリアルのまま]
    rclpy.init(args=args)

    minimal_publisher = MinimalPublisher()

    rclpy.spin(minimal_publisher)

    # Destroy the node explicitly
    # (optional - otherwise it will be done automatically
    # when the garbage collector destroys the node object)
    minimal_publisher.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
