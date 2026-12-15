#! /usr/bin/env python3

# =====================================================================
# 課題3：MoveIt2 で目標姿勢を指定してオブジェクトを取得する (Python)
#
# 仕様（Node 起動後、以下を1度だけ行う）
#   ① グリッパを開く
#   ② 手先位置をベースリンクから (x=0.4, y=0.05, z=0.08) の位置に移動させる
#   ③ グリッパを閉じる
#   ④ 走行姿勢に移動（アームとオブジェクトがベースの上にくるようにする）
#
# 要件
#   - オブジェクトは直径 60mm、高さ 120mm の円柱（置き場所は自由）
#   - MoveIt Setup Assistant で Robot Pose（名前付きの姿勢）を作ってもよい
#   - グリッパの開閉は control_msgs/action/GripperCommand
#     （position: 1.0 で開く、0.0 で閉じる）
#
# ---------------------------------------------------------------------
# 考え方（課題2との関係）
#   課題2は Nav2 という「運転手」に、アクションで行き先を伝えた。
#   課題3も同じで、2つの係にアクションで頼むだけ。
#     - move_group（MoveIt2 本体）：アームの道すじを計画して動かす係
#         アクション名 'move_action'、型 moveit_msgs/action/MoveGroup
#     - グリッパのコントローラ：グリッパを開け閉めする係
#         型 control_msgs/action/GripperCommand
#   どちらも「頼む → 結果が返るまで待つ → 成功したか見る」をくり返す。
#
# ---------------------------------------------------------------------
# このファイルの元になったもの
#   [土台] ROS 2 公式チュートリアル「Writing an action client (Python)」
#          https://docs.ros.org/en/humble/Tutorials/Intermediate/
#            Writing-an-Action-Server-Client/Py.html
#          （ActionClient を作る → サーバを待つ → 目標を送る → 結果を待つ）
#   [参考] pymoveit2（MoveIt2 を Python から使うライブラリ、BSD License）
#          https://github.com/AndrejOrsula/pymoveit2
#          - pymoveit2/moveit2.py の __init_move_action_goal()
#              → MoveGroup の目標の初期値の作り方
#          - pymoveit2/moveit2.py の create_position_constraint()
#              → 「手先をこの位置へ」という条件の作り方
#          - pymoveit2/gripper_command.py の __init_gripper_command_goal()
#              → GripperCommand の目標の作り方
#          ライブラリ自体はインストールせず、書き方だけを参考にした。
#          （Jetson に追加のインストールがいらないようにするため）
#   [参考] メッセージの定義（Humble ブランチ）
#          https://github.com/moveit/moveit_msgs/tree/humble
#            msg/MotionPlanRequest.msg、msg/MoveItErrorCodes.msg
#          https://github.com/ros-controls/control_msgs/tree/humble
#            control_msgs/action/GripperCommand.action
#
# 自分で決めたこと
#   - 手先は「位置だけ」指定する（向きは指定しない）。
#       6軸のホビー用アームは、向きまで指定すると逆運動学が解けない
#       （届く姿勢がない）ことが多いため。向きも指定したくなったら
#       USE_ORIENTATION を True にして、GRASP_ORIENTATION を決める。
#   - 走行姿勢は「関節の角度」で指定する。
#       MoveGroup アクションは Setup Assistant で作った姿勢の「名前」を
#       直接受け付けないので、SRDF に書かれた角度を TRAVEL_JOINTS に写す。
#   - 速度は最大の 10%（安全のため。慣れたら上げる）。
#   - 途中で失敗したら、そこで止める（失敗したまま次へ進まないため）。
#
# ---------------------------------------------------------------------
# 使い方
#   1. このファイルを robot_test/robot_test/manipulation_test.py に置く
#      （課題2で作った robot_test パッケージ。場所の指定は
#        garbage_collection_robot/src/tutorials/robot_test）
#   2. robot_test/package.xml に依存を足す
#        <depend>control_msgs</depend>
#        <depend>moveit_msgs</depend>
#        <depend>shape_msgs</depend>
#   3. robot_test/setup.py の console_scripts に1行足す
#        'manipulation_test = robot_test.manipulation_test:main',
#   4. 下の「ロボットに合わせて書き換える設定」を埋める（TODO の所）
#   5. ワークスペースの一番上でビルドして実行
#        colcon build --packages-select robot_test
#        source install/setup.bash
#        ros2 run robot_test manipulation_test
#   ※ 実行前に MoveIt2（move_group）とアーム・グリッパの
#      コントローラを起動しておくこと
# =====================================================================

import sys

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node

from control_msgs.action import GripperCommand
from geometry_msgs.msg import Pose
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import (
    Constraints,
    JointConstraint,
    MoveItErrorCodes,
    OrientationConstraint,
    PositionConstraint,
)
from shape_msgs.msg import SolidPrimitive


# =====================================================================
# ロボットに合わせて書き換える設定
#   調べ方：
#   - グループ名・手先リンク名・走行姿勢の角度：
#       MoveIt の設定パッケージ（〜_moveit_config）の中の .srdf ファイル
#         <group name="arm">            ← ARM_GROUP
#         <end_effector ... parent_link="xxx"/>  ← END_EFFECTOR_LINK
#         <group_state name="travel" group="arm">
#           <joint name="joint1" value="0.0"/>   ← TRAVEL_JOINTS
#   - グリッパのアクション名：
#       ros2 action list -t
#       の中で [control_msgs/action/GripperCommand] と出ているもの
#   - 関節の名前：
#       ros2 topic echo /joint_states --once
# =====================================================================

ARM_GROUP = 'arm'                 # TODO: SRDF のアームのグループ名
BASE_LINK = 'base_link'           # 仕様の「ベースリンク」
END_EFFECTOR_LINK = ''            # TODO: 手先のリンク名（例 'gripper_link'）
GRIPPER_ACTION = '/gripper_controller/gripper_cmd'   # TODO: ros2 action list で確認
MOVE_ACTION = 'move_action'       # move_group のアクション名（MoveIt2 の標準）

# ② 手先の目標位置 [m]（仕様の値。base_link から見た位置）
GRASP_POSITION = (0.4, 0.05, 0.08)

# ④ 走行姿勢：関節名 → 角度 [rad]
#   TODO: Setup Assistant で作った「走行姿勢」の値を SRDF から写す
#   （アームとつかんだ物がベースの上にくる姿勢）
TRAVEL_JOINTS = {
    # 'joint1': 0.0,
    # 'joint2': 0.0,
}

# グリッパ（仕様の値）
GRIPPER_OPEN = 1.0
GRIPPER_CLOSE = 0.0
GRIPPER_MAX_EFFORT = 0.0          # 0.0 = コントローラの設定に任せる

# 計画の設定
POSITION_TOLERANCE = 0.01         # 手先の位置のずれの許容 [m]（1 cm）
JOINT_TOLERANCE = 0.01            # 関節角度のずれの許容 [rad]
PLANNING_TIME = 5.0               # 計画にかけてよい時間 [s]
PLANNING_ATTEMPTS = 5             # 計画を試す回数
VELOCITY_SCALE = 0.1              # 最大速度の何割で動かすか（0.1 = 10%）
ACCELERATION_SCALE = 0.1          # 最大加速度の何割で動かすか

# 手先の向きも指定するか（初めは False 推奨。上の「自分で決めたこと」参照）
USE_ORIENTATION = False
GRASP_ORIENTATION = (0.0, 0.0, 0.0, 1.0)   # (x, y, z, w) クォータニオン
ORIENTATION_TOLERANCE = 0.2               # [rad]


# MoveItErrorCodes の主な値と意味（moveit_msgs/msg/MoveItErrorCodes.msg より）
ERROR_HINTS = {
    MoveItErrorCodes.PLANNING_FAILED: '計画に失敗（届かない位置かも）',
    MoveItErrorCodes.NO_IK_SOLUTION: '逆運動学が解けない（届かない位置・向き）',
    MoveItErrorCodes.GOAL_IN_COLLISION: '目標の姿勢で何かにぶつかる',
    MoveItErrorCodes.START_STATE_IN_COLLISION: '今の姿勢がすでにぶつかっている判定',
    MoveItErrorCodes.INVALID_GROUP_NAME: 'グループ名が違う（ARM_GROUP を確認）',
    MoveItErrorCodes.INVALID_LINK_NAME: 'リンク名が違う（END_EFFECTOR_LINK を確認）',
    MoveItErrorCodes.CONTROL_FAILED: '計画はできたが、アームが動ききらなかった',
    MoveItErrorCodes.TIMED_OUT: '時間切れ（PLANNING_TIME を延ばす）',
}


class ManipulationTest(Node):

    def __init__(self):
        super().__init__('manipulation_test')
        # [公式チュートリアルの ActionClient の作り方]
        #   「型」と「アクション名」を指定して、頼む窓口を作る
        self.move_client = ActionClient(self, MoveGroup, MOVE_ACTION)
        self.gripper_client = ActionClient(self, GripperCommand, GRIPPER_ACTION)

    # -----------------------------------------------------------------
    # 共通：アクションを送って、結果が返るまで待つ
    # -----------------------------------------------------------------
    def send_and_wait(self, client, goal, name):
        """目標を送り、結果を返す。失敗したら None を返す"""
        # [公式チュートリアル] サーバ（頼む相手）が起動するまで待つ
        if not client.wait_for_server(timeout_sec=10.0):
            self.get_logger().error(
                f'{name}：アクションサーバが見つかりません（起動しているか、名前が合っているか確認）')
            return None

        # [公式チュートリアル] 目標を送る → 受け付けられたか確認する
        send_future = client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, send_future)
        goal_handle = send_future.result()
        if not goal_handle.accepted:
            self.get_logger().error(f'{name}：目標を受け付けてもらえませんでした')
            return None

        # [公式チュートリアル] 結果が返るまで待つ
        #   課題2の while not isTaskComplete() と同じ「着くまで待つ」部分。
        #   ここでは rclpy.spin_until_future_complete がその役をする。
        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future)
        return result_future.result().result

    # -----------------------------------------------------------------
    # グリッパを動かす（①③）
    # -----------------------------------------------------------------
    def move_gripper(self, position, name):
        # [pymoveit2 gripper_command.py の __init_gripper_command_goal() を参考]
        goal = GripperCommand.Goal()
        goal.command.position = float(position)
        goal.command.max_effort = float(GRIPPER_MAX_EFFORT)

        self.get_logger().info(f'{name}')
        result = self.send_and_wait(self.gripper_client, goal, name)
        if result is None:
            return False

        # 結果の見方（GripperCommand.action の定義より）
        #   reached_goal：指定した位置まで動けた
        #   stalled     ：力いっぱいで止まった
        #   物をつかんで閉じると、物に当たって止まるので stalled になるのが普通。
        #   なので、どちらかが True なら成功とみなす。
        if result.reached_goal or result.stalled:
            self.get_logger().info(f'{name}：完了')
            return True
        self.get_logger().error(f'{name}：グリッパが目標まで動きませんでした')
        return False

    # -----------------------------------------------------------------
    # MoveGroup の目標の「ひな形」を作る
    # -----------------------------------------------------------------
    def make_move_goal(self):
        # [pymoveit2 moveit2.py の __init_move_action_goal() を参考]
        goal = MoveGroup.Goal()
        request = goal.request
        request.group_name = ARM_GROUP

        # 計画を考える範囲（base_link のまわり ±1 m の箱）
        request.workspace_parameters.header.frame_id = BASE_LINK
        request.workspace_parameters.min_corner.x = -1.0
        request.workspace_parameters.min_corner.y = -1.0
        request.workspace_parameters.min_corner.z = -1.0
        request.workspace_parameters.max_corner.x = 1.0
        request.workspace_parameters.max_corner.y = 1.0
        request.workspace_parameters.max_corner.z = 1.0

        # [自分で追加] スタートは「今の姿勢」から
        #   is_diff = True で中身を空にすると、move_group が今の姿勢を使う
        request.start_state.is_diff = True

        request.num_planning_attempts = PLANNING_ATTEMPTS
        request.allowed_planning_time = PLANNING_TIME
        # [自分で変更] pymoveit2 は 0.0（＝設定ファイルの既定値）。
        #   ここでは安全のため、はっきり 10% と指定する。
        request.max_velocity_scaling_factor = VELOCITY_SCALE
        request.max_acceleration_scaling_factor = ACCELERATION_SCALE

        # plan_only = False：計画したら、そのまま実行まで行う
        goal.planning_options.plan_only = False
        return goal

    # -----------------------------------------------------------------
    # 手先を指定した位置へ（②）
    # -----------------------------------------------------------------
    def move_to_position(self, position, name):
        goal = self.make_move_goal()
        constraints = Constraints()

        # [pymoveit2 moveit2.py の create_position_constraint() を参考]
        #   「手先リンクの点が、この位置を中心とした小さな球の中に入ること」
        #   という条件を作る。球の半径 = 位置のずれの許容。
        pc = PositionConstraint()
        pc.header.frame_id = BASE_LINK          # どこから見た位置か
        pc.link_name = END_EFFECTOR_LINK         # どのリンクを動かすか
        center = Pose()
        center.position.x = position[0]
        center.position.y = position[1]
        center.position.z = position[2]
        center.orientation.w = 1.0
        sphere = SolidPrimitive()
        sphere.type = SolidPrimitive.SPHERE
        sphere.dimensions = [POSITION_TOLERANCE]
        pc.constraint_region.primitives.append(sphere)
        pc.constraint_region.primitive_poses.append(center)
        pc.weight = 1.0
        constraints.position_constraints.append(pc)

        # [任意] 手先の向きも指定する場合
        if USE_ORIENTATION:
            oc = OrientationConstraint()
            oc.header.frame_id = BASE_LINK
            oc.link_name = END_EFFECTOR_LINK
            (oc.orientation.x, oc.orientation.y,
             oc.orientation.z, oc.orientation.w) = GRASP_ORIENTATION
            oc.absolute_x_axis_tolerance = ORIENTATION_TOLERANCE
            oc.absolute_y_axis_tolerance = ORIENTATION_TOLERANCE
            oc.absolute_z_axis_tolerance = ORIENTATION_TOLERANCE
            oc.weight = 1.0
            constraints.orientation_constraints.append(oc)

        goal.request.goal_constraints.append(constraints)
        return self.execute(goal, name)

    # -----------------------------------------------------------------
    # 関節の角度を指定して動かす（④ 走行姿勢）
    # -----------------------------------------------------------------
    def move_to_joints(self, joints, name):
        goal = self.make_move_goal()
        constraints = Constraints()
        # 関節ごとに「この角度 ± 許容」という条件を足す
        for joint_name, angle in joints.items():
            jc = JointConstraint()
            jc.joint_name = joint_name
            jc.position = float(angle)
            jc.tolerance_above = JOINT_TOLERANCE
            jc.tolerance_below = JOINT_TOLERANCE
            jc.weight = 1.0
            constraints.joint_constraints.append(jc)
        goal.request.goal_constraints.append(constraints)
        return self.execute(goal, name)

    # -----------------------------------------------------------------
    # MoveGroup に送って、成功したか見る
    # -----------------------------------------------------------------
    def execute(self, goal, name):
        self.get_logger().info(f'{name}')
        result = self.send_and_wait(self.move_client, goal, name)
        if result is None:
            return False
        code = result.error_code.val
        if code == MoveItErrorCodes.SUCCESS:
            self.get_logger().info(f'{name}：完了')
            return True
        hint = ERROR_HINTS.get(code, 'MoveItErrorCodes.msg で番号を確認')
        self.get_logger().error(f'{name}：失敗（エラー番号 {code}：{hint}）')
        return False


def settings_are_filled(logger):
    """TODO の設定が埋まっているか確認する（埋まっていなければ動かさない）"""
    ok = True
    if END_EFFECTOR_LINK == '':
        logger.error('END_EFFECTOR_LINK（手先のリンク名）を設定してください')
        ok = False
    if not TRAVEL_JOINTS:
        logger.error('TRAVEL_JOINTS（走行姿勢の関節角度）を設定してください')
        ok = False
    return ok


def main():
    rclpy.init()
    node = ManipulationTest()

    if not settings_are_filled(node.get_logger()):
        node.destroy_node()
        rclpy.shutdown()
        sys.exit(1)

    # 仕様の ①〜④ を順番に1度だけ行う。途中で失敗したら止める。
    ok = node.move_gripper(GRIPPER_OPEN, '① グリッパを開く')
    if ok:
        ok = node.move_to_position(GRASP_POSITION, '② 手先をオブジェクトの位置へ')
    if ok:
        ok = node.move_gripper(GRIPPER_CLOSE, '③ グリッパを閉じる')
    if ok:
        ok = node.move_to_joints(TRAVEL_JOINTS, '④ 走行姿勢へ')

    if ok:
        node.get_logger().info('すべて完了しました')
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
