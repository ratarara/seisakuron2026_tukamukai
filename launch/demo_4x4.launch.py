# 中間発表のデモ：カメラでピースを見つけ、4×4 のケースに敷き詰める（Enter なしで通しで動く）
#
#   ros2 launch crane_x7_examples demo.launch.py port_name:=/dev/ttyUSB0 use_d435:=true
#   ros2 launch tukamukai demo_4x4.launch.py
#
# 起動するもの：
#   1. 認識のノード piece_tf_node.py（tf piece_<種類>_<番号> を出す）
#   2. デモの画面（demo_view.py）：認識した画像と、ソルバーの解・今何個目かを並べた画像を
#      rqt_image_view /demo_view/image で見せる（#35）。view:=false で出さない
#   3. fill_4x4（piece_source:=camera）：1 個ごとに
#      「撮影姿勢 A へ動く → 止まってから撮った画像で、次に置く種類のピースを探す → つかんで置く」
#      を繰り返し、最後に撮影姿勢 B でケースを見せてから、ホーム姿勢に戻る
#
# 撮影姿勢 A・B の値は config/observation_pose.yaml。初めての場所や照明では、
# step_by_step:=true で 1 動作ずつ確かめてから、通しで動かす。

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction, TimerAction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

# 認識のノードに渡すもの
RECOGNIZER_ARGS = {
    'image_topic': ('/camera/color/image_raw', 'color image topic'),
    'plane_z': ('0.005', 'height [m] of the top of the pieces (from base_link)'),
    'case_cells': ('4', 'cells per side of the case (4 or 8; 0 = tell from the camera)'),
    'case_mark_z': ('0.010', 'height [m] of the black dots in the case (from base_link)'),
}

# fill_4x4 に渡すもの
FILL_ARGS = {
    'step_by_step': ('false', 'true: confirm each motion with Enter (opens xterm)'),
    'speed_scale': ('0.3', 'speed scale 0.0-1.0'),
    # 撮影姿勢 A・ケースの位置・撮り直し・補正は、12/7 に実機の 4×4 カメラありで 4 個とも入った値
    # （docs/tests/2026-12-07_camera_4x4.md）
    'observe_x': ('0.27', 'hand x [m] to look at the pieces (pose A)'),
    'observe_y': ('0.19', 'hand y [m] to look at the pieces (pose A)'),
    'observe_z': ('0.30', 'hand height [m] to look at the pieces (pose A)'),
    'observe_yaw': ('-90.0', 'hand yaw [deg] at pose A'),
    'remember_pieces': ('true', 'remember the pieces seen and go straight to the next one'),
    'survey': ('false', 'first look around (left side to right side) and remember every piece'),
    'survey_poses': (
        '0.082,0.226,-110;0.184,0.154,-140;0.232,0.062,-165;'
        '0.226,-0.082,145;0.154,-0.184,115;0.042,-0.236,85',
        'survey poses "x,y,yaw;..." [m, deg] (hand looking down)',
    ),
    'survey_z': ('0.33', 'hand height [m] for the survey'),
    'search': ('false', 'look at both sides of the robot if not seen at A / A2'),
    'search_angles_deg': ('45', 'angles [deg] about the base for search (45 = beside the robot)'),
    'observe2': ('false', 'true: if the piece is not seen at pose A, look at pose A2 (right)'),
    'observe2_x': ('0.30', 'hand x [m] to look at the pieces on the right (pose A2)'),
    'observe2_y': ('-0.17', 'hand y [m] to look at the pieces on the right (pose A2)'),
    'observe2_z': ('0.30', 'hand height [m] to look at the pieces on the right (pose A2)'),
    'observe2_yaw': ('-90.0', 'hand yaw [deg] at pose A2'),
    'prefill_count': ('0', 'put this many pieces (nearest to the base) in the case by hand first'),
    # 撮影姿勢 B：始めにカメラでケースを見つける姿勢でもある。0.31 だと D435 で 4×4 のケースの手前の辺が
    # 画像の端から 1.3 cm しかなかったので、手前に寄せた（2026-12-19、Mock の tf で写る範囲を計算）
    'show_x': ('0.285', 'hand x [m] at pose B (find the case first, show it at the end)'),
    'show_y': ('0.02', 'hand y [m] to show the case at the end (pose B)'),
    'show_z': ('0.30', 'hand height [m] to show the case at the end (pose B)'),
    'show_yaw': ('-90.0', 'hand yaw [deg] at pose B'),
    'show_at_end': ('true', 'move to pose B at the end'),
    'observe_wait_sec': ('5.0', 'wait this long [s] for the next piece at pose A'),
    'refine_max_iter': ('1', 'look again from above the piece this many times (0 = off)'),
    'refine_max_shift': ('0.03', 'maximum distance [m] to match a piece during refinement'),
    'refine_hand_yaw': ('observe', 'grasp = current grasp yaw, observe = observation yaw'),
    'refine_z': ('0.0', 'refinement hand height [m] (0 = pick_z + fill_lift_dz)'),
    'fill_lift_dz': ('0.08', 'height to lift above pick_z [m]'),
    'planar_tol_deg': ('5.0', 'maximum arm twist above a piece [deg]'),
    'refine_stop_on_fail': (
        'false', 'fill_4x4 (camera): stop at the piece if refinement fails',
    ),
    'grasp_check_min_deg': ('0.0', 'stop if the finger angle after grasping is below this'),
    'comp_stop_on_fail': (
        'false', 'pick_move / fill_4x4: stop if compensation fails or exceeds a limit',
    ),
    'pick_z': ('0.106', 'hand height [m] when grasping'),
    'fill_release_dz': ('0.007', 'fill_4x4 mode: release this much [m] above pick_z'),
    'hand_offset_deg': (
        '0.0', 'hand yaw - piece yaw [deg] (0: fingers across the handle thickness)',
    ),
    'grasp_tilt_front_deg': (
        '-1.5',
        'pick_move / fill_4x4: target hand tilt [deg] when going down to grasp '
        '(+ = fingertip to the front)',
    ),
    'comp_max_mm': ('15.0', 'pick_move mode: max total correction [mm] (safety)'),
    'comp_max_iter': ('2', 'pick_move mode: max number of correction moves'),
    'comp_max_tilt_deg': ('6.0', 'max total tilt correction [deg] (safety)'),
    'lift_speed': ('0.02', 'straight-line speed near the piece (go down, put down) [m/s]'),
    'carry_speed': (
        '0.0', 'straight-line speed away from the piece (lift, move sideways, move away) '
        '[m/s]. 0 = same as lift_speed',
    ),
    # 関節で動く経路が見つからなかったら、探す時間を延ばして 3 回まで探し直す（4×4・8×8 とも）
    'move_attempts': ('3', 'joint moves: plan again up to this many times if no path is found'),
    'carry_turn_speed_deg': ('0.0', 'turn the wrist while carrying [deg/s] (0 = after)'),
    # 人が先にケースへ置いたピースをカメラで読み、残りを解いて置く（8×8 だけ、2026-12-19）
    'player_prefill': ('false', '8x8: read the pieces put in the case by hand, then fill it'),
    'player_prefill_count': ('3', 'player_prefill: number of pieces put by hand (0 = any)'),
    'player_prefill_stable': ('3', 'player_prefill: same reading in this many images to start'),
    'player_prefill_wait_sec': ('120.0', 'player_prefill: give up after this many seconds'),
    'empty_speed': ('0.0', 'straight-line speed [m/s] without a piece (0 = carry_speed)'),
    'empty_speed_scale': ('0.0', 'joint speed scale without a piece (0 = speed_scale)'),
    'slow_dz': (
        '0.0', 'going down: carry_speed until this high [m] above the target, then lift_speed',
    ),
    'case_x': ('0.214', 'x [m] of the case corner (outside of cell 0,0)'),
    'case_y': ('-0.033', 'y [m] of the case corner'),
    'case_yaw_deg': ('0.0', 'case yaw [deg]'),
    'case_wall': ('0.0', 'inset [m] from the outside corner of the case to cell (0, 0)'),
    'tray_file': (
        '', 'YAML of the waiting spots (camera: pick the piece near its assigned spot)',
    ),
    'down_elbow_min_deg': ('-135.0', 'elbow limit [deg] when the hand looks down'),
    # 4×4 も始めにカメラでケースを見つける（2026-12-19。撮影姿勢 B に 4×4 のケース全体が 5 cm 以上の
    # 余裕で写る）。決め打ちの位置に置くときは case_source:=fixed（case_x・case_y を使う）
    'case_source': (
        'camera', 'camera = find the black dots of the case first, fixed = case_x / case_y',
    ),
    'place_order': ('walls_first', 'walls_first = from a corner, solver = solver order'),
}

# 置き方の表示だけに使う
LAYOUT_ARGS = {
    'ruler_dx': ('0.0', 'ruler (from the base corner) x - robot x [m] (measured once)'),
    'ruler_dy': ('0.0', 'ruler (from the base corner) y - robot y [m] (measured once)'),
}

# ピースを置く場所：取っ手の中心のロボットの座標 [m]。向きは自由。
# 撮影姿勢 A（x = 0.24）で写り、手が届く（実機では x = 0.20〜0.30 m が安全）ように決めた
PIECE_SPOTS = [
    ('I（水色）', 0.21, 0.11),
    ('S（緑）', 0.29, 0.11),
    ('L（オレンジ）', 0.21, 0.20),
    ('L（オレンジ）', 0.29, 0.20),
]
CASE_CELLS = 4
CELL = 0.02


def layout_lines_8x8(context, value):
    """8×8（demo_8x8.launch.py）のときの表示."""
    n = int(value('case_cells'))
    if n == 0:
        return [
            '',
            '========== ケースの大きさは自動（case_cells:=0） ==========',
            '始めに撮影姿勢 B でケースを見て、黒い円の並びから 4×4 か 8×8 かを決める。',
            f'ケース：黒い角（手前の右）を目安 ({value("case_x"):.3f}, {value("case_y"):.3f}) '
            'のあたりに、全体が撮影姿勢 B の画像に写るように置く。ケースは空にしておく',
            '8×8 で先に置くピースがあるとき（prefill_count）は、始める前に置いてよい'
            '（円が 8 個ほど隠れても 8×8 と分かる）。4×4 なら先に置くピースはない',
            'ピース：ケースの左右の置き場に（土台より後ろには置かない）',
            '==============================================',
            '',
        ]
    cx, cy, wall = value('case_x'), value('case_y'), value('case_wall')
    outer = n * CELL + 2 * wall
    camera = LaunchConfiguration('case_source').perform(context) == 'camera'
    prefill = int(value('prefill_count'))
    lines = [
        '',
        f'========== {n}×{n} の準備 ==========',
        '（ロボットの座標 [m]。x が前、y が左）',
        f'ケース：外側の角（黒い 2 辺が交わる角、ロボットから見て手前の右）を ({cx:.3f}, {cy:.3f}) に。'
        f'外形 {outer * 1000:.0f} mm 角で、x {cx:.3f}〜{cx + outer:.3f}、y {cy:.3f}〜{cy + outer:.3f}',
    ]
    if camera:
        lines.append('        （case_source:=camera：始めに撮影姿勢 B でケースを見つけ、その位置と向きに'
                     '置く。上の位置は目安で、数 cm ずれてもよい）')
    if LaunchConfiguration('player_prefill').perform(context).lower() == 'true':
        count = int(value('player_prefill_count'))
        lines.append(f'人が置くピース（player_prefill）：{count or "好きな数の"} 個を選んで、ケースの'
                     'マス目に合わせて好きな所に置く。ロボットは撮影姿勢 B でケースを見て、解ける'
                     '置き方が読めたら残りを置き始める（画面に読めた結果と待っている理由が出る）')
    if prefill > 0:
        lines.append(f'先に置くピース：{prefill} 個。下に出る「[fill] put these ... by hand」の'
                     '位置と向き（マス）に、ケースに置いてから始める')
    lines += [
        'ピース（ロボットが置く分）：ケースの左と右の置き場に。撮影姿勢 A（左）と A2（右）で、'
        '確認用の画像に全部写っているかを見る。同じ色のグループ（赤・オレンジ・黄、水色・紺・紫）の'
        'ピースどうしをくっつけない',
        '==============================================',
        '',
    ]
    return lines


def layout_message(context):
    """起動したときに、ケースとピースを置く場所を表示する."""
    def value(name):
        return float(LaunchConfiguration(name).perform(context))

    cx, cy = value('case_x'), value('case_y')
    dx, dy = value('ruler_dx'), value('ruler_dy')
    if int(value('case_cells')) != CASE_CELLS:
        return [LogInfo(msg='\n'.join(layout_lines_8x8(context, value)))]
    size = CASE_CELLS * CELL

    def ruler(x, y):
        side = '左' if y + dy >= 0 else '右'
        return f'前 {(x + dx) * 1000:.0f} mm・{side} {abs(y + dy) * 1000:.0f} mm'

    lines = [
        '',
        '========== この位置に置いてください ==========',
        '（ロボットの座標 [m]。x が前、y が左。認識画像のラベル「-> (x, y)」で確かめる）',
        f'ケース：マス (0, 0) の外側の角を ({cx:.3f}, {cy:.3f})。'
        f'マスは x {cx:.3f}〜{cx + size:.3f}、y {cy:.3f}〜{cy + size:.3f}',
        f'        定規なら {ruler(cx, cy)}',
    ]
    if LaunchConfiguration('case_source').perform(context) == 'camera':
        lines.append(
            '        （case_source:=camera：始めに撮影姿勢 B でケースの黒い円を見て、'
            'その位置に置く。上の位置は目安。ケースは空にしておく）')
    lines += [
        'ピース（取っ手の中心、向きは自由）：',
    ]
    for name, x, y in PIECE_SPOTS:
        lines.append(f'  {name}  ({x:.2f}, {y:.2f})   定規なら {ruler(x, y)}')
    lines += [
        f'定規：土台の右下の頂点から。前 = x + {dx * 1000:.0f} mm、左 = y + {dy * 1000:.0f} mm'
        '（2026-11-16 に 1 回測った目安。ずれるときは認識画像の値に合わせる）',
        '==============================================',
        '',
    ]
    return [LogInfo(msg='\n'.join(lines))]


def generate_launch_description():
    args = [
        DeclareLaunchArgument(name, default_value=default, description=description)
        for name, (default, description) in
        {**RECOGNIZER_ARGS, **FILL_ARGS, **LAYOUT_ARGS}.items()
    ]
    args.append(DeclareLaunchArgument(
        'view', default_value='true', description='true: show the recognition image'))

    recognizer = Node(
        package='tukamukai',
        executable='piece_tf_node.py',
        name='piece_tf_node',
        output='screen',
        parameters=[{
            'image_topic': LaunchConfiguration('image_topic'),
            'plane_z': ParameterValue(LaunchConfiguration('plane_z'), value_type=float),
            'case_cells': ParameterValue(LaunchConfiguration('case_cells'), value_type=int),
            'case_mark_z': ParameterValue(LaunchConfiguration('case_mark_z'), value_type=float),
            'case_yaw_deg': ParameterValue(
                LaunchConfiguration('case_yaw_deg'), value_type=float),
        }],
    )

    # 認識した画像と、fill_4x4 の解（/tukamukai/plan）を並べた画面
    demo_view = Node(
        package='tukamukai',
        executable='demo_view.py',
        name='demo_view',
        output='screen',
        condition=IfCondition(LaunchConfiguration('view')),
    )

    viewer = Node(
        package='rqt_image_view',
        executable='rqt_image_view',
        arguments=['/demo_view/image'],
        condition=IfCondition(LaunchConfiguration('view')),
    )

    fill_args = {'mode': 'fill_4x4', 'piece_source': 'camera'}
    fill_args.update({name: LaunchConfiguration(name) for name in FILL_ARGS})
    fill_args['case_cells'] = LaunchConfiguration('case_cells')  # 認識のノードと同じ盤の大きさ
    fill = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('tukamukai'), 'launch', 'pick_place.launch.py')
        ),
        launch_arguments=fill_args.items(),
    )

    # 認識のノードが起動してから動き始める
    return LaunchDescription(args + [
        OpaqueFunction(function=layout_message),
        recognizer,
        demo_view,
        viewer,
        TimerAction(period=2.0, actions=[fill]),
    ])
