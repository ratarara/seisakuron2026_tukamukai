# Based on crane_x7_examples/launch/example.launch.py
# Copyright 2022 RT Corporation, licensed under the Apache License, Version 2.0

from crane_x7_description.robot_description_loader import RobotDescriptionLoader
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.actions import SetParameter
from launch_ros.parameter_descriptions import ParameterValue
from moveit_configs_utils import MoveItConfigsBuilder

# ノードに渡す設定: 名前 -> (既定値, 型, 説明)
# 実行時に  名前:=値  の形で変えられる。 例: ros2 launch tukamukai pick_place.launch.py mode:=corners
NODE_ARGS = {
    'mode': (
        'single', str,
        'home | single | corners | rotations | gripper | gripper_sweep | gripper_cycle | '
        'hand_down | mount_check | lower | lift_place | pick_move | fingertip_zero | fill_4x4',
    ),
    'speed_scale': ('0.3', float, 'speed scale 0.0-1.0 (0.3 on the real robot; 1.0 only on Mock)'),
    'step_by_step': ('false', bool, 'true: confirm each motion with Enter (opens xterm)'),
    'origin_x': ('0.19', float, 'robot x [m] of the center of cell (row 0, col 0)'),
    'origin_y': ('-0.07', float, 'robot y [m] of the center of cell (row 0, col 0)'),
    'cell_size': ('0.02', float, 'size of one cell [m] (20 mm, hardware/dimensions.md)'),
    'yaw_at_rot0': ('-90.0', float, 'hand yaw [deg] when the solver rotation is 0'),
    'yaw_sign': ('-1.0', float, '+1 or -1: direction of yaw for solver clockwise rotation'),
    'row': ('0.0', float, 'target row (single / rotations mode)'),
    'col': ('0.0', float, 'target column (single / rotations mode)'),
    'rotation': ('0.0', float, 'solver rotation [deg] (single mode)'),
    'place_z': ('0.13', float, 'hand height [m] when placing'),
    'pick_x': ('0.25', float, 'single / pick_move mode: hand x [m] when picking'),
    'pick_y': ('0.0', float, 'single / pick_move mode: hand y [m] when picking'),
    'pick_z': ('0.106', float, 'single / pick_move mode: hand height [m] when picking'),
    'pick_yaw': ('-90.0', float, 'single / pick_move mode: hand yaw [deg] when picking'),
    'lift_z': ('0.3', float, 'hand height [m] when moving above the pieces'),
    'gripper_open_deg': ('20.0', float, 'gripper angle [deg] when open (0 = closed)'),
    'gripper_grasp_deg': ('10.0', float, 'gripper angle [deg] when grasping the handle'),
    'sweep_step_deg': ('1.0', float, 'gripper_sweep mode: closing step [deg] per motion'),
    'sweep_interval_sec': ('0.5', float, 'gripper_sweep mode: wait [s] after each motion'),
    'cycle_max_deg': ('90.0', float, 'gripper_cycle mode: max gripper angle [deg] (limit: 90)'),
    'cycle_min_deg': ('-2.0', float, 'gripper_cycle mode: min gripper angle [deg] (0 = closed)'),
    'cycle_count': ('1', int, 'gripper_cycle mode: number of repetitions'),
    'down_x': ('0.25', float, 'hand_down mode: hand x [m]'),
    'down_y': ('0.0', float, 'hand_down mode: hand y [m]'),
    'down_z': ('0.2', float, 'hand_down mode: hand height [m]'),
    'down_gripper_deg': ('-2.0', float, 'hand_down mode: gripper angle [deg] while moving'),
    'down_end_gripper_deg': ('10.0', float, 'hand_down mode: gripper angle [deg] at the end'),
    'down_elbow_min_deg': ('-135.0', float, 'hand_down / lower mode: min elbow angle [deg]'),
    'down_elbow_max_deg': ('-45.0', float, 'hand_down / lower mode: max elbow angle [deg]'),
    'lower_start_z': ('0.2', float, 'lower mode: start hand height [m]'),
    'lower_min_z': ('0.09', float, 'lower mode: lowest hand height [m] (fingertip: ~6 mm up)'),
    'lower_speed': ('0.01', float, 'lower mode: going-down speed [m/s]'),
    'lift_dz': ('0.05', float, 'lift_place / pick_move mode: how high to lift [m]'),
    'lift_speed': (
        '0.02', float, 'lift_place mode: lifting speed. pick_move / fill_4x4: straight-line speed '
        'near the piece (go down, put down) [m/s]',
    ),
    'carry_speed': (
        '0.0', float, 'pick_move / fill_4x4: straight-line speed away from the piece (lift, '
        'move sideways, move away) [m/s]. 0 = same as lift_speed',
    ),
    'empty_speed': (
        '0.0', float, 'straight-line speed [m/s] without a piece (go down before grasping, move '
        'away after releasing). 0 = same as carry_speed',
    ),
    'empty_speed_scale': (
        '0.0', float, 'speed scale of joint moves without a piece (0 = same as speed_scale)',
    ),
    'move_attempts': (
        '1', int, 'joint moves: plan again (longer) up to this many times if no path is found',
    ),
    'carry_turn_speed_deg': (
        '0.0', float, 'turn the wrist while moving sideways at this speed [deg/s] '
        '(0 = turn after moving)',
    ),
    'slow_dz': (
        '0.0', float, 'pick_move / fill_4x4: when going down, use carry_speed until this high [m] '
        'above the target, then lift_speed (0 = lift_speed all the way)',
    ),
    'place_dx': ('0.0', float, 'pick_move mode: move forward by [m] before placing'),
    'place_dy': ('0.15', float, 'pick_move mode: move left by [m] before placing'),
    'pick_grasp_deg': ('-2.0', float, 'pick_move mode: gripper angle [deg] to grasp'),
    'piece_kind': ('L', str, 'pick_move mode: piece kind (I O T S Z J L)'),
    'pick_piece_deg': ('0.0', float, 'pick_move mode: piece yaw [deg] when picking (CCW)'),
    'place_piece_deg': ('0.0', float, 'pick_move mode: piece yaw [deg] when placing (CCW)'),
    'hand_offset_deg': (
        '0.0', float, 'hand yaw - piece yaw [deg] (0: fingers across the handle thickness)',
    ),
    'case_x': ('0.22', float, 'fill_4x4 mode: x [m] of the case corner (outside of cell 0,0)'),
    'case_y': ('-0.04', float, 'fill_4x4 mode: y [m] of the case corner'),
    'case_yaw_deg': ('0.0', float, 'fill_4x4 mode: case yaw [deg]'),
    'calib_x': ('0.26', float, 'camera_calib mode: hand x [m] above the case center'),
    'calib_y': ('0.0', float, 'camera_calib mode: hand y [m] above the case center'),
    'calib_z': ('0.30', float, 'camera_calib mode: hand height [m]'),
    'calib_yaws_deg': ('-90,0,90,180', str, 'camera_calib mode: hand yaws [deg] to stop at'),
    'calib_hold_sec': ('5.0', float, 'camera_calib mode: stay at each yaw [s]'),
    'case_source': (
        'fixed', str, 'fill_4x4 (camera): fixed = case_x / case_y / case_yaw_deg, '
        'camera = look at the black dots of the case from the show pose first '
        '(tf tukamukai_case from piece_tf_node.py)',
    ),
    'case_cells': ('4', int, 'fill_4x4 mode: board width and height in cells'),
    'case_wall': ('0.0', float, 'fill_4x4 mode: inset from the outside corner to cell (0, 0) [m]'),
    'max_reach': ('0.0', float, 'fill_4x4: max radius [m] from base_link (0 = no check)'),
    'place_order': (
        'walls_first', str, 'fill_4x4 mode: walls_first = place pieces so that few go into a gap '
        'closed on both sides (from a corner), solver = the order of the solver (#91)',
    ),
    'tray_x': ('0.20', float, 'fill_4x4 mode: x [m] of the first waiting piece (handle)'),
    'tray_y': ('0.12', float, 'fill_4x4 mode: y [m] of the first waiting piece (handle)'),
    'tray_dx': ('0.08', float, 'fill_4x4 mode: spacing [m] of the waiting pieces along x'),
    'tray_dy': ('0.09', float, 'fill_4x4 mode: spacing [m] of the waiting pieces along y'),
    'tray_piece_deg': ('0.0', float, 'fill_4x4 mode: yaw [deg] of the waiting pieces'),
    'tray_file': (
        '', str, 'fill_4x4 mode: YAML list of fixed tray spots (empty = legacy 2x2 grid)'),
    'piece_source': (
        'tray', str,
        'fill_4x4 mode: tray = fixed waiting positions, '
        'tf = read tf frames piece_<kind>_<n> from the recognizer',
    ),
    'tf_wait_sec': ('5.0', float, 'fill_4x4 mode (tf): wait this long [s] for all pieces'),
    'tf_max_age_sec': ('5.0', float, 'fill_4x4 mode (tf): ignore tf older than this [s]'),
    'remember_pieces': (
        'true', bool, 'fill_4x4 (camera): remember the pieces seen at the observation poses and '
        'go straight to the next one (checked from above before grasping)',
    ),
    'survey': (
        'false', bool, 'fill_4x4 (camera): first look at all survey poses (left side to '
        'right side of the robot) and remember every piece, instead of poses A / A2',
    ),
    'survey_poses': (
        '0.082,0.226,-110;0.184,0.154,-140;0.232,0.062,-165;'
        '0.226,-0.082,145;0.154,-0.184,115;0.042,-0.236,85', str,
        'fill_4x4 (camera): survey poses "x,y,yaw;..." [m, deg] (hand looking down)',
    ),
    'survey_z': ('0.33', float, 'fill_4x4 (camera): hand height [m] for the survey'),
    'check_poses': ('L40;R50', str, 'mount_check: survey pose names to compare, separated by ;'),
    'check_kind': ('', str, 'mount_check: only check this piece kind (I O T S Z J L)'),
    'check_down_z': ('0.15', float, 'mount_check: hand height [m] when checking the handle'),
    'check_refine': ('true', bool, 'mount_check: also compare the overhead refinement position'),
    'search': (
        'false', bool, 'fill_4x4 (camera): if the piece is not seen at A / A2, also look around '
        '(A and A2 turned about the base by search_angles_deg). The arm swings to the sides',
    ),
    'search_angles_deg': (
        '45', str, 'fill_4x4 (camera): angles [deg] for search (45 = right beside the robot; '
        'not behind it: there is no table)',
    ),
    'observe2': (
        'false', bool, 'fill_4x4 (camera): if the next piece is not seen at pose A, '
        'look again at pose A2 (the waiting pieces on the right of the case)',
    ),
    'observe2_x': ('0.30', float, 'fill_4x4 (camera): hand x [m] at pose A2'),
    'observe2_y': ('-0.17', float, 'fill_4x4 (camera): hand y [m] at pose A2'),
    'observe2_z': ('0.30', float, 'fill_4x4 (camera): hand height [m] at pose A2'),
    'observe2_yaw': ('-90.0', float, 'fill_4x4 (camera): hand yaw [deg] at pose A2'),
    'prefill_count': (
        '0', int, 'fill_4x4: put this many pieces (nearest to the base) in the case by hand '
        'before starting; the robot places the rest',
    ),
    'player_prefill': (
        'false', bool, 'fill_4x4 (8x8, camera): first read the pieces a player put in the case '
        'by hand (at the show pose), then solve and place the rest. case_source:=fixed でも使用可能：'
        '読み取りはカメラで見たケース、配置は固定のケース位置',
    ),
    'player_prefill_count': (
        '3', int, 'player_prefill: start when this many pieces are in the case (0 = any)',
    ),
    'player_prefill_stable': (
        '3', int, 'player_prefill: start when the same pieces are read in this many images',
    ),
    'player_prefill_wait_sec': (
        '120.0', float, 'player_prefill: stop if no solvable placement is read within [s]',
    ),
    'observe_x': ('0.30', float, 'fill_4x4 (camera): hand x [m] to look at the pieces'),
    'observe_y': ('0.17', float, 'fill_4x4 (camera): hand y [m] to look at the pieces'),
    'observe_z': ('0.30', float, 'fill_4x4 (camera): hand height [m] to look at the pieces'),
    'observe_yaw': ('-90.0', float, 'fill_4x4 (camera): hand yaw [deg] to look at the pieces'),
    'show_x': ('0.31', float, 'fill_4x4 (camera): hand x [m] to show the case at the end'),
    'show_y': ('0.02', float, 'fill_4x4 (camera): hand y [m] to show the case at the end'),
    'show_z': ('0.30', float, 'fill_4x4 (camera): hand height [m] to show the case'),
    'show_yaw': ('-90.0', float, 'fill_4x4 (camera): hand yaw [deg] to show the case'),
    'show_at_end': ('true', bool, 'fill_4x4 (camera): move to the show pose at the end'),
    'show_hold_sec': ('3.0', float, 'fill_4x4 (camera): stay at the show pose for [s]'),
    'observe_settle_sec': (
        '1.0', float, 'fill_4x4 (camera): use only images taken this long [s] after arriving',
    ),
    'observe_wait_sec': ('5.0', float, 'fill_4x4 (camera): wait this long [s] for the piece'),
    'case_margin': ('0.01', float, 'fill_4x4 (camera): pieces this close [m] to the case are '
                    'treated as already placed'),
    'refine_max_iter': (
        '2', int, 'fill_4x4 (camera): look again from above the piece this many times '
        'before grasping (0 = off)',
    ),
    'refine_max_shift': (
        '0.03', float, 'fill_4x4 (camera): ignore pieces farther than this [m] when looking again',
    ),
    'refine_done_mm': (
        '2.0', float, 'fill_4x4 (camera): stop looking again when the shift is below this [mm]',
    ),
    'refine_stop_on_fail': (
        'true', bool, 'fill_4x4 (camera): stop at the piece if refinement fails',
    ),
    'refine_hand_yaw': (
        'grasp', str, 'fill_4x4 (camera): grasp = current grasp yaw, observe = observation yaw',
    ),
    'refine_z': ('0.0', float, 'fill_4x4 (camera): refinement hand height (0 = pick_z + lift)'),
    'grasp_check_min_deg': (
        '0.0', float, 'stop if the finger angle after grasping is below this [deg] '
        '(empty hand). 0 = only print the angle',
    ),
    'fill_lift_dz': ('0.08', float, 'fill_4x4 mode: how high to lift [m]'),
    'fill_place_open_deg': ('5.0', float, 'fill_4x4 mode: finger angle [deg] when releasing'),
    'fill_release_dz': ('0.007', float, 'fill_4x4 mode: release this much [m] above pick_z'),
    'comp_enabled': ('true', bool, 'pick_move mode: correct the position error (false = off)'),
    'comp_tol_mm': ('1.0', float, 'pick_move mode: do not correct errors smaller than this [mm]'),
    'comp_max_iter': ('2', int, 'pick_move mode: max number of correction moves'),
    'comp_max_mm': ('15.0', float, 'pick_move mode: max total correction [mm] (safety)'),
    'comp_stop_on_fail': (
        'true', bool, 'pick_move / fill_4x4: stop if compensation fails or exceeds a limit',
    ),
    'comp_use_z': ('false', bool, 'pick_move mode: also correct the height'),
    'comp_fake_error_mm': ('0.0', float, 'test on Mock only: pretend a y error [mm]'),
    'grasp_tilt_front_deg': (
        '-1.5', float,
        'pick_move / fill_4x4: target hand tilt [deg] when going down to grasp '
        '(+ = fingertip to the front)',
    ),
    'comp_use_tilt': ('true', bool, 'pick_move / fill_4x4: also correct the hand tilt'),
    'comp_tol_tilt_deg': ('0.5', float, 'do not correct tilts smaller than this [deg]'),
    'comp_max_tilt_deg': ('6.0', float, 'max total tilt correction [deg] (safety)'),
    'comp_fake_tilt_deg': ('0.0', float, 'test on Mock only: pretend a tilt about y [deg]'),
    'planar_tol_deg': ('5.0', float, 'pick_move mode: max arm twist [deg] above the piece'),
    'tip_x': ('0.25', float, 'fingertip_zero mode: fingertip x [m]'),
    'tip_y': ('0.0', float, 'fingertip_zero mode: fingertip y [m]'),
    'tip_z': ('0.0', float, 'fingertip_zero mode: fingertip height [m] (0 = robot base bottom)'),
    'finger_length': ('0.084', float, 'from gripper_base_link to the fingertip [m]'),
    'tip_speed': ('0.005', float, 'fingertip_zero mode: going-down speed [m/s] (5 mm/s)'),
}


def generate_launch_description():
    declare_use_sim_time = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        choices=['true', 'false'],
        description='Set true when using the gazebo simulator.',
    )

    declare_node_args = []
    node_params = {}
    for name, (default, value_type, description) in NODE_ARGS.items():
        declare_node_args.append(
            DeclareLaunchArgument(name, default_value=default, description=description)
        )
        node_params[name] = ParameterValue(LaunchConfiguration(name), value_type=value_type)

    description_loader = RobotDescriptionLoader()

    moveit_config = MoveItConfigsBuilder('crane_x7').to_moveit_configs()
    moveit_config.robot_description = {
        'robot_description': description_loader.load(),
    }

    # Enter の入力を受け取るモードかどうか（ステップ実行、または Enter で止めるモード）
    use_keyboard = PythonExpression(
        [
            "'", LaunchConfiguration('step_by_step'), "' == 'true' or '",
            LaunchConfiguration('mode'), "' in ('gripper_sweep', 'lower', 'mount_check')",
        ]
    )

    def make_node(**kwargs):
        return Node(
            name='tukamukai_pick_place',
            package='tukamukai',
            executable='pick_place_node',
            output='screen',
            parameters=[moveit_config.to_dict(), node_params],
            **kwargs,
        )

    # 通常: そのまま起動する
    normal_node = make_node(condition=UnlessCondition(use_keyboard))

    # キーボード入力を使うとき: ros2 launch はキーボード入力をノードに渡せないので、
    # xterm の新しいウィンドウの中でノードを起動し、そこで Enter を受け取る。
    # -hold は、終了後もウィンドウを閉じずに、ログを読めるようにするため。
    step_node = make_node(
        condition=IfCondition(use_keyboard),
        prefix='xterm -hold -e',
    )

    return LaunchDescription(
        [
            declare_use_sim_time,
            SetParameter(name='use_sim_time', value=LaunchConfiguration('use_sim_time')),
            *declare_node_args,
            normal_node,
            step_node,
        ]
    )
