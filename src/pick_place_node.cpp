// Copyright 2022 RT Corporation
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

// Based on crane_x7_examples/src/pick_and_place.cpp
// Reference:
// https://github.com/ros-planning/moveit2_tutorials/blob
// /a547cf49ff7d1fe16a93dfe020c6027bcb035b51/doc/move_group_interface
// /src/move_group_interface_tutorial.cpp

#include <atomic>
#include <chrono>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdarg>
#include <cstring>
#include <deque>
#include <future>
#include <fstream>
#include <iostream>
#include <limits>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <regex>
#include <set>
#include <sstream>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "angles/angles.h"
#include "geometry_msgs/msg/pose.hpp"
#include "moveit/move_group_interface/move_group_interface.hpp"
#include "moveit/robot_state/robot_state.hpp"
#include "moveit/utils/moveit_error_code.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rcutils/logging.h"
#include "std_msgs/msg/string.hpp"
#include "tf2/utils.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/buffer.hpp"
#include "tf2_ros/transform_listener.hpp"
#include "tukamukai/board_geometry.hpp"
#include "tukamukai/grasp_yaw.hpp"
#include "tukamukai/piece_assignment.hpp"
#include "tukamukai/place_order.hpp"
#include "tukamukai/planar_ik.hpp"
#include "tukamukai/solver.hpp"
#include "tukamukai/tray_layout.hpp"

using MoveGroupInterface = moveit::planning_interface::MoveGroupInterface;

// 置く位置の補正の設定（correct_position）
struct CompConfig
{
  bool enabled = true;
  double tol = 0.001;        // これより小さいずれは補正しない [m]
  int max_iter = 2;          // 動き直す回数の上限
  double max_total = 0.015;  // 指令をずらす量の上限 [m]。超えたら補正しない
  bool use_z = false;        // 高さも補正するか（つかむ高さは実機で決めた指令値なので、初期値は補正しない）
  // 試験用：測ったずれに、横（y）にこの量を足す [m]。Mock は腕が指令どおりに止まり、
  // ずれが 0 なので、補正の動きを確かめるときに使う。実機では 0 のままにする
  double fake_error_y = 0.0;
  // 手の傾き（前後・左右）も補正するか。腕や手の重さで手首が下がると、手の前側が下がるように
  // 傾く（2026-11-08、実機でつかむとき）。位置と同じく、傾いた分だけ逆に傾けた向きを指令する
  bool use_tilt = true;
  double tol_tilt = 0.5 * M_PI / 180.0;   // これより小さい傾きは補正しない [rad]
  double max_tilt = 6.0 * M_PI / 180.0;   // 傾けて指令する量の上限 [rad]。超えたら補正しない
  // 試験用：測った傾きに、base_link の y 軸まわりにこの量を足す [rad]（Mock は傾かないため）
  double fake_tilt_y = 0.0;
};

// 指令のずらし量（位置 [m] と、base_link の x・y 軸まわりの傾き [rad]）
struct Offset
{
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
  double rx = 0.0;
  double ry = 0.0;
};

// 手の向き q を、base_link の x・y 軸まわりに (rx, ry) だけ回す（小さな角度の補正用）
geometry_msgs::msg::Quaternion tilt_orientation(
  const geometry_msgs::msg::Quaternion & q, const double rx, const double ry)
{
  const double angle = std::hypot(rx, ry);
  if (angle < 1e-9) {return q;}
  tf2::Quaternion q_tilt;
  q_tilt.setRotation(tf2::Vector3(rx / angle, ry / angle, 0.0), angle);
  tf2::Quaternion q_in;
  tf2::fromMsg(q, q_in);
  return tf2::toMsg((q_tilt * q_in).normalized());
}

// 実際の手の向きが、目標の向きから base_link の x・y 軸まわりにどれだけ傾いているか [rad]
std::pair<double, double> tilt_error(
  const geometry_msgs::msg::Quaternion & actual, const geometry_msgs::msg::Quaternion & target)
{
  tf2::Quaternion qa;
  tf2::Quaternion qt;
  tf2::fromMsg(actual, qa);
  tf2::fromMsg(target, qt);
  const tf2::Quaternion qe = (qa * qt.inverse()).normalized();
  double angle = qe.getAngle();  // 0〜2π
  if (angle > M_PI) {angle -= 2.0 * M_PI;}
  if (std::abs(angle) < 1e-9) {return {0.0, 0.0};}
  const tf2::Vector3 axis = qe.getAxis();
  return {axis.x() * angle, axis.y() * angle};
}

class PickAndPlace
{
public:
  // グリッパを閉じきったときの角度
  inline static const double GRIPPER_CLOSE = 0.0;

  // 関節の名前
  inline static const char * const kPanJoint = "crane_x7_shoulder_fixed_part_pan_joint";  // 根本の回転
  inline static const char * const kTwistJoint =
    "crane_x7_upper_arm_revolute_part_twist_joint";  // 上腕のねじり
  inline static const char * const kElbowJoint =
    "crane_x7_upper_arm_revolute_part_rotate_joint";  // 肘
  inline static const char * const kShoulderTiltJoint =
    "crane_x7_shoulder_revolute_part_tilt_joint";
  inline static const char * const kWristBendJoint = "crane_x7_lower_arm_revolute_part_joint";
  inline static const char * const kForearmTwistJoint =
    "crane_x7_lower_arm_fixed_part_joint";  // 前腕のねじり
  inline static const char * const kWristJoint = "crane_x7_wrist_joint";  // 手首の回転（関節 7）
  // 手首の関節の可動範囲に残す余裕 [deg]。補正や運ぶ途中で少し回っても、範囲を超えないように
  inline static const double kWristMarginDeg = 5.0;

  // ノードを受け取り、アーム・グリッパのMoveGroupInterfaceを初期化する
  explicit PickAndPlace(rclcpp::Node::SharedPtr node)
  {
    move_group_arm_ = std::make_shared<MoveGroupInterface>(node, "arm");
    move_group_arm_->setMaxVelocityScalingFactor(1.0);  // Set 0.0 ~ 1.0
    move_group_arm_->setMaxAccelerationScalingFactor(1.0);  // Set 0.0 ~ 1.0

    move_group_gripper_ = std::make_shared<MoveGroupInterface>(node, "gripper");
  }

  // グリッパの開く角度・つかむ角度 [deg] を設定する。取っ手の大きさに合わせて実機で調整する
  void set_gripper_angles(const double open_deg, const double grasp_deg)
  {
    gripper_open_ = angles::from_degrees(open_deg);
    gripper_grasp_ = angles::from_degrees(grasp_deg);
  }

  // グリッパを開く（離す）。成功したら true
  bool open_gripper()
  {
    return move_gripper_angle(gripper_open_);
  }

  // グリッパでつかむ。成功したら true
  bool grasp_gripper()
  {
    return move_gripper_angle(gripper_grasp_);
  }

  // ステップ実行モードの切り替え。true のとき、動作の前に毎回 Enter で確認する
  void set_step_by_step(const bool enable)
  {
    step_by_step_ = enable;
  }

  // ステップ実行で q が押された（または入力が閉じた）ら true。以後、動作は実行されない
  bool aborted() const
  {
    return aborted_;
  }

  // つかむ直前の高さを 1 mm 単位で調整する
  bool adjust_pick_z(double & pick_z, const double lower_min_z, const rclcpp::Logger & logger)
  {
    if (!step_by_step_) {return true;}
    while (true) {
      ++step_count_;
      std::printf(
        "\n[STEP %d] go down (pick_z=%.3f [m])"
        "\n  + = 1 mm up / - = 1 mm down / Enter = run / q + Enter = abort > ",
        step_count_, pick_z);
      std::fflush(stdout);
      std::string line;
      if (!std::getline(std::cin, line) || line == "q" || line == "Q") {
        aborted_ = true;
        std::cout << "Aborted. No further motion will be executed." << std::endl;
        return false;
      }
      if (line.empty()) {
        skip_next_confirm_ = true;
        return true;
      }
      if (line == "+") {
        const double old_z = pick_z;
        pick_z += 0.001;
        RCLCPP_INFO(logger, "pick_z %.3f -> %.3f [m]", old_z, pick_z);
        continue;
      }
      if (line == "-") {
        if (pick_z - 0.001 < lower_min_z) {
          RCLCPP_WARN(logger, "pick_z %.3f [m] is below lower_min_z %.3f [m]; adjustment rejected",
            pick_z - 0.001, lower_min_z);
          continue;
        }
        const double old_z = pick_z;
        pick_z -= 0.001;
        RCLCPP_INFO(logger, "pick_z %.3f -> %.3f [m]", old_z, pick_z);
        continue;
      }
    }
  }

  // 速度・加速度の倍率を設定する（0.0 ~ 1.0）。実機では小さい値から始める
  void set_speed_scale(const double scale)
  {
    move_group_arm_->setMaxVelocityScalingFactor(scale);
    move_group_arm_->setMaxAccelerationScalingFactor(scale);
  }

  // 関節で動くときの倍率を、ピースを持っているとき（held）と持っていないとき（empty）で分ける
  // （2026-12-19）。set_holding で切り替える。はじめは持っていない
  void set_speed_scales(const double held, const double empty)
  {
    held_scale_ = held;
    empty_scale_ = empty;
    set_holding(false);
  }

  void set_holding(const bool holding)
  {
    holding_ = holding;
    set_speed_scale(holding ? held_scale_ : empty_scale_);
  }

  // 設定した目標へ関節で動く（MoveIt の move）。経路の探し方がランダムなので、たまに見つからない
  // ことがある。失敗したら、探す時間を延ばして最大 move_attempts 回まで探し直す（2026-12-19）。
  // 動き始めの腕の形が制約（ねじり・肘）の外なら、その 1 回だけ制約を外して探す
  bool move_arm_with_retry()
  {
    const auto logger = rclcpp::get_logger("tukamukai_pick_place");
    bool constraints_off = false;
    bool ok = false;
    for (int attempt = 1; attempt <= move_attempts_ && !ok && !aborted_; ++attempt) {
      move_group_arm_->setPlanningTime(attempt == 1 ? 5.0 : 10.0);
      const auto code = move_group_arm_->move();
      ok = static_cast<bool>(code);
      if (ok) {break;}
      RCLCPP_WARN(
        logger, "[move] attempt %d/%d failed: %s", attempt, move_attempts_,
        moveit::core::errorCodeToString(code).c_str());
      if (code.val == moveit_msgs::msg::MoveItErrorCodes::START_STATE_VIOLATES_PATH_CONSTRAINTS &&
        !constraints_off)
      {
        RCLCPP_WARN(
          logger, "[move] the arm is outside the joint constraints now; "
          "planning this move without them");
        move_group_arm_->clearPathConstraints();
        constraints_off = true;
      }
    }
    if (constraints_off) {move_group_arm_->setPathConstraints(path_constraints_);}
    move_group_arm_->setPlanningTime(5.0);
    return ok;
  }

  void set_move_attempts(const int n) {move_attempts_ = std::max(1, n);}

  // アームを目標位置・姿勢（Pose）に動かす。成功したら true
  // （ステップ実行の確認は、これを呼ぶ control_arm 側で行う）
  bool move_arm_to_pose(const geometry_msgs::msg::Pose & pose)
  {
    move_group_arm_->setPoseTarget(pose);
    return move_arm_with_retry();
  }

  // アームを目標位置（x, y, z [m]）・姿勢（roll, pitch, yaw [deg]）に動かす。成功したら true
  bool control_arm(
    const double x, const double y, const double z,
    const double roll, const double pitch, const double yaw)
  {
    char text[160];
    std::snprintf(
      text, sizeof(text),
      "Move hand to x=%.3f y=%.3f z=%.3f [m]  roll=%.0f pitch=%.0f yaw=%.0f [deg]",
      x, y, z, roll, pitch, yaw);
    if (!confirm_step(text)) {return false;}

    geometry_msgs::msg::Pose target_pose;
    tf2::Quaternion q;
    target_pose.position.x = x;
    target_pose.position.y = y;
    target_pose.position.z = z;
    q.setRPY(angles::from_degrees(roll), angles::from_degrees(pitch), angles::from_degrees(yaw));
    target_pose.orientation = tf2::toMsg(q);
    return move_arm_to_pose(target_pose);
  }

  // SRDFに定義された姿勢名でアームを動かす。成功したら true
  bool move_arm_to_named_pose(const std::string & name)
  {
    if (!confirm_step("Move arm to named pose '" + name + "'")) {return false;}
    move_group_arm_->setNamedTarget(name);
    return move_arm_with_retry();
  }

  // グリッパを角度[rad]を指定して開閉する。成功したら true
  bool move_gripper_angle(const double angle)
  {
    char text[160];
    std::snprintf(
      text, sizeof(text), "Move gripper to %.0f [deg]  (open=%.0f, grasp=%.0f, close=0)",
      angles::to_degrees(angle), angles::to_degrees(gripper_open_),
      angles::to_degrees(gripper_grasp_));
    if (!confirm_step(text)) {return false;}
    return move_gripper_angle_now(angle);
  }

  // 今のグリッパの角度 [rad]（実際の指の角度。命令した角度とはずれることがある）
  // （角度を読めなかったときは NaN）
  double current_gripper_angle()
  {
    const auto values = move_group_gripper_->getCurrentJointValues();
    return values.empty() ? std::nan("") : values[0];
  }

  // 関節の角度を受け取れるまで待つ（最大 timeout_sec 秒）。受け取れたら true。
  // 起動した直後は、MoveIt がまだ関節の角度を受け取っていないことがあり、
  // そのまま動かそうとすると、空のデータを読んでプログラムが落ちる
  bool wait_for_robot_state(const double timeout_sec)
  {
    const auto start = std::chrono::steady_clock::now();
    while (std::chrono::steady_clock::now() - start <
      std::chrono::duration<double>(timeout_sec))
    {
      if (move_group_arm_->getCurrentState(1.0) &&
        !move_group_gripper_->getCurrentJointValues().empty())
      {
        return true;
      }
    }
    return false;
  }

  // グリッパを角度[rad]に動かす（ステップ実行の確認をしない）。成功したら true
  bool move_gripper_angle_now(const double angle)
  {
    auto joint_values = move_group_gripper_->getCurrentJointValues();
    if (joint_values.empty()) {return false;}  // 今の角度を読めなかった
    joint_values[0] = angle;
    move_group_gripper_->setJointValueTarget(joint_values);
    if (!static_cast<bool>(move_group_gripper_->move())) {return false;}
    wait_gripper_settled(angle);
    return true;
  }

  // グリッパの指が止まるまで待つ。
  // グリッパの制御は、目標との差が 0.1 rad（約 5.7°）以内なら、指が動いている途中でも
  // 完了を返す。すぐ次の動作を計画すると、出発点が実際の指の位置とずれて中止されるので、
  // 「目標に着いた」か「動かなくなった（取っ手をつかんだなど）」まで待つ（最大 3 秒）
  void wait_gripper_settled(const double target)
  {
    const auto start = std::chrono::steady_clock::now();
    double prev = current_gripper_angle();
    while (std::chrono::steady_clock::now() - start < std::chrono::seconds(3)) {
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
      const double now = current_gripper_angle();
      // 動き始める前を「止まった」と誤判定しないよう、最初の 0.3 秒は着いたかだけを見る
      const bool started = std::chrono::steady_clock::now() - start >
        std::chrono::milliseconds(300);
      if (std::abs(now - target) < angles::from_degrees(0.5) ||
        (started && std::abs(now - prev) < angles::from_degrees(0.1)))
      {
        return;
      }
      prev = now;
    }
  }

  // アームの関節の一部に可動制限を設定する
  void set_constraints()
  {
    moveit_msgs::msg::Constraints constraints;
    constraints.name = "arm_constraints";

    moveit_msgs::msg::JointConstraint joint_constraint;
    joint_constraint.joint_name = "crane_x7_lower_arm_fixed_part_joint";
    joint_constraint.position = 0.0;
    joint_constraint.tolerance_above = angles::from_degrees(30);
    joint_constraint.tolerance_below = angles::from_degrees(30);
    joint_constraint.weight = 1.0;
    constraints.joint_constraints.push_back(joint_constraint);

    joint_constraint.joint_name = "crane_x7_upper_arm_revolute_part_twist_joint";
    joint_constraint.position = 0.0;
    joint_constraint.tolerance_above = angles::from_degrees(30);
    joint_constraint.tolerance_below = angles::from_degrees(30);
    joint_constraint.weight = 0.8;
    constraints.joint_constraints.push_back(joint_constraint);

    // 肘の角度の範囲（set_elbow_limit で指定したときだけ）
    if (elbow_limit_enabled_) {
      joint_constraint.joint_name = "crane_x7_upper_arm_revolute_part_rotate_joint";
      joint_constraint.position = (elbow_min_ + elbow_max_) / 2.0;
      joint_constraint.tolerance_above = (elbow_max_ - elbow_min_) / 2.0;
      joint_constraint.tolerance_below = (elbow_max_ - elbow_min_) / 2.0;
      joint_constraint.weight = 1.0;
      constraints.joint_constraints.push_back(joint_constraint);
    }

    path_constraints_ = constraints;
    move_group_arm_->setPathConstraints(constraints);
  }

  // 今の手先（crane_x7_gripper_base_link）の高さ [m]
  double current_hand_z()
  {
    return move_group_arm_->getCurrentPose().pose.position.z;
  }

  // 手先を waypoints の順にまっすぐ（直線でつないで）、speed [m/s] の一定の速さで動かす。
  // 小さな動作を何回も計画すると、7 軸のアームは途中で腕の形を変えることがあるので、
  // 直線の経路（Cartesian path）を一度に計算する。経路にも関節の可動制限（肘など）をかける。
  // 実機の腕は重さで指令より少し下がるので、waypoints には「測った位置」ではなく
  // 「本来あるべき位置と向き」を渡す（測った値から作ると、ずれが動くたびにたまる）。
  // 実行中に *stop が true になったら、その場で止める（stopped_by_user = true）。
  // stop が nullptr のときは止めない。
  // allow_partial が false のとき、経路を最後まで計算できなければ動かさずに false を返す
  bool move_hand_cartesian(
    const std::vector<geometry_msgs::msg::Pose> & waypoints, const double speed,
    const std::shared_ptr<std::atomic<bool>> & stop, const rclcpp::Logger & logger,
    bool & stopped_by_user, const std::string & what, const bool allow_partial = false,
    const bool log_error = true, const double turn_speed_deg = 10.0)
  {
    stopped_by_user = false;
    if (waypoints.empty() || speed <= 0.0) {
      RCLCPP_ERROR(logger, "[cartesian] invalid waypoints or speed=%.3f", speed);
      return false;
    }
    if (!confirm_step(what)) {return false;}

    // 経路の長さ（今の手の位置から、waypoints を順にたどった距離）と、手の向きの変わる角度
    const auto start = move_group_arm_->getCurrentPose().pose;
    geometry_msgs::msg::Point prev = start.position;
    double length = 0.0;
    for (const auto & w : waypoints) {
      length += std::hypot(
        w.position.x - prev.x, w.position.y - prev.y, w.position.z - prev.z);
      prev = w.position;
    }
    // 手の向きの変化 [rad]：中継点ごとの変化の合計（中継点で回す向きを決めたとき、
    // 始めと終わりの差だけでは回す量が分からない。例：270° 回すと差は 90°）
    double turn = 0.0;
    tf2::Quaternion q_prev;
    tf2::fromMsg(start.orientation, q_prev);
    for (const auto & w : waypoints) {
      tf2::Quaternion q;
      tf2::fromMsg(w.orientation, q);
      turn += q_prev.angleShortestPath(q);
      q_prev = q;
    }
    // もう着いている（0.5 mm 未満、かつ向きの差 0.1° 未満）ときは動かない。
    // 向きだけを直すとき（傾きの補正）は、位置がほとんど変わらなくても動く
    if (length < 0.0005 && turn < angles::from_degrees(0.1)) {return true;}

    moveit_msgs::msg::RobotTrajectory trajectory;
    const double eef_step = 0.001;  // 1 mm ごとに経路を計算する
    const double fraction = move_group_arm_->computeCartesianPath(
      waypoints, eef_step, trajectory, path_constraints_);
    auto & points = trajectory.joint_trajectory.points;
    if (fraction <= 0.0 || points.size() < 2) {
      RCLCPP_ERROR(logger, "[cartesian] %s: could not compute a straight path", what.c_str());
      return false;
    }
    if (fraction < 0.999) {
      RCLCPP_WARN(
        logger, "[cartesian] %s: can follow only %.0f %% of the path (joint or elbow limit)",
        what.c_str(), fraction * 100.0);
      // 最後に計算できた点の関節の角度（どの関節が制限に当たったかを見るため）
      const auto & names = trajectory.joint_trajectory.joint_names;
      const auto & last = points.back().positions;
      std::string joints;
      for (size_t i = 0; i < names.size() && i < last.size(); ++i) {
        char buf[96];
        std::snprintf(buf, sizeof(buf), " %s=%.1f", names[i].c_str(), angles::to_degrees(last[i]));
        joints += buf;
      }
      RCLCPP_WARN(logger, "[cartesian] %s: last joints [deg]:%s", what.c_str(), joints.c_str());
      if (!allow_partial) {return false;}
    }

    // 一定の速さで動くよう、各点の時刻を付け直す（点は経路上にほぼ等間隔に並ぶ）。
    // 向きを変えるときは、毎秒 10° より速く回らないようにする
    const double duration = std::max(
      {length * fraction / speed, turn / angles::from_degrees(turn_speed_deg), 0.1});
    for (size_t i = 0; i < points.size(); ++i) {
      const double t = duration * static_cast<double>(i) / static_cast<double>(points.size() - 1);
      points[i].time_from_start = rclcpp::Duration::from_seconds(t);
      points[i].velocities.clear();
      points[i].accelerations.clear();
    }

    // 実行は別スレッドで行い、そのあいだ Enter（*stop）を見張る
    auto result = std::async(
      std::launch::async, [this, &trajectory]() {
        return move_group_arm_->execute(trajectory);
      });
    while (result.wait_for(std::chrono::milliseconds(50)) != std::future_status::ready) {
      if (stop && *stop && !stopped_by_user) {
        move_group_arm_->stop();
        stopped_by_user = true;
      }
    }
    const auto code = result.get();

    // 目標（waypoints の最後）と、モーターのエンコーダが読んだ実際の手の位置の差を表示する。
    // 腕が目標に着いているか、重さでたわんでいないかの確認に使う（止められたときは除く）
    if (log_error && !stopped_by_user && static_cast<bool>(code)) {
      std::this_thread::sleep_for(std::chrono::milliseconds(500));  // 止まるのを待つ
      const auto actual = move_group_arm_->getCurrentPose().pose.position;
      const auto & goal = waypoints.back().position;
      RCLCPP_INFO(
        logger, "[cartesian] %s: error (actual - target) dx=%+.1f dy=%+.1f dz=%+.1f [mm]",
        what.c_str(), (actual.x - goal.x) * 1000.0, (actual.y - goal.y) * 1000.0,
        (actual.z - goal.z) * 1000.0);
    }
    return stopped_by_user || static_cast<bool>(code);
  }

  // 手先を今の向きのまま、真上または真下へまっすぐ target_z [m] まで動かす
  // （今の位置と向きを出発点にする。lower・lift_place モード用。
  //   届かないときは、届くところまで動かす）
  bool move_hand_vertical(
    const double target_z, const double speed, const std::shared_ptr<std::atomic<bool>> & stop,
    const rclcpp::Logger & logger, bool & stopped_by_user)
  {
    geometry_msgs::msg::Pose goal = move_group_arm_->getCurrentPose().pose;
    const double z0 = goal.position.z;
    goal.position.z = target_z;
    return move_hand_cartesian(
      {goal}, speed, stop, logger, stopped_by_user,
      "Move hand straight from z=" + std::to_string(z0) + " to z=" +
      std::to_string(target_z) + " [m]", true);
  }

  // 今いる位置で、target（本来あるべき位置）とのずれを測り、ずれの分だけ指令をずらして
  // まっすぐ動き直す。ずれが comp.tol より小さくなるか、comp.max_iter 回動き直したら終わる。
  //
  // なぜ直るか：モーターは「指令と今の角度の差」に比例した力しか出さない（P 制御）ので、
  // 腕の重さを支えるぶん、いつも目標の手前で止まる。このずれは同じ姿勢ならほぼ同じ
  // （実機で ±1〜1.5 mm）。そこで target − ずれ を指令すると、同じだけ手前で止まった位置が
  // ちょうど target になる。target そのものは変えず、指令（offset）だけをずらすので、
  // ずれがたまることはない。
  //
  // offset：指令のずらし量 [m]。前の場所で決まった値を持ち越し、この中で更新する
  // （上で横の位置を合わせたあと、下ろすときも同じだけずらすため）
  bool correct_position(
    const geometry_msgs::msg::Pose & target, const double speed, const CompConfig & comp,
    Offset & offset, const rclcpp::Logger & logger, const std::string & what,
    const bool stop_on_fail = true)
  {
    for (int k = 0; ; ++k) {
      std::this_thread::sleep_for(std::chrono::milliseconds(500));  // 止まるのを待つ
      const auto actual_pose = move_group_arm_->getCurrentPose().pose;
      const auto & actual = actual_pose.position;
      const double ex = actual.x - target.position.x;
      const double ey = actual.y - target.position.y + comp.fake_error_y;
      const double ez = comp.use_z ? actual.z - target.position.z : 0.0;
      auto [erx, ery] = tilt_error(actual_pose.orientation, target.orientation);
      ery += comp.fake_tilt_y;
      if (!comp.use_tilt) {erx = ery = 0.0;}
      RCLCPP_INFO(
        logger, "[comp] %s: try %d error dx=%+.1f dy=%+.1f dz=%+.1f [mm]%s, "
        "tilt rx=%+.2f ry=%+.2f [deg]%s", what.c_str(), k, ex * 1000.0, ey * 1000.0,
        (actual.z - target.position.z) * 1000.0, comp.use_z ? "" : " (z not corrected)",
        angles::to_degrees(erx), angles::to_degrees(ery),
        comp.use_tilt ? "" : " (tilt not corrected)");

      const bool tilt_ok = std::hypot(erx, ery) < comp.tol_tilt;
      if (std::hypot(ex, ey) < comp.tol && std::abs(ez) < comp.tol && tilt_ok) {return true;}
      if (k >= comp.max_iter) {
        if (stop_on_fail) {
          RCLCPP_ERROR(
            logger, "[comp] stopped at %s: offset remains dx=%+.1f dy=%+.1f dz=%+.1f mm, "
            "tilt rx=%+.2f ry=%+.2f deg after %d tries", what.c_str(), ex * 1000.0,
            ey * 1000.0, ez * 1000.0, angles::to_degrees(erx), angles::to_degrees(ery), k);
          return false;
        }
        RCLCPP_WARN(logger, "[comp] %s: offset remains %.1f mm after %d tries; continuing",
          what.c_str(), std::hypot(ex, ey) * 1000.0, k);
        return true;
      }

      Offset next{offset.x - ex, offset.y - ey, offset.z - ez, offset.rx - erx, offset.ry - ery};
      if (std::hypot(next.rx, next.ry) > comp.max_tilt) {
        if (stop_on_fail) {
          RCLCPP_ERROR(
            logger, "[comp] stopped at %s: tilt correction %.2f deg exceeds limit %.2f deg",
            what.c_str(), angles::to_degrees(std::hypot(next.rx, next.ry)),
            angles::to_degrees(comp.max_tilt));
          return false;
        }
        RCLCPP_WARN(
          logger, "[comp] %s: tilt correction %.1f deg is over the limit %.1f deg. "
          "Tilt not corrected.", what.c_str(), angles::to_degrees(std::hypot(next.rx, next.ry)),
          angles::to_degrees(comp.max_tilt));
        next.rx = offset.rx;
        next.ry = offset.ry;
      }
      if (std::hypot(next.x, next.y, next.z) > comp.max_total) {
        // 測り間違いなどで大きく動くのを防ぐ
        if (stop_on_fail) {
          RCLCPP_ERROR(
            logger, "[comp] stopped at %s: correction %.2f mm exceeds limit %.2f mm",
            what.c_str(), std::hypot(next.x, next.y, next.z) * 1000.0,
            comp.max_total * 1000.0);
          return false;
        }
        RCLCPP_WARN(
          logger, "[comp] %s: correction %.1f mm is over the limit %.1f mm. Not corrected.",
          what.c_str(), std::hypot(next.x, next.y, next.z) * 1000.0, comp.max_total * 1000.0);
        return true;
      }
      offset = next;
      geometry_msgs::msg::Pose command = target;
      command.position.x += offset.x;
      command.position.y += offset.y;
      command.position.z += offset.z;
      command.orientation = tilt_orientation(target.orientation, offset.rx, offset.ry);
      bool stopped = false;
      if (!move_hand_cartesian(
          {command}, speed, nullptr, logger, stopped,
          what + " (correction " + std::to_string(k + 1) + ")", false, false))
      {
        return false;
      }
    }
  }

  // target へまっすぐ動き、comp.enabled なら、着いたところでずれを補正する。
  // 指令は、持ち越した offset だけ最初からずらしておく
  bool move_hand_compensated(
    const geometry_msgs::msg::Pose & target, const double speed, const CompConfig & comp,
    Offset & offset, const rclcpp::Logger & logger, const std::string & what,
    const bool stop_on_fail = true)
  {
    geometry_msgs::msg::Pose command = target;
    if (comp.enabled) {
      command.position.x += offset.x;
      command.position.y += offset.y;
      command.position.z += offset.z;
      command.orientation = tilt_orientation(target.orientation, offset.rx, offset.ry);
    }
    bool stopped = false;
    if (!move_hand_cartesian(
        {command}, speed, nullptr, logger, stopped, what, false, !comp.enabled))
    {
      return false;
    }
    return !comp.enabled || correct_position(target, speed, comp, offset, logger, what,
      stop_on_fail);
  }

  // 手を pose にして、腕を「平らな形」にする：上腕のねじり（twist）と前腕のねじり
  // （lower_arm_fixed）が ±tol_deg 以内で、根本の回転（pan）を手の方向に向けた形。
  //
  // なぜ：7 軸のアームは、同じ手の位置・向きでも腕の形がいくつもある。MoveIt に手の位置だけ
  // を渡すと、上腕がねじれた形を選ぶことがあり、そこから左右へまっすぐ動くと、ねじりの関節が
  // 制限（±30°）の端に当たって途中で止まる。ねじりがほぼ 0 の形から始めれば、左右の動きは
  // 根本の回転が受け持つので、制限に当たりにくい。
  //
  // 関節の角度は自分で逆運動学（IK）を解いて決め、その角度へ動かす（関節の目標で動く）
  bool move_arm_planar(
    const geometry_msgs::msg::Pose & pose, const double tol_deg, const rclcpp::Logger & logger,
    const std::string & what)
  {
    if (!confirm_step(what)) {return false;}
    const auto state = solve_planar_ik(pose, tol_deg);
    if (!state) {
      RCLCPP_ERROR(
        logger, "[planar] %s: no IK solution with twists within %.0f deg", what.c_str(), tol_deg);
      return false;
    }
    // 目標の手の向きへ、手首の関節だけを回す（手の位置と、腕の平らな形は変わらない）
    double turn = 0.0;
    if (!turn_wrist_in_state(*state, yaw_deg_of(pose), logger, turn)) {return false;}
    std::vector<double> joints;
    state->copyJointGroupPositions("arm", joints);
    RCLCPP_INFO(
      logger, "[planar] %s: pan=%.1f twist=%.1f elbow=%.1f forearm_twist=%.1f wrist=%.1f "
      "[deg]", what.c_str(), angles::to_degrees(state->getVariablePosition(kPanJoint)),
      angles::to_degrees(state->getVariablePosition(kTwistJoint)),
      angles::to_degrees(state->getVariablePosition(kElbowJoint)),
      angles::to_degrees(state->getVariablePosition(kForearmTwistJoint)),
      angles::to_degrees(state->getVariablePosition(kWristJoint)));
    move_group_arm_->setJointValueTarget(joints);
    return move_arm_with_retry();
  }

  // pose の位置に、手の向きを届くことが分かっている -90° にした、平らな形の腕の状態を IK で
  // 求める（腕は動かさない）。解がなければ nullptr。
  // ねじりの条件が厳しいので、ほかの手の向きのままだと、ランダムに探す IK が時間内に解を
  // 見つけられないことがある。目標の向きへは、あとで手首の関節だけを回して合わせる
  moveit::core::RobotStatePtr solve_planar_ik(
    const geometry_msgs::msg::Pose & pose, const double tol_deg)
  {
    auto state = move_group_arm_->getCurrentState(2.0);
    if (!state) {return nullptr;}

    const auto flat = tukamukai::planar_joints(
      pose.position.x, pose.position.y, pose.position.z,
      elbow_limit_enabled_ ? elbow_min_ : -M_PI,
      elbow_limit_enabled_ ? elbow_max_ : M_PI);
    geometry_msgs::msg::Pose preferred = pose;
    tf2::Quaternion q_preferred;
    q_preferred.setRPY(
      angles::from_degrees(-180.0), 0.0, angles::from_degrees(tukamukai::kPreferredHandDeg));
    preferred.orientation = tf2::toMsg(q_preferred);

    // 解の条件：ねじり 2 つが ±tol_deg 以内、肘が set_elbow_limit の範囲内
    const double tol = angles::from_degrees(tol_deg);
    const auto acceptable = [this, tol](
      moveit::core::RobotState * s, const moveit::core::JointModelGroup * g,
      const double * values) {
        s->setJointGroupPositions(g, values);
        const double elbow = s->getVariablePosition(kElbowJoint);
        return std::abs(s->getVariablePosition(kTwistJoint)) <= tol &&
               std::abs(s->getVariablePosition(kForearmTwistJoint)) <= tol &&
               (!elbow_limit_enabled_ || (elbow >= elbow_min_ && elbow <= elbow_max_));
      };
    auto * group = state->getJointModelGroup("arm");
    if (!flat) {
      state->setVariablePosition(kPanJoint, std::atan2(pose.position.y, pose.position.x));
      state->setVariablePosition(kTwistJoint, 0.0);
      state->setVariablePosition(kForearmTwistJoint, 0.0);
      if (state->setFromIK(group, preferred, 1.0, acceptable)) {return state;}
      return nullptr;
    }
    for (int attempt = 0; attempt < 6; ++attempt) {
      const double sign = attempt % 2 == 0 ? 1.0 : -1.0;
      const double delta = attempt == 0 ? 0.0 : sign * angles::from_degrees(2.0 * attempt);
      state->setVariablePosition(kPanJoint, std::atan2(pose.position.y, pose.position.x));
      state->setVariablePosition(kShoulderTiltJoint, flat->shoulder + delta);
      state->setVariablePosition(kElbowJoint, flat->elbow - delta);
      state->setVariablePosition(kWristBendJoint, flat->wrist);
      state->setVariablePosition(kTwistJoint, 0.0);
      state->setVariablePosition(kForearmTwistJoint, 0.0);
      if (state->setFromIK(group, preferred, 1.0, acceptable)) {return state;}
    }
    return nullptr;
  }

  // 手の向きの候補のうち、手が届く最初のものを選ぶ（腕は動かさない）。
  // つかむ場所の真上（つかむ手の向き）、置く場所の真上（運んできた手の向き、置く手の向き）の
  // 3 か所で、手首の関節が可動範囲に収まるかを確かめる。届く候補がなければ false
  bool choose_reachable_yaw(
    const std::vector<tukamukai::GraspYaw> & candidates,
    const geometry_msgs::msg::Pose & pick_above, const geometry_msgs::msg::Pose & place_above,
    const double tol_deg, const rclcpp::Logger & logger, tukamukai::GraspYaw & chosen)
  {
    const auto pick_state = solve_planar_ik(pick_above, tol_deg);
    const auto place_state = solve_planar_ik(place_above, tol_deg);
    if (!pick_state || !place_state) {
      RCLCPP_ERROR(logger, "[yaw] no IK solution above the %s", pick_state ? "place" : "piece");
      return false;
    }
    const auto reachable = [](const moveit::core::RobotState & base, const double yaw) {
        moveit::core::RobotState state(base);
        return wrist_target_for_yaw(state, yaw).has_value();
      };
    for (const auto & g : candidates) {
      const bool ok = reachable(*pick_state, g.pick_hand) &&
        reachable(*place_state, g.pick_hand) && reachable(*place_state, g.place_hand);
      RCLCPP_INFO(
        logger, "[yaw] hand yaw %.1f -> %.1f (wrist turn %.1f%s) [deg] : %s", g.pick_hand,
        g.place_hand, g.wrist_turn, g.flipped ? ", handle from the other side" : "",
        ok ? "reachable" : "out of the wrist range");
      if (ok) {
        chosen = g;
        return true;
      }
    }
    RCLCPP_ERROR(logger, "[yaw] no reachable hand yaw");
    return false;
  }

  // 今の手の向き（手首の付け根の yaw）[deg]。手を真下に向けているときの値
  double current_hand_yaw_deg()
  {
    const auto q = move_group_arm_->getCurrentPose().pose.orientation;
    double roll, pitch, yaw;
    tf2::Matrix3x3(tf2::Quaternion(q.x, q.y, q.z, q.w)).getRPY(roll, pitch, yaw);
    return angles::to_degrees(yaw);
  }

  // Pose の手の向き（yaw）[deg]
  static double yaw_deg_of(const geometry_msgs::msg::Pose & pose)
  {
    double roll, pitch, yaw;
    tf2::Matrix3x3(tf2::Quaternion(
        pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w))
    .getRPY(roll, pitch, yaw);
    return angles::to_degrees(yaw);
  }

  // state の腕の形のまま、手の向きを target_yaw_deg にする手首の関節（関節 7）の角度 [rad] を
  // 求める。可動範囲（余裕 kWristMarginDeg つき）に収まらなければ、値なし。
  // 手首の関節を回す向きと、手の向きが変わる向きの関係は腕の形で変わるので、
  // ロボットのモデルで関節を少し回したときの手の向きの変化から、回す向きを決める。
  // 手の向きは 360° で同じなので、回す向きは短いほうから試し、だめなら反対回りも試す
  static std::optional<double> wrist_target_for_yaw(
    moveit::core::RobotState & state, const double target_yaw_deg)
  {
    state.update();
    const auto * link = state.getLinkModel("crane_x7_gripper_base_link");
    const auto yaw_of = [&]() {
        const Eigen::Matrix3d r = state.getGlobalLinkTransform(link).rotation();
        return angles::to_degrees(std::atan2(r(1, 0), r(0, 0)));
      };
    const double wrist0 = state.getVariablePosition(kWristJoint);
    const double yaw0 = yaw_of();
    state.setVariablePosition(kWristJoint, wrist0 + angles::from_degrees(1.0));
    state.update();
    const double sign = tukamukai::normalize_deg(yaw_of() - yaw0) > 0.0 ? 1.0 : -1.0;
    state.setVariablePosition(kWristJoint, wrist0);
    state.update();

    const double turn = tukamukai::normalize_deg(target_yaw_deg - yaw0);
    const auto & bounds = state.getRobotModel()->getVariableBounds(kWristJoint);
    const double margin = angles::from_degrees(kWristMarginDeg);
    for (const double t : {turn, turn > 0.0 ? turn - 360.0 : turn + 360.0}) {
      const double wrist = wrist0 + sign * angles::from_degrees(t);
      if (wrist >= bounds.min_position_ + margin && wrist <= bounds.max_position_ - margin) {
        return wrist;
      }
    }
    return std::nullopt;
  }

  // state の手首の関節（関節 7）だけを回して、手の向きを target_yaw_deg にする
  // （手首の付け根は手首の関節の軸の上にあるので、手の位置は変わらない）。
  // turn_deg：手首の関節を回す量（手の向きの変化とは符号が逆のことがある）。
  // 可動範囲を超えるときは false（state は変えない）
  bool turn_wrist_in_state(
    moveit::core::RobotState & state, const double target_yaw_deg,
    const rclcpp::Logger & logger, double & turn_deg)
  {
    const auto wrist = wrist_target_for_yaw(state, target_yaw_deg);
    if (!wrist) {
      RCLCPP_ERROR(
        logger, "[wrist] hand yaw %.1f deg is out of the wrist range (wrist joint now %.1f deg)",
        target_yaw_deg, angles::to_degrees(state.getVariablePosition(kWristJoint)));
      return false;
    }
    turn_deg = angles::to_degrees(*wrist - state.getVariablePosition(kWristJoint));
    state.setVariablePosition(kWristJoint, *wrist);
    state.update();
    return true;
  }

  // 手首の関節（関節 7）だけを回して、手の向きを target_yaw_deg にする（手の位置は変わらない）
  bool rotate_wrist_to(const double target_yaw_deg, const rclcpp::Logger & logger)
  {
    char text[120];
    std::snprintf(text, sizeof(text), "Rotate the wrist to hand yaw %.1f [deg]", target_yaw_deg);
    if (!confirm_step(text)) {return false;}

    auto state = move_group_arm_->getCurrentState(2.0);
    if (!state) {return false;}
    const double yaw0 = current_hand_yaw_deg();
    double turn = 0.0;
    if (!turn_wrist_in_state(*state, target_yaw_deg, logger, turn)) {return false;}
    std::vector<double> joints;
    state->copyJointGroupPositions("arm", joints);
    move_group_arm_->setJointValueTarget(joints);
    if (!move_arm_with_retry()) {return false;}
    RCLCPP_INFO(
      logger, "[wrist] wrist joint turned %.1f: hand yaw %.1f -> %.1f (target %.1f) [deg]", turn,
      yaw0,
      current_hand_yaw_deg(), target_yaw_deg);
    return true;
  }

  // 肘の角度の範囲 [deg] を set_constraints に加える。
  // 肘を折りたたみすぎて、手が根本にぶつかるのを防ぐ（0 に近いほど腕が伸びる）
  void set_elbow_limit(const double min_deg, const double max_deg)
  {
    elbow_limit_enabled_ = true;
    elbow_min_ = angles::from_degrees(min_deg);
    elbow_max_ = angles::from_degrees(max_deg);
  }

  // 設定された関節可動制限をクリアする
  void clear_constraints()
  {
    move_group_arm_->clearPathConstraints();
  }

private:
  // ステップ実行の確認。実行してよければ true
  //   Enter      : 実行する
  //   q + Enter  : 中止する（以後の動作はすべて実行されない）
  // 入力を受け取れない場合（端末につながっていないとき）も、安全のため中止する
  bool confirm_step(const std::string & description)
  {
    if (aborted_) {return false;}
    if (!step_by_step_) {return true;}
    if (skip_next_confirm_) {
      skip_next_confirm_ = false;
      return true;
    }

    ++step_count_;
    std::cout << "\n[STEP " << step_count_ << "] " << description
              << "\n  Enter = run / q + Enter = abort > " << std::flush;

    std::string line;
    if (!std::getline(std::cin, line) || line == "q" || line == "Q") {
      aborted_ = true;
      std::cout << "Aborted. No further motion will be executed." << std::endl;
      return false;
    }
    return true;
  }

  std::shared_ptr<MoveGroupInterface> move_group_arm_;
  int move_attempts_ = 1;
  double held_scale_ = 1.0;
  double empty_scale_ = 1.0;
  bool holding_ = false;
  std::shared_ptr<MoveGroupInterface> move_group_gripper_;
  double gripper_open_ = angles::from_degrees(20.0);
  double gripper_grasp_ = angles::from_degrees(10.0);
  moveit_msgs::msg::Constraints path_constraints_;
  bool elbow_limit_enabled_ = false;
  double elbow_min_ = 0.0;
  double elbow_max_ = 0.0;
  bool step_by_step_ = false;
  bool aborted_ = false;
  bool skip_next_confirm_ = false;
  int step_count_ = 0;
};

// 手の位置 [m] と姿勢 [deg]
struct HandPose
{
  double x, y, z;
  double roll, pitch, yaw;
};

// ケースの設定。値は launch の引数で変えられる（未決定なので仮の値から始める）
// 行が増える向き = ロボットの +X（前）、列が増える向き = ロボットの +Y（左）
struct CaseConfig
{
  double origin_x;   // マス(行0, 列0)の中心のx [m]
  double origin_y;   // マス(行0, 列0)の中心のy [m]
  double cell_size;  // 1マスの一辺 [m]
};

// ソルバーの回転角 → 手の向き(yaw) の変換設定
struct YawConfig
{
  double at_rot0;  // ソルバーの回転角が0のときの手の向き [deg]
  double sign;     // ソルバーの回転(時計回り)に対する yaw の増減の向き。+1 か -1
};

// 角度を (-180, 180] に収める
double normalize_deg(double a)
{
  while (a > 180.0) {a -= 360.0;}
  while (a <= -180.0) {a += 360.0;}
  return a;
}

// HandPose（位置 [m]、姿勢 [deg]）→ geometry_msgs の Pose
geometry_msgs::msg::Pose to_pose(const HandPose & h)
{
  geometry_msgs::msg::Pose p;
  p.position.x = h.x;
  p.position.y = h.y;
  p.position.z = h.z;
  tf2::Quaternion q;
  q.setRPY(angles::from_degrees(h.roll), angles::from_degrees(h.pitch),
    angles::from_degrees(h.yaw));
  p.orientation = tf2::toMsg(q);
  return p;
}

// (行, 列, ソルバーの回転角) → 手の位置と向き
// 行・列は小数でもよい（4隅や中央を調べるため）
HandPose make_place_pose(
  const CaseConfig & c, const YawConfig & yc,
  const double row, const double col, const double rotation_deg, const double z)
{
  HandPose p;
  p.x = c.origin_x + c.cell_size * row;
  p.y = c.origin_y + c.cell_size * col;
  p.z = z;
  p.roll = -180.0;
  p.pitch = 0.0;
  p.yaw = normalize_deg(yc.at_rot0 + yc.sign * rotation_deg);
  return p;
}

// 1個を掴んで置く。途中で失敗したら、そこで止めて false を返す
bool pick_and_place_once(
  PickAndPlace & robot, const HandPose & pick, const HandPose & place, const double lift)
{
  // 指定した位置の、高さ z へ手を動かす
  auto go = [&robot](const HandPose & p, const double z) {
      return robot.control_arm(p.x, p.y, z, p.roll, p.pitch, p.yaw);
    };

  // ピック動作
  if (!go(pick, lift)) {return false;}                                         // 物体の上へ
  if (!go(pick, pick.z)) {return false;}                                       // 降りる
  if (!robot.grasp_gripper()) {return false;}                                  // 掴む
  if (!go(pick, lift)) {return false;}                                         // 持ち上げる

  // プレース動作
  if (!go(place, lift)) {return false;}                                        // 置く位置の上へ
  if (!go(place, place.z)) {return false;}                                     // 下ろす
  if (!robot.open_gripper()) {return false;}                                   // 離す
  if (!go(place, lift)) {return false;}                                        // 持ち上げる
  return true;
}

// Enter が押されたら true になるフラグを返す（別スレッドで入力を待つ）。
// 入力を受け取れない場合（端末につながっていないとき）も、安全のためすぐ true にする。
// スレッドは呼び出し元の関数が終わっても残るので、フラグは shared_ptr で共有する
std::shared_ptr<std::atomic<bool>> start_enter_watcher()
{
  auto stop = std::make_shared<std::atomic<bool>>(false);
  std::thread([stop]() {
      std::string line;
      std::getline(std::cin, line);
      *stop = true;
    }).detach();
  return stop;
}

// テスト5：手を真下に向けた開始位置から、まっすぐゆっくり下ろし、Enter で止める。
// 止めた高さを表示するので、つかむ高さ（pick_z）を決めるのに使う
bool run_lower_test(
  PickAndPlace & robot, const rclcpp::Logger & logger, const HandPose & start,
  const double min_z, const double speed)
{
  if (!robot.control_arm(start.x, start.y, start.z, start.roll, start.pitch, start.yaw)) {
    RCLCPP_ERROR(logger, "[lower] could not move to the start pose");
    return false;
  }
  std::cout << "\n[lower] The hand goes down from z=" << start.z << " to z=" << min_z
            << " [m] at " << speed * 100.0 << " [cm/s].\n"
            << "  Press Enter to stop." << std::endl;
  const auto stop = start_enter_watcher();

  bool stopped_by_user = false;
  const bool ok = robot.move_hand_vertical(min_z, speed, stop, logger, stopped_by_user);
  const double z = robot.current_hand_z();
  if (stopped_by_user) {
    RCLCPP_INFO(logger, "[lower] stopped at z=%.3f [m]  -> try pick_z:=%.3f", z, z);
  } else {
    RCLCPP_INFO(logger, "[lower] %s at z=%.3f [m] (without Enter)", ok ? "reached" : "FAILED", z);
  }
  return ok;
}

// テスト6：今の位置から、グリッパはそのままで手をまっすぐ dz [m] 持ち上げ、
// 同じ道をまっすぐ下ろして元の位置に戻し、グリッパを開いて離す
bool run_lift_place(
  PickAndPlace & robot, const rclcpp::Logger & logger, const double dz, const double speed,
  const double release_deg)
{
  const double z0 = robot.current_hand_z();
  RCLCPP_INFO(logger, "[lift_place] start z=%.3f -> lift to z=%.3f [m]", z0, z0 + dz);
  bool stopped = false;
  if (!robot.move_hand_vertical(z0 + dz, speed, nullptr, logger, stopped)) {
    RCLCPP_ERROR(logger, "[lift_place] lifting failed");
    return false;
  }
  std::this_thread::sleep_for(std::chrono::seconds(1));
  if (!robot.move_hand_vertical(z0, speed, nullptr, logger, stopped)) {
    RCLCPP_ERROR(logger, "[lift_place] going back down failed");
    return false;
  }
  if (!robot.move_gripper_angle(angles::from_degrees(release_deg))) {
    RCLCPP_ERROR(logger, "[lift_place] opening the gripper failed");
    return false;
  }
  RCLCPP_INFO(
    logger, "[lift_place] placed at z=%.3f [m], gripper -> %.1f [deg]",
    robot.current_hand_z(), release_deg);
  return true;
}

// テスト8：指先を、ロボットの高さ 0（base_link、土台の底の高さ）の tip_z [m] に合わせて止める。
// 机の面がロボットの高さ 0 からどれだけ低いかを、指先から机までを定規で測って調べるため。
// 指を閉じ（0°）、(x, y) の真上から手を真下に向けてまっすぐ下ろす。腕の重さで下がる分は、
// 高さも含めて補正する（comp.use_z を true にする）。指先は手首の付け根（gripper_base_link）
// から finger_length [m] 下にあるとして計算する
bool run_fingertip_zero(
  PickAndPlace & robot, const rclcpp::Logger & logger, const double x, const double y,
  const double tip_z, const double finger_length, const double speed, CompConfig comp,
  const double planar_tol_deg, const bool comp_stop_on_fail)
{
  comp.enabled = true;
  comp.use_z = true;
  // 高さ（10〜17 mm）と前後（約 10 mm）のずれが合わさるので、補正の上限を広げる。
  // 机は高さ 0 より約 3 cm 低いので、25 mm 動き直しても机には届かない
  comp.max_total = std::max(comp.max_total, 0.025);
  comp.max_iter = std::max(comp.max_iter, 3);
  HandPose hand{x, y, tip_z + finger_length, -180.0, 0.0, -90.0};
  HandPose above = hand;
  above.z += 0.05;
  Offset offset;
  RCLCPP_INFO(
    logger, "[fingertip_zero] fingertip -> (%.3f, %.3f, %.3f) [m], hand (gripper_base_link) z=%.3f",
    x, y, tip_z, hand.z);
  const auto step = [&logger](const bool ok, const char * what) {
      RCLCPP_INFO(logger, "[fingertip_zero] %s : %s", what, ok ? "OK" : "FAILED");
      return ok;
    };
  const bool ok =
    step(robot.move_gripper_angle(PickAndPlace::GRIPPER_CLOSE), "close the fingers") &&
    step(robot.move_arm_planar(to_pose(above), planar_tol_deg, logger, "move above"),
    "move above") &&
    step(robot.move_hand_compensated(
      to_pose(hand), speed, comp, offset, logger, "go down", comp_stop_on_fail), "go down");
  if (ok) {
    RCLCPP_INFO(
      logger, "[fingertip_zero] The fingertip is now at height %.3f m. Measure from the "
      "fingertip to the table with a ruler.", tip_z);
  }
  return ok;
}

// 1 個のピースをつかんで置くのに必要な値
struct PieceMove
{
  char kind;               // ピースの種類
  double pick_x, pick_y;   // つかむ位置（取っ手）[m]
  double pick_piece_deg;   // つかむときのピースの向き [deg]
  double place_x, place_y;   // 置く位置（取っ手）[m]
  double place_piece_deg;  // 置くときのピースの向き [deg]
};

// つかみ方・置き方の、ピースによらない設定
struct MotionConfig
{
  double pick_z;           // つかむ高さ（手首の付け根）[m]
  double lower_min_z;      // step_by_step で下げられる高さの下限 [m]
  double release_dz;       // 置くとき、つかむ高さよりこれだけ上で離す [m]
  double dz;               // 持ち上げる高さ [m]
  // まっすぐ動かすときの速さ [m/s]。ピースの近く（つかむために下ろす・置く）は near_speed で遅く、
  // それ以外（真上での位置合わせ・持ち上げる・横へ運ぶ・離れる）は carry_speed で速く動かす。
  // 1 個の時間の大半はこの直線の動きで、speed_scale は効かない（関節で動く区間だけに効く）
  double near_speed;
  double carry_speed;
  double grasp_deg;        // つかむ指の角度 [deg]
  double pick_open_deg;    // つかむ前に開く指の角度 [deg]
  double place_open_deg;   // 置いて離すときの指の角度 [deg]
  double hand_offset_deg;  // 手の向き - ピースの向き [deg]
  double planar_tol_deg;   // 腕を平らな形にするときの、ねじりの許容 [deg]
  CompConfig comp;
  // つかむために下ろすときの手の傾きの目標 [deg]。指先が前（+x）へ傾くと正。実機では、
  // 水平を目標にしても指先が下がって本体を掴んだので（#80）、わざと傾けた向きを目標にする
  double grasp_tilt_front_deg;
  // 握ったあと、指の角度がこれより小さければ「何もつかめていない」とみなして止める [deg]。
  // 0 以下なら止めない（角度の表示だけ）。取っ手（厚さ 4 mm）を挟むと指は閉じきらない
  double grasp_check_min_deg;
  bool comp_stop_on_fail;
  bool refine_stop_on_fail;
  // 下ろすとき（つかむ・置く）、目標のこれだけ上までは carry_speed で速く下ろし、残りだけ
  // near_speed でゆっくり下ろす [m]（2026-12-19、時間を縮めるため）。0 以下なら全部 near_speed
  double slow_dz;
  // ピースを持っていないときの直線の速さ [m/s]（つかむために下ろす前半・離れる・真上での位置合わせ）
  double empty_speed;
  // 横に運びながら手首を回すときの、手の向きの速さ [deg/s]。0 以下なら運んでから回す（前と同じ）
  double carry_turn_speed_deg;
};

// 手の向きを選ぶ（腕は動かさない）。届く候補がなければ false
bool choose_yaw_for(
  PickAndPlace & robot, const rclcpp::Logger & logger, const PieceMove & m,
  const MotionConfig & c, tukamukai::GraspYaw & yaw)
{
  const HandPose pick_above{m.pick_x, m.pick_y, c.pick_z + c.dz, -180.0, 0.0, -90.0};
  const HandPose place_above{m.place_x, m.place_y, c.pick_z + c.dz, -180.0, 0.0, -90.0};
  return robot.choose_reachable_yaw(
    tukamukai::grasp_yaw_candidates(
      m.kind, m.pick_piece_deg, m.place_piece_deg, c.hand_offset_deg),
    to_pose(pick_above), to_pose(place_above), c.planar_tol_deg, logger, yaw);
}

// 1 個のピースを運ぶ：つかむ場所の真上へ移動（腕は平らな形）→ 指を開く → まっすぐ下ろす →
// つかむ → まっすぐ持ち上げる → 手の向きを変えずに、置く場所の真上へまっすぐ運ぶ →
// 手首を回して向きを合わせる → まっすぐ下ろす → 指を開いて離す → まっすぐ持ち上げる。
// 手は常に真下を向く。目標はすべて「本来あるべき位置と向き」から計算する（測った値を使うと、
// ずれがたまる）。comp.enabled なら、腕が手前で止まるぶんを補正する（correct_position）
bool pick_and_place_piece(
  PickAndPlace & robot, const rclcpp::Logger & logger, const PieceMove & m,
  MotionConfig & c, const tukamukai::GraspYaw & yaw)
{
  HandPose pick{m.pick_x, m.pick_y, c.pick_z, -180.0, 0.0, yaw.pick_hand};
  HandPose above = pick;
  above.z += c.dz;
  HandPose place{
    m.place_x, m.place_y, c.pick_z + c.release_dz, -180.0, 0.0, yaw.place_hand};
  HandPose place_above = place;
  place_above.z = above.z;
  // 横に運ぶあいだは、つかんだときの手の向きのまま。置く場所の真上で手首を回す
  HandPose place_above_before_turn = place_above;
  place_above_before_turn.yaw = yaw.pick_hand;

  RCLCPP_INFO(
    logger, "[pick_move] pick (%.3f, %.3f, %.3f) -> place (%.3f, %.3f, %.3f) [m], "
    "compensation %s", pick.x, pick.y, pick.z, place.x, place.y, place.z,
    c.comp.enabled ? "ON" : "OFF");
  RCLCPP_INFO(
    logger, "[pick_move] piece %c: piece yaw %.1f -> %.1f, hand yaw %.1f -> %.1f "
    "(wrist turn %.1f%s) [deg]", m.kind, m.pick_piece_deg, m.place_piece_deg, yaw.pick_hand,
    yaw.place_hand, yaw.wrist_turn, yaw.flipped ? ", handle grasped from the other side" : "");
  const std::string piece_context = "piece " + std::string(1, m.kind) + " (" +
    std::to_string(m.pick_x) + ", " + std::to_string(m.pick_y) + ")";

  bool stopped = false;
  const auto step = [&logger](const bool ok, const char * what) {
      RCLCPP_INFO(logger, "[pick_move] %s : %s", what, ok ? "OK" : "FAILED");
      return ok;
    };
  // 下ろす前半：目標（target、補正前）の slow_dz 上まで carry_speed でまっすぐ下ろす。
  // 補正のずらし量（offset）は、真上で測った値をそのまま使い、ここでは測り直さない
  // （最後の slow_dz をゆっくり下ろしたあとに、いつもどおり測って直す）
  const auto fast_down = [&](
    const geometry_msgs::msg::Pose & target, const double from_z, const Offset & offset,
    const double speed, const char * what) {
      if (c.slow_dz <= 0.0 || from_z - target.position.z <= c.slow_dz + 0.005) {return true;}
      geometry_msgs::msg::Pose command = target;
      command.position.z += c.slow_dz;
      if (c.comp.enabled) {
        command.position.x += offset.x;
        command.position.y += offset.y;
        command.position.z += offset.z;
        command.orientation = tilt_orientation(target.orientation, offset.rx, offset.ry);
      }
      const std::string name = std::string(what) + " (fast part)";
      return step(
        robot.move_hand_cartesian(
          {command}, speed, nullptr, logger, stopped, name, false, !c.comp.enabled),
        name.c_str());
    };
  const auto straight = [&](const HandPose & to, const double speed, const char * what) {
      return step(
        robot.move_hand_cartesian({to_pose(to)}, speed, nullptr, logger, stopped, what),
        what);
    };
  // 握る・離すと同時に、持っているかを切り替える（関節で動く速さの倍率が変わる）
  const auto gripper = [&](const double deg, const bool holding, const char * what) {
      const bool ok = step(robot.move_gripper_angle(angles::from_degrees(deg)), what);
      if (ok) {robot.set_holding(holding);}
      return ok;
    };
  // 補正は、つかむ場所・置く場所のそれぞれで、まず真上（周りに当たらない高さ）で横の位置を
  // 合わせ、同じずらし量のまま下ろし、下でもう一度合わせる。場所ごとにずらし量を測り直す
  Offset at_pick;
  Offset at_place;
  const auto compensated = [&](
    const HandPose & to, const double speed, Offset & offset, const char * what) {
      return step(
        robot.move_hand_compensated(
          to_pose(to), speed, c.comp, offset, logger, piece_context + ": " + what,
          c.comp_stop_on_fail), what);
    };
  // つかむために下ろすときだけ、手を grasp_tilt_front_deg だけ傾けた向きを目標にする
  // （base_link の y 軸まわりに +θ 回すと、指先は後ろへ θ 傾く）
  const auto compensated_tilted = [&](const HandPose & to, Offset & offset, const char * what) {
      if (std::string(what) == "go down") {
        if (!robot.adjust_pick_z(c.pick_z, c.lower_min_z, logger)) {return false;}
        pick.z = c.pick_z;
        above.z = c.pick_z + c.dz;
        place.z = c.pick_z + c.release_dz;
        place_above.z = above.z;
        place_above_before_turn.z = above.z;
      }
      geometry_msgs::msg::Pose target = to_pose(to);
      target.orientation = tilt_orientation(
        target.orientation, 0.0, angles::from_degrees(-c.grasp_tilt_front_deg));
      if (!fast_down(target, above.z, offset, c.empty_speed, what)) {return false;}
      return step(
        robot.move_hand_compensated(
          target, c.near_speed, c.comp, offset, logger, piece_context + ": " + what,
          c.comp_stop_on_fail), what);
    };
  // 置く場所の上へ運ぶ。まっすぐ運べないとき（つかんだときの腕の形によっては、途中で関節の
  // 限界に当たる。2026-12-14 の Mock の 8×8 で、右の置き場の土台に近い L から奥へ運ぶとき）は、
  // 関節で動く普通の計画で運ぶ。持ち上げた高さなので、周りには当たらない
  // 横に運びながら手首を回す（carry_turn_speed_deg > 0、2026-12-19）。回す向きを決めるため、
  // 45° 以内ごとに中継点を置く（まっすぐな動きは、中継点のあいだを近い向きで回る）。
  // まっすぐ計算できなければ false（腕は動かない）で、運んでから回す前のやり方に戻す
  bool turned_while_carrying = false;
  const auto carry_and_turn = [&]() {
      const double dist = std::hypot(place_above.x - above.x, place_above.y - above.y);
      if (c.carry_turn_speed_deg <= 0.0 || std::abs(yaw.wrist_turn) < 0.5 || dist < 0.04) {
        return false;
      }
      const int n = std::max(2, static_cast<int>(std::ceil(std::abs(yaw.wrist_turn) / 45.0)));
      std::vector<geometry_msgs::msg::Pose> waypoints;
      for (int i = 1; i <= n; ++i) {
        const double r = static_cast<double>(i) / n;
        HandPose w = place_above;
        w.x = above.x + (place_above.x - above.x) * r;
        w.y = above.y + (place_above.y - above.y) * r;
        w.yaw = yaw.pick_hand + yaw.wrist_turn * r;
        geometry_msgs::msg::Pose command = to_pose(w);
        if (c.comp.enabled) {
          command.position.x += at_place.x;
          command.position.y += at_place.y;
          command.position.z += at_place.z;
          command.orientation = tilt_orientation(command.orientation, at_place.rx, at_place.ry);
        }
        waypoints.push_back(command);
      }
      const char * what = "move sideways and turn the wrist";
      if (!robot.move_hand_cartesian(
          waypoints, c.carry_speed, nullptr, logger, stopped, what, false, false,
          c.carry_turn_speed_deg))
      {
        return false;
      }
      turned_while_carrying = true;
      // 手の向きが置く向きになったかを確かめ、ずれていれば手首だけ回して合わせる
      const double yaw_error = std::remainder(robot.current_hand_yaw_deg() - yaw.place_hand, 360.0);
      RCLCPP_INFO(
        logger, "[pick_move] %s (%.0f deg) : OK, hand yaw error %.1f deg", what, yaw.wrist_turn,
        yaw_error);
      if (std::abs(yaw_error) > 2.0 &&
        !step(robot.rotate_wrist_to(yaw.place_hand, logger), "rotate the wrist (fix)"))
      {
        return false;
      }
      return !c.comp.enabled || step(
        robot.correct_position(
          to_pose(place_above), c.carry_speed, c.comp, at_place, logger,
          piece_context + ": " + what, c.comp_stop_on_fail),
        "correct above the place");
    };
  const auto move_sideways = [&]() {
      if (carry_and_turn()) {return true;}
      if (turned_while_carrying || robot.aborted()) {return false;}
      if (compensated(place_above_before_turn, c.carry_speed, at_place, "move sideways")) {
        return true;
      }
      if (robot.aborted()) {return false;}
      RCLCPP_WARN(
        logger,
      "[pick_move] move sideways: the straight line is blocked; moving by joints instead");
      return step(
        robot.move_arm_planar(
          to_pose(place_above_before_turn), c.planar_tol_deg, logger, "move sideways (joints)"),
        "move sideways (joints)") &&
             (!c.comp.enabled ||
             step(
               robot.correct_position(
                 to_pose(place_above_before_turn), c.carry_speed, c.comp, at_place, logger,
                 piece_context + ": move sideways (joints)", c.comp_stop_on_fail),
               "correct above the place"));
    };
  // 置く場所へまっすぐ下ろす。運んできた腕の形によっては、下ろす途中で関節の限界に当たる
  // （2026-12-14 の Mock の 8×8 で、土台に近い置き場から土台に近いマスへ運んだ O）。そのときは、
  // 置く場所の真上で腕を平らな形（ねじりがほぼ 0）に組み直してから、もう一度まっすぐ下ろす。
  // 下ろす先は同じなので、置く位置は変わらない
  const auto put_down = [&]() {
      if (fast_down(to_pose(place), place_above.z, at_place, c.carry_speed, "put down") &&
        compensated(place, c.near_speed, at_place, "put down"))
      {
        return true;
      }
      if (robot.aborted()) {return false;}
      RCLCPP_WARN(
        logger, "[pick_move] put down: the straight line is blocked; "
        "re-forming the arm above the place and trying again");
      return step(
        robot.move_arm_planar(
          to_pose(place_above), c.planar_tol_deg, logger, "above the place (re-formed)"),
        "above the place (re-formed)") &&
             compensated(place, c.near_speed, at_place, "put down (again)");
    };
  // 握ったあとの指の角度を表示し、閉じきっていたら（空振り）指を開いて持ち上げ、止める
  const auto check_grasp = [&]() {
      const double deg = angles::to_degrees(robot.current_gripper_angle());
      if (std::isnan(deg)) {
        if (c.grasp_check_min_deg > 0.0) {
          RCLCPP_ERROR(
            logger, "[pick_move] stopped at piece %c (%.3f, %.3f): grasp check could not read "
            "finger angle (threshold %.2f deg)", m.kind, m.pick_x, m.pick_y,
            c.grasp_check_min_deg);
          gripper(c.pick_open_deg, false, "open (grasp angle unavailable)");
          straight(above, c.empty_speed, "lift (grasp angle unavailable)");
          return false;
        }
        RCLCPP_INFO(logger, "[pick_move] finger angle unavailable; grasp check is off");
        return true;
      }
      const bool ok = c.grasp_check_min_deg <= 0.0 || deg >= c.grasp_check_min_deg;
      RCLCPP_INFO(
        logger, "[pick_move] finger angle after grasp: %.2f deg (check %s %.2f)", deg,
        c.grasp_check_min_deg <= 0.0 ? "off," : (ok ? "OK >=" : "FAILED <"),
        c.grasp_check_min_deg);
      if (!ok) {
        RCLCPP_ERROR(
          logger, "[pick_move] stopped at piece %c (%.3f, %.3f): grasp check failed, "
          "finger angle %.2f deg is below %.2f deg", m.kind, m.pick_x, m.pick_y, deg,
          c.grasp_check_min_deg);
        gripper(c.pick_open_deg, false, "open (empty)");
        straight(above, c.empty_speed, "lift (empty)");
      }
      return ok;
    };
  return
    // 真上へは、腕を「平らな形」（ねじりがほぼ 0）にして移動する。左右へ運ぶとき、
    // ねじりの関節が制限に当たって途中で止まらないように（move_arm_planar）
    step(
    robot.move_arm_planar(to_pose(above), c.planar_tol_deg, logger, "move above the piece"),
    "move above the piece") &&
    step(
    !c.comp.enabled ||
    robot.correct_position(
      to_pose(above), c.empty_speed, c.comp, at_pick, logger,
      piece_context + ": above the piece",
      c.comp_stop_on_fail),
    "correct above the piece") &&
    step(robot.move_gripper_angle(angles::from_degrees(c.pick_open_deg)), "open") &&
    compensated_tilted(pick, at_pick, "go down") &&
    gripper(c.grasp_deg, true, "grasp") &&
    check_grasp() &&
    straight(above, c.carry_speed, "lift") &&
    move_sideways() &&
    (std::abs(yaw.wrist_turn) < 0.5 || turned_while_carrying ||
    step(robot.rotate_wrist_to(yaw.place_hand, logger), "rotate the wrist")) &&
    put_down() &&
    gripper(c.place_open_deg, false, "release") &&
    straight(place_above, c.empty_speed, "move away");
}

// テスト7：1 個のピースをつかんで、(dx, dy) [m] だけ横に運んで置く
bool run_pick_move(
  PickAndPlace & robot, const rclcpp::Logger & logger, const PieceMove & m,
  MotionConfig & c)
{
  tukamukai::GraspYaw yaw{};
  return choose_yaw_for(robot, logger, m, c, yaw) &&
         pick_and_place_piece(robot, logger, m, c, yaw);
}

// テスト9：決まった位置（置き場）に置いた 4 ピースを、4×4 のケースに敷き詰める（カメラなし）。
// 置き場は tray_x, tray_y を先頭にした 2×2 の格子で、ピースはすべて同じ向き（tray_piece_deg）。
// ソルバーの答えから置く位置・向きを計算する（board_geometry）。
// 途中で届かないと分かるとピースを持ったまま止まるので、動き出す前に全部のピースの手の向きを
// 確かめる。手首が 1 回も回らない組み合わせなら、動かさずに false を返す
// 途中で止まったときに、デモの画面へ理由を出すため、このプログラムの中で出たエラーのログ
// （MoveIt のものも含む）と、関節で動く経路の探し直しの失敗（[move] の警告）を、直近の数行だけ
// 覚えておく（2026-12-19）。rclcpp のログの出力先の手前に挟む
namespace error_log
{
struct Line
{
  double time;
  std::string text;
};
std::mutex mutex;
std::deque<Line> lines;
rcutils_logging_output_handler_t previous = nullptr;

void handler(
  const rcutils_log_location_t * location, int severity, const char * name,
  rcutils_time_point_value_t timestamp, const char * format, va_list * args)
{
  // どの動きで失敗したか（[pick_move] ... : FAILED、INFO）も拾う
  const bool move_warn = severity == RCUTILS_LOG_SEVERITY_WARN &&
    std::strncmp(format, "[move]", 6) == 0;
  const bool step_info = severity == RCUTILS_LOG_SEVERITY_INFO &&
    std::strncmp(format, "[pick_move] %s : %s", 19) == 0;
  if (severity >= RCUTILS_LOG_SEVERITY_ERROR || move_warn || step_info) {
    char buf[400];
    va_list copy;
    va_copy(copy, *args);
    std::vsnprintf(buf, sizeof(buf), format, copy);
    va_end(copy);
    const size_t len = std::strlen(buf);
    if (step_info && (len < 6 || std::strcmp(buf + len - 6, "FAILED") != 0)) {
      if (previous) {previous(location, severity, name, timestamp, format, args);}
      return;
    }
    std::lock_guard<std::mutex> lock(mutex);
    lines.push_back({static_cast<double>(timestamp) * 1e-9, buf});
    while (lines.size() > 8) {lines.pop_front();}
  }
  if (previous) {previous(location, severity, name, timestamp, format, args);}
}

// rclcpp::init のあとに呼ぶ
void install()
{
  previous = rcutils_logging_get_output_handler();
  rcutils_logging_set_output_handler(handler);
}

// 直近 within_sec 秒のログを、古い順に JSON の文字列の配列にする
std::string recent_json(const double within_sec = 60.0)
{
  std::lock_guard<std::mutex> lock(mutex);
  const double now = lines.empty() ? 0.0 : lines.back().time;
  std::string out = "[";
  bool first = true;
  for (const auto & l : lines) {
    if (now - l.time > within_sec) {continue;}
    std::string e;
    for (const char ch : l.text) {
      if (ch == '"' || ch == '\\') {
        e += '\\';
        e += ch;
      } else if (static_cast<unsigned char>(ch) < 0x20) {
        e += ' ';
      } else {
        e += ch;
      }
    }
    out += std::string(first ? "" : ", ") + "\"" + e + "\"";
    first = false;
  }
  return out + "]";
}
}  // namespace error_log

// fill_4x4 の解と進み具合を、トピック /tukamukai/plan（std_msgs/String、JSON）に出す（#35）。
// デモの画面（demo_view.py）が、これを読んで解の盤面と今何個目かを描く。
// 後から起動した画面にも届くよう、最後の 1 つを残す（transient_local）。
// {"rows": 4, "cols": 4, "pieces": [{"kind": "L", "cells": [[1, 0], ...]}, ...],
//  "current": 今運んでいる番号（0 から。なければ -1）, "done": 置いた数,
//  "phase": "ready" / "working" / "done" / "stopped",
//  "errors": ["...", ...]}（stopped のときだけ。直近のエラーのログ、古い順）
class PlanReporter
{
public:
  // solution の先頭 offset 個は、人が先に置いておいたピース（はじめから置いたものとして出す）
  void start(
    const rclcpp::Node::SharedPtr & node, int rows, int cols,
    const std::vector<tukamukai::Placement> & solution, int offset = 0)
  {
    init(node, rows, cols, solution, offset);
    update(-1, 0, "ready");
  }

  // 人がケースに置いたピースを読んでいるあいだ（player_prefill、2026-12-19）。placed は読めた
  // ピース。wait は待っている理由の符号（demo_board.py が日本語にする）、extra は足す JSON
  void waiting(
    const rclcpp::Node::SharedPtr & node, int rows, int cols,
    const std::vector<tukamukai::Placement> & placed, const std::string & wait,
    const std::string & extra = "")
  {
    init(node, rows, cols, placed, static_cast<int>(placed.size()));
    update(-1, 0, "waiting", ", \"wait\": \"" + wait + "\"" + extra);
  }

  // ロボットが置く順番を入れ替えたとき（同じ種類の置き先の入れ替え）に、出し直す
  void reorder(const std::vector<tukamukai::Placement> & order)
  {
    if (!pub_) {return;}
    std::vector<tukamukai::Placement> all = prefix_;
    all.insert(all.end(), order.begin(), order.end());
    set_pieces(all);
    update(current_, done_, "working");
  }

  // 覚えているピース（認識したピースの地図）を /tukamukai/seen に出す（JSON。demo_view.py が描く）
  void seen(const std::string & json)
  {
    if (!seen_pub_) {return;}
    std_msgs::msg::String msg;
    msg.data = json;
    seen_pub_->publish(msg);
  }

private:
  void init(
    const rclcpp::Node::SharedPtr & node, int rows, int cols,
    const std::vector<tukamukai::Placement> & solution, int offset)
  {
    offset_ = offset;
    rows_ = rows;
    cols_ = cols;
    prefix_.assign(solution.begin(), solution.begin() + std::min<size_t>(offset, solution.size()));
    if (!pub_) {
      pub_ = node->create_publisher<std_msgs::msg::String>(
        "/tukamukai/plan", rclcpp::QoS(1).transient_local());
      seen_pub_ = node->create_publisher<std_msgs::msg::String>(
        "/tukamukai/seen", rclcpp::QoS(1).transient_local());
    }
    set_pieces(solution);
  }

  void set_pieces(const std::vector<tukamukai::Placement> & solution)
  {
    char buf[64];
    pieces_ = "\"rows\": " + std::to_string(rows_) + ", \"cols\": " + std::to_string(cols_) +
      ", \"pieces\": [";
    for (size_t i = 0; i < solution.size(); ++i) {
      pieces_ += std::string(i ? ", " : "") + "{\"kind\": \"" + solution[i].kind +
        "\", \"cells\": [";
      for (size_t k = 0; k < solution[i].cells.size(); ++k) {
        std::snprintf(
          buf, sizeof(buf), "%s[%d, %d]", k ? ", " : "", solution[i].cells[k].row,
          solution[i].cells[k].col);
        pieces_ += buf;
      }
      pieces_ += "]}";
    }
    pieces_ += "]";
  }

public:
  // 何も start していなければ何もしない（fill_4x4 以外のモード）。current・done はロボットが
  // 置くピースの中での番号・数（先に置いたピースの分は、ここで足す）
  void update(int current, int done, const std::string & phase, const std::string & extra = "")
  {
    current_ = current;
    done_ = done;
    if (!pub_) {return;}
    std_msgs::msg::String msg;
    msg.data = "{" + pieces_ + ", \"current\": " +
      std::to_string(current < 0 ? -1 : current + offset_) + ", \"done\": " +
      std::to_string(done + offset_) + ", \"prefilled\": " + std::to_string(offset_) +
      ", \"phase\": \"" + phase + "\"" + extra + "}";
    pub_->publish(msg);
  }

  // 途中で止まったとき：最後に始めたピースのところで止まったことにする
  // 直近のエラーのログ（error_log）も "errors" に入れる。デモの画面が、理由を日本語にして出す
  void stopped() {update(current_, done_, "stopped", ", \"errors\": " + error_log::recent_json());}

private:
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr seen_pub_;
  std::string pieces_;
  std::vector<tukamukai::Placement> prefix_;
  int rows_ = 0;
  int cols_ = 0;
  int current_ = -1;
  int done_ = 0;
  int offset_ = 0;
};

PlanReporter & plan_reporter()
{
  static PlanReporter reporter;
  return reporter;
}

// つかむ位置：取っ手の位置 [m] とピースの向き [deg]（上から見て反時計回り）
struct PickSpot
{
  double x, y, piece_deg;
  std::string from;  // ログ用（"tray 1"、"piece_L_0" など）
};

// 決め打ちの置き場：答えの i 番目のピースは、置き場の i 番目（2 列に並べる）で待っている
std::vector<PickSpot> tray_spots(
  const size_t count, const double tray_x, const double tray_y, const double tray_dx,
  const double tray_dy, const double tray_piece_deg)
{
  std::vector<PickSpot> spots;
  for (size_t i = 0; i < count; ++i) {
    spots.push_back(
      {tray_x + static_cast<double>(i % 2) * tray_dx,
        tray_y + static_cast<double>(i / 2) * tray_dy, tray_piece_deg,
        "tray " + std::to_string(i + 1)});
  }
  return spots;
}

// tray_file の簡易 YAML（spots の各要素はインライン map）を読む。
std::optional<std::vector<tukamukai::TraySpot>> read_tray_file(const std::string & path)
{
  std::ifstream input(path);
  if (!input) {return std::nullopt;}
  const std::regex item(
    R"(\{\s*kind:\s*([A-Z]),\s*x:\s*([-+0-9.eE]+),\s*y:\s*([-+0-9.eE]+),\s*yaw_deg:\s*([-+0-9.eE]+)\s*\})");
  std::vector<tukamukai::TraySpot> result;
  std::string line;
  while (std::getline(input, line)) {
    std::smatch match;
    if (std::regex_search(line, match, item)) {
      result.push_back({match[1].str()[0], std::stod(match[2]), std::stod(match[3]),
          std::stod(match[4])});
    }
  }
  return result.empty() ? std::nullopt : std::optional<std::vector<tukamukai::TraySpot>>(result);
}

// 認識のノードが出す tf "piece_<種類>_<番号>"（base_link から見た取っ手の位置と向き）を読み、
// 答えの各ピースに割り当てる。必要なピースがそろうまで wait_sec 秒待ち、そろわなければ空を返す。
// 動いている途中の画像で作った古い結果を使わないよう、max_age_sec 秒より古い tf は使わない
// （static_transform_publisher のように時刻 0 で出している tf は、古さを見ない）。
// 認識のノードは 1 枚の画像のピースを同じ時刻で出す。画像ごとに番号（piece_L_0 と piece_L_1）が
// 入れ替わることがあるので、違う画像の tf を混ぜると 2 つが同じピースを指すおそれがある。
// そのため、同じ時刻の tf だけをまとめて使う（新しい時刻から順に、そろうものを探す）
// tf にある piece_<種類>_<番号> を、時刻ごとにまとめて読む（max_age_sec 秒より古いものは除く）
std::map<int64_t, std::vector<tukamukai::DetectedPiece>> read_piece_tf(
  const rclcpp::Node::SharedPtr & node, const tf2_ros::Buffer & buffer,
  const std::string & base_frame, const double max_age_sec)
{
  std::map<int64_t, std::vector<tukamukai::DetectedPiece>> by_stamp;
  for (const auto & name : buffer.getAllFrameNames()) {
    const auto kind = tukamukai::kind_from_frame(name);
    if (!kind) {continue;}
    geometry_msgs::msg::TransformStamped t;
    try {
      t = buffer.lookupTransform(base_frame, name, tf2::TimePointZero);
    } catch (const tf2::TransformException &) {
      continue;
    }
    const rclcpp::Time stamp(t.header.stamp, RCL_ROS_TIME);
    if (stamp.nanoseconds() != 0 && (node->now() - stamp).seconds() > max_age_sec) {
      continue;
    }
    by_stamp[stamp.nanoseconds()].push_back(
      {*kind, t.transform.translation.x, t.transform.translation.y,
        tf2::getYaw(t.transform.rotation), name});
  }
  return by_stamp;
}

std::optional<std::vector<PickSpot>> tf_spots(
  const rclcpp::Node::SharedPtr & node, const tf2_ros::Buffer & buffer,
  const std::vector<tukamukai::Placement> & solution, const std::string & base_frame,
  const double wait_sec, const double max_age_sec, const rclcpp::Logger & logger)
{
  const auto deadline = node->now() + rclcpp::Duration::from_seconds(wait_sec);
  std::string error;
  for (;; ) {
    const auto by_stamp = read_piece_tf(node, buffer, base_frame, max_age_sec);
    if (by_stamp.empty()) {
      tukamukai::assign_pieces(solution, {}, error);  // 足りないものを error に書くため
    }
    for (auto it = by_stamp.rbegin(); it != by_stamp.rend(); ++it) {
      const auto & detected = it->second;
      const auto order = tukamukai::assign_pieces(solution, detected, error);
      if (!order) {continue;}
      std::vector<PickSpot> spots;
      for (const size_t i : *order) {
        const auto & d = detected[i];
        spots.push_back({d.x, d.y, angles::to_degrees(d.yaw), d.frame});
      }
      return spots;
    }
    if (node->now() > deadline) {
      RCLCPP_ERROR(
        logger, "[fill] pieces not found in tf within %.1f s (%s). Is the recognizer running?",
        wait_sec, error.c_str());
      return std::nullopt;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
  }
}

// solution の i 番目のピースを、spots[i] からつかんで置く。
// require_turn：手首が 1 回も回らないなら動かさない（決め打ちの置き場で、デモで回転を見せるため）
bool run_fill_4x4(
  PickAndPlace & robot, const rclcpp::Logger & logger, const tukamukai::CaseFrame & frame,
  const std::vector<tukamukai::Placement> & solution, const std::vector<PickSpot> & spots,
  const bool require_turn, MotionConfig & c, const int case_cells)
{
  RCLCPP_INFO(logger, "[fill] solution:\n%s",
    tukamukai::render(case_cells, case_cells, solution).c_str());

  std::vector<PieceMove> moves;
  std::vector<tukamukai::GraspYaw> yaws;
  int turns = 0;
  for (size_t i = 0; i < solution.size(); ++i) {
    const auto & p = solution[i];
    const auto target = tukamukai::placement_in_robot(p, frame);
    const PieceMove m{
      p.kind, spots[i].x, spots[i].y, spots[i].piece_deg,
      target.x, target.y, angles::to_degrees(target.yaw)};
    tukamukai::GraspYaw yaw{};
    if (!choose_yaw_for(robot, logger, m, c, yaw)) {
      RCLCPP_ERROR(logger, "[fill] piece %zu (%c) is out of reach. Nothing moved.", i + 1, p.kind);
      return false;
    }
    if (std::abs(yaw.wrist_turn) >= 0.5) {++turns;}
    RCLCPP_INFO(
      logger, "[fill] %zu: %c  %s at (%.3f, %.3f) yaw %.0f  ->  place (%.3f, %.3f) yaw %.0f "
      "(wrist turn %.0f)", i + 1, p.kind, spots[i].from.c_str(), m.pick_x, m.pick_y,
      m.pick_piece_deg, m.place_x, m.place_y, m.place_piece_deg, yaw.wrist_turn);
    moves.push_back(m);
    yaws.push_back(yaw);
  }
  if (turns == 0 && require_turn) {
    RCLCPP_ERROR(logger, "[fill] the wrist never turns. Change tray_piece_deg. Nothing moved.");
    return false;
  }
  RCLCPP_INFO(logger, "[fill] the wrist turns for %d of %zu pieces", turns, moves.size());

  for (size_t i = 0; i < moves.size(); ++i) {
    RCLCPP_INFO(logger, "[fill] ===== piece %zu / %zu : %c =====", i + 1, moves.size(),
      moves[i].kind);
    plan_reporter().update(static_cast<int>(i), static_cast<int>(i), "working");
    if (!pick_and_place_piece(robot, logger, moves[i], c, yaws[i])) {
      RCLCPP_ERROR(logger, "[fill] stopped at piece %zu (%c)", i + 1, moves[i].kind);
      return false;
    }
  }
  RCLCPP_INFO(logger, "[fill] finished: all %zu pieces placed", moves.size());
  plan_reporter().update(-1, static_cast<int>(moves.size()), "done");
  return true;
}

// 撮影姿勢（手を真下に向けた姿勢）と、撮り直しの設定
struct ObserveConfig
{
  HandPose observe;        // ピースの置き場を見る姿勢（撮影姿勢 A）
  HandPose show;           // 置き終わったあと、ケースを見せる姿勢（撮影姿勢 B）
  bool show_at_end;        // 置き終わったら show の姿勢に動くか
  double settle_sec;       // 撮影姿勢に着いてから、この時間より後に撮った画像だけを使う [s]
  double wait_sec;         // 撮影姿勢で、ピースが見つかるまで待つ時間 [s]
  double case_margin;      // ケースの周りのこの幅 [m] にあるピースは、置いたものとみなしてつかまない
  double show_hold_sec;    // show の姿勢で止まっている時間 [s]
  // つかむ前に、ピースの真上（持ち上げる高さ）で撮り直して位置と向きを直す回数（0 = しない）。
  // 撮影姿勢 A は遠くて斜めから見るので、近くの真上から見た方が正確（バナナ班の color_sorting と同じ考え）
  int refine_max_iter;
  double refine_max_shift;  // 撮り直しで、これより遠くに見えたピースは別のものとみなす [m]
  double refine_done;       // 直す量がこれより小さくなったら撮り直しをやめる [m]
  std::string refine_hand_yaw;
  double refine_z;
  // 始めに撮影姿勢 B でケースを撮り、認識のノードが出す tf tukamukai_case の位置に置くか
  // （case_source:=camera）。false なら case_x・case_y・case_yaw_deg の位置
  bool case_from_camera;
  // 撮影姿勢 A2（右の置き場を見る）。A で次に置く種類が見つからなければ、A2 に移って探す
  // （8×8 では、ピースをケースの左右両方に置く。2026-12-14）
  bool use_observe2;
  HandPose observe2;
  // 撮影姿勢で見たピースの種類と位置を覚えておき、次からは覚えている中にあれば撮影姿勢に行かずに
  // 直接つかみに行く（つかむ前に真上で撮り直して確かめる。refine_max_iter が 0 なら使わない）
  bool remember_pieces;
  // A・A2 で見つからなければ、まわりを探す撮影姿勢（A を左へ、A2 を右へ、土台のまわりに回した位置）。
  // 初期値は 45°（左右の真横）。真横より後ろは机がなく、ピースを置けないので見ない。名前は表示用（"A+45" など）
  std::vector<HandPose> search_poses;
  std::vector<std::string> search_names;
  // 最初に一巡する撮影姿勢（survey）。空でなければ、A・A2・search の代わりにこれを使い、
  // 始めに全部を見てピースを覚える（つかめる範囲 130〜300 mm を、左の真横から右の真横まで見る）
  std::vector<HandPose> survey_poses;
  std::vector<std::string> survey_names;
};

// 撮影姿勢 a を土台（base_link の z 軸）のまわりに deg 度回した姿勢（手の向きも同じだけ回す）
HandPose rotate_about_base(const HandPose & a, const double deg)
{
  const double r = angles::from_degrees(deg);
  return {a.x * std::cos(r) - a.y * std::sin(r), a.x * std::sin(r) + a.y * std::cos(r), a.z,
    a.roll, a.pitch,
    angles::to_degrees(angles::normalize_angle(angles::from_degrees(a.yaw + deg)))};
}

// 認識のノードが出す tf "tukamukai_case"（マス (0, 0) の外側の角と、ケースの向き）を、
// min_stamp より後に撮った画像のものが来るまで（deadline まで）待って読む
std::optional<tukamukai::CaseFrame> read_case_tf(
  const rclcpp::Node::SharedPtr & node, const tf2_ros::Buffer & buffer, const int64_t min_stamp,
  const rclcpp::Time & deadline, const double cell_size)
{
  for (;; ) {
    try {
      const auto t = buffer.lookupTransform("base_link", "tukamukai_case", tf2::TimePointZero);
      if (rclcpp::Time(t.header.stamp, RCL_ROS_TIME).nanoseconds() >= min_stamp) {
        return tukamukai::CaseFrame{
          t.transform.translation.x, t.transform.translation.y, 0.0,
          tf2::getYaw(t.transform.rotation), cell_size};
      }
    } catch (const tf2::TransformException &) {
    }
    if (node->now() > deadline) {return std::nullopt;}
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
  }
}

// case_cells:=0（盤の大きさを自動で決める、2026-12-14）：撮影姿勢 B に動き、認識のノードが
// /piece_tf_node/board（JSON）に出す見分けた大きさを待つ。着いてから settle_sec 後に撮った画像で、
// 同じ大きさが認識のノードの決める回数（confirm）続いたら、その大きさ（4 か 8）。見つからなければ空
std::optional<int> detect_board_size(
  PickAndPlace & robot, const rclcpp::Logger & logger, const rclcpp::Node::SharedPtr & node,
  const ObserveConfig & o, const double wait_sec)
{
  struct Latest
  {
    std::mutex mutex;
    double stamp = -1.0;
    int guess = 0;
    int streak = 0;
    int confirm = 1;
  };
  auto latest = std::make_shared<Latest>();
  const auto number = [](const std::string & text, const std::string & key) {
      const std::regex re("\"" + key + "\":\\s*(-?[0-9.eE+-]+)");
      std::smatch m;
      return std::regex_search(text, m, re) ? std::stod(m[1].str()) : -1.0;
    };
  const auto sub = node->create_subscription<std_msgs::msg::String>(
    "/piece_tf_node/board", 10, [latest, number](const std_msgs::msg::String & msg) {
      std::lock_guard<std::mutex> lock(latest->mutex);
      latest->stamp = number(msg.data, "stamp");
      latest->guess = static_cast<int>(number(msg.data, "guess"));
      latest->streak = static_cast<int>(number(msg.data, "streak"));
      latest->confirm = std::max(1, static_cast<int>(number(msg.data, "confirm")));
    });
  const auto & s = o.show;
  RCLCPP_INFO(logger, "[fill] looking at the case to tell 4x4 from 8x8 (case_cells:=0)");
  if (!robot.control_arm(s.x, s.y, s.z, s.roll, s.pitch, s.yaw)) {
    RCLCPP_ERROR(logger, "[fill] could not move to the pose to look at the case");
    return std::nullopt;
  }
  const auto arrived = node->now();
  const double min_stamp = (arrived + rclcpp::Duration::from_seconds(o.settle_sec)).seconds();
  const auto deadline = arrived + rclcpp::Duration::from_seconds(o.settle_sec + wait_sec);
  int last_guess = -1;
  while (rclcpp::ok() && node->now() < deadline) {
    {
      std::lock_guard<std::mutex> lock(latest->mutex);
      if (latest->stamp >= min_stamp) {
        if (latest->guess != last_guess) {
          last_guess = latest->guess;
          RCLCPP_INFO(logger, "[fill] case looks %s",
            last_guess ? (std::to_string(last_guess) + "x" + std::to_string(last_guess)).c_str() :
            "like neither 4x4 nor 8x8");
        }
        if ((latest->guess == 4 || latest->guess == 8) && latest->streak >= latest->confirm) {
          return latest->guess;
        }
      }
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
  }
  RCLCPP_ERROR(
    logger, "[fill] could not tell the case size within %.1f s. Is the whole case in view and "
    "empty (or only the pieces to put first)? Is piece_tf_node started with case_cells:=0?",
    o.settle_sec + wait_sec);
  return std::nullopt;
}

// 撮影姿勢に着いたあと（settle_sec 後）に撮った画像の認識結果を待つ。見つからなければ空
std::vector<tukamukai::DetectedPiece> wait_fresh_pieces(
  const rclcpp::Node::SharedPtr & node, const tf2_ros::Buffer & buffer, const ObserveConfig & o)
{
  const auto arrived = node->now();
  const int64_t min_stamp = (arrived + rclcpp::Duration::from_seconds(o.settle_sec)).nanoseconds();
  const auto deadline = arrived + rclcpp::Duration::from_seconds(o.settle_sec + o.wait_sec);
  for (;; ) {
    const auto by_stamp = read_piece_tf(node, buffer, "base_link", 1e9);
    if (!by_stamp.empty() && by_stamp.rbegin()->first >= min_stamp) {
      return by_stamp.rbegin()->second;
    }
    if (node->now() > deadline) {return {};}
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
  }
}

// 人がケースに置いたピース（player_prefill、2026-12-19）を読んだ結果
struct PlayerPrefill
{
  tukamukai::CaseFrame frame;                  // 見つけたケース
  std::vector<tukamukai::Placement> placed;    // 人が置いたピース（マスに直したもの）
  std::vector<tukamukai::Placement> solution;  // 残りを埋める解
};

// 撮影姿勢 B でケースを撮り続け、人が置いたピースを読む。expected 個（0 なら何個でも）がマスに
// 合っていて、残りのピースで解けて、同じ置き方が stable 枚続いて見えたら返す。それまではデモの画面に
// 待っている理由（マスに合わない・数が違う・解けない）を出す。wait_sec 秒で決まらなければ空
std::optional<PlayerPrefill> wait_player_prefill(
  PickAndPlace & robot, const rclcpp::Logger & logger, const rclcpp::Node::SharedPtr & node,
  const tf2_ros::Buffer & buffer, const ObserveConfig & o, const int case_cells,
  const double cell_size, const tukamukai::PieceCounts & pieces, const int expected,
  const int stable, const double wait_sec)
{
  const auto & s = o.show;
  if (!robot.control_arm(s.x, s.y, s.z, s.roll, s.pitch, s.yaw)) {
    RCLCPP_ERROR(logger, "[fill] could not move to the pose to look at the case");
    return std::nullopt;
  }
  RCLCPP_INFO(
    logger, "[fill] player_prefill: waiting for %d pieces put in the case by hand (up to %.0f s)",
    expected, wait_sec);
  const auto arrived = node->now();
  int64_t last_stamp = (arrived + rclcpp::Duration::from_seconds(o.settle_sec)).nanoseconds() - 1;
  const auto deadline = arrived + rclcpp::Duration::from_seconds(o.settle_sec + wait_sec);
  std::string last_wait;
  std::string last_message = "the case was not found";
  std::string prev_key;
  int same = 0;
  plan_reporter().waiting(node, case_cells, case_cells, {}, "no_case");
  while (rclcpp::ok() && node->now() < deadline) {
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    // 新しく撮った画像のケース（ピースの tf も同じ時刻で出る）
    geometry_msgs::msg::TransformStamped t;
    try {
      t = buffer.lookupTransform("base_link", "tukamukai_case", tf2::TimePointZero);
    } catch (const tf2::TransformException &) {
      continue;
    }
    const int64_t stamp = rclcpp::Time(t.header.stamp, RCL_ROS_TIME).nanoseconds();
    if (stamp <= last_stamp) {continue;}
    last_stamp = stamp;
    const tukamukai::CaseFrame frame{
      t.transform.translation.x, t.transform.translation.y, 0.0,
      tf2::getYaw(t.transform.rotation), cell_size};
    const auto by_stamp = read_piece_tf(node, buffer, "base_link", 1e9);
    const auto it = by_stamp.find(stamp);
    const std::vector<tukamukai::DetectedPiece> detected =
      it == by_stamp.end() ? std::vector<tukamukai::DetectedPiece>{} : it->second;
    std::string error;
    const auto placed = tukamukai::placed_in_case(
      detected, frame, case_cells, case_cells, o.case_margin, error);
    std::string wait;
    std::string extra;
    std::string key = error;
    std::optional<std::vector<tukamukai::Placement>> solution;
    std::vector<tukamukai::Placement> shown;
    std::set<tukamukai::Cell> filled;
    if (!placed) {
      // マスに合わないピースがあれば not_on_grid、なければ（重なっているだけなら）overlap
      wait = error.find("not on the grid") != std::string::npos ? "not_on_grid" : "overlap";
      last_message = "pieces in the case could not be read:" + error;
    } else {
      shown = *placed;
      tukamukai::PieceCounts rest = pieces;
      std::string over;
      for (const auto & p : *placed) {
        filled.insert(p.cells.begin(), p.cells.end());
        key += std::string(1, p.kind);
        for (const auto & cell : p.cells) {
          key += "," + std::to_string(cell.row) + "," + std::to_string(cell.col);
        }
        key += ";";
        if (--rest[p.kind] < 0) {over += p.kind;}
      }
      extra = ", \"seen_count\": " + std::to_string(placed->size()) +
        ", \"expected\": " + std::to_string(expected);
      if (expected > 0 && static_cast<int>(placed->size()) != expected) {
        wait = "count";
        last_message = std::to_string(placed->size()) +
          " pieces in the case (player_prefill_count " +
          std::to_string(expected) + ")";
      } else if (!over.empty()) {
        wait = "too_many";
        extra += ", \"kinds\": \"" + over + "\"";
        last_message = "more pieces of " + over + " in the case than we have";
      } else {
        solution = tukamukai::solve(case_cells, case_cells, rest, filled);
        if (!solution) {
          wait = "unsolvable";
          last_message = "the pieces put by hand leave no solution";
        }
      }
    }
    same = key == prev_key ? same + 1 : 1;
    prev_key = key;
    if (solution && same < stable) {wait = "checking";}
    const std::string state = wait + extra;
    if (state != last_wait) {
      last_wait = state;
      plan_reporter().waiting(node, case_cells, case_cells, shown, wait.empty() ? "ok" : wait,
        extra);
      RCLCPP_INFO(
        logger, "[fill] player_prefill: %zu pieces read in the case%s%s",
        shown.size(), wait.empty() || wait == "checking" ? "" : " - ",
        wait.empty() || wait == "checking" ? "" : last_message.c_str());
    }
    if (solution && same >= stable) {
      RCLCPP_INFO(
        logger, "[fill] player_prefill: pieces put by hand (# below):\n%s",
        tukamukai::render(case_cells, case_cells, *solution, filled).c_str());
      return PlayerPrefill{frame, *placed, *solution};
    }
  }
  RCLCPP_ERROR(
    logger, "[fill] player_prefill: could not start within %.0f s: %s", wait_sec,
    last_message.c_str());
  return std::nullopt;
}

// 撮影姿勢ごとに認識位置と真上からの位置を比べ、取っ手の上へ手を下ろす
bool run_mount_check(
  PickAndPlace & robot, const rclcpp::Logger & logger, const rclcpp::Node::SharedPtr & node,
  const tf2_ros::Buffer & buffer, const ObserveConfig & source, const tukamukai::CaseFrame & frame,
  const int case_cells, const std::string & pose_list, const std::string & check_kind,
  const double down_z, const bool check_refine)
{
  std::stringstream names_stream(pose_list);
  std::string name;
  bool all_ok = true;
  while (std::getline(names_stream, name, ';')) {
    const auto it = std::find(source.survey_names.begin(), source.survey_names.end(), name);
    if (it == source.survey_names.end()) {
      RCLCPP_ERROR(logger, "[mount_check] unknown check pose: %s", name.c_str());
      return false;
    }
    const size_t index = static_cast<size_t>(it - source.survey_names.begin());
    const auto & pose = source.survey_poses[index];
    if (!robot.control_arm(pose.x, pose.y, pose.z, pose.roll, pose.pitch, pose.yaw)) {
      all_ok = false;
      break;
    }
    ObserveConfig observe = source;
    observe.settle_sec = 0.5;
    observe.wait_sec = 3.0;
    const auto detected = wait_fresh_pieces(node, buffer, observe);
    const tukamukai::DetectedPiece * nearest = nullptr;
    double nearest_dist = std::numeric_limits<double>::infinity();
    for (const auto & piece : detected) {
      const bool inside = tukamukai::in_case(
        piece.x, piece.y, frame, case_cells, case_cells, source.case_margin);
      RCLCPP_INFO(logger, "[mount_check] %s kind=%c x=%.3f y=%.3f yaw=%.1f inside_case=%s",
        name.c_str(), piece.kind, piece.x, piece.y, angles::to_degrees(piece.yaw),
        inside ? "true" : "false");
      if (inside || (!check_kind.empty() && check_kind[0] != piece.kind)) {continue;}
      const double distance = std::hypot(piece.x, piece.y);
      if (distance < nearest_dist) {
        nearest = &piece;
        nearest_dist = distance;
      }
    }
    if (nearest == nullptr) {
      RCLCPP_WARN(logger, "[mount_check] no eligible piece at %s", name.c_str());
      all_ok = false;
      continue;
    }
    const double survey_x = nearest->x;
    const double survey_y = nearest->y;
    const auto lower = [&](const double x, const double y) {
        return robot.control_arm(x, y, down_z, -180.0, 0.0, -90.0);
      };
    if (!lower(survey_x, survey_y)) {all_ok = false; break;}
    RCLCPP_INFO(logger, "[mount_check] survey (%.3f, %.3f), check offset between claw and handle, "
      "press Enter", survey_x, survey_y);
    std::string line;
    std::getline(std::cin, line);
    if (check_refine) {
      const double observe_yaw = source.observe.yaw;
      const double refine_z = source.refine_z > 0.0 ? source.refine_z : 0.246;
      if (!robot.control_arm(survey_x, survey_y, refine_z, -180.0, 0.0, observe_yaw)) {
        all_ok = false;
        break;
      }
      const auto refined = wait_fresh_pieces(node, buffer, observe);
      const tukamukai::DetectedPiece * best = nullptr;
      double best_distance = std::numeric_limits<double>::infinity();
      for (const auto & piece : refined) {
        if (piece.kind != nearest->kind || tukamukai::in_case(
            piece.x, piece.y, frame, case_cells, case_cells, source.case_margin)) {continue;}
        const double distance = std::hypot(piece.x - survey_x, piece.y - survey_y);
        if (distance < best_distance) {best = &piece; best_distance = distance;}
      }
      if (best == nullptr) {
        RCLCPP_WARN(logger, "[mount_check] refine did not see kind %c", nearest->kind);
      } else {
        RCLCPP_INFO(logger, "[mount_check] survey (%.3f, %.3f) / refine (%.3f, %.3f) / "
          "diff %.1f mm", survey_x, survey_y, best->x, best->y, best_distance * 1000.0);
        if (!lower(best->x, best->y)) {all_ok = false; break;}
        RCLCPP_INFO(logger, "[mount_check] refine (%.3f, %.3f), check offset between claw and "
          "handle, press Enter", best->x, best->y);
        std::getline(std::cin, line);
      }
    }
  }
  return all_ok;
}

// つかむ前に、ピースの真上へ動いて撮り直し、m の位置と向き（と yaw）を直す。
// 真上で見つからない・届かないときは、もとの値のまま（撮影姿勢 A の結果でつかむ）
bool refine_from_above(
  PickAndPlace & robot, const rclcpp::Logger & logger, const rclcpp::Node::SharedPtr & node,
  const tf2_ros::Buffer & buffer, const tukamukai::CaseFrame & frame, const ObserveConfig & o,
  const MotionConfig & c, const size_t piece_index, PieceMove & m, tukamukai::GraspYaw & yaw,
  const int case_cells, bool * missing = nullptr)
{
  const auto failed = [&](const char * reason) {
      if (c.refine_stop_on_fail) {
        RCLCPP_ERROR(
          logger, "[refine] stopped at piece %zu (%c, %.3f, %.3f): %s", piece_index, m.kind,
          m.pick_x, m.pick_y, reason);
        return false;
      }
      RCLCPP_WARN(logger, "[refine] %s; continuing with initial estimate", reason);
      // 手首は回さない：このあと、つかむ場所の真上へ動くとき（move_arm_planar）に、つかむ向きへ
      // 手首も合わせる（2026-12-19。前は、ここで別に回していた）
      return true;
    };
  for (int iter = 0; iter < o.refine_max_iter; ++iter) {
    const double observe_yaw = o.refine_hand_yaw == "observe" ? o.observe.yaw : yaw.pick_hand;
    const double hover_z = o.refine_z > 0.0 ? o.refine_z : c.pick_z + c.dz;
    const HandPose hover{m.pick_x, m.pick_y, hover_z, -180.0, 0.0, observe_yaw};
    if (!robot.move_arm_planar(to_pose(hover), c.planar_tol_deg, logger, "look from above")) {
      return failed("could not move above the piece (planar motion failed)");
    }
    const auto detected = wait_fresh_pieces(node, buffer, o);
    // 同じ種類で、今の推定に一番近いもの
    const tukamukai::DetectedPiece * best = nullptr;
    double best_dist = o.refine_max_shift;
    for (const auto & d : detected) {
      if (d.kind != m.kind || tukamukai::in_case(d.x, d.y, frame, case_cells, case_cells,
        o.case_margin))
      {
        continue;
      }
      const double dist = std::hypot(d.x - m.pick_x, d.y - m.pick_y);
      if (dist < best_dist) {
        best_dist = dist;
        best = &d;
      }
    }
    if (best == nullptr && missing != nullptr) {
      for (const auto & d : detected) {
        const bool inside = tukamukai::in_case(
          d.x, d.y, frame, case_cells, case_cells, o.case_margin);
        RCLCPP_WARN(logger, "[refine] visible kind=%c (%.3f, %.3f), %.1f mm from remembered "
          "position, inside_case=%s", d.kind, d.x, d.y,
          std::hypot(d.x - m.pick_x, d.y - m.pick_y) * 1000.0, inside ? "true" : "false");
      }
      // 覚えていた位置で見つからない（動いた・取られた）：呼んだ側でその置き場を見直す
      RCLCPP_WARN(
        logger, "[refine] %c not seen within %.1f mm from above at the remembered position "
        "(%zu pieces seen); looking at the waiting area again", m.kind,
        o.refine_max_shift * 1000.0, detected.size());
      *missing = true;
      return false;
    }
    if (best == nullptr) {
      for (const auto & d : detected) {
        const bool inside = tukamukai::in_case(
          d.x, d.y, frame, case_cells, case_cells, o.case_margin);
        RCLCPP_WARN(logger, "[refine] visible kind=%c (%.3f, %.3f), %.1f mm from remembered "
          "position, inside_case=%s", d.kind, d.x, d.y,
          std::hypot(d.x - m.pick_x, d.y - m.pick_y) * 1000.0, inside ? "true" : "false");
      }
      char reason[160];
      std::snprintf(reason, sizeof(reason),
        "%c not seen within %.1f mm from above (%zu pieces seen)", m.kind,
        o.refine_max_shift * 1000.0, detected.size());
      return failed(reason);
    }
    // 向きは、今の推定と近いときだけ使う（形の対称性で 180° 違う値が出ることがあるため）
    const double new_deg = angles::to_degrees(best->yaw);
    const double turn = normalize_deg(new_deg - m.pick_piece_deg);
    PieceMove next = m;
    next.pick_x = best->x;
    next.pick_y = best->y;
    if (std::abs(turn) < 20.0) {next.pick_piece_deg = new_deg;}
    tukamukai::GraspYaw next_yaw{};
    if (!choose_yaw_for(robot, logger, next, c, next_yaw)) {
      return failed("refined pose is out of reach");
    }
    RCLCPP_INFO(
      logger, "[refine] %d: (%.3f, %.3f) yaw %.1f -> (%.3f, %.3f) yaw %.1f  "
      "(shift %.1f mm, turn %.1f deg%s)", iter + 1, m.pick_x, m.pick_y, m.pick_piece_deg,
      next.pick_x, next.pick_y, next.pick_piece_deg, best_dist * 1000.0, turn,
      std::abs(turn) < 20.0 ? "" : ", yaw not used");
    m = next;
    yaw = next_yaw;
    // 手首は、このあと真上へ動くときに合わせる（上と同じ）
    if (best_dist < o.refine_done) {return true;}
  }
  return true;
}

// 1 個ずつ「撮影姿勢で撮る → 次に置く種類のピースを 1 個つかんで置く」を繰り返す。
// 毎回撮り直すので、ピースが動いても次の画像の位置を使える。ケースの中のピースはつかまない
bool run_fill_4x4_observe(
  PickAndPlace & robot, const rclcpp::Logger & logger, const rclcpp::Node::SharedPtr & node,
  const tf2_ros::Buffer & buffer, tukamukai::CaseFrame frame,
  const std::vector<tukamukai::Placement> & solution, const ObserveConfig & o,
  MotionConfig & c, const int case_cells,
  const std::vector<tukamukai::TraySpot> & expected_sources)
{
  RCLCPP_INFO(logger, "[fill] solution:\n%s",
    tukamukai::render(case_cells, case_cells, solution).c_str());
  if (o.case_from_camera) {
    // 始めに撮影姿勢 B でケースを撮り、置く場所の基準にする。ピースを置くと
    // ケースの黒い円が隠れるので、空のうちに 1 回だけ見る
    const auto & s = o.show;
    if (!robot.control_arm(s.x, s.y, s.z, s.roll, s.pitch, s.yaw)) {
      RCLCPP_ERROR(logger, "[fill] could not move to the pose to look at the case");
      return false;
    }
    const auto arrived = node->now();
    const auto found = read_case_tf(
      node, buffer, (arrived + rclcpp::Duration::from_seconds(o.settle_sec)).nanoseconds(),
      arrived + rclcpp::Duration::from_seconds(o.settle_sec + o.wait_sec), frame.cell_size);
    if (!found) {
      RCLCPP_ERROR(
        logger, "[fill] the case was not found within %.1f s. Is the whole case in view? "
        "Are the black dots visible? (case_source:=fixed uses case_x / case_y)",
        o.settle_sec + o.wait_sec);
      return false;
    }
    RCLCPP_INFO(
      logger, "[fill] case found: corner (%.3f, %.3f) yaw %.1f deg  (fixed: (%.3f, %.3f) %.1f)",
      found->x, found->y, angles::to_degrees(found->yaw), frame.x, frame.y,
      angles::to_degrees(frame.yaw));
    frame = *found;
  }
  // 撮影姿勢 A（左の置き場）と A2（右の置き場）。置き場ごとに、最後に見たピースを覚えておく
  std::vector<std::pair<const char *, HandPose>> poses;
  if (!o.survey_poses.empty()) {
    for (size_t k = 0; k < o.survey_poses.size(); ++k) {
      poses.emplace_back(o.survey_names[k].c_str(), o.survey_poses[k]);
    }
  } else {
    poses.emplace_back("A", o.observe);
    if (o.use_observe2) {poses.emplace_back("A2", o.observe2);}
    // まわりを探す撮影姿勢は、A・A2 のあと（まだ見ていない撮影姿勢は、この順に見る）
    for (size_t k = 0; k < o.search_poses.size(); ++k) {
      poses.emplace_back(o.search_names[k].c_str(), o.search_poses[k]);
    }
  }
  std::vector<std::vector<tukamukai::DetectedPiece>> memory(poses.size());
  std::vector<bool> observed(poses.size(), false);
  // 覚えた位置でつかむ前に、真上で撮り直して確かめるので、撮り直しをしないなら覚えない
  const bool remember = o.remember_pieces && o.refine_max_iter > 0;
  // 置く順番と、置き場の割り当て（同じ種類の置き先を入れ替えることがあるので、写しを使う）
  std::vector<tukamukai::Placement> order(solution.begin(), solution.end());
  std::vector<tukamukai::TraySpot> expected(expected_sources.begin(), expected_sources.end());
  bool fresh = false;

  // 撮影姿勢 k に動き、着いたあとに撮った画像で見えたピース（ケースの中は除く）を覚える。
  // 置きたい種類 kind が見えるまで、最長 settle_sec + wait_sec 待つ
  const auto look_at = [&](size_t k, char kind) {
      const auto & a = poses[k].second;
      if (!robot.control_arm(a.x, a.y, a.z, a.roll, a.pitch, a.yaw)) {
        RCLCPP_ERROR(logger, "[fill] could not move to the observation pose %s", poses[k].first);
        return false;
      }
      const auto arrived = node->now();
      const int64_t min_stamp = (arrived +
        rclcpp::Duration::from_seconds(o.settle_sec)).nanoseconds();
      const auto deadline = arrived + rclcpp::Duration::from_seconds(o.settle_sec + o.wait_sec);
      for (;; ) {
        const auto by_stamp = read_piece_tf(node, buffer, "base_link", 1e9);
        if (!by_stamp.empty() && by_stamp.rbegin()->first >= min_stamp) {
          fresh = true;
          memory[k].clear();
          for (const auto & d : by_stamp.rbegin()->second) {
            if (!tukamukai::in_case(d.x, d.y, frame, case_cells, case_cells, o.case_margin)) {
              memory[k].push_back(d);
            }
          }
          observed[k] = true;
          // となりの撮影姿勢にも写った同じピース（同じ種類で 2.5 cm 以内）は、新しく見た方だけ覚える
          for (size_t j = 0; j < poses.size(); ++j) {
            if (j == k) {continue;}
            auto & other = memory[j];
            other.erase(
              std::remove_if(
                other.begin(), other.end(), [&](const auto & o2) {
                  return std::any_of(
                    memory[k].begin(), memory[k].end(), [&](const auto & d) {
                      return d.kind == o2.kind && std::hypot(d.x - o2.x, d.y - o2.y) < 0.025;
                    });
                }), other.end());
          }
          // kind が '\0'（一巡）なら、最初に撮れた画像で終わる
          const bool has_kind = kind == '\0' || std::any_of(
            memory[k].begin(), memory[k].end(), [&](const auto & d) {return d.kind == kind;});
          if (has_kind) {break;}
        }
        if (node->now() > deadline) {break;}
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
      }
      if (observed[k]) {
        std::string kinds;
        for (const auto & d : memory[k]) {
          kinds += d.kind;
        }
        RCLCPP_INFO(
          logger, "[fill] observation pose %s: %zu pieces (%s)", poses[k].first, memory[k].size(),
          kinds.c_str());
      }
      return true;
    };

  // 見えたピースの中から、置きたいピースを選ぶ。同じ種類が 2 個以上あるときは、手首が届くもののうち、
  // tray_file の割り当ての置き場に近いもの（#115）
  const auto choose_from = [&](const std::vector<tukamukai::DetectedPiece> & detected,
    const tukamukai::Placement & p, size_t i) -> std::optional<tukamukai::DetectedPiece> {
      const auto index = tukamukai::choose_piece(
        detected, p.kind, frame, case_cells, case_cells, o.case_margin);
      if (!index) {return std::nullopt;}
      const auto target = tukamukai::placement_in_robot(p, frame);
      const auto & spot = i < expected.size() ? expected[i] :
        tukamukai::TraySpot{p.kind, target.x, target.y, 0.0};
      std::optional<tukamukai::DetectedPiece> best;
      double nearest = std::numeric_limits<double>::infinity();
      for (const auto & d : detected) {
        if (d.kind != p.kind) {continue;}
        const PieceMove trial{
          p.kind, d.x, d.y, angles::to_degrees(d.yaw),
          target.x, target.y, angles::to_degrees(target.yaw)};
        tukamukai::GraspYaw trial_yaw{};
        if (choose_yaw_for(robot, logger, trial, c, trial_yaw)) {
          const double distance = std::hypot(d.x - spot.x, d.y - spot.y);
          if (distance < nearest) {
            nearest = distance;
            best = d;
          }
        }
      }
      return best;  // 手首が届くものがなければ空（入れ替え・持ち替えを試す）
    };

  // 覚えているピースのうち、置き先 p に手首が届くもの（どの撮影姿勢で見たか）
  const auto reachable_in_memory = [&](const tukamukai::Placement & p, size_t i)
    -> std::optional<std::pair<tukamukai::DetectedPiece, size_t>> {
      for (size_t k = 0; k < poses.size(); ++k) {
        if (!observed[k]) {continue;}
        if (const auto d = choose_from(memory[k], p, i)) {return std::make_pair(*d, k);}
      }
      return std::nullopt;
    };

  // 置き先 i に届くピースがないとき、同じ種類のあとの置き先 j に届くピースがあれば、j を先に置く
  const auto try_swap = [&](size_t i)
    -> std::optional<std::pair<tukamukai::DetectedPiece, size_t>> {
      for (size_t j = i + 1; j < order.size(); ++j) {
        if (order[j].kind != order[i].kind) {continue;}
        const auto found = reachable_in_memory(order[j], j);
        if (!found) {continue;}
        RCLCPP_INFO(
          logger, "[fill] swap: no %c can reach placement %zu now, so place %zu first "
          "(same kind)", order[i].kind, i + 1, j + 1);
        std::swap(order[i], order[j]);
        if (i < expected.size() && j < expected.size()) {std::swap(expected[i], expected[j]);}
        plan_reporter().reorder(order);
        // 入れ替えた置き先 i で選び直す（手首の届く向きは置き先で変わる）
        return reachable_in_memory(order[i], i);
      }
      return std::nullopt;
    };

  // 認識したピースの地図（demo_view.py）：ケースの位置、覚えているピース、今つかみに行くピース
  const auto publish_seen = [&](const tukamukai::DetectedPiece * target) {
      char buf[200];
      std::snprintf(
        buf, sizeof(buf), "{\"case\": {\"x\": %.4f, \"y\": %.4f, \"yaw\": %.4f, \"cell\": %.4f, "
        "\"cells\": %d}, \"pieces\": [", frame.x, frame.y, frame.yaw, frame.cell_size,
        case_cells);
      std::string json = buf;
      bool first = true;
      for (size_t k = 0; k < poses.size(); ++k) {
        for (const auto & d : memory[k]) {
          std::snprintf(
            buf, sizeof(buf), "%s{\"kind\": \"%c\", \"x\": %.4f, \"y\": %.4f, \"yaw\": %.4f, "
            "\"pose\": \"%s\"}", first ? "" : ", ", d.kind, d.x, d.y, d.yaw, poses[k].first);
          json += buf;
          first = false;
        }
      }
      json += "], \"target\": ";
      if (target) {
        std::snprintf(
          buf, sizeof(buf), "{\"kind\": \"%c\", \"x\": %.4f, \"y\": %.4f}", target->kind,
          target->x, target->y);
        json += buf;
      } else {
        json += "null";
      }
      std::string observed_names;
      for (size_t k = 0; k < poses.size(); ++k) {
        if (observed[k]) {
          observed_names += std::string(observed_names.empty() ? "\"" : ", \"") + poses[k].first +
            "\"";
        }
      }
      json += ", \"observed\": [" + observed_names + "]}";
      plan_reporter().seen(json);
    };

  // 持ち替え：置き先 p に届くピースがないとき、覚えている同じ種類のピースを、その場でつかんで
  // 90°・-90°・180° のどれかだけ回して置き直す（回したあとなら手首が届く向きを選ぶ）。
  // 置き直したら覚えている向きを直す。置き直せなければ false（stopped が true なら動作の失敗）
  const auto regrasp = [&](const tukamukai::Placement & p, size_t i, bool & stopped) {
      stopped = false;
      const auto target = tukamukai::placement_in_robot(p, frame);
      for (size_t k = 0; k < poses.size(); ++k) {
        for (auto & d : memory[k]) {
          if (d.kind != p.kind) {continue;}
          for (const double turn_deg : {90.0, -90.0, 180.0}) {
            const double now_deg = angles::to_degrees(d.yaw);
            PieceMove rot{p.kind, d.x, d.y, now_deg, d.x, d.y, now_deg + turn_deg};
            tukamukai::GraspYaw rot_yaw{};
            if (!choose_yaw_for(robot, logger, rot, c, rot_yaw)) {continue;}
            const PieceMove after{
              p.kind, d.x, d.y, now_deg + turn_deg,
              target.x, target.y, angles::to_degrees(target.yaw)};
            tukamukai::GraspYaw after_yaw{};
            if (!choose_yaw_for(robot, logger, after, c, after_yaw)) {continue;}
            RCLCPP_WARN(
              logger, "[fill] regrasp: no %c can reach placement %zu; turning the %c at "
              "(%.3f, %.3f) by %.0f deg on the spot", p.kind, i + 1, d.kind, d.x, d.y, turn_deg);
            publish_seen(&d);
            if (!refine_from_above(
                robot, logger, node, buffer, frame, o, c, i + 1, rot, rot_yaw, case_cells))
            {
              stopped = true;
              return false;
            }
            // 撮り直した位置に置き直す
            rot.place_x = rot.pick_x;
            rot.place_y = rot.pick_y;
            rot.place_piece_deg = rot.pick_piece_deg + turn_deg;
            if (!choose_yaw_for(robot, logger, rot, c, rot_yaw) ||
              !pick_and_place_piece(robot, logger, rot, c, rot_yaw))
            {
              stopped = true;
              return false;
            }
            d.x = rot.place_x;
            d.y = rot.place_y;
            d.yaw = angles::from_degrees(rot.place_piece_deg);
            publish_seen(nullptr);
            return true;
          }
        }
      }
      return false;
    };

  // 最初に一巡して、つかめる範囲のピースを全部覚える（survey）
  if (!o.survey_poses.empty() && remember) {
    for (size_t k = 0; k < poses.size(); ++k) {
      if (!look_at(k, '\0')) {return false;}
      publish_seen(nullptr);
    }
    size_t total = 0;
    std::string kinds;
    for (const auto & seen : memory) {
      total += seen.size();
      for (const auto & d : seen) {
        kinds += d.kind;
      }
    }
    std::sort(kinds.begin(), kinds.end());
    RCLCPP_INFO(logger, "[fill] survey: %zu pieces remembered (%s)", total, kinds.c_str());
  }

  for (size_t i = 0; i < order.size(); ++i) {
    const auto & p = order[i];
    RCLCPP_INFO(logger, "[fill] ===== piece %zu / %zu : %c =====", i + 1, order.size(), p.kind);
    plan_reporter().update(static_cast<int>(i), static_cast<int>(i), "working");

    // 置きたい種類を探す：覚えている中に届くものがあれば撮影姿勢に行かない → 同じ種類の置き先を
    // 入れ替える → まだ見ていない置き場、見たことのある置き場の順に見る → 持ち替える
    std::optional<tukamukai::DetectedPiece> chosen;
    size_t source = 0;
    bool from_memory = false;
    PieceMove m{};
    tukamukai::GraspYaw yaw{};
    bool ready = false;
    for (int attempt = 0; attempt < 4 && !ready; ++attempt) {
      if (!remember) {
        for (size_t k = 0; k < poses.size(); ++k) {
          observed[k] = false;
        }                                                                 // 毎回見る
      }
      chosen.reset();
      from_memory = false;
      auto found = reachable_in_memory(order[i], i);
      if (!found) {found = try_swap(i);}
      if (found) {
        from_memory = true;
        RCLCPP_INFO(
          logger, "[fill] %c remembered from observation pose %s at (%.3f, %.3f)", p.kind,
          poses[found->second].first, found->first.x, found->first.y);
      } else {
        std::vector<size_t> look_order;
        for (size_t k = 0; k < poses.size(); ++k) {
          if (!observed[k]) {look_order.push_back(k);}
        }
        // 見たことのある撮影姿勢を見直すのは、置きたい種類をどこでも覚えていないときだけ（人が
        // 置き足したかもしれない）。覚えているが手首が届かないだけなら、見直さずに持ち替える
        bool kind_known = false;
        for (size_t k = 0; k < poses.size(); ++k) {
          for (const auto & d : memory[k]) {
            kind_known = kind_known || d.kind == p.kind;
          }
        }
        for (size_t k = 0; k < poses.size(); ++k) {
          if (observed[k] && remember && !kind_known) {look_order.push_back(k);}
        }
        for (const size_t k : look_order) {
          if (!look_at(k, p.kind)) {return false;}
          publish_seen(nullptr);
          found = reachable_in_memory(order[i], i);
          if (!found) {found = try_swap(i);}
          if (found) {
            RCLCPP_INFO(
              logger, "[fill] %c found at observation pose %s", p.kind,
              poses[found->second].first);
            break;
          }
          RCLCPP_INFO(
            logger, "[fill] no reachable %c at observation pose %s", p.kind, poses[k].first);
        }
      }
      if (!found) {
        // 見えているが、どれも手首が届かない向き：持ち替えて、もう一度探す
        bool stopped = false;
        if (regrasp(order[i], i, stopped)) {continue;}
        if (stopped) {
          RCLCPP_ERROR(logger, "[fill] stopped while turning a %c to regrasp", p.kind);
          return false;
        }
      } else {
        chosen = found->first;
        source = found->second;
      }
      if (!chosen) {
        RCLCPP_ERROR(
          logger, "[fill] no %c piece found outside the case within %.1f s at %zu observation "
          "poses. Is the recognizer running? Is the piece in view?", p.kind,
          o.settle_sec + o.wait_sec, poses.size());
        if (!fresh) {
          RCLCPP_ERROR(
            logger, "[fill]   no tf from images taken after arriving at the observation pose "
            "(recognizer not running, camera moving, or no piece found in the image)");
        }
        for (size_t k = 0; k < poses.size(); ++k) {
          for (const auto & d : memory[k]) {
            RCLCPP_ERROR(
              logger, "[fill]   seen at %s: %s at (%.3f, %.3f) yaw %.0f", poses[k].first,
              d.frame.c_str(), d.x, d.y, angles::to_degrees(d.yaw));
          }
        }
        return false;
      }

      publish_seen(&*chosen);
      const auto target = tukamukai::placement_in_robot(p, frame);
      m = PieceMove{
        p.kind, chosen->x, chosen->y, angles::to_degrees(chosen->yaw),
        target.x, target.y, angles::to_degrees(target.yaw)};
      yaw = tukamukai::GraspYaw{};
      if (!choose_yaw_for(robot, logger, m, c, yaw)) {
        RCLCPP_ERROR(
          logger, "[fill] %s at (%.3f, %.3f) yaw %.0f is out of reach. Put the pieces at "
          "x = 0.20-0.30 m (the label in the recognition image shows x, y)",
          chosen->frame.c_str(), chosen->x, chosen->y, angles::to_degrees(chosen->yaw));
        return false;
      }
      bool missing = false;
      if (refine_from_above(
          robot, logger, node, buffer, frame, o, c, i + 1, m, yaw, case_cells,
          from_memory ? &missing : nullptr))
      {
        ready = true;
      } else if (!missing) {
        return false;
      } else {
        // 覚えていた位置になかった：その置き場の記憶を捨てて、見直す
        memory[source].clear();
        observed[source] = false;
      }
    }
    if (!ready) {
      RCLCPP_ERROR(logger, "[fill] %c: the remembered pieces kept moving. Stopped.", p.kind);
      return false;
    }
    RCLCPP_INFO(
      logger, "[fill] %zu: %c  %s at (%.3f, %.3f) yaw %.0f  ->  place (%.3f, %.3f) yaw %.0f "
      "(wrist turn %.0f)", i + 1, p.kind, chosen->frame.c_str(), m.pick_x, m.pick_y,
      m.pick_piece_deg, m.place_x, m.place_y, m.place_piece_deg, yaw.wrist_turn);
    if (!pick_and_place_piece(robot, logger, m, c, yaw)) {
      RCLCPP_ERROR(logger, "[fill] stopped at piece %zu (%c)", i + 1, p.kind);
      return false;
    }
    // つかんだピースを記憶から消す（撮り直す前の位置で、同じ種類の 2.5 cm 以内のもの。どの撮影姿勢でも）
    for (auto & seen : memory) {
      seen.erase(
        std::remove_if(
          seen.begin(), seen.end(), [&](const auto & d) {
            return d.kind == chosen->kind &&
                   std::hypot(d.x - chosen->x, d.y - chosen->y) < 0.025;
          }), seen.end());
    }
    publish_seen(nullptr);
  }
  RCLCPP_INFO(logger, "[fill] finished: all %zu pieces placed", order.size());
  plan_reporter().update(-1, static_cast<int>(solution.size()), "done");
  if (o.show_at_end) {
    const auto & s = o.show;
    if (robot.control_arm(s.x, s.y, s.z, s.roll, s.pitch, s.yaw)) {
      std::this_thread::sleep_for(std::chrono::duration<double>(o.show_hold_sec));
    }
  }
  return true;
}

// テスト3：グリッパを開く角度から少しずつ閉じていき、Enter が押されたら止める
// 止まった角度を表示するので、取っ手をつかむ角度（gripper_grasp_deg）を決めるのに使う
// グリッパの制御は、目標との差が 0.1 rad（約 5.7°）以内なら「着いた」とみなすので、
// 命令するたびに interval_sec だけ待ち、実際の指の角度を読んで表示する
// Enter で止めたら true（そのあと指を閉じきらないようにするため）
bool run_gripper_sweep(
  PickAndPlace & robot, const rclcpp::Logger & logger,
  const double open_deg, const double step_deg, const double interval_sec, bool & stopped)
{
  stopped = false;
  if (step_deg <= 0.0) {
    RCLCPP_ERROR(logger, "[sweep] sweep_step_deg must be positive: %.1f", step_deg);
    return false;
  }

  // Enter を待つのは別スレッドで行い、そのあいだもグリッパを動かし続ける
  std::cout << "\n[sweep] The gripper closes slowly from " << open_deg << " [deg].\n"
            << "  Press Enter to stop." << std::endl;
  const auto stop = start_enter_watcher();

  double angle = open_deg;
  while (!*stop && angle > 0.0) {
    angle = std::max(angle - step_deg, 0.0);
    if (!robot.move_gripper_angle_now(angles::from_degrees(angle))) {
      RCLCPP_ERROR(logger, "[sweep] gripper motion failed at %.1f [deg]", angle);
      return false;
    }
    std::this_thread::sleep_for(std::chrono::duration<double>(interval_sec));
    RCLCPP_INFO(
      logger, "[sweep] command = %.1f [deg]  actual = %.1f [deg]",
      angle, angles::to_degrees(robot.current_gripper_angle()));
  }

  if (*stop) {
    stopped = true;
    const double actual = angles::to_degrees(robot.current_gripper_angle());
    RCLCPP_INFO(
      logger, "[sweep] stopped. command = %.1f [deg]  actual = %.1f [deg]  "
      "-> try gripper_grasp_deg:=%.1f", angle, actual, angle);
  } else {
    RCLCPP_INFO(logger, "[sweep] reached 0 [deg] (fully closed) without Enter");
  }
  return true;
}

// テスト4：グリッパを最大 → 最小と動かすのを count 回くり返す（動作の確認用）
// 指の間には何も入れないこと（最小は閉じきった状態）
bool run_gripper_cycle(
  PickAndPlace & robot, const rclcpp::Logger & logger,
  const double max_deg, const double min_deg, const int count)
{
  for (int i = 1; i <= count; ++i) {
    if (robot.aborted()) {return false;}
    const bool ok =
      robot.move_gripper_angle(angles::from_degrees(max_deg)) &&
      robot.move_gripper_angle(angles::from_degrees(min_deg));
    RCLCPP_INFO(
      logger, "[cycle] %d / %d : max=%.0f -> min=%.0f [deg] : %s",
      i, count, max_deg, min_deg, ok ? "OK" : "FAILED");
    if (!ok) {return false;}
  }
  return true;
}

// テスト1：ケースの4隅と中央に、手が届くか調べる（上空 → 降下 → 上空）
// 失敗した箇所があっても、残りも調べる（ステップ実行で中止した場合は、そこで終わる）
// 全部成功したら true
bool run_corner_test(
  PickAndPlace & robot, const rclcpp::Logger & logger, const CaseConfig & c,
  const YawConfig & yc, const double lift, const double z)
{
  const double points[5][2] = {{0.0, 0.0}, {0.0, 7.0}, {7.0, 0.0}, {7.0, 7.0}, {3.5, 3.5}};
  int failed = 0;
  for (const auto & pt : points) {
    if (robot.aborted()) {break;}
    const HandPose p = make_place_pose(c, yc, pt[0], pt[1], 0.0, z);
    const bool ok =
      robot.control_arm(p.x, p.y, lift, p.roll, p.pitch, p.yaw) &&
      robot.control_arm(p.x, p.y, p.z, p.roll, p.pitch, p.yaw) &&
      robot.control_arm(p.x, p.y, lift, p.roll, p.pitch, p.yaw);
    RCLCPP_INFO(
      logger, "[corner] row=%.1f col=%.1f -> x=%.3f y=%.3f : %s",
      pt[0], pt[1], p.x, p.y, ok ? "OK" : "FAILED");
    if (!ok) {++failed;}
  }
  RCLCPP_INFO(logger, "[corner] failed points: %d / 5", failed);
  return failed == 0 && !robot.aborted();
}

// テスト2：1つのマスの上で、回転角を 0, 90, 180, 270 度と変えて、手の向きを確認する
bool run_rotation_test(
  PickAndPlace & robot, const rclcpp::Logger & logger, const CaseConfig & c,
  const YawConfig & yc, const double row, const double col, const double lift)
{
  bool all_ok = true;
  for (const int rot : {0, 90, 180, 270}) {
    if (robot.aborted()) {break;}
    const HandPose p = make_place_pose(c, yc, row, col, static_cast<double>(rot), lift);
    const bool ok = robot.control_arm(p.x, p.y, p.z, p.roll, p.pitch, p.yaw);
    RCLCPP_INFO(
      logger, "[rotation] solver_rotation=%d -> hand yaw=%.1f : %s",
      rot, p.yaw, ok ? "OK" : "FAILED");
    if (!ok) {all_ok = false;}
    std::this_thread::sleep_for(std::chrono::seconds(1));  // RVizで見えるように少し待つ
  }
  return all_ok && !robot.aborted();
}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  error_log::install();
  rclcpp::NodeOptions node_options;
  node_options.automatically_declare_parameters_from_overrides(true);
  auto node = rclcpp::Node::make_shared("tukamukai_pick_place", node_options);

  // MoveGroupInterfaceのデッドロックを防ぐため、スピン処理を別スレッドで走らせる
  std::thread spin_thread([node]() {rclcpp::spin(node);});

  PickAndPlace controller(node);
  const auto logger = node->get_logger();
  if (!controller.wait_for_robot_state(10.0)) {
    RCLCPP_ERROR(logger, "Could not receive the robot joint states. Is the robot running?");
    rclcpp::shutdown();
    spin_thread.join();
    return 1;
  }

  // launch の引数から設定を読む（指定が無ければ、右の値を使う）
  const std::string mode = node->get_parameter_or<std::string>("mode", "single");
  const double speed_scale = node->get_parameter_or<double>("speed_scale", 1.0);
  const bool step_by_step = node->get_parameter_or<bool>("step_by_step", false);
  const CaseConfig case_cfg{
    node->get_parameter_or<double>("origin_x", 0.19),
    // 1マスは 20mm（#31、hardware/dimensions.md）。8×8 のケースが左右の真ん中に来るよう、
    // マス(行0, 列0)の中心は y = -3.5 マス
    node->get_parameter_or<double>("origin_y", -3.5 * tukamukai::kDefaultCellSize),
    node->get_parameter_or<double>("cell_size", tukamukai::kDefaultCellSize)};
  const YawConfig yaw_cfg{
    node->get_parameter_or<double>("yaw_at_rot0", -90.0),
    node->get_parameter_or<double>("yaw_sign", -1.0)};
  const double row = node->get_parameter_or<double>("row", 0.0);
  const double col = node->get_parameter_or<double>("col", 0.0);
  const double rotation = node->get_parameter_or<double>("rotation", 0.0);
  const double place_z = node->get_parameter_or<double>("place_z", 0.13);
  const double gripper_open_deg = node->get_parameter_or<double>("gripper_open_deg", 20.0);
  const double gripper_grasp_deg = node->get_parameter_or<double>("gripper_grasp_deg", 10.0);
  const double sweep_step_deg = node->get_parameter_or<double>("sweep_step_deg", 1.0);
  const double sweep_interval_sec = node->get_parameter_or<double>("sweep_interval_sec", 0.5);
  const double cycle_max_deg = node->get_parameter_or<double>("cycle_max_deg", 90.0);
  const double cycle_min_deg = node->get_parameter_or<double>("cycle_min_deg", -2.0);
  const int cycle_count = node->get_parameter_or<int>("cycle_count", 1);
  const HandPose hand_down_pose{
    node->get_parameter_or<double>("down_x", 0.25),
    node->get_parameter_or<double>("down_y", 0.0),
    node->get_parameter_or<double>("down_z", 0.2),
    -180.0, 0.0, -90.0};  // roll=-180, pitch=0 で手が真下を向く
  const double down_gripper_deg = node->get_parameter_or<double>("down_gripper_deg", -2.0);
  const double down_end_gripper_deg =
    node->get_parameter_or<double>("down_end_gripper_deg", 10.0);
  const double lower_start_z = node->get_parameter_or<double>("lower_start_z", 0.2);
  const double lower_min_z = node->get_parameter_or<double>("lower_min_z", 0.09);
  const double lower_speed = node->get_parameter_or<double>("lower_speed", 0.01);
  const double lift_dz = node->get_parameter_or<double>("lift_dz", 0.05);
  const double lift_speed = node->get_parameter_or<double>("lift_speed", 0.02);
  // pick_move・fill_4x4：ピースから離れたところをまっすぐ動かす速さ [m/s]（持ち上げる・横へ運ぶ・
  // 離れる）。ピースの近く（下ろす・置く）は lift_speed のまま。0 以下なら lift_speed と同じ
  const double carry_speed_param = node->get_parameter_or<double>("carry_speed", 0.0);
  const double carry_speed = carry_speed_param > 0.0 ? carry_speed_param : lift_speed;
  // ピースを持っていないときの直線の速さ（0 以下なら carry_speed と同じ）
  const double empty_speed_param = node->get_parameter_or<double>("empty_speed", 0.0);
  const double empty_speed = empty_speed_param > 0.0 ? empty_speed_param : carry_speed;
  const double place_dx = node->get_parameter_or<double>("place_dx", 0.0);
  const double place_dy = node->get_parameter_or<double>("place_dy", 0.15);
  const double pick_grasp_deg = node->get_parameter_or<double>("pick_grasp_deg", -2.0);
  // ピースの種類と向き [deg]（ソルバー・認識と同じ、上から見て反時計回り）
  const std::string piece_kind = node->get_parameter_or<std::string>("piece_kind", "L");
  const double pick_piece_deg = node->get_parameter_or<double>("pick_piece_deg", 0.0);
  const double place_piece_deg = node->get_parameter_or<double>("place_piece_deg", 0.0);
  const double hand_offset_deg =
    node->get_parameter_or<double>("hand_offset_deg", tukamukai::kDefaultHandOffsetDeg);
  // fill_4x4：ケースの角（マス (0, 0) の外側の角）。根本に近いと肘の制限内で届かないので前 22 cm から
  const double case_x = node->get_parameter_or<double>("case_x", 0.22);
  const double case_y = node->get_parameter_or<double>("case_y", -0.04);
  const double case_yaw_deg = node->get_parameter_or<double>("case_yaw_deg", 0.0);
  // 0 なら、始めに撮影姿勢 B でケースを見て 4×4 か 8×8 かを決める（case_source・piece_source が camera のとき）
  int case_cells = static_cast<int>(node->get_parameter_or<int64_t>("case_cells", 4));
  const bool board_auto = case_cells == 0;
  const double case_wall = node->get_parameter_or<double>("case_wall", 0.0);
  const double max_reach = node->get_parameter_or<double>("max_reach", 0.0);
  const std::string tray_file = node->get_parameter_or<std::string>("tray_file", "");
  // fill_4x4：置き場（ピースが待っている位置。取っ手の位置）
  const double tray_x = node->get_parameter_or<double>("tray_x", 0.20);
  const double tray_y = node->get_parameter_or<double>("tray_y", 0.12);
  const double tray_dx = node->get_parameter_or<double>("tray_dx", 0.08);
  const double tray_dy = node->get_parameter_or<double>("tray_dy", 0.09);
  const double tray_piece_deg = node->get_parameter_or<double>("tray_piece_deg", 0.0);
  // fill_4x4：ピースの位置をどこから得るか。tray = 決め打ちの置き場、tf = 認識のノードが出す tf
  const std::string piece_source = node->get_parameter_or<std::string>("piece_source", "tray");
  const double tf_wait_sec = node->get_parameter_or<double>("tf_wait_sec", 5.0);
  const double tf_max_age_sec = node->get_parameter_or<double>("tf_max_age_sec", 5.0);
  // fill_4x4（piece_source:=camera）：撮影姿勢 A（置き場を見る）と B（ケースを見せる）。
  // 手を真下に向けた姿勢。2026-11-02 に、写る範囲と届くかを Mock で確かめた値（docs/real_robot.md）
  ObserveConfig observe_cfg{
    {node->get_parameter_or<double>("observe_x", 0.30),
      node->get_parameter_or<double>("observe_y", 0.17),
      node->get_parameter_or<double>("observe_z", 0.30), -180.0, 0.0,
      node->get_parameter_or<double>("observe_yaw", -90.0)},
    {node->get_parameter_or<double>("show_x", 0.31),
      node->get_parameter_or<double>("show_y", 0.02),
      node->get_parameter_or<double>("show_z", 0.30), -180.0, 0.0,
      node->get_parameter_or<double>("show_yaw", -90.0)},
    node->get_parameter_or<bool>("show_at_end", true),
    node->get_parameter_or<double>("observe_settle_sec", 1.0),
    node->get_parameter_or<double>("observe_wait_sec", 5.0),
    node->get_parameter_or<double>("case_margin", 0.01),
    node->get_parameter_or<double>("show_hold_sec", 3.0),
    static_cast<int>(node->get_parameter_or<int64_t>("refine_max_iter", 2)),
    node->get_parameter_or<double>("refine_max_shift", 0.03),
    node->get_parameter_or<double>("refine_done_mm", 2.0) / 1000.0,
    node->get_parameter_or<std::string>("refine_hand_yaw", "grasp"),
    node->get_parameter_or<double>("refine_z", 0.0),
    node->get_parameter_or<std::string>("case_source", "fixed") == "camera",
    // 撮影姿勢 A2：初期値は A を左右に反転した位置（手の向きは A と同じ -90°。Mock で届くことを確認）
    node->get_parameter_or<bool>("observe2", false),
    {node->get_parameter_or<double>("observe2_x", 0.30),
      node->get_parameter_or<double>("observe2_y", -0.17),
      node->get_parameter_or<double>("observe2_z", 0.30), -180.0, 0.0,
      node->get_parameter_or<double>("observe2_yaw", -90.0)},
    node->get_parameter_or<bool>("remember_pieces", true), {}, {}, {}, {}};
  if (node->get_parameter_or<bool>("survey", false) || mode == "mount_check") {
    // 最初に一巡する撮影姿勢（手の x, y [m], 手の向き [deg] を ; で区切る。高さは survey_z）。
    // 初期値は 12/14 に計算した 6 か所：カメラはハンドの中心から土台側へ約 45 mm（12/7 の取り付け）。
    // 画像の長い辺がドーナツ（つかめる範囲、土台から 130〜300 mm）の幅の向きに近くなる手の向きで、
    // 左の真横から右の真横まで、つかめる範囲を全部写す（ピースの端まで 3 cm の余裕を見て 100%）
    const double z = node->get_parameter_or<double>("survey_z", 0.33);
    std::stringstream ss(node->get_parameter_or<std::string>(
        "survey_poses",
        "0.082,0.226,-110;0.184,0.154,-140;0.232,0.062,-165;"
        "0.226,-0.082,145;0.154,-0.184,115;0.042,-0.236,85"));
    std::string item;
    while (std::getline(ss, item, ';')) {
      std::stringstream fields(item);
      std::string f;
      std::vector<double> v;
      while (std::getline(fields, f, ',')) {
        try {
          v.push_back(std::stod(f));
        } catch (const std::exception &) {
        }
      }
      if (v.size() != 3) {
        RCLCPP_ERROR(logger, "[fill] bad survey pose (x,y,yaw): %s", item.c_str());
        continue;
      }
      observe_cfg.survey_poses.push_back({v[0], v[1], z, -180.0, 0.0, v[2]});
      char name[16];
      const double dir = angles::to_degrees(std::atan2(v[1], v[0]));
      std::snprintf(name, sizeof(name), "%c%.0f", dir >= 0 ? 'L' : 'R', std::abs(dir));
      observe_cfg.survey_names.push_back(name);
    }
  }
  if (node->get_parameter_or<bool>("search", false)) {
    // A を左へ、A2 を右へ、土台のまわりに search_angles_deg 度ずつ回した位置も見る
    std::stringstream ss(node->get_parameter_or<std::string>("search_angles_deg", "45"));
    std::string item;
    std::vector<double> angles_deg;
    while (std::getline(ss, item, ',')) {
      try {
        angles_deg.push_back(std::stod(item));
      } catch (const std::exception &) {
      }
    }
    for (const double d : angles_deg) {
      char name[32];
      std::snprintf(name, sizeof(name), "A%+.0f", d);
      observe_cfg.search_poses.push_back(rotate_about_base(observe_cfg.observe, d));
      observe_cfg.search_names.push_back(name);
      if (observe_cfg.use_observe2) {
        std::snprintf(name, sizeof(name), "A2%+.0f", -d);
        observe_cfg.search_poses.push_back(rotate_about_base(observe_cfg.observe2, -d));
        observe_cfg.search_names.push_back(name);
      }
    }
  }
  // tf を受け取り始めるのは時間がかかるので、最初に作っておく
  const auto tf_buffer = std::make_shared<tf2_ros::Buffer>(node->get_clock());
  const auto tf_listener = std::make_shared<tf2_ros::TransformListener>(*tf_buffer, node, false);
  const double fill_lift_dz = node->get_parameter_or<double>("fill_lift_dz", 0.08);
  // 置いて離すときの指の角度。4×4 ではとなりの取っ手まで約 25 mm しかないので、大きく開かない
  // （20° だと片側約 24 mm 開き、当たる。5° なら片側約 6 mm）
  const double fill_place_open_deg = node->get_parameter_or<double>("fill_place_open_deg", 5.0);
  const double fill_release_dz = node->get_parameter_or<double>("fill_release_dz", 0.007);
  CompConfig comp;
  comp.enabled = node->get_parameter_or<bool>("comp_enabled", true);
  const bool comp_stop_on_fail = node->get_parameter_or<bool>("comp_stop_on_fail", true);
  comp.tol = node->get_parameter_or<double>("comp_tol_mm", 1.0) / 1000.0;
  comp.max_iter = node->get_parameter_or<int>("comp_max_iter", 2);
  comp.max_total = node->get_parameter_or<double>("comp_max_mm", 15.0) / 1000.0;
  comp.use_z = node->get_parameter_or<bool>("comp_use_z", false);
  comp.fake_error_y = node->get_parameter_or<double>("comp_fake_error_mm", 0.0) / 1000.0;
  comp.use_tilt = node->get_parameter_or<bool>("comp_use_tilt", true);
  comp.tol_tilt = angles::from_degrees(node->get_parameter_or<double>("comp_tol_tilt_deg", 0.5));
  comp.max_tilt = angles::from_degrees(node->get_parameter_or<double>("comp_max_tilt_deg", 6.0));
  comp.fake_tilt_y =
    angles::from_degrees(node->get_parameter_or<double>("comp_fake_tilt_deg", 0.0));
  const double planar_tol_deg = node->get_parameter_or<double>("planar_tol_deg", 5.0);
  const double tip_x = node->get_parameter_or<double>("tip_x", 0.25);
  const double tip_y = node->get_parameter_or<double>("tip_y", 0.0);
  const double tip_z = node->get_parameter_or<double>("tip_z", 0.0);
  // 手首の付け根から指先まで [m]（ロボットのモデル：指の付け根 0.024 ＋ 指の長さ 0.060）
  const double finger_length = node->get_parameter_or<double>("finger_length", 0.084);
  // 指先を下ろす速さ [m/s]。机との間を見ながら止められるよう、ゆっくりにする
  const double tip_speed = node->get_parameter_or<double>("tip_speed", 0.005);
  const double down_elbow_min_deg = node->get_parameter_or<double>("down_elbow_min_deg", -135.0);
  const double down_elbow_max_deg = node->get_parameter_or<double>("down_elbow_max_deg", -45.0);

  // ピースを持っていないときの倍率（0 以下なら speed_scale と同じ）
  const double empty_scale_param = node->get_parameter_or<double>("empty_speed_scale", 0.0);
  const double empty_speed_scale = empty_scale_param > 0.0 ? empty_scale_param : speed_scale;
  controller.set_speed_scales(speed_scale, empty_speed_scale);
  controller.set_step_by_step(step_by_step);
  // 関節で動く経路が見つからなかったときに探し直す回数（1 なら探し直さない）
  controller.set_move_attempts(
    static_cast<int>(node->get_parameter_or<int64_t>("move_attempts", 1)));
  controller.set_gripper_angles(gripper_open_deg, gripper_grasp_deg);

  RCLCPP_INFO(
    logger, "mode=%s speed=%.2f step_by_step=%s origin=(%.3f, %.3f) cell=%.3f yaw0=%.1f sign=%.0f",
    mode.c_str(), speed_scale, step_by_step ? "true" : "false",
    case_cfg.origin_x, case_cfg.origin_y, case_cfg.cell_size, yaw_cfg.at_rot0, yaw_cfg.sign);
  RCLCPP_INFO(
    logger, "gripper open=%.1f grasp=%.1f [deg]", gripper_open_deg, gripper_grasp_deg);
  if (step_by_step) {
    std::cout << "STEP-BY-STEP MODE: confirm every motion with Enter. "
              << "Type q + Enter to abort.\n"
              << "(Keep the emergency stop within reach.)" << std::endl;
  }

  // アプローチ・退避時の高さ [m]
  const double LIFTING_HEIGHT = node->get_parameter_or<double>("lift_z", 0.3);

  // 掴む位置（今は固定。あとでカメラの認識結果に置き換える）
  // z は指先ではなく、手首の付け根（crane_x7_gripper_base_link）の高さ
  const HandPose PICK{
    node->get_parameter_or<double>("pick_x", 0.25),
    node->get_parameter_or<double>("pick_y", 0.0),
    node->get_parameter_or<double>("pick_z", 0.106),
    -180.0, 0.0,
    node->get_parameter_or<double>("pick_yaw", -90.0)};

  // hand_down モードでは、グリッパを一度開いてから down_gripper_deg まで閉じる
  const bool is_hand_down = (mode == "hand_down");
  // camera_calib モード：ケースの真上で手の向きを変えて止まる（camera_calib.py が取り付け位置を計算）
  const bool is_camera_calib = (mode == "camera_calib");

  RCLCPP_INFO(
    logger, "[speed] joint moves speed_scale=%.2f (without a piece %.2f), straight lines near "
    "the piece %.3f m/s, holding a piece %.3f m/s, without a piece %.3f m/s "
    "(going down: fast until %.3f m above)", speed_scale, empty_speed_scale, lift_speed,
    carry_speed, empty_speed, node->get_parameter_or<double>("slow_dz", 0.0));

  // pick_move・fill_4x4 で共通の設定
  MotionConfig motion{
    PICK.z, lower_min_z, fill_release_dz, fill_lift_dz, lift_speed, carry_speed, pick_grasp_deg,
    gripper_open_deg,
    fill_place_open_deg, hand_offset_deg, planar_tol_deg, comp,
    node->get_parameter_or<double>("grasp_tilt_front_deg", -1.5),
    node->get_parameter_or<double>("grasp_check_min_deg", 0.0),
    comp_stop_on_fail,
    node->get_parameter_or<bool>("refine_stop_on_fail", true),
    node->get_parameter_or<double>("slow_dz", 0.0),
    empty_speed,
    node->get_parameter_or<double>("carry_turn_speed_deg", 0.0)};

  // fill の個数・半径は home 動作より前に検査し、不正な配置では腕を動かさない。
  if (mode == "fill_4x4" && board_auto) {
    // 盤の大きさはケースを見てから決めるので、ここでは置き場・半径の検査をしない
    if (!observe_cfg.case_from_camera || piece_source != "camera") {
      RCLCPP_ERROR(
        logger, "[fill] case_cells:=0 (auto) needs case_source:=camera and piece_source:=camera");
      rclcpp::shutdown(); spin_thread.join(); return 1;
    }
  } else if (mode == "fill_4x4") {
    if (case_cells != 4 && case_cells != 8) {
      RCLCPP_ERROR(logger, "[fill] case_cells must be 4 or 8 (or 0: tell from the camera)");
      rclcpp::shutdown();
      spin_thread.join();
      return 1;
    }
    const tukamukai::PieceCounts pieces = case_cells == 8 ?
      tukamukai::PieceCounts{{'O', 3}, {'J', 3}, {'I', 2}, {'T', 2}, {'S', 2}, {'Z', 2}, {'L', 2}} :
    tukamukai::PieceCounts{{'I', 1}, {'S', 1}, {'L', 2}};
    const auto preflight_solution = tukamukai::solve(case_cells, case_cells, pieces);
    if (!preflight_solution) {
      RCLCPP_ERROR(logger, "[fill] no solution for %d x %d", case_cells, case_cells);
      rclcpp::shutdown(); spin_thread.join(); return 1;
    }
    const double yaw = angles::from_degrees(case_yaw_deg);
    const tukamukai::CaseFrame frame{
      case_x + case_wall * (std::cos(yaw) - std::sin(yaw)),
      case_y + case_wall * (std::sin(yaw) + std::cos(yaw)), 0.0, yaw,
      tukamukai::kDefaultCellSize};
    std::vector<std::pair<double, double>> points;
    if (piece_source == "tray") {
      std::vector<tukamukai::TraySpot> layout;
      if (tray_file.empty()) {
        const auto old = tray_spots(
          preflight_solution->size(), tray_x, tray_y, tray_dx, tray_dy, tray_piece_deg);
        for (size_t i = 0; i < old.size(); ++i) {
          layout.push_back({(*preflight_solution)[i].kind, old[i].x, old[i].y, old[i].piece_deg});
        }
      } else {
        const auto loaded = read_tray_file(tray_file);
        if (!loaded) {
          RCLCPP_ERROR(logger, "[fill] could not read tray_file: %s", tray_file.c_str());
          rclcpp::shutdown(); spin_thread.join(); return 1;
        }
        layout = *loaded;
      }
      std::vector<tukamukai::TraySpot> ordered;
      std::string error;
      if (!tukamukai::assign_tray_spots(*preflight_solution, layout, ordered, error)) {
        RCLCPP_ERROR(logger, "[fill] tray piece counts do not match solution (%s)", error.c_str());
        rclcpp::shutdown(); spin_thread.join(); return 1;
      }
      for (const auto & spot : ordered) {
        points.emplace_back(spot.x, spot.y);
      }
    }
    for (const auto & placement : *preflight_solution) {
      const auto target = tukamukai::placement_in_robot(placement, frame);
      points.emplace_back(target.x, target.y);
    }
    if (max_reach > 0.0 && !tukamukai::all_within_reach(points, max_reach)) {
      RCLCPP_ERROR(logger,
        "[fill] a tray or placement handle exceeds max_reach %.3f m. Nothing moved.",
        max_reach);
      rclcpp::shutdown(); spin_thread.join(); return 1;
    }
  }

  // lift_place モードは、今の姿勢とグリッパのまま始める（home に戻らない）
  const bool keep_start = (mode == "lift_place");

  // 初期化動作：失敗したら、先へ進まずに止める
  const bool init_ok = keep_start || (
    controller.move_arm_to_named_pose("home") &&
    controller.open_gripper() &&  // 何かを掴んでいた時のために開く
    (!is_hand_down || controller.move_gripper_angle(angles::from_degrees(down_gripper_deg))));
  if (!init_ok) {
    RCLCPP_ERROR(logger, "Initialization failed or aborted. Stopping.");
    rclcpp::shutdown();
    spin_thread.join();
    return 1;
  }
  // 手を真下に向けるモードでは、肘を折りたたみすぎて根本にぶつからないよう制限する
  if (is_hand_down || mode == "mount_check" || mode == "lower" || keep_start ||
    mode == "pick_move" ||
    mode == "fingertip_zero" || mode == "fill_4x4" || is_camera_calib)
  {
    controller.set_elbow_limit(down_elbow_min_deg, down_elbow_max_deg);
  }
  controller.set_constraints();

  bool ok = true;
  bool keep_gripper = false;  // true のとき、終了時にグリッパを閉じない
  bool keep_pose = false;     // true のとき、終了時に home へ戻らない
  if (mode == "home") {
    // 初期化で home に移動済み。終了動作で、もう一度 home を確認してグリッパを閉じる
    RCLCPP_INFO(logger, "[home] OK");
  } else if (mode == "gripper") {
    // アームは home のまま、グリッパだけを「開く → つかむ → 開く」と動かす。
    // 取っ手を指の間に手で持って、開き具合・つかみ具合を確かめる
    ok = controller.grasp_gripper();
    std::this_thread::sleep_for(std::chrono::seconds(2));
    ok = ok && controller.open_gripper();
    RCLCPP_INFO(logger, "[gripper] %s", ok ? "OK" : "FAILED");
  } else if (mode == "gripper_sweep") {
    ok = run_gripper_sweep(
      controller, logger, gripper_open_deg, sweep_step_deg, sweep_interval_sec, keep_gripper);
  } else if (mode == "gripper_cycle") {
    ok = run_gripper_cycle(controller, logger, cycle_max_deg, cycle_min_deg, cycle_count);
    keep_gripper = true;  // 終了時も、最小の角度のままにする
  } else if (is_hand_down) {
    // 手を真下に向けた、つかむときの姿勢で止まる（グリッパは down_gripper_deg のまま）
    const HandPose & p = hand_down_pose;
    ok = controller.control_arm(p.x, p.y, p.z, p.roll, p.pitch, p.yaw);
    RCLCPP_INFO(
      logger, "[hand_down] x=%.3f y=%.3f z=%.3f gripper=%.1f [deg] : %s",
      p.x, p.y, p.z, down_gripper_deg, ok ? "OK" : "FAILED");
    // 動作が終わったら、指を押しつけたままにしないよう、少し開いて止める
    if (!controller.aborted()) {
      controller.move_gripper_angle(angles::from_degrees(down_end_gripper_deg));
      RCLCPP_INFO(logger, "[hand_down] gripper -> %.1f [deg]", down_end_gripper_deg);
    }
    keep_gripper = true;
    keep_pose = true;
  } else if (mode == "mount_check") {
    const double check_down_z = node->get_parameter_or<double>("check_down_z", 0.15);
    const bool check_refine = node->get_parameter_or<bool>("check_refine", true);
    const std::string check_poses = node->get_parameter_or<std::string>("check_poses", "L40;R50");
    const std::string check_kind = node->get_parameter_or<std::string>("check_kind", "");
    const double case_yaw = angles::from_degrees(case_yaw_deg);
    const tukamukai::CaseFrame frame{
      case_x + case_wall * (std::cos(case_yaw) - std::sin(case_yaw)),
      case_y + case_wall * (std::sin(case_yaw) + std::cos(case_yaw)), 0.0, case_yaw,
      tukamukai::kDefaultCellSize};
    observe_cfg.refine_hand_yaw = node->get_parameter_or<std::string>("refine_hand_yaw", "observe");
    observe_cfg.refine_z = node->get_parameter_or<double>("refine_z", 0.0);
    ok = run_mount_check(controller, logger, node, *tf_buffer, observe_cfg, frame,
      case_cells, check_poses, check_kind, check_down_z, check_refine);
  } else if (is_camera_calib) {
    // ケースの真上（calib_x, calib_y、高さ calib_z）で、手の向きを calib_yaws_deg の順に変えて
    // calib_hold_sec ずつ止まる。届かない向きは飛ばす。2 つ以上の向きで止まれれば成功
    const double cx = node->get_parameter_or<double>("calib_x", 0.26);
    const double cy = node->get_parameter_or<double>("calib_y", 0.0);
    const double cz = node->get_parameter_or<double>("calib_z", 0.30);
    const double hold = node->get_parameter_or<double>("calib_hold_sec", 5.0);
    const std::string yaws_text =
      node->get_parameter_or<std::string>("calib_yaws_deg", "-90,0,90,180");
    std::vector<double> yaws;
    std::stringstream ss(yaws_text);
    std::string item;
    while (std::getline(ss, item, ',')) {
      try {
        yaws.push_back(std::stod(item));
      } catch (const std::exception &) {
        RCLCPP_ERROR(logger, "[camera_calib] bad calib_yaws_deg: %s", yaws_text.c_str());
      }
    }
    int reached = 0;
    for (const double yaw : yaws) {
      if (controller.aborted()) {break;}
      const bool moved = controller.control_arm(cx, cy, cz, -180.0, 0.0, yaw);
      RCLCPP_INFO(
        logger, "[camera_calib] hand above (%.3f, %.3f, %.3f) yaw %.0f deg : %s", cx, cy, cz, yaw,
        moved ? "OK, holding" : "FAILED (skipped)");
      if (!moved) {continue;}
      ++reached;
      std::this_thread::sleep_for(std::chrono::duration<double>(hold));
    }
    ok = reached >= 2;
    RCLCPP_INFO(
      logger, "[camera_calib] held at %d of %zu yaws%s", reached, yaws.size(),
      ok ? "" : " (need 2 or more)");
  } else if (mode == "lower") {
    HandPose start = hand_down_pose;  // 位置（down_x, down_y）と向きは hand_down と同じ
    start.z = lower_start_z;
    ok = run_lower_test(controller, logger, start, lower_min_z, lower_speed);
    keep_pose = true;     // 止めた高さのままにする
    keep_gripper = true;
  } else if (mode == "fingertip_zero") {
    ok = run_fingertip_zero(
      controller, logger, tip_x, tip_y, tip_z, finger_length, tip_speed, comp, planar_tol_deg,
      comp_stop_on_fail);
    keep_pose = true;     // 定規で測れるよう、その位置のままにする
    keep_gripper = true;
  } else if (mode == "pick_move") {
    MotionConfig c = motion;
    c.place_open_deg = gripper_open_deg;
    c.release_dz = 0.0;
    c.dz = lift_dz;
    const PieceMove m{
      piece_kind.empty() ? 'L' : piece_kind[0], PICK.x, PICK.y, pick_piece_deg,
      PICK.x + place_dx, PICK.y + place_dy, place_piece_deg};
    ok = run_pick_move(controller, logger, m, c);
    keep_gripper = true;  // 終わったら home に戻り、グリッパは開いたままにする
  } else if (mode == "fill_4x4") {
    if (board_auto) {
      const auto size = detect_board_size(controller, logger, node, observe_cfg,
          node->get_parameter_or<double>("board_wait_sec", 10.0));
      if (!size) {
        rclcpp::shutdown(); spin_thread.join(); return 1;
      }
      case_cells = *size;
      RCLCPP_INFO(logger, "[fill] the case is %d x %d", case_cells, case_cells);
    }
    const double case_yaw = angles::from_degrees(case_yaw_deg);
    const double cs = std::cos(case_yaw);
    const double sn = std::sin(case_yaw);
    tukamukai::CaseFrame frame{
      case_x + case_wall * (cs - sn), case_y + case_wall * (sn + cs), 0.0, case_yaw,
      tukamukai::kDefaultCellSize};
    const tukamukai::PieceCounts pieces = case_cells == 8 ?
      tukamukai::PieceCounts{{'O', 3}, {'J', 3}, {'I', 2}, {'T', 2}, {'S', 2}, {'Z', 2}, {'L', 2}} :
    tukamukai::PieceCounts{{'I', 1}, {'S', 1}, {'L', 2}};
    // 人が先にケースへ置いたピースをカメラで読んで、残りを解く（player_prefill、2026-12-19。8×8 だけ）
    const bool player_prefill = node->get_parameter_or<bool>("player_prefill", false);
    std::optional<PlayerPrefill> player;
    if (player_prefill) {
      if (case_cells != 8 || piece_source != "camera") {
        RCLCPP_ERROR(
          logger, "[fill] player_prefill needs an 8x8 case and piece_source:=camera");
        rclcpp::shutdown(); spin_thread.join(); return 1;
      }
      player = wait_player_prefill(
        controller, logger, node, *tf_buffer, observe_cfg, case_cells, frame.cell_size, pieces,
        static_cast<int>(node->get_parameter_or<int64_t>("player_prefill_count", 3)),
        static_cast<int>(node->get_parameter_or<int64_t>("player_prefill_stable", 3)),
        node->get_parameter_or<double>("player_prefill_wait_sec", 120.0));
      if (!player) {
        plan_reporter().stopped();
        std::this_thread::sleep_for(std::chrono::seconds(1));
        rclcpp::shutdown(); spin_thread.join(); return 1;
      }
      // ケースはもう見つけた（人が置いたピースで黒い円が隠れるので、あとで撮り直さない）
      if (observe_cfg.case_from_camera) {
        frame = player->frame;
      } else {
        RCLCPP_INFO(
          logger,
          "[fill] player_prefill: read the pieces with the case seen at (%.3f, %.3f) %.1f deg; "
          "placing with the fixed case (%.3f, %.3f) %.1f deg",
          player->frame.x, player->frame.y, angles::to_degrees(player->frame.yaw),
          case_x, case_y, case_yaw_deg);
      }
      observe_cfg.case_from_camera = false;
    }
    auto solution = player ? std::optional<std::vector<tukamukai::Placement>>(player->solution) :
      tukamukai::solve(case_cells, case_cells, pieces);
    // ソルバーの出した順。決め打ちの置き場（tray_file なし）は、この順で種類を割り当てる
    // （docs/real_robot.md の表・図と同じ並び。置く順番を変えても置き場の並びは変えない）
    const auto solver_order = solution;
    // 人が先に置いておくピース（2026-12-14）：置く位置（取っ手）が土台に近い順に prefill_count 個。
    // 8×8 のいちばん手前の行の I 2 個は土台から約 0.16 m、次の J・O は約 0.19 m と近く、肘の制限で
    // 届きにくい。ロボットは残りを置く。置く順番は、先に置いたピースのマスを壁として計算し直す
    // case_cells:=0 で 4×4 と分かったときは、先に置かない（prefill_count は 8×8 のための値）
    const int prefill_count = player || (board_auto && case_cells == 4) ? 0 :
      static_cast<int>(node->get_parameter_or<int64_t>("prefill_count", 0));
    std::vector<tukamukai::Placement> prefilled;
    std::set<tukamukai::Cell> filled;
    if (player) {
      prefilled = player->placed;
      for (const auto & p : prefilled) {
        filled.insert(p.cells.begin(), p.cells.end());
      }
    }
    if (solution && prefill_count > 0) {
      std::vector<size_t> idx(solution->size());
      for (size_t i = 0; i < idx.size(); ++i) {
        idx[i] = i;
      }
      const auto radius = [&](size_t i) {
          const auto t = tukamukai::placement_in_robot((*solution)[i], frame);
          return std::hypot(t.x, t.y);
        };
      std::stable_sort(
        idx.begin(), idx.end(), [&](size_t a, size_t b) {return radius(a) < radius(b);});
      const size_t k = std::min(static_cast<size_t>(prefill_count), idx.size());
      std::vector<bool> take(solution->size(), false);
      std::string text;
      for (size_t n = 0; n < k; ++n) {
        const auto & p = (*solution)[idx[n]];
        take[idx[n]] = true;
        prefilled.push_back(p);
        filled.insert(p.cells.begin(), p.cells.end());
        const auto t = tukamukai::placement_in_robot(p, frame);
        char line[200];
        std::snprintf(
          line, sizeof(line),
          "\n  %c  handle (%.3f, %.3f) yaw %.0f deg  (%.3f m from the base)  cells",
          p.kind, t.x, t.y, angles::to_degrees(t.yaw), std::hypot(t.x, t.y));
        text += line;
        for (const auto & cell : p.cells) {
          std::snprintf(line, sizeof(line), " (%d,%d)", cell.row, cell.col);
          text += line;
        }
      }
      std::vector<tukamukai::Placement> rest;
      for (size_t i = 0; i < solution->size(); ++i) {
        if (!take[i]) {rest.push_back((*solution)[i]);}
      }
      *solution = rest;
      RCLCPP_INFO(
        logger, "[fill] put these %zu pieces in the case by hand before starting "
        "(prefill_count; the robot places the other %zu):%s\n%s", k, rest.size(), text.c_str(),
        tukamukai::render(case_cells, case_cells, prefilled).c_str());
    }
    // 置く順番（#91）。walls_first：枠や置いたピースに両側から挟まれるすき間に入れる回数が
    // 少なくなる順（角から詰める）。solver：ソルバーが出した順のまま
    const std::string place_order =
      node->get_parameter_or<std::string>("place_order", "walls_first");
    if (solution && place_order == "walls_first") {
      *solution = tukamukai::order_walls_first(case_cells, case_cells, *solution, filled);
    } else if (solution && place_order != "solver") {
      RCLCPP_ERROR(
        logger, "[fill] unknown place_order: %s (walls_first / solver)", place_order.c_str());
      solution.reset();
    }
    if (solution) {
      // 置く順番と、置くときに挟まれる軸の数（0〜2。2 は上下・左右とも挟まれて入れにくい）
      std::set<tukamukai::Cell> occupied = filled;
      std::string text;
      for (size_t i = 0; i < solution->size(); ++i) {
        const auto & p = (*solution)[i];
        const auto c = tukamukai::place_contact(case_cells, case_cells, occupied, p);
        char line[160];
        std::snprintf(
          line, sizeof(line), "\n  %zu: %c cells", i + 1, p.kind);
        text += line;
        for (const auto & cell : p.cells) {
          std::snprintf(line, sizeof(line), " (%d,%d)", cell.row, cell.col);
          text += line;
        }
        std::snprintf(
          line, sizeof(line), "  pinched %d, corner cells %d, contact %d",
          c.pinched_axes, c.corner_cells, c.contact);
        text += line;
        occupied.insert(p.cells.begin(), p.cells.end());
      }
      RCLCPP_INFO(logger, "[fill] place order (%s):%s", place_order.c_str(), text.c_str());
      // デモの画面に解を出す（demo_view.py）。置く順番に並べ替えたあとの順
      // 先に置いたピースは、はじめから置いたものとして先頭に入れる
      std::vector<tukamukai::Placement> shown = prefilled;
      shown.insert(shown.end(), solution->begin(), solution->end());
      plan_reporter().start(
        node, case_cells, case_cells, shown, static_cast<int>(prefilled.size()));
    }
    std::optional<std::vector<PickSpot>> spots;
    const bool use_camera = (piece_source == "camera");
    if (!solution) {
      RCLCPP_ERROR(logger, "[fill] no solution for 4x4 with I, S, L, L");
    } else if (use_camera) {
      // 1 個ごとに撮影姿勢で撮り直す（下の run_fill_4x4_observe）
    } else if (piece_source == "tray") {
      std::vector<tukamukai::TraySpot> layout;
      if (tray_file.empty()) {
        const auto legacy = tray_spots(
          solver_order->size(), tray_x, tray_y, tray_dx, tray_dy, tray_piece_deg);
        for (size_t i = 0; i < legacy.size(); ++i) {
          layout.push_back(
            {(*solver_order)[i].kind, legacy[i].x, legacy[i].y, legacy[i].piece_deg});
        }
      } else {
        const auto loaded = read_tray_file(tray_file);
        if (!loaded) {
          RCLCPP_ERROR(logger, "[fill] could not read tray_file: %s", tray_file.c_str());
          ok = false;
        } else {layout = *loaded;}
      }
      // 置き場は、ソルバーの出した順で同じ種類を割り当てる（config/tray_8x8.yaml は、この順で
      // 左右の置き場や 180° 回した向きを決めている）。そのあと、置く順番（place_order）に並べ直す
      std::vector<tukamukai::TraySpot> by_solver;
      std::vector<tukamukai::TraySpot> ordered;
      std::string assignment_error;
      bool assigned = ok &&
        tukamukai::assign_tray_spots(*solver_order, layout, by_solver, assignment_error);
      if (assigned) {
        for (const auto & p : *solution) {
          for (size_t j = 0; j < solver_order->size(); ++j) {
            if ((*solver_order)[j].cells == p.cells) {ordered.push_back(by_solver[j]);}
          }
        }
        assigned = ordered.size() == solution->size();
      }
      if (!assigned) {
        if (ok) {
          RCLCPP_ERROR(logger, "[fill] tray piece counts do not match solution (%s)",
            assignment_error.c_str());
        }
        spots = std::nullopt;
      } else {
        std::vector<std::pair<double, double>> points;
        for (const auto & p : ordered) {
          points.emplace_back(p.x, p.y);
        }
        for (const auto & p : *solution) {
          const auto target = tukamukai::placement_in_robot(p, frame);
          points.emplace_back(target.x, target.y);
        }
        if (max_reach > 0.0 && !tukamukai::all_within_reach(points, max_reach)) {
          RCLCPP_ERROR(logger,
            "[fill] a tray or placement handle exceeds max_reach %.3f m. Nothing moved.",
            max_reach);
          spots = std::nullopt;
        } else {
          spots.emplace();
          for (size_t i = 0; i < ordered.size(); ++i) {
            // ログの番号は、置き場の一覧（tray_file）の何番目か（置く順番を変えても同じ番号）
            size_t number = i + 1;
            for (size_t k = 0; k < layout.size(); ++k) {
              if (layout[k].x == ordered[i].x && layout[k].y == ordered[i].y &&
                layout[k].yaw_deg == ordered[i].yaw_deg)
              {
                number = k + 1;
                break;
              }
            }
            spots->push_back({ordered[i].x, ordered[i].y, ordered[i].yaw_deg,
                "tray " + std::to_string(number)});
          }
        }
      }
    } else if (piece_source == "tf") {
      spots = tf_spots(
        node, *tf_buffer, *solution, "base_link", tf_wait_sec, tf_max_age_sec, logger);
    } else {
      RCLCPP_ERROR(
        logger, "[fill] unknown piece_source: %s (tray / tf / camera)", piece_source.c_str());
    }
    if (use_camera) {
      std::vector<tukamukai::TraySpot> expected_sources;
      // case_cells:=0 で 4×4 と分かったときは、8×8 用の置き場の割り当て（tray_file）を使わない
      if (solution && solver_order && !tray_file.empty() && !(board_auto && case_cells == 4)) {
        auto layout = read_tray_file(tray_file);
        // 人がケースに置いたピース（player_prefill）は置き場から取ったものなので、同じ種類の置き場を
        // 1 か所ずつ（後ろから）除いて数を合わせる。どの置き場から取ったかは分からないが、
        // 割り当ては同じ種類が複数見えたときに選ぶ目安にしか使わない
        for (const auto & p : prefilled) {
          if (!player || !layout) {break;}
          const auto it = std::find_if(
            layout->rbegin(), layout->rend(), [&](const auto & t) {return t.kind == p.kind;});
          if (it != layout->rend()) {layout->erase(std::next(it).base());}
        }
        std::vector<tukamukai::TraySpot> by_solver;
        std::string assignment_error;
        if (layout && tukamukai::assign_tray_spots(
            *solver_order, *layout, by_solver, assignment_error))
        {
          for (const auto & p : *solution) {
            for (size_t j = 0; j < solver_order->size(); ++j) {
              if ((*solver_order)[j].cells == p.cells) {
                expected_sources.push_back(by_solver[j]);
                break;
              }
            }
          }
        } else {
          RCLCPP_WARN(logger,
            "[fill] tray_file could not be assigned for camera piece selection: %s",
            layout ? assignment_error.c_str() : tray_file.c_str());
        }
      }
      ok = solution.has_value() && run_fill_4x4_observe(
        controller, logger, node, *tf_buffer, frame, *solution, observe_cfg, motion, case_cells,
        expected_sources);
    } else {
      ok = spots.has_value() &&
        run_fill_4x4(controller, logger, frame, *solution, *spots, piece_source == "tray", motion,
          case_cells);
    }
    if (!ok) {
      plan_reporter().stopped();
      // 終了する前に、デモの画面に「止まった」と理由が届くよう少し待つ
      std::this_thread::sleep_for(std::chrono::seconds(1));
    }
    keep_gripper = true;
  } else if (keep_start) {
    ok = run_lift_place(controller, logger, lift_dz, lift_speed, gripper_open_deg);
    keep_pose = true;     // 置いた位置のままにする
    keep_gripper = true;
  } else if (mode == "corners") {
    ok = run_corner_test(controller, logger, case_cfg, yaw_cfg, LIFTING_HEIGHT, place_z);
  } else if (mode == "rotations") {
    ok = run_rotation_test(controller, logger, case_cfg, yaw_cfg, row, col, LIFTING_HEIGHT);
  } else if (mode == "single") {
    const HandPose place = make_place_pose(case_cfg, yaw_cfg, row, col, rotation, place_z);
    RCLCPP_INFO(
      logger, "[single] row=%.1f col=%.1f rotation=%.0f -> x=%.3f y=%.3f yaw=%.1f",
      row, col, rotation, place.x, place.y, place.yaw);
    ok = pick_and_place_once(controller, PICK, place, LIFTING_HEIGHT);
    if (!ok) {
      // 失敗したときは、勝手に動かさず、その場で止める（実機での安全のため）
      RCLCPP_ERROR(logger, "Motion failed or aborted. Stopping here.");
      rclcpp::shutdown();
      spin_thread.join();
      return 1;
    }
    RCLCPP_INFO(logger, "Pick and place finished.");
  } else {
    RCLCPP_ERROR(
      logger, "Unknown mode: %s (home / single / corners / rotations / gripper / gripper_sweep / "
      "gripper_cycle / hand_down / mount_check / lower / lift_place / pick_move / "
      "fingertip_zero / fill_4x4)",
      mode.c_str());
    ok = false;
  }

  // 終了動作（ステップ実行で中止した場合と、姿勢を保つモードでは、動かさずに終わる）
  if (!controller.aborted() && !keep_pose) {
    controller.clear_constraints();
    controller.move_arm_to_named_pose("home");
    if (!keep_gripper) {
      controller.move_gripper_angle(PickAndPlace::GRIPPER_CLOSE);
    }
  }

  rclcpp::shutdown();
  spin_thread.join();
  return ok ? 0 : 1;
}
