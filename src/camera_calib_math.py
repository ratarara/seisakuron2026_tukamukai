# カメラの取り付け位置の校正：計算の部分（ROS に依存しない。camera_calib.py から使う）
#
# ケース（黒い円の模様、マスの間隔が決まっている）を机に置いたまま、手の向きを変えて真上から何回か
# 撮る。ケースは動いていないので、カメラの位置（tf）が正しければ、毎回同じ位置に見えるはず。
#
# - 取り付け位置（ハンドから見たカメラの位置）が δ だけずれていると、本当のカメラは tf より
#   R·δ だけずれた所にある（R：base_link から見たハンドの向き）。真下を見ていると、
#   机の上の点は横に -(R·δ) の横の成分だけずれて見え、高さのずれ（R·δ の z）の分だけ
#   カメラの真下を中心に拡大・縮小して見える
# - 拡大・縮小は、円の間隔（pitch）とマスの間隔（cell）の比でわかる。円から逆算した高さ
#   height_case = height_tf × cell / pitch が本当の高さなので、測ったケースの中心を、カメラの
#   真下を中心に height_case / height_tf 倍に縮めて直す（corrected_center）
# - 直した中心は「ケースの本当の中心 p − (R·δ) の横の成分」。高さは「height_case − height_tf
#   = (R·δ) の z」。どちらも p と δ について 1 次式なので、最小二乗で解く
# - 手の向きが 2 通り以上ないと、δ の横の成分と p を分けられない
#
# カメラの向き（取り付けの傾き）のずれも、同じ高さなら横のずれと同じように見えるので、δ の横の
# 成分に含まれる（撮影の高さが大きく違うと合わなくなる）。

import numpy as np


def quat_to_matrix(q):
    """クォータニオン (x, y, z, w) を回転行列にする."""
    x, y, z, w = q
    n = x * x + y * y + z * z + w * w
    if n == 0.0:
        return np.eye(3)
    s = 2.0 / n
    return np.array([
        [1 - s * (y * y + z * z), s * (x * y - z * w), s * (x * z + y * w)],
        [s * (x * y + z * w), 1 - s * (x * x + z * z), s * (y * z - x * w)],
        [s * (x * z - y * w), s * (y * z + x * w), 1 - s * (x * x + y * y)],
    ])


def corrected_center(center, camera, height_tf, height_case):
    """測ったケースの中心 (x, y) を、カメラの真下を中心に height_case / height_tf 倍にする."""
    c = np.asarray(camera, dtype=float)[:2]
    return c + (np.asarray(center, dtype=float) - c) * (height_case / height_tf)


def solve_mount_offset(observations):
    """取り付け位置のずれ δ（ハンドの座標、[m]）と、ケースの本当の中心 p を求める.

    observations: dict の一覧。キー
      'center'：corrected_center() で直したケースの中心 (x, y) [m]
      'hand_rotation'：base_link から見たハンドの向き（3×3）
      'dz'：height_case − height_tf [m]（本当のカメラが tf よりどれだけ高いか）
    返り値: dict(delta=δ (3), center=p (2), residual_xy=横の残り [m] の一覧, residual_z=高さの残り)
    手の向きが 2 通り以上ない（横の成分を分けられない）ときは ValueError
    """
    rows = []
    rhs = []
    for o in observations:
        r = np.asarray(o['hand_rotation'], dtype=float)
        cx, cy = o['center']
        # 横：corrected = p - (R δ)_xy
        rows.append([1.0, 0.0, -r[0, 0], -r[0, 1], -r[0, 2]])
        rhs.append(cx)
        rows.append([0.0, 1.0, -r[1, 0], -r[1, 1], -r[1, 2]])
        rhs.append(cy)
        # 高さ：dz = (R δ)_z
        rows.append([0.0, 0.0, r[2, 0], r[2, 1], r[2, 2]])
        rhs.append(o['dz'])
    a = np.array(rows)
    b = np.array(rhs)
    if len(observations) < 2 or np.linalg.matrix_rank(a, tol=1e-6) < 5:
        raise ValueError('need at least 2 different hand yaws')
    x, *_ = np.linalg.lstsq(a, b, rcond=None)
    fit = a @ x - b
    return {
        'center': x[:2],
        'delta': x[2:],
        'residual_xy': [float(np.hypot(fit[3 * k], fit[3 * k + 1]))
                        for k in range(len(observations))],
        'residual_z': [float(fit[3 * k + 2]) for k in range(len(observations))],
    }


def hand_yaw(rotation):
    """ハンドの x 軸が base_link で向いている角度 [rad]（手の向きごとにまとめるのに使う）."""
    r = np.asarray(rotation, dtype=float)
    return float(np.arctan2(r[1, 0], r[0, 0]))
