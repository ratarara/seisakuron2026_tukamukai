# camera_calib_math.py（カメラの取り付け位置の校正の計算）のテスト

import math
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src'))
from camera_calib_math import (  # noqa: E402, I100
    corrected_center, hand_yaw, quat_to_matrix, solve_mount_offset)


def hand_down(yaw):
    """手を真下に向けて、手の x 軸を yaw に向けた向き（roll 180°）."""
    c, s = math.cos(yaw), math.sin(yaw)
    rz = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
    rx = np.diag([1.0, -1.0, -1.0])
    return rz @ rx


def simulate(delta, center, yaw, camera_tf, mark_z=0.010):
    """取り付け位置が delta ずれているときに、ケースがどう見えるかを計算する."""
    r = hand_down(yaw)
    cam_tf = np.asarray(camera_tf, dtype=float)
    cam_true = cam_tf + r @ np.asarray(delta)
    h_true = cam_true[2] - mark_z
    h_tf = cam_tf[2] - mark_z
    # 本当の視線で見えた点を、tf のカメラから投影し直す（同じ方向の視線）
    d = np.append(np.asarray(center) - cam_true[:2], -h_true)
    s = -h_tf / d[2]
    seen = cam_tf[:2] + s * d[:2]
    pitch = 0.020 * h_tf / h_true  # 円の間隔も同じ比で大きく・小さく見える
    h_case = h_tf * 0.020 / pitch
    return {'seen': seen, 'rotation': r, 'h_tf': h_tf, 'h_case': h_case, 'camera': cam_tf}


@pytest.mark.parametrize('delta', [(0.0, 0.0, 0.0), (0.012, -0.020, 0.008), (-0.03, 0.01, -0.01)])
def test_recovers_mount_offset(delta):
    center = (0.26, 0.02)
    obs = []
    for yaw_deg in (-90, 0, 90, 180):
        yaw = math.radians(yaw_deg)
        # 手の向きでカメラの位置も変わる（ハンドから 4 cm ずれた所に付いている）
        cam = np.array([0.27, 0.0, 0.27]) + hand_down(yaw) @ np.array([0.04, 0.0, 0.0])
        sim = simulate(delta, center, yaw, cam)
        obs.append({
            'center': corrected_center(sim['seen'], sim['camera'], sim['h_tf'], sim['h_case']),
            'hand_rotation': sim['rotation'],
            'dz': sim['h_case'] - sim['h_tf'],
        })
    r = solve_mount_offset(obs)
    assert np.allclose(r['delta'], delta, atol=1e-9)
    assert np.allclose(r['center'], center, atol=1e-9)
    assert max(r['residual_xy']) < 1e-9


def test_two_yaws_are_enough_and_one_is_not():
    delta, center = (0.01, 0.02, 0.0), (0.25, 0.0)
    obs = []
    for yaw_deg in (-90, 90):
        yaw = math.radians(yaw_deg)
        sim = simulate(delta, center, yaw, (0.25, 0.0, 0.27))
        obs.append({'center': sim['seen'], 'hand_rotation': sim['rotation'],
                    'dz': sim['h_case'] - sim['h_tf']})
    r = solve_mount_offset(obs)
    assert np.allclose(r['delta'][:2], delta[:2], atol=1e-9)
    with pytest.raises(ValueError):
        solve_mount_offset(obs[:1])
    with pytest.raises(ValueError):
        solve_mount_offset([obs[0], obs[0]])  # 同じ向きを 2 回では分けられない


def test_quat_and_hand_yaw():
    # z 軸まわりに 90°
    r = quat_to_matrix((0.0, 0.0, math.sin(math.pi / 4), math.cos(math.pi / 4)))
    assert np.allclose(r @ [1, 0, 0], [0, 1, 0], atol=1e-12)
    assert hand_yaw(hand_down(math.radians(30))) == pytest.approx(math.radians(30))
    assert hand_yaw(hand_down(math.radians(-150))) == pytest.approx(math.radians(-150))


def test_corrected_center_scales_about_camera():
    # 高さが 10% 高く計算されていると、カメラの真下から 10% 遠くに見える
    seen = corrected_center((0.33, 0.0), (0.30, 0.0, 0.3), 0.33, 0.30)
    assert seen == pytest.approx((0.30 + 0.03 * 0.30 / 0.33, 0.0))
