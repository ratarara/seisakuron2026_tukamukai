# case_dots.py（黒い円の並びからケースの位置と向きを求める）のテスト

import math
import os
import sys

import cv2
import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src'))
from case_dots import find_dark_dots, fit_dot_grid  # noqa: E402, I100

CELL = 0.020


def make_dots(n, corner, yaw, dot_at_origin=True, cell=CELL):
    """マス (0, 0) の外側の角が corner、向き yaw のケースの、円の中心（机の上）."""
    rot = np.array([[math.cos(yaw), -math.sin(yaw)], [math.sin(yaw), math.cos(yaw)]])
    pts = []
    for i in range(n):
        for j in range(n):
            if ((i + j) % 2 == 0) == dot_at_origin:
                pts.append(np.asarray(corner) + rot @ [(i + 0.5) * cell, (j + 0.5) * cell])
    return np.array(pts)


@pytest.mark.parametrize('n', [4, 8])
@pytest.mark.parametrize('yaw_deg', [0.0, 3.0, -7.0, 20.0])
@pytest.mark.parametrize('dot_at_origin', [True, False])
def test_fit_exact(n, yaw_deg, dot_at_origin):
    corner = (0.22, -0.04)
    r = fit_dot_grid(make_dots(n, corner, math.radians(yaw_deg), dot_at_origin), n, CELL)
    assert r is not None
    assert np.allclose(r['corner'], corner, atol=1e-6)
    assert math.degrees(r['yaw']) == pytest.approx(yaw_deg, abs=1e-6)
    assert r['used'] == r['expected'] == n * n // 2
    assert r['dot_at_origin'] == dot_at_origin


@pytest.mark.parametrize('yaw_deg', [88.0, -91.0, 180.0])
def test_turned_case_gives_same_cells(yaw_deg):
    """90° 回して置いても、yaw_ref（0）に近い向きで、x・y が最小のマスを (0, 0) とする."""
    n = 4
    yaw = math.radians(yaw_deg)
    center = np.array([0.26, 0.0])
    rot = np.array([[math.cos(yaw), -math.sin(yaw)], [math.sin(yaw), math.cos(yaw)]])
    corner = center - rot @ [n * CELL / 2, n * CELL / 2]
    r = fit_dot_grid(make_dots(n, corner, yaw), n, CELL)
    assert r is not None
    expected_yaw = math.remainder(yaw, math.pi / 2)
    assert r['yaw'] == pytest.approx(expected_yaw, abs=1e-6)
    rr = np.array([[math.cos(r['yaw']), -math.sin(r['yaw'])],
                   [math.sin(r['yaw']), math.cos(r['yaw'])]])
    assert np.allclose(r['corner'] + rr @ [n * CELL / 2, n * CELL / 2], center, atol=1e-6)


def test_noise_missing_and_outliers():
    rng = np.random.default_rng(0)
    n, corner, yaw = 8, (0.20, -0.08), math.radians(4.0)
    pts = make_dots(n, corner, yaw) + rng.normal(0, 0.0008, (32, 2))
    pts = np.delete(pts, [3, 17, 30], axis=0)  # 3 個見えない
    outliers = np.array([[0.10, 0.10], [0.19, -0.10], [0.37, 0.05]])  # ケースの外の黒い点
    r = fit_dot_grid(np.vstack([pts, outliers]), n, CELL)
    assert r is not None
    assert np.linalg.norm(r['corner'] - corner) < 0.001
    assert math.degrees(r['yaw']) == pytest.approx(4.0, abs=0.3)
    assert r['used'] == 29


def test_partial_view_is_rejected():
    pts = make_dots(8, (0.2, -0.08), 0.0)
    pts = pts[pts[:, 0] < 0.2 + 6 * CELL]  # 手前の 6 行しか写っていない
    assert fit_dot_grid(pts, 8, CELL) is None


def test_too_few_dots_is_rejected():
    assert fit_dot_grid(make_dots(4, (0.2, 0.0), 0.0)[:4], 4, CELL) is None
    assert fit_dot_grid([], 4, CELL) is None


def test_find_dark_dots_ignores_thin_marks():
    img = np.full((240, 320, 3), 235, np.uint8)
    centers = [(60, 60), (140, 60), (100, 120)]
    for c in centers:
        cv2.circle(img, c, 15, (20, 20, 20), -1)
    cv2.line(img, (20, 200), (300, 210), (10, 10, 10), 4)  # ケーブルのような細長いもの
    cv2.circle(img, (250, 80), 15, (0, 140, 255), -1)      # オレンジのピース（黒ではない）
    found = find_dark_dots(img)
    assert len(found) == 3
    for c in centers:
        assert np.min(np.hypot(*(found - c).T)) < 1.0


@pytest.mark.parametrize('pitch', [0.020, 0.0225])
def test_pitch_is_measured(pitch):
    """マスの間隔が cell と違うとき、pitch に実際の間隔が出る（4×4 なら 12% 違っても合わせられる）."""
    pts = make_dots(4, (0.2, -0.04), math.radians(3.0), cell=pitch)
    r = fit_dot_grid(pts, 4, CELL)
    assert r is not None
    assert r['pitch'] == pytest.approx(pitch, abs=1e-6)
