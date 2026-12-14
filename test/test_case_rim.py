# case_rim.py（枠の黒い 2 辺でケースの向きと角を決める）のテスト
#
# 真上から見たケースの画像を描いて（1 mm = 2.5 px）、locate_case が正しい角と向きを返すかを見る。
# 黒い 2 辺が交わる角が、マス (0, 0) の外側の角（ケースの座標の原点側）。

import math
import os
import sys

import cv2
import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src'))
from case_rim import (  # noqa: E402, I100
    find_rim_corner, guess_board_size, locate_case, orient_by_rim, refine_with_dots,
    rim_to_grid)

SCALE = 2500.0            # px / m
ORIGIN = (60.0, 60.0)     # 机の上の (0, 0) が写る画素
CELL = 0.020
INSET = 0.004             # 8×8：枠の外側の角から格子の角まで
RIM = 0.003               # 枠の上の面の幅


def to_px(xy):
    return (ORIGIN[0] + SCALE * xy[0], ORIGIN[1] + SCALE * xy[1])


def project(px, py, z):
    return np.array([(px - ORIGIN[0]) / SCALE, (py - ORIGIN[1]) / SCALE])


def rot(yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s], [s, c]])


def draw_case(n, corner, yaw, covered=(), cable=False, size=(640, 620), inset=INSET):
    """格子の角 corner・向き yaw のケースを描く. covered のマス (i, j) はピース（オレンジ）で隠す."""
    img = np.full((size[1], size[0], 3), (170, 185, 200), np.uint8)   # 机
    r = rot(yaw)
    corner = np.asarray(corner)

    def poly(local_pts, color):
        pts = np.array([to_px(corner + r @ np.asarray(p)) for p in local_pts], np.int32)
        cv2.fillPoly(img, [pts], color)

    s = n * CELL
    o = -inset
    e = s + inset
    poly([(o, o), (e, o), (e, e), (o, e)], (235, 235, 235))         # ケース（白）
    # 黒い 2 辺：手前（x が最小）と右（y が最小）の枠の上の面
    poly([(o, o), (o + RIM, o), (o + RIM, e), (o, e)], (20, 20, 20))
    poly([(o, o), (e, o), (e, o + RIM), (o, o + RIM)], (20, 20, 20))
    for i in range(n):
        for j in range(n):
            c = corner + r @ np.array([(i + 0.5) * CELL, (j + 0.5) * CELL])
            if (i, j) in covered:
                continue
            if (i + j) % 2 == 1:   # マス (0, 0) には円がない
                cv2.circle(img, tuple(int(v) for v in to_px(c)), int(0.006 * SCALE),
                           (25, 25, 25), -1)
    for (i, j) in covered:          # ピース（1 マスずつ）
        poly([(i * CELL + 0.001, j * CELL + 0.001), ((i + 1) * CELL - 0.001, j * CELL + 0.001),
              ((i + 1) * CELL - 0.001, (j + 1) * CELL - 0.001),
              (i * CELL + 0.001, (j + 1) * CELL - 0.001)], (20, 120, 240))
    if cable:   # 黒いケーブル（ケースの外を斜めに通る）
        cv2.line(img, (5, size[1] - 40), (size[0] - 5, size[1] - 120), (15, 15, 15), 8)
    return img


def check(result, corner, yaw, tol=0.0015):
    assert result is not None
    assert np.linalg.norm(result['corner'] - np.asarray(corner)) < tol, result
    assert abs(math.remainder(result['yaw'] - yaw, 2 * math.pi)) < math.radians(1.5)


@pytest.mark.parametrize('yaw_deg', [0.0, 4.0, -6.0])
def test_dots_and_rim(yaw_deg):
    corner, yaw = (0.03, 0.03), math.radians(yaw_deg)
    img = draw_case(8, corner, yaw, cable=True)
    r = locate_case(img, project, 8, CELL, INSET, RIM, 0.0, 0.0)
    check(r, corner, yaw)
    assert r['method'] == 'dots+rim'


@pytest.mark.parametrize('turn', [1, 2, 3])
def test_turned_case_uses_black_corner(turn):
    """ケースを 90°・180°・270° 回して置いても、黒い角をマス (0, 0) の角にする."""
    yaw = turn * math.pi / 2
    size = 8 * CELL
    center = np.array([0.11, 0.11])
    corner = center - rot(yaw) @ np.array([size / 2, size / 2])
    img = draw_case(8, corner, yaw)
    r = locate_case(img, project, 8, CELL, INSET, RIM, 0.0, 0.0, yaw_ref=0.0)
    check(r, corner, yaw)
    assert r['method'] == 'dots+rim'


def test_pieces_hide_most_dots():
    """ピースで円が 26 個隠れても（見えるのは 6 個）、L の字と残りの円で見つける."""
    corner, yaw = (0.03, 0.03), math.radians(3.0)
    covered = [(i, j) for i in range(8) for j in range(8) if not (i >= 5 and j >= 4)]
    img = draw_case(8, corner, yaw, covered=covered, cable=True)
    r = locate_case(img, project, 8, CELL, INSET, RIM, 0.0, 0.0)
    check(r, corner, yaw)
    assert r['method'] == 'rim+dots'
    assert r['dots_used'] >= 4


def test_no_dots_visible():
    corner, yaw = (0.03, 0.03), math.radians(-2.0)
    covered = [(i, j) for i in range(8) for j in range(8)]
    img = draw_case(8, corner, yaw, covered=covered)
    r = locate_case(img, project, 8, CELL, INSET, RIM, 0.0, 0.0)
    check(r, corner, yaw, tol=0.003)
    assert r['method'] == 'rim'


def test_4x4():
    corner, yaw = (0.04, 0.05), math.radians(2.0)
    img = draw_case(4, corner, yaw, size=(420, 420), inset=0.005)
    r = locate_case(img, project, 4, CELL, 0.005, RIM, 0.0, 0.0)
    check(r, corner, yaw)
    assert r['method'] == 'dots+rim'


def test_nothing_found_on_empty_table():
    img = np.full((480, 640, 3), (170, 185, 200), np.uint8)
    assert locate_case(img, project, 8, CELL, INSET, RIM, 0.0, 0.0) is None


def test_orient_by_rim_needs_a_clear_pair():
    # 辺 3（手前）と辺 0（右）が暗い → 角 0 のまま
    assert orient_by_rim((0, 0), 0.0, 4, CELL, [0.9, 0.1, 0.0, 0.8])[2] == 0
    # 辺 0 と辺 1 が暗い → 角 1 が黒い角（90° 回す）
    c, yaw, k = orient_by_rim((0, 0), 0.0, 4, CELL, [0.9, 0.9, 0.1, 0.0])
    assert k == 1 and yaw == pytest.approx(math.pi / 2) and np.allclose(c, (0.08, 0.0))
    # はっきりしない（3 辺が暗い、どれも暗くない）
    assert orient_by_rim((0, 0), 0.0, 4, CELL, [0.9, 0.9, 0.9, 0.1]) is None
    assert orient_by_rim((0, 0), 0.0, 4, CELL, [0.1, 0.1, 0.1, 0.1]) is None


def test_find_rim_corner_and_grid():
    # 角 (0.1, 0.2)、x 軸が 10° の L の字（腕の長さ 0.15 m）。斜めの関係ない線も混ぜる
    yaw = math.radians(10)
    p = np.array([0.1, 0.2])
    x = rot(yaw) @ [1, 0]
    y = rot(yaw) @ [0, 1]
    segs = [(p + 0.002 * x, p + 0.15 * x), (p + 0.003 * y, p + 0.14 * y),
            ((0.0, 0.0), (0.12, 0.05))]
    rim = find_rim_corner(segs, 0.168)
    assert rim is not None
    assert np.allclose(rim['point'], p, atol=1e-9)
    assert np.allclose(rim['x'], x, atol=1e-9)
    corner, got_yaw = rim_to_grid(rim, RIM, INSET)
    assert got_yaw == pytest.approx(yaw)
    assert np.allclose(corner, p + (INSET - RIM / 2) * (x + y))


def test_refine_with_dots_shifts_only():
    corner, yaw = np.array([0.05, 0.0]), math.radians(5)
    dots = [np.array([0.05, 0.0]) + rot(yaw) @ ((np.array([i, j]) + 0.5) * CELL)
            for i in range(4) for j in range(4) if (i + j) % 2 == 1]
    # 1.5 mm ずれた角から直す
    start = corner + np.array([0.0015, -0.001])
    got, used, _ = refine_with_dots(start, yaw, dots, 4, CELL)
    assert used == 8
    assert np.allclose(got, corner, atol=1e-9)


def test_black_l_without_case_is_ignored():
    """机の上の黒い L の字（ケーブルや箱の縁）だけでは、ケースとみなさない."""
    img = np.full((620, 640, 3), (170, 185, 200), np.uint8)
    cv2.line(img, (100, 100), (100, 520), (15, 15, 15), 8)
    cv2.line(img, (100, 100), (520, 100), (15, 15, 15), 8)
    assert locate_case(img, project, 8, CELL, INSET, RIM, 0.0, 0.0) is None


def test_corners_without_dot():
    from case_rim import corners_without_dot
    # 8×8、今の格子の角 C0 のマスに円がない → 円のない角は C0 と C2
    assert corners_without_dot(8, False) == [0, 2]
    # C0 のマスに円がある → 円のない角は C1 と C3
    assert corners_without_dot(8, True) == [1, 3]


def test_shadow_on_far_side_does_not_turn_the_case():
    # 奥の辺にも影（暗い帯）があって 3 辺が暗く見えても、白丸の角（円のない角）の中から選ぶので
    # 90° 回った向きにならない（12/14 の実機で、奥の右を角にした）
    corner, yaw = (0.03, 0.03), math.radians(2.0)
    img = draw_case(8, corner, yaw)
    r = rot(yaw)
    s, o = 8 * CELL, -INSET
    e = s + INSET
    pts = np.array([to_px(np.asarray(corner) + r @ np.asarray(p))
                    for p in [(e - RIM, o), (e, o), (e, e), (e - RIM, e)]], np.int32)
    cv2.fillPoly(img, [pts], (40, 40, 40))   # 奥の辺（x が最大）の枠の上の面が影で暗い
    got = locate_case(img, project, 8, CELL, INSET, RIM, 0.0, 0.0)
    check(got, corner, yaw)


def test_rim_pointing_to_a_dotted_corner_is_rejected():
    # 12/14 の実機：右（辺 0）と奥（辺 1）が暗く見えて、奥の右の角 C1 を選んだ。C1 のマスには円がある
    # ので、白丸の角 C0・C2 の中から選び直す（黒い 2 辺がはっきりしないので、yaw_ref に近い C0）
    from case_rim import orient_by_rim, orient_by_rim_and_dots
    scores = [0.9, 0.9, 0.1, 0.1]
    assert orient_by_rim((0, 0), 0.0, 8, CELL, scores)[2] == 1   # 前の処理は C1 を選んでいた
    corner, yaw, k, how = orient_by_rim_and_dots((0, 0), 0.0, 8, CELL, scores, [0, 2])
    assert k == 0 and how == 'yaw_ref'
    assert yaw == pytest.approx(0.0) and np.allclose(corner, (0, 0))
    # 黒い 2 辺が白丸の角を指していれば、そちらを選ぶ（180° 回して置いたとき）
    corner, yaw, k, how = orient_by_rim_and_dots(
        (0, 0), 0.0, 8, CELL, [0.1, 0.9, 0.9, 0.1], [0, 2])
    assert k == 2 and how == 'rim' and yaw == pytest.approx(math.pi)


# ---- 盤の大きさを見分ける（case_cells:=0） ----

SETTINGS = {8: (INSET, RIM, 0.0), 4: (0.005, RIM, 0.0)}


def visible_in(img):
    h, w = img.shape[:2]

    def visible(x, y, z):
        px, py = to_px((x, y))
        return 0 <= px < w and 0 <= py < h
    return visible


@pytest.mark.parametrize('yaw_deg', [0.0, 3.0, 90.0])
def test_guess_8x8(yaw_deg):
    yaw = math.radians(yaw_deg)
    center = np.array([0.11, 0.11])
    corner = center - rot(yaw) @ np.array([0.08, 0.08])
    img = draw_case(8, corner, yaw, cable=True)
    g = guess_board_size(img, project, visible_in(img), CELL, SETTINGS, 0.0)
    assert g is not None and g[0] == 8
    check(g[1], corner, yaw)


def test_guess_8x8_with_pieces_put_first():
    """先に置いたピース（手前の 2 行の半分、円 8 個）で隠れても 8×8."""
    corner, yaw = (0.03, 0.03), math.radians(2.0)
    covered = [(i, j) for i in range(2) for j in range(8)]
    img = draw_case(8, corner, yaw, covered=covered)
    g = guess_board_size(img, project, visible_in(img), CELL, SETTINGS, 0.0)
    assert g is not None and g[0] == 8


@pytest.mark.parametrize('yaw_deg', [0.0, -4.0, 180.0])
def test_guess_4x4(yaw_deg):
    yaw = math.radians(yaw_deg)
    center = np.array([0.08, 0.08])
    corner = center - rot(yaw) @ np.array([0.04, 0.04])
    img = draw_case(4, corner, yaw, size=(420, 420), inset=0.005)
    g = guess_board_size(img, project, visible_in(img), CELL, SETTINGS, 0.0)
    assert g is not None and g[0] == 4
    check(g[1], corner, yaw)


def test_guess_part_of_8x8_is_not_4x4():
    """8×8 の一部（5 マス分）しか写っていなければ、4×4 とは言わない."""
    corner, yaw = (0.03, 0.03), 0.0
    end = int(ORIGIN[0] + SCALE * 0.135)
    img = draw_case(8, corner, yaw)[:end, :end]
    g = guess_board_size(img, project, visible_in(img), CELL, SETTINGS, 0.0)
    assert g is None


def test_guess_nothing():
    img = np.full((480, 640, 3), (170, 185, 200), np.uint8)
    assert guess_board_size(img, project, visible_in(img), CELL, SETTINGS, 0.0) is None
