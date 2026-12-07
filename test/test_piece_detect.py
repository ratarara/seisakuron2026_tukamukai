# piece_detect.py（7 種類を色と形で見分ける）のテスト
#
# ピースを描いた画像（1 マス 40 px、真ん中に白い取っ手）で、種類と向きが合うかを見る。
# 色が近い種類（赤・オレンジ・黄、水色・青）は、色がずれても形で見分けられることを確かめる。

import math
import os
import sys

import cv2
import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src'))
from piece_detect import detect_pieces, piece_cells, symmetry_period  # noqa: E402, I100

CELL = 40.0

# テトリスの標準色に近い色（HSV、H は 0〜179）
HSV = {
    'I': (95, 200, 220),    # 水色
    'O': (27, 220, 240),    # 黄
    'T': (140, 160, 180),   # 紫
    'S': (60, 180, 170),    # 緑
    'Z': (2, 220, 210),     # 赤
    'J': (114, 200, 180),   # 青
    'L': (12, 230, 240),    # オレンジ
}


def bgr_of(hsv):
    px = np.uint8([[hsv]])
    return tuple(int(v) for v in cv2.cvtColor(px, cv2.COLOR_HSV2BGR)[0, 0])


def draw(img, kind, yaw, cx, cy, hsv=None):
    color = bgr_of(hsv or HSV[kind])
    for cell in piece_cells(kind, yaw, CELL, cx, cy):
        cv2.fillConvexPoly(img, np.round(np.array(cell)).astype(np.int32), color)
    cv2.rectangle(img, (int(cx) - 5, int(cy) - 9), (int(cx) + 5, int(cy) + 9), (245, 245, 245), -1)


def table(w=900, h=700):
    return np.full((h, w, 3), (170, 185, 200), np.uint8)


def angle_ok(kind, got, want):
    p = symmetry_period(kind)
    return abs(math.remainder(got - want, p)) < math.radians(2.0)


def test_all_seven_kinds():
    img = table()
    placed = [('I', 0.3, 150, 150), ('O', 0.2, 400, 150), ('T', 1.0, 650, 160),
              ('S', -0.5, 150, 420), ('Z', 2.0, 400, 430), ('J', -1.2, 650, 420),
              ('L', 2.8, 400, 600)]
    for kind, yaw, x, y in placed:
        draw(img, kind, yaw, x, y)
    found = detect_pieces(img)
    assert len(found) == len(placed)
    for kind, yaw, x, y in placed:
        hit = [f for f in found if abs(f[2] - x) < 15 and abs(f[3] - y) < 15]
        assert len(hit) == 1, (kind, [f[:4] for f in found])
        assert hit[0][0] == kind
        assert angle_ok(kind, hit[0][1], yaw), (kind, hit[0][1], yaw)


@pytest.mark.parametrize('kind,hsv', [
    ('L', (5, 230, 240)),    # D415 でオレンジが赤寄りに出た（11/16）
    ('L', (3, 230, 240)),    # 赤の範囲に入っても形で L
    ('Z', (8, 220, 210)),    # 赤がオレンジ寄り
    ('Z', (175, 220, 210)),  # 赤が H 179 側
    ('O', (18, 220, 240)),   # 黄がオレンジ寄り
    ('L', (24, 230, 240)),   # オレンジが黄寄り
    ('I', (108, 200, 220)),  # 水色が青寄り
    ('J', (98, 200, 180)),   # 青が水色寄り
    ('J', (124, 180, 90)),   # 紺が紫寄り（実物の J は H 117・暗い）
    ('T', (115, 140, 150)),  # 紫が紺寄り（実物の T は H 122）
    ('O', (38, 220, 240)),   # 黄が緑寄り
])
def test_shape_decides_when_colors_shift(kind, hsv):
    img = table(400, 400)
    draw(img, kind, 0.7, 200, 200, hsv)
    found = detect_pieces(img)
    assert [f[0] for f in found] == [kind]


def test_piece_at_image_edge_is_skipped_and_skin_is_ignored():
    img = table(400, 400)
    draw(img, 'L', 0.0, 20, 200)                                        # 端で切れる
    cv2.circle(img, (300, 300), 40, bgr_of((10, 80, 200)), -1)          # 肌（彩度が低い）
    assert detect_pieces(img) == []
