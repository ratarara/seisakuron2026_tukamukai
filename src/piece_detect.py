# ピースを色と形で見分けて、向きと位置（画像の上）を求める（ROS に依存しない部分）
#
# piece_tf_node.py から使う。テストは test/test_piece_detect.py
#
# 最終発表の 7 種類（テトリスの標準色：I 水色、O 黄、T 紫、S 緑、Z 赤、J 青、L オレンジ）。
# 赤・オレンジ・黄、水色・青は照明やカメラで色が混ざりやすい（D415 ではオレンジの色相が 4〜7 に出て、
# 赤の範囲と重なった。2026-11-16）。そこで色の近いものはまとめて 1 つのグループで切り出し、
# グループの候補の形をそれぞれ重ねて、いちばんよく重なる形に決める（CLAUDE.md の「輪郭で二重チェック」）。
# Z・L・O、I・J は形が違うので、色が少しずれても形で見分けられる（違う形どうしは 4 マス中 3 マスしか
# 重ならず、重なりは 0.6 くらいにしかならない）。
#
# 色の範囲は perception/scripts/piece_detector.py（堀さん）をもとに、グループの境目を決めた。

import math

import cv2
import numpy as np

# 色のグループ：(名前, HSV の範囲の一覧（OpenCV の H は 0〜179）, 候補の種類)。H の範囲は重ならない。
# 境目は、実物のピースの色（2026-12-07 の写真で測った H：赤 0・178、黄 30、緑 76、水色 104、
# 紺（J）117、紫（T）122）からなるべく離した。紺と紫は 5 しか離れていないので、同じグループにして
# 形で見分ける
GROUPS = [
    # 赤（Z）・オレンジ（L）・黄（O）。赤は H が 0 の前後なので 2 つに分かれる
    ('warm', [([0, 100, 100], [40, 255, 255]), ([170, 100, 100], [179, 255, 255])],
     ['L', 'Z', 'O']),
    ('green', [([41, 50, 40], [89, 255, 255])], ['S']),
    # 水色（I）・紺（J）・紫（T）
    ('cool', [([90, 70, 50], [169, 255, 255])], ['I', 'J', 'T']),
]


# ソルバーと同じ形（include/tukamukai/solver.hpp の shape()）。(行, 列)
SHAPES = {
    'I': [(0, 0), (0, 1), (0, 2), (0, 3)],
    'O': [(0, 0), (0, 1), (1, 0), (1, 1)],
    'T': [(0, 0), (0, 1), (0, 2), (1, 1)],
    'S': [(0, 1), (0, 2), (1, 0), (1, 1)],
    'Z': [(0, 0), (0, 1), (1, 1), (1, 2)],
    'J': [(0, 0), (1, 0), (1, 1), (1, 2)],
    'L': [(0, 2), (1, 0), (1, 1), (1, 2)],
}


def symmetry_period(kind):
    """形が同じに見える回転の周期 [rad]."""
    if kind == 'O':
        return math.pi / 2
    if kind in ('I', 'S', 'Z'):
        return math.pi
    return 2 * math.pi


def rotate(x, y, yaw):
    """画像を見て反時計回りに yaw 回す（画像は y が下向き）."""
    c, s = math.cos(yaw), math.sin(yaw)
    return x * c + y * s, -x * s + y * c


def piece_cells(kind, yaw, cell_px, cx, cy):
    """形を向き yaw・1 マス cell_px で (cx, cy) に置いたときの、4 マスの四角形の角 [px]."""
    cells = SHAPES[kind]
    mr = sum(r for r, _ in cells) / 4.0
    mc = sum(c for _, c in cells) / 4.0
    result = []
    for r, c in cells:
        corners = []
        for dr, dc in ((-0.5, -0.5), (-0.5, 0.5), (0.5, 0.5), (0.5, -0.5)):
            x, y = rotate((c + dc - mc) * cell_px, (r + dr - mr) * cell_px, yaw)
            corners.append((cx + x, cy + y))
        result.append(corners)
    return result


def estimate_angle(contour, kind, coarse_deg=5.0, fine_deg=0.5):
    """輪郭の内側を 1 つのピースとみなし、(向き [rad], 重心 x, y, 1 マス [px], 重なり) を返す."""
    m = cv2.moments(contour)
    if m['m00'] <= 0:
        return None
    cx, cy = m['m10'] / m['m00'], m['m01'] / m['m00']
    cell_px = math.sqrt(m['m00'] / 4.0)
    pad = int(math.ceil(cell_px))
    x, y, w, h = cv2.boundingRect(contour)
    ox, oy = x - pad, y - pad
    region = np.zeros((h + 2 * pad, w + 2 * pad), np.uint8)
    cv2.drawContours(region, [contour], 0, 255, cv2.FILLED, offset=(-ox, -oy))
    area = np.count_nonzero(region)

    def overlap(yaw):
        shape = np.zeros_like(region)
        for cell in piece_cells(kind, yaw, cell_px, cx - ox, cy - oy):
            cv2.fillConvexPoly(shape, np.round(np.array(cell)).astype(np.int32), 255)
        both = np.count_nonzero(cv2.bitwise_and(region, shape))
        return both / float(area + np.count_nonzero(shape) - both)

    period = symmetry_period(kind)
    best_yaw, best = 0.0, -1.0
    for a in np.arange(0.0, period, math.radians(coarse_deg)):
        s = overlap(a)
        if s > best:
            best_yaw, best = a, s
    start = best_yaw
    for a in np.arange(start - math.radians(coarse_deg), start + math.radians(coarse_deg) + 1e-9,
                       math.radians(fine_deg)):
        s = overlap(a)
        if s > best:
            best_yaw, best = a, s
    yaw = math.remainder(best_yaw, 2 * math.pi)
    return yaw, cx, cy, cell_px, best


def detect_pieces(bgr, min_area=500.0, min_score=0.8, groups=None):
    """色のグループごとに領域を切り出し、候補の形でいちばんよく重なる種類に決める.

    返り値: [(種類, 向き [rad], 重心 x, y [px], 1 マス [px], 重なり, 輪郭), ...]（画像の左から右の順）
    """
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    kernel = np.ones((5, 5), np.uint8)
    h, w = bgr.shape[:2]
    found = []
    for _, ranges, kinds in (GROUPS if groups is None else groups):
        mask = np.zeros((h, w), np.uint8)
        for lower, upper in ranges:
            mask |= cv2.inRange(hsv, np.array(lower), np.array(upper))
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        for contour in contours:
            if cv2.contourArea(contour) < min_area:
                continue
            x, y, bw, bh = cv2.boundingRect(contour)
            if x <= 1 or y <= 1 or x + bw >= w - 1 or y + bh >= h - 1:
                continue  # 画像の端で切れている（角度を間違えやすい）
            best = None
            for kind in kinds:
                r = estimate_angle(contour, kind)
                if r is not None and (best is None or r[4] > best[1][4]):
                    best = (kind, r)
            if best is None or best[1][4] < min_score:
                continue
            found.append((best[0],) + best[1] + (contour,))
    found.sort(key=lambda p: p[2])
    return found
