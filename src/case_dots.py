# ケースのマスに 1 マスおき（市松の並び）に塗った黒い円から、ケースの位置と向きを求める
#
# ROS に依存しない処理だけをここに置く（piece_tf_node.py から使う。テストは test/test_case_dots.py）
#
# - find_dark_dots：画像から黒くて丸い領域を探し、中心 [px] を返す
# - fit_dot_grid：机の上の点 [m]（または px）を「1 マス cell の間隔で 1 マスおきに並ぶ n×n の模様」
#   に重ね、マス (0, 0) の外側の角と向きを返す
#
# 円の大きさは 4×4 と 8×8 のケースで違うので、大きさでは決めず、並び方で決める。
# ケースは正方形なので、90° 回して置いても、マスの位置は同じになる。向きは yaw_ref（ふつうは 0、
# ケースの辺をロボットの x・y 軸にそろえて置く）にいちばん近いものを選び、そのときの x・y が
# いちばん小さいマスを (0, 0) とする（docs/interfaces.md のケースの座標系と同じ）。

import math

import cv2
import numpy as np


def find_dark_dots(bgr, max_value=90, max_saturation=120, min_area_px=30.0,
                   max_area_px=20000.0, min_circularity=0.6):
    """黒くて丸い領域の中心 [px] の一覧（N×2）を返す.

    塗りのはみ出しやケーブルのような細長いものは、丸さ（4π 面積 / 周の長さ²）で外す.
    """
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, np.array([0, 0, 0]), np.array([179, max_saturation, max_value]))
    kernel = np.ones((3, 3), np.uint8)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    centers = []
    for c in contours:
        area = cv2.contourArea(c)
        if area < min_area_px or area > max_area_px:
            continue
        perimeter = cv2.arcLength(c, True)
        if perimeter <= 0 or 4 * math.pi * area / perimeter ** 2 < min_circularity:
            continue
        m = cv2.moments(c)
        centers.append((m['m10'] / m['m00'], m['m01'] / m['m00']))
    return np.array(centers, dtype=float).reshape(-1, 2)


def _grid_yaw(points, cell, yaw_ref):
    """となり合う円（斜めに √2 マス）の向きから、マスの並びの向きを yaw_ref の ±45° で返す."""
    diag = math.sqrt(2) * cell
    s = c = 0.0
    for i in range(len(points)):
        d = points - points[i]
        dist = np.hypot(d[:, 0], d[:, 1])
        for j in np.nonzero(np.abs(dist - diag) < 0.25 * cell)[0]:
            # 斜めの向きは「マスの向き ＋ 45°」。90° ごとに同じなので 4 倍して平均する
            a = 4 * (math.atan2(d[j, 1], d[j, 0]) - math.pi / 4)
            s += math.sin(a)
            c += math.cos(a)
    if s == 0.0 and c == 0.0:
        return None
    yaw = math.atan2(s, c) / 4
    return yaw_ref + math.remainder(yaw - yaw_ref, math.pi / 2)


def _fit_rigid(model, points):
    """最小二乗で points ≈ R(yaw) model + t となる yaw と t を求める（2 次元）."""
    mm, pm = model.mean(axis=0), points.mean(axis=0)
    a, b = model - mm, points - pm
    yaw = math.atan2(np.sum(a[:, 0] * b[:, 1] - a[:, 1] * b[:, 0]),
                     np.sum(a[:, 0] * b[:, 0] + a[:, 1] * b[:, 1]))
    r = np.array([[math.cos(yaw), -math.sin(yaw)], [math.sin(yaw), math.cos(yaw)]])
    return yaw, pm - r @ mm


def fit_dot_grid(points, n, cell, yaw_ref=0.0, tol=0.3, min_ratio=0.75):
    """点を n×n・1 マスおきの模様に重ねる.

    points: 机の上の円の中心（N×2）。cell: 1 マスの大きさ（points と同じ単位）
    tol: 格子の位置からのずれの許容（マスの何倍か）。min_ratio: 円の数（n²/2）の何割が見つかればよいか
    返り値: dict(corner=マス (0, 0) の外側の角, yaw=向き [rad], rms=ずれの二乗平均,
                 pitch=円の並びから測ったマスの間隔（cell と同じ単位）, used=使った点の数,
                 expected=円の数, dot_at_origin=マス (0, 0) に円があるか, inliers=使った点の番号)
            合わなければ None
    """
    p = np.asarray(points, dtype=float).reshape(-1, 2)
    expected = (n * n + 1) // 2
    if len(p) < max(3, min_ratio * expected):
        return None
    yaw = _grid_yaw(p, cell, yaw_ref)
    if yaw is None:
        return None

    # マスの向きにそろえて、格子のずれ（円の中心がマスの中心からどれだけずれているか）を求める
    r = np.array([[math.cos(yaw), math.sin(yaw)], [-math.sin(yaw), math.cos(yaw)]])  # R(-yaw)
    q = p @ r.T / cell - 0.5
    phase = np.angle(np.exp(2j * math.pi * q).mean(axis=0)) / (2 * math.pi)
    idx = np.round(q - phase).astype(int)
    res = q - phase - idx
    ok = np.all(np.abs(res) < tol, axis=1)
    # 市松の並び：行 ＋ 列の偶奇がそろう点だけ使う（多い方）
    parity = (idx[:, 0] + idx[:, 1]) % 2
    keep = parity[ok].sum() * 2 > ok.sum()
    ok &= parity == int(keep)
    # 同じマスに 2 つ以上あれば、そのマスは使わない（塗りが割れたなど）
    cells = [tuple(x) for x in idx[ok]]
    dup = {x for x in cells if cells.count(x) > 1}
    ok &= np.array([tuple(x) not in dup for x in idx])
    if ok.sum() < max(3, min_ratio * expected):
        return None

    # n×n の範囲に入る円がいちばん多い位置をケースとする（ケースの外の黒い点は捨てる）
    lo, hi = idx[ok].min(axis=0), idx[ok].max(axis=0)
    if np.any(hi - lo < n - 1):
        return None  # 一部しか写っていない
    best = None
    for i0 in range(lo[0], hi[0] - n + 2):
        for j0 in range(lo[1], hi[1] - n + 2):
            inside = ok & np.all((idx >= [i0, j0]) & (idx < [i0 + n, j0 + n]), axis=1)
            if best is None or inside.sum() > best[0].sum():
                best = (inside, i0, j0)
    ok, i0, j0 = best
    if ok.sum() < max(3, min_ratio * expected):
        return None

    model = (idx[ok] - [i0, j0] + 0.5) * cell
    fit_yaw, corner = _fit_rigid(model, p[ok])
    rr = np.array([[math.cos(fit_yaw), -math.sin(fit_yaw)],
                   [math.sin(fit_yaw), math.cos(fit_yaw)]])
    err = p[ok] - (model @ rr.T + corner)
    # 円の並びの大きさ：格子（cell 間隔）に対して何倍に広がって見えるか。1 からずれていれば、
    # マスの間隔が cell と違うか、投影（カメラの高さ・case_mark_z）がずれている
    a = model - model.mean(axis=0)
    b = (p[ok] - p[ok].mean(axis=0)) @ rr  # 向きをそろえる
    scale = float(np.sum(a * b) / np.sum(a * a)) if np.sum(a * a) > 0 else 1.0
    return {
        'corner': corner,
        'yaw': fit_yaw,
        'rms': float(np.sqrt(np.mean(np.sum(err ** 2, axis=1)))),
        'pitch': cell * scale,
        'used': int(ok.sum()),
        'expected': expected,
        'dot_at_origin': bool((i0 + j0) % 2 == int(keep)),
        'inliers': np.nonzero(ok)[0],
    }
