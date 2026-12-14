# ケースの枠の上の面に黒く塗った 2 辺で、ケースの向きと角を決め、円が隠れていても見つける
#
# ROS に依存しない処理だけをここに置く（piece_tf_node.py から使う。テストは test/test_case_rim.py）
#
# 決まり（2026-12-07）：黒い 2 辺が交わる角は、ロボットと同じ向きで見た右下（手前の右）。
# これはマス (0, 0) の外側の角（x・y が最小の角）と同じ。ケースの座標は x が行（ロボットの前）、
# y が列（ロボットの左）。
#
# 見つけ方：
#   1. 円が十分見えるとき（case_dots.fit_dot_grid）：円で格子を合わせたあと、4 辺の枠の上の面の
#      暗さを調べ、黒い 2 辺が交わる角をマス (0, 0) の角にする（90° ごとの向きを区別できる）
#   2. 円があまり見えないとき（ピースで隠れた、画面の端で切れた）：黒くて細い直線のうち、
#      直角に交わる 2 本（L の字）を探し、その角と向きからケースの位置を決める。見えている円が
#      あれば、それに合わせて位置を少し直す
#
# 座標はどれも机の上（ロボットの x・y、[m]）。画像の点を机の上に直す関数（project）は外から渡す。

import math

from case_dots import find_dark_dots, fit_dot_grid
import cv2
import numpy as np


def rot(yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s], [s, c]])


# ---------------------------------------------------------------------------------------------
# 1. 格子が分かっているときに、黒い 2 辺から角を決める
# ---------------------------------------------------------------------------------------------

def rim_samples(corner, yaw, n, cell, inset, rim_width, side, count=24):
    """辺 side の、枠の上の面の真ん中の線の上の点（机の上 [m]）を count 個返す.

    辺の番号：格子の角 C0 = (0, 0)、C1 = (L, 0)、C2 = (L, L)、C3 = (0, L)（L = n·cell、ケースの座標）
    として、辺 k は C_k から C_{k+1} へ向かう辺。辺 0 は y が最小（右）、辺 3 は x が最小（手前）。
    inset：枠の外側の角から格子の角までの距離 [m]
    """
    size = n * cell
    mid = -inset + rim_width / 2           # 格子の外側へ、枠の上の面の真ん中まで
    far = size + inset - rim_width / 2
    lo, hi = -inset + rim_width, size + inset - rim_width   # 角の近くは避ける
    t = np.linspace(lo, hi, count)
    if side == 0:
        pts = np.stack([t, np.full_like(t, mid)], axis=1)
    elif side == 1:
        pts = np.stack([np.full_like(t, far), t], axis=1)
    elif side == 2:
        pts = np.stack([t, np.full_like(t, far)], axis=1)
    else:
        pts = np.stack([np.full_like(t, mid), t], axis=1)
    return np.asarray(corner) + pts @ rot(yaw).T


def corners_without_dot(n, fit_dot_at_origin, dot_at_origin=False):
    """格子の 4 つの角 C0〜C3 のうち、角のマスの円のあり・なしが dot_at_origin と同じものの番号.

    C0 = マス (0, 0)、C1 = (n-1, 0)、C2 = (n-1, n-1)、C3 = (0, n-1)。fit_dot_at_origin は、
    今の格子の C0 のマスに円があるか（fit_dot_grid の dot_at_origin）。黒い 2 辺が交わる角のマスは
    白丸（円がない、2026-12-14）。n が偶数なら、条件に合う角は対角の 2 つ
    """
    cells = [(0, 0), (n - 1, 0), (n - 1, n - 1), (0, n - 1)]
    return [k for k, (i, j) in enumerate(cells)
            if (((i + j) % 2 == 0) == fit_dot_at_origin) == dot_at_origin]


def corner_frame(corner, yaw, n, cell, k):
    """角 C_k をマス (0, 0) の角にした (角, 向き)."""
    size = n * cell
    ck = [(0.0, 0.0), (size, 0.0), (size, size), (0.0, size)][k]
    return (np.asarray(corner) + rot(yaw) @ np.array(ck),
            math.remainder(yaw + k * math.pi / 2, 2 * math.pi))


def orient_by_rim_and_dots(corner, yaw, n, cell, scores, allowed, yaw_ref=0.0, dark=0.5):
    """円の並びで絞った角 allowed から、黒い 2 辺が交わる角を選ぶ.

    辺 k-1 と辺 k がいちばん暗く、残りの 2 辺との差が大きい角を選ぶ。黒い 2 辺がはっきりしなければ、
    yaw_ref に近い向きの角を選ぶ。返り値: (角, 向き, k, 'rim' か 'yaw_ref')
    """
    best = None
    for k in allowed:
        pair = min(scores[(k - 1) % 4], scores[k])
        others = max(scores[(k + 1) % 4], scores[(k + 2) % 4])
        if pair >= dark and (best is None or pair - others > best[0]):
            best = (pair - others, k)
    if best is not None and best[0] > 0.15:
        return corner_frame(corner, yaw, n, cell, best[1]) + (best[1], 'rim')
    # 黒い 2 辺がはっきりしない：向きが yaw_ref にいちばん近い角

    def turn_from_ref(k):
        return abs(math.remainder(yaw + k * math.pi / 2 - yaw_ref, 2 * math.pi))
    k = min(allowed, key=turn_from_ref)
    return corner_frame(corner, yaw, n, cell, k) + (k, 'yaw_ref')


def orient_by_rim(corner, yaw, n, cell, scores, dark=0.6, light=0.35):
    """4 辺の暗さ（0〜1）から黒い 2 辺が交わる角を選び、そこをマス (0, 0) の角にした (角, 向き) を返す.

    辺 k-1 と辺 k が暗く、残りの 2 辺が明るいとき、角 C_k が黒い角。はっきりしなければ None
    """
    found = []
    for k in range(4):
        pair = (scores[(k - 1) % 4], scores[k])
        others = (scores[(k + 1) % 4], scores[(k + 2) % 4])
        if min(pair) >= dark and max(others) <= light:
            found.append(k)
    if len(found) != 1:
        return None
    k = found[0]
    size = n * cell
    ck = [(0.0, 0.0), (size, 0.0), (size, size), (0.0, size)][k]
    new_corner = np.asarray(corner) + rot(yaw) @ np.array(ck)
    new_yaw = math.remainder(yaw + k * math.pi / 2, 2 * math.pi)
    return new_corner, new_yaw, k


# ---------------------------------------------------------------------------------------------
# 2. 黒い L の字から見つける
# ---------------------------------------------------------------------------------------------

def _line_intersection(p1, d1, p2, d2):
    a = np.array([d1, -d2]).T
    if abs(np.linalg.det(a)) < 1e-9:
        return None
    t = np.linalg.solve(a, np.asarray(p2) - np.asarray(p1))
    return np.asarray(p1) + t[0] * np.asarray(d1)


def find_rim_corner(segments, outer, angle_tol_deg=6.0, min_len_ratio=0.45, join_tol=0.015,
                    max_len_ratio=1.15):
    """机の上の線分 [((x1, y1), (x2, y2)), ...] から、黒い L の字の角を探す.

    2 本がほぼ直角で、どちらも outer（ケースの外形の一辺）の min_len_ratio 倍以上 max_len_ratio 倍以下、
    延長した交点が両方の端から join_tol 以内のものを選ぶ（いちばん長い組）。
    返り値: dict(point=交点（枠の上の面の線どうしの交点）, x=ケースの x 軸の向き, y=y 軸の向き,
                 lengths=(x の腕の長さ, y の腕の長さ))、なければ None
    x・y は右手系（x を左に 90° 回すと y）。L の腕は角から x と y の向きに伸びる
    """
    segs = []
    for a, b in segments:
        a, b = np.asarray(a, dtype=float), np.asarray(b, dtype=float)
        length = float(np.linalg.norm(b - a))
        if outer * min_len_ratio <= length <= outer * max_len_ratio:
            segs.append((a, b, length))
    best = None
    cos_tol = math.sin(math.radians(angle_tol_deg))
    for i in range(len(segs)):
        for j in range(i + 1, len(segs)):
            a1, b1, l1 = segs[i]
            a2, b2, l2 = segs[j]
            d1, d2 = (b1 - a1) / l1, (b2 - a2) / l2
            if abs(float(np.dot(d1, d2))) > cos_tol:
                continue
            p = _line_intersection(a1, d1, a2, d2)
            if p is None:
                continue
            # 交点に近い端と、遠い端（腕の向き）
            e1 = min((a1, b1), key=lambda e: np.linalg.norm(e - p))
            e2 = min((a2, b2), key=lambda e: np.linalg.norm(e - p))
            if np.linalg.norm(e1 - p) > join_tol or np.linalg.norm(e2 - p) > join_tol:
                continue
            f1 = b1 if e1 is a1 else a1
            f2 = b2 if e2 is a2 else a2
            u1 = (f1 - p) / np.linalg.norm(f1 - p)
            u2 = (f2 - p) / np.linalg.norm(f2 - p)
            # 右手系に：u1 × u2 > 0 なら u1 が x
            if u1[0] * u2[1] - u1[1] * u2[0] > 0:
                x, y, lx, ly = u1, u2, l1, l2
            else:
                x, y, lx, ly = u2, u1, l2, l1
            score = l1 + l2
            if best is None or score > best[0]:
                best = (score, {'point': p, 'x': x, 'y': y, 'lengths': (lx, ly)})
    return None if best is None else best[1]


def rim_to_grid(rim, rim_width, inset):
    """L の字（枠の上の面の真ん中の線の交点と向き）から、格子の角とケースの向きを返す."""
    x, y = np.asarray(rim['x']), np.asarray(rim['y'])
    outer_corner = np.asarray(rim['point']) - rim_width / 2 * (x + y)
    corner = outer_corner + inset * (x + y)
    # x と y が少し直角からずれていても、x と y の二等分線の向きから向きを決める
    bis = (x + y) / np.linalg.norm(x + y)
    yaw = math.atan2(bis[1], bis[0]) - math.pi / 4
    return corner, math.remainder(yaw, 2 * math.pi)


def refine_with_dots(corner, yaw, dots, n, cell, dot_at_origin=False, tol=0.3):
    """向きはそのままで、見えている円に合わせて格子の角を平行に直す.

    返り値: (直した角, 合った円の数, 直す前のずれの二乗平均 [m])
    """
    pts = np.asarray(dots, dtype=float).reshape(-1, 2)
    if len(pts) == 0:
        return np.asarray(corner), 0, 0.0
    r = rot(yaw)
    local = (pts - np.asarray(corner)) @ r   # ケースの座標へ
    q = local / cell - 0.5
    idx = np.round(q).astype(int)
    res = (q - idx) * cell
    inside = np.all((idx >= 0) & (idx < n), axis=1)
    parity_ok = ((idx[:, 0] + idx[:, 1]) % 2 == 0) == dot_at_origin
    ok = inside & parity_ok & np.all(np.abs(res) < tol * cell, axis=1)
    if not np.any(ok):
        return np.asarray(corner), 0, 0.0
    shift = res[ok].mean(axis=0)
    rms = float(np.sqrt(np.mean(np.sum(res[ok] ** 2, axis=1))))
    return np.asarray(corner) + r @ shift, int(ok.sum()), rms


# ---------------------------------------------------------------------------------------------
# 画像から（1 と 2 をまとめる）
# ---------------------------------------------------------------------------------------------

def dark_mask(bgr, max_value=90, max_saturation=120):
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    return cv2.inRange(hsv, np.array([0, 0, 0]), np.array([179, max_saturation, max_value]))


def dark_segments(bgr, dot_pixels, min_len_px=40):
    """黒くて細い直線（円は消してから）の線分 [px] を返す."""
    mask = dark_mask(bgr)
    for px, py in dot_pixels:   # 円を消す（円の縁が線に見えないように、少し大きめに）
        cv2.circle(mask, (int(px), int(py)), 18, 0, -1)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((2, 2), np.uint8))
    lines = cv2.HoughLinesP(mask, 1, math.pi / 360, threshold=30, minLineLength=min_len_px,
                            maxLineGap=8)
    return [] if lines is None else [((s[0], s[1]), (s[2], s[3])) for s in lines[:, 0]]


def locate_case(bgr, project, n, cell, inset, rim_width, mark_z, rim_z, yaw_ref=0.0,
                dot_at_origin=False, min_dots_ratio=0.75):
    """画像からケースを探す.

    project(px, py, z)：画像の点 [px] を高さ z [m] の机の上の点 (x, y) にする（写らなければ None）
    返り値: dict(corner, yaw, method, ...)。method は
      'dots+rim'：円で合わせ、黒い 2 辺で角を決めた
      'dots'    ：円で合わせたが、黒い 2 辺がはっきりせず、向きは yaw_ref に近いものにした
      'rim+dots'：黒い L の字で見つけ、見えている円で位置を直した
      'rim'     ：黒い L の字だけで見つけた
    見つからなければ None
    """
    dots_px = find_dark_dots(bgr)
    dots = []
    dots_kept_px = []
    for px, py in dots_px:
        p = project(px, py, mark_z)
        if p is not None:
            dots.append(p)
            dots_kept_px.append((px, py))
    dots = np.asarray(dots, dtype=float).reshape(-1, 2)
    mask = dark_mask(bgr)
    h, w = mask.shape[:2]

    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)

    def fraction(points, m):
        """机の上の点のうち、画像の中に写るものの何割が m（暗い）か（割合, 写った数）."""
        hit = total = 0
        for x, y in points:
            px = inverse(x, y)
            if px is None:
                continue
            u, v = px
            if 1 <= u < w - 1 and 1 <= v < h - 1:
                total += 1
                hit += m[v - 1:v + 2, u - 1:u + 2].max() > 0
        return (hit / total if total else 0.0), total

    def is_dark_fraction(points):
        return fraction(points, mask)[0]

    value = hsv[:, :, 2]

    def mean_value(points):
        vals = []
        for x, y in points:
            px = inverse(x, y)
            if px is not None and 1 <= px[0] < w - 1 and 1 <= px[1] < h - 1:
                vals.append(float(value[px[1], px[0]]))
        return (float(np.mean(vals)) if vals else None), len(vals)

    def far_rim_is_bright(corner, yaw, contrast=25.0):
        checked = 0
        for side in (1, 2):
            rim_v, seen = mean_value(rim_samples(corner, yaw, n, cell, inset, rim_width, side))
            out_v, seen_out = mean_value(
                rim_samples(corner, yaw, n, cell, inset + 0.006, 0.0, side))
            if rim_v is None or out_v is None or seen < 8 or seen_out < 8:
                continue
            if rim_v - out_v < contrast:
                return False
            checked += 1
        return checked > 0

    # project の逆（机の上 → 画像）を、画像の 4 隅から作る射影変換で近似する
    corners_px = np.float32([[0, 0], [w - 1, 0], [w - 1, h - 1], [0, h - 1]])
    corners_rim = [project(px, py, rim_z) for px, py in corners_px]
    hm = None
    if all(c is not None for c in corners_rim):
        hm = cv2.getPerspectiveTransform(np.float32(corners_rim), corners_px)

    def inverse(x, y):
        if hm is None:
            return None
        v = hm @ np.array([x, y, 1.0])
        return int(round(v[0] / v[2])), int(round(v[1] / v[2]))

    result = None
    fit = fit_dot_grid(dots, n, cell, yaw_ref, min_ratio=min_dots_ratio) if len(dots) else None
    if fit is not None:
        scores = [is_dark_fraction(
            rim_samples(fit['corner'], fit['yaw'], n, cell, inset, rim_width, k))
            for k in range(4)]
        # 黒い 2 辺が交わる角のマスは白丸（円がない）。円の並びで角を 2 つに絞り、黒い 2 辺で決める
        allowed = corners_without_dot(n, fit['dot_at_origin'], dot_at_origin)
        if allowed:
            c, y, _, how = orient_by_rim_and_dots(
                fit['corner'], fit['yaw'], n, cell, scores, allowed, yaw_ref)
            result = {'corner': c, 'yaw': y,
                      'method': 'dots+rim' if how == 'rim' else 'dots+parity'}
        else:
            # 円の並びの角と dot_at_origin が合わない（n が奇数で角が全部同じなど）：黒い 2 辺だけで
            o = orient_by_rim(fit['corner'], fit['yaw'], n, cell, scores)
            if o is not None:
                result = {'corner': o[0], 'yaw': o[1], 'method': 'dots+rim'}
            else:
                result = {'corner': fit['corner'], 'yaw': fit['yaw'], 'method': 'dots'}
        result.update({'rim_scores': scores, 'dots_used': fit['used'], 'fit': fit,
                       'dots_px': dots_kept_px})
        return result

    # 円が足りない：黒い L の字を探す
    segs_px = dark_segments(bgr, dots_kept_px)
    segs = []
    for a, b in segs_px:
        pa, pb = project(a[0], a[1], rim_z), project(b[0], b[1], rim_z)
        if pa is not None and pb is not None:
            segs.append((pa, pb))
    outer = n * cell + 2 * inset
    rim = find_rim_corner(segs, outer)
    if rim is None:
        return None
    corner, yaw = rim_to_grid(rim, rim_width, inset)
    corner, used, _ = refine_with_dots(corner, yaw, dots, n, cell, dot_at_origin)
    # ケースでない黒い L の字（ケーブル、箱の縁など）を除く：
    #   - 見えている円が 2 つ以上、格子にぴったり乗る → ケース
    #   - 円が足りなければ、奥と左の枠の上の面（白）が、そのすぐ外側（机）より明るいことを確かめる
    #     （机も明るいので、白さだけでは区別できない）。どちらも写っていなければ、ケースとみなさない
    if used < 2 and not far_rim_is_bright(corner, yaw):
        return None
    return {'corner': corner, 'yaw': yaw, 'method': 'rim+dots' if used else 'rim',
            'dots_used': used, 'rim': rim, 'dots_px': dots_kept_px}


# ---------------------------------------------------------------------------------------------
# 盤の大きさ（4×4 / 8×8）を見分ける（case_cells:=0、2026-12-14）
# ---------------------------------------------------------------------------------------------

def dot_coverage(corner, yaw, n, cell, dots, visible, dot_at_origin=False, tol=0.3, ring=2):
    """n×n のケースがその位置にあるとしたときの、円の見え方を数える.

    visible(x, y)：机の上の点が画像に写るか
    返り値: (見つかった円の数, 写るはずの円の数, ケースの外（周り ring マス）で格子に乗る円の数)
    """
    pts = np.asarray(dots, dtype=float).reshape(-1, 2)
    r = rot(yaw)
    used = set()
    if len(pts):
        q = (pts - np.asarray(corner)) @ r / cell - 0.5
        idx = np.round(q).astype(int)
        ok = np.all(np.abs(q - idx) < tol, axis=1)
        used = {tuple(x) for x in idx[ok]}
    found = expected = outside = 0
    for i in range(-ring, n + ring):
        for j in range(-ring, n + ring):
            if ((i + j) % 2 == 0) != dot_at_origin:
                continue
            inside = 0 <= i < n and 0 <= j < n
            if not inside:
                outside += (i, j) in used
                continue
            center = np.asarray(corner) + r @ (np.array([i + 0.5, j + 0.5]) * cell)
            if not visible(center[0], center[1]):
                continue
            expected += 1
            found += (i, j) in used
    return found, expected, outside


def board_size_ok(found, expected, outside, n, dot_at_origin=False, min_seen=0.6,
                  min_found=0.5, max_outside=2):
    """dot_coverage の結果から、n×n のケースとみなせるか.

    - ケースの大部分（円の min_seen 以上）が画像に写っている
    - 写るはずの円の min_found 以上が見つかった（先に置いたピースで隠れる分は許す）
    - ケースの外に、同じ格子に乗る円がほとんどない（大きい盤の一部を小さい盤と見誤らない）
    """
    total = (n * n + int(dot_at_origin)) // 2
    return (expected >= max(3, min_seen * total) and found >= min_found * expected
            and outside <= max_outside)


def guess_board_size(bgr, project, visible, cell, settings, rim_z, yaw_ref=0.0,
                     dot_at_origin=False):
    """画像のケースが 8×8 か 4×4 かを見分ける.

    settings：{n: (inset, rim_width, mark_z)}。大きい n から試す（小さい盤の模様は大きい盤の一部にも
    合うので）。visible(x, y, z)：机の上の点が画像に写るか
    返り値: (n, locate_case の結果, dot_coverage の結果)。どれも合わなければ None
    """
    for n in sorted(settings, reverse=True):
        inset, rim_width, mark_z = settings[n]
        r = locate_case(bgr, project, n, cell, inset, rim_width, mark_z, rim_z, yaw_ref,
                        dot_at_origin)
        if r is None:
            continue
        dots = [p for p in (project(px, py, mark_z) for px, py in r['dots_px']) if p is not None]
        cov = dot_coverage(r['corner'], r['yaw'], n, cell, dots,
                           lambda x, y, z=mark_z: visible(x, y, z), dot_at_origin)
        if board_size_ok(*cov, n, dot_at_origin):
            return n, r, cov
    return None
