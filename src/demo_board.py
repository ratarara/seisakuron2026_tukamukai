# デモの画面を描く（ROS に依存しない部分。demo_view.py から使う。テストは test/test_demo_board.py）
#
# 左に認識の画像（piece_tf_node.py の ~/image）、右にソルバーの解の盤面を並べた 1 枚の画像を作る。
# - 盤面：テトリスの色。置いたピースは濃く、今運んでいるピースは白い太枠、まだのピースは薄く描き、
#   各ピースに置く順番の番号を書く
# - 盤面の向き：行 0 が上、列 0 が左。撮影姿勢 B のカメラ画像（画像の下 = ロボットの前、
#   画像の右 = ロボットの左）と同じ向き
# - 日本語のフォント（Noto Sans CJK）がなければ、英語で書く

import json
import math
import os
import re

import numpy as np
from piece_detect import SHAPES
from PIL import Image, ImageDraw, ImageFont

# テトリスの標準色（RGB）
COLORS = {
    'I': (0, 190, 230),
    'O': (240, 205, 0),
    'T': (160, 60, 200),
    'S': (60, 185, 60),
    'Z': (220, 45, 45),
    'J': (40, 80, 220),
    'L': (245, 140, 20),
}
KIND_NAMES = {'I': '水色', 'O': '黄', 'T': '紫', 'S': '緑', 'Z': '赤', 'J': '青', 'L': 'オレンジ'}

FONT_PATHS = [
    '/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc',
    '/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc',
    '/usr/share/fonts/truetype/droid/DroidSansFallbackFull.ttf',
]

BACKGROUND = (30, 32, 36)
TEXT = (240, 240, 240)
SUBTEXT = (170, 175, 185)


def load_font(size):
    """日本語のフォントと、日本語が使えるかを返す."""
    for path in FONT_PATHS:
        if os.path.exists(path):
            try:
                return ImageFont.truetype(path, size), True
            except OSError:
                continue
    return ImageFont.load_default(), False


def parse_plan(text):
    """/tukamukai/plan の JSON を dict にする. 読めなければ None."""
    try:
        plan = json.loads(text)
        rows, cols = int(plan['rows']), int(plan['cols'])
        pieces = [(p['kind'], [tuple(c) for c in p['cells']]) for p in plan['pieces']]
        return {
            'rows': rows, 'cols': cols, 'pieces': pieces,
            'current': int(plan.get('current', -1)), 'done': int(plan.get('done', 0)),
            'phase': plan.get('phase', 'ready'),
            # 先頭のこの数のピースは、人が最初から置いておいたもの（prefill_count）
            'prefilled': int(plan.get('prefilled', 0)),
            # 止まったときの直近のエラーのログ（古い順）。stop_reason() で日本語にする
            'errors': [str(e) for e in plan.get('errors', [])],
            # 人がケースに置いたピースを読んでいるとき（phase "waiting"、player_prefill）の理由と数
            'wait': str(plan.get('wait', '')),
            'seen_count': int(plan.get('seen_count', 0)),
            'expected': int(plan.get('expected', 0)),
            'kinds': str(plan.get('kinds', '')),
        }
    except (ValueError, KeyError, TypeError):
        return None


def parse_seen(text):
    """/tukamukai/seen（認識したピースの地図）の JSON を dict にする. 読めなければ None."""
    try:
        seen = json.loads(text)
        case = seen.get('case')
        pieces = [(p['kind'], float(p['x']), float(p['y']), float(p['yaw']), p.get('pose', ''))
                  for p in seen.get('pieces', [])]
        target = seen.get('target')
        return {
            'case': case, 'pieces': pieces,
            'target': (target['kind'], float(target['x']), float(target['y'])) if target else None,
            'observed': list(seen.get('observed', [])),
        }
    except (ValueError, KeyError, TypeError, AttributeError):
        return None


def piece_polygons(kind, x, y, yaw, cell=0.02):
    """取っ手の位置 (x, y)・向き yaw [rad] のピースの、マスごとの四角形（机の上 [m]）.

    ピースの x 軸が行の向き、y 軸が列の向き（docs/interfaces.md、board_geometry と同じ）
    """
    cells = SHAPES[kind]
    mr = sum(r for r, _ in cells) / 4.0
    mc = sum(c for _, c in cells) / 4.0
    co, si = math.cos(yaw), math.sin(yaw)
    out = []
    for r, c in cells:
        quad = []
        for dr, dc in ((-0.5, -0.5), (0.5, -0.5), (0.5, 0.5), (-0.5, 0.5)):
            lx, ly = (r + dr - mr) * cell, (c + dc - mc) * cell
            quad.append((x + lx * co - ly * si, y + lx * si + ly * co))
        out.append(quad)
    return out


def draw_map(draw, seen, plan, left, top, width, height, font, small, japanese, blink):
    """認識したピースの地図：上から見た図.

    右の盤面・カメラの画像と同じ向き（上がロボット側、下がロボットの前、右がロボットの左）
    """
    x_min, x_max, y_half = -0.03, 0.36, 0.30
    head = 52   # 見出しの 2 行
    scale = min(width / (2 * y_half), (height - head - 6) / (x_max - x_min))
    cx = left + width / 2
    y0 = top + head

    def to_px(x, y):
        return (cx + y * scale, y0 + (x - x_min) * scale)

    draw.rectangle([left, top, left + width, top + height], fill=(38, 40, 46))
    title = '認識したピース（上から見た地図）' if japanese else 'recognized pieces (top view)'
    draw.text((left + 10, top + 4), title, font=font, fill=SUBTEXT)
    # ロボットの土台
    rx, ry = to_px(0.0, 0.0)
    rr = 0.055 * scale
    draw.ellipse([rx - rr, ry - rr, rx + rr, ry + rr], fill=(70, 74, 84), outline=(130, 134, 144))
    draw.text((rx, ry), 'ロボット' if japanese else 'robot', font=small, fill=SUBTEXT, anchor='mm')
    if seen is None:
        draw.text((cx, top + height / 2), 'まだ見ていません' if japanese else 'nothing seen yet',
                  font=font, fill=SUBTEXT, anchor='mm')
        return
    # ケースと、置き終わったピース・今置くところ
    case = seen.get('case')
    if case:
        n, cell = int(case.get('cells', 8)), float(case.get('cell', 0.02))
        co, si = math.cos(case['yaw']), math.sin(case['yaw'])

        def case_px(u, v):
            return to_px(case['x'] + u * co - v * si, case['y'] + u * si + v * co)
        size = n * cell
        draw.polygon([case_px(0, 0), case_px(size, 0), case_px(size, size), case_px(0, size)],
                     fill=(225, 225, 225), outline=(255, 255, 255))
        if plan is not None:
            for i, (kind, cells) in enumerate(plan['pieces']):
                placed = i < plan['done']
                current = i == plan['current'] and plan['phase'] in ('working', 'stopped')
                if not placed and not current:
                    continue
                color = COLORS.get(kind, (200, 200, 200))
                for r, c in cells:
                    poly = [case_px(r * cell, c * cell), case_px((r + 1) * cell, c * cell),
                            case_px((r + 1) * cell, (c + 1) * cell),
                            case_px(r * cell, (c + 1) * cell)]
                    if placed:
                        draw.polygon(poly, fill=color, outline=(30, 30, 30))
                    elif blink:
                        draw.polygon(poly, outline=(255, 255, 255), width=3)
        draw.text(case_px(size / 2, size / 2), 'ケース' if japanese else 'case', font=small,
                  fill=(90, 90, 90), anchor='mm')
    # 覚えているピース
    target = seen.get('target')
    for kind, x, y, yaw, pose in seen['pieces']:
        if kind not in SHAPES:
            continue
        color = COLORS.get(kind, (200, 200, 200))
        is_target = target is not None and target[0] == kind and \
            math.hypot(target[1] - x, target[2] - y) < 0.005
        for quad in piece_polygons(kind, x, y, yaw):
            draw.polygon([to_px(*q) for q in quad], fill=color, outline=(20, 20, 20))
        if is_target:
            for quad in piece_polygons(kind, x, y, yaw):
                draw.polygon([to_px(*q) for q in quad], outline=(255, 255, 255) if blink
                             else (140, 140, 140), width=4)
        hx, hy = to_px(x, y)
        draw.ellipse([hx - 3, hy - 3, hx + 3, hy + 3], fill=(250, 250, 250))
        draw.text((hx + 6, hy - 6), kind, font=small, fill=(250, 250, 250), anchor='lm')
    count = len(seen['pieces'])
    where = '・'.join(seen.get('observed', [])) or '-'
    info = (f'覚えているピース {count} 個（見た撮影姿勢：{where}）' if japanese
            else f'{count} pieces remembered (seen at {where})')
    draw.text((left + 10, top + 30), info, font=small, fill=SUBTEXT)


# 止まった理由：エラーのログ（英語）の決まった文句 -> (理由, どうすればよいか)。上から順に探す
STOP_REASONS = [
    (r'could not move to the pose to look at the case',
     'ケースを見る姿勢（撮影姿勢 B）に動けなかった', '腕のまわりに物がないか確かめる'),
    (r'case was not found',
     'ケースが見つからなかった', 'ケース全体が画像に写り、黒い円が見えるか確かめる'),
    (r'could not tell the case size',
     'ケースの大きさ（4×4 / 8×8）が分からなかった', 'ケース全体が画像に写っているか確かめる'),
    (r'leave no solution',
     '人が置いたピースのままでは、残りで埋められなかった', 'どれか 1 個を動かして、起動し直す'),
    (r'not on the grid',
     'マス目に合っていないピースがあった', 'マス目に合わせて置き直して、起動し直す'),
    (r'overlaps another piece',
     'ケースの中のピースが重なって見えた', 'マス目に合わせて置き直して、起動し直す'),
    (r'pieces in the case \(player_prefill_count',
     'ケースの中のピースの数が違った', '決めた数（player_prefill_count）だけ置いて、起動し直す'),
    (r'in the case than we have',
     'ケースの中に、持っている数より多い種類があった', '色の見分けを確かめて、起動し直す'),
    (r'could not move to the observation pose',
     'ピースを見る撮影姿勢に動けなかった', '腕のまわりに物がないか確かめる'),
    (r'no \w piece found outside the case',
     '次に置くピースが見つからなかった', '置き場にあるか、カメラに写っているか確かめる'),
    (r'is out of reach',
     'ピースに手が届かない', 'ピースを土台から 20〜28 cm の所に置き直す'),
    (r'remembered pieces kept moving',
     '覚えていた位置にピースが何度もなかった', 'ピースが動いていないか確かめる'),
    (r'grasp check failed|grasp angle unavailable',
     'ピースをつかめていなかった（空振り）', '取っ手の位置と高さ（pick_z）を確かめる'),
    (r'\[refine\] stopped',
     '真上から撮り直したら、ピースが見えなかった', 'ピースの位置とカメラを確かめる'),
    (r'stopped while turning',
     '持ち替えの途中で止まった', 'ピースのまわりに物がないか確かめる'),
    (r'exceeds|correction',
     '位置の補正が上限を超えた', '腕に何か当たっていないか確かめる'),
    (r'no IK solution',
     '手が届く腕の形が見つからなかった', 'ピースや置く場所が土台に近すぎないか確かめる'),
    (r'could not compute a straight path|can follow only',
     '手をまっすぐ動かせなかった（関節の限界）', 'ピースを土台から少し離して置く'),
    (r'Failed to fetch current robot state|Communication|servo',
     'ロボットの状態が読めない（通信）', 'ロボットの電源と USB を確かめて、起動し直す'),
    (r'\[comp\] stopped|offset remains',
     '位置の補正が収まらなかった', '腕に何か当たっていないか確かめる'),
    (r'out of the wrist range',
     '手首が回りきらない', 'ピースの向きを変えて置き直す'),
    (r'could not read finger angle',
     '指の角度が読めない', 'ロボットの状態（通信）を確かめる'),
    (r'Could not receive the robot joint states',
     'ロボットの関節の角度が読めない', 'ロボットが起動しているか確かめる'),
    (r'move\(\) failed or timeout',
     '腕を動かせなかった', '腕のまわりに物がないか確かめる'),
    (r'no reachable hand yaw',
     '手首が届く向きがなかった', 'ピースの向きを変えて置き直す'),
]
# どの動きで失敗したか（[pick_move] 動き : FAILED）-> 説明。move sideways・put down は失敗しても
# 別のやり方でやり直すので、理由にしない（やり直しも失敗すれば (joints)・(again) が出る）
STEP_FAILED = {
    'move above the piece': 'ピースの真上へ動けなかった',
    'correct above the piece': 'ピースの真上で位置を合わせられなかった',
    'open': '指を開けなかった',
    'go down': 'ピースへ手を下ろせなかった',
    'grasp': 'ピースをつかむ動作ができなかった',
    'lift': 'ピースを持ち上げられなかった',
    'move sideways (joints)': '置く場所へ運べなかった',
    'correct above the place': '置く場所の真上で位置を合わせられなかった',
    'rotate the wrist': '手首を回せなかった',
    'rotate the wrist (fix)': '手首を回せなかった',
    'above the place (re-formed)': '置く場所の上で腕の形を直せなかった',
    'put down (again)': '置く場所へ下ろせなかった',
    'release': '指を開いて離せなかった',
    'move away': 'ピースから離れられなかった',
}
# 関節で動く経路の探し直し（[move] attempt N/M failed: コード）のコード -> 説明
MOVE_ERRORS = {
    'PLANNING_FAILED': '腕の動き方（経路）が見つからなかった',
    'GOAL_STATE_INVALID': '目標の姿勢に腕が届かない',
    'GOAL_IN_COLLISION': '目標の姿勢で腕がどこかに当たる',
    'CONTROL_FAILED': '動かす途中でモーターが目標に追いつかなかった（何かに当たった？）',
    'TIMED_OUT': '経路を探す時間が足りなかった',
    'START_STATE_VIOLATES_PATH_CONSTRAINTS': '動き始めの腕の形が、決めた範囲の外だった',
    'START_STATE_INVALID': '動き始めの腕の形がおかしい',
    'NO_IK_SOLUTION': '手が届く腕の形が見つからなかった',
}
# 理由にならない（どこで止まったかだけの）ログ
GENERIC = re.compile(r'stopped at piece \d+ \(\w\)$|Stopping here|Motion failed or aborted')


def stop_reason(errors, japanese=True):
    """止まった理由を (理由, どうすればよいか, 元のログ) にする. 分からなければ None.

    errors は古い順。新しいものから、決まった文句に合う最初のログを理由にする。
    関節で動く経路の探し直しが失敗していれば、そのコードの説明を理由に足す
    """
    if not errors:
        return None
    move = None
    for e in reversed(errors):
        m = re.search(r'\[move\] attempt \d+/\d+ failed: (\w+)', e)
        if m:
            move = m.group(1)
            break
    step = None
    for e in reversed(errors):
        m = re.match(r'\[pick_move\] (.+) : FAILED$', e)
        if m and m.group(1) in STEP_FAILED:
            step = (STEP_FAILED[m.group(1)], e)
            break
    for e in reversed(errors):
        if GENERIC.search(e) or e.startswith('[move]') or e.endswith(' : FAILED'):
            continue
        for pattern, reason, hint in STOP_REASONS:
            if re.search(pattern, e):
                if not japanese:
                    return e, '', e
                if move:
                    reason += f'：{MOVE_ERRORS.get(move, move)}'
                return reason, hint, e
    if step:
        if not japanese:
            return step[1], '', step[1]
        text = step[0] + (f'：{MOVE_ERRORS.get(move, move)}' if move else '')
        return text, '腕のまわりに物がないか確かめる', step[1]
    if move:
        text = MOVE_ERRORS.get(move, move)
        return (text if japanese else move), ('腕のまわりに物がないか確かめる' if japanese else ''), \
            errors[-1]
    last = next((e for e in reversed(errors) if not GENERIC.search(e)), errors[-1])
    return ('エラーで止まった' if japanese else last), '', last


def panel_reason(plan, japanese=True):
    """画面の下に出す理由：止まったとき（stop_reason）か、ピースを読んでいるとき（wait_reason）."""
    if plan['phase'] == 'stopped':
        return stop_reason(plan.get('errors'), japanese)
    if plan['phase'] == 'waiting':
        return wait_reason(plan, japanese)
    return None


def wait_reason(plan, japanese=True):
    """人が置いたピースを読んでいるとき（phase "waiting"）の (理由, どうすればよいか, '')."""
    wait = plan.get('wait', '')
    seen, expected = plan.get('seen_count', 0), plan.get('expected', 0)
    if not japanese:
        return f'waiting: {wait}', '', ''
    table = {
        'no_case': ('ケースが見えません', 'ケース全体がカメラに写るように、手をどけてください'),
        'not_on_grid': ('マス目に合っていないピースがあります', 'ピースをマス目にぴったり合わせて置いてください'),
        'overlap': ('ピースが重なって見えます', 'ピースをマス目に合わせて置き直してください'),
        'count': (f'ケースの中に {seen} 個あります（{expected} 個置いてください）',
                  f'好きなピースを {expected} 個選んで、好きなマスに置いてください'),
        'too_many': (f'{plan.get("kinds", "")} が持っている数より多く見えます',
                     '色が見分けられているか確かめてください'),
        'unsolvable': ('この置き方では、残りのピースで埋められません', 'どれか 1 個を動かしてください'),
        'checking': ('解けます！ 確かめています', 'ピースに触らないでください'),
        'ok': ('解けます！ 置き始めます', ''),
    }
    reason, hint = table.get(wait, ('ピースを読んでいます', ''))
    return reason, hint, ''


def wrap_text(draw, text, font, width):
    """幅 width [px] に収まるように text を行に分ける（日本語は 1 文字ずつ、英語は空白で）."""
    lines, line = [], ''
    tokens = re.findall(r'[ -~]+?(?: |$)|.', text) if text else []
    for t in tokens:
        if draw.textlength(line + t, font=font) <= width or not line:
            line += t
        else:
            # 開きかっこは行末に残さず、次の行へ送る
            carry = line[-1] if line[-1] in '（(「' else ''
            lines.append(line[:len(line) - len(carry)].rstrip())
            line = carry + t.lstrip()
    if line:
        lines.append(line.rstrip())
    return lines


def status_text(plan, japanese):
    if plan is None:
        return '解を待っています' if japanese else 'waiting for the plan'
    # 数はロボットが置くピースだけで数える（最初から置いたピースは除く）
    pre = plan.get('prefilled', 0)
    n, done, phase = len(plan['pieces']) - pre, plan['done'] - pre, plan['phase']
    extra = (f'（最初から {pre} 個）' if japanese else f' ({pre} pre-placed)') if pre else ''
    if phase == 'waiting':
        return ('置いたピースを読んでいます' if japanese
                else 'reading the pieces put in the case')
    if phase == 'done':
        if pre:
            return (f'完成！ ロボットが {n} 個置きました{extra}' if japanese
                    else f'Done! the robot placed {n} pieces{extra}')
        return f'完成！ {n} 個とも置きました' if japanese else f'Done! all {n} pieces placed'
    if phase == 'stopped' and n == 0 and pre:
        # 人が置いたピースを読んでいるうちに止まった（player_prefill）
        return '始める前に止まりました' if japanese else 'stopped before starting'
    if phase == 'stopped':
        k = plan['current'] + 1 - pre if plan['current'] >= 0 else done + 1
        return f'{k} 個目で止まりました' if japanese else f'stopped at piece {k}'
    if phase == 'working' and plan['current'] >= 0:
        k = plan['current'] + 1 - pre
        kind = plan['pieces'][plan['current']][0]
        if japanese:
            return f'{k} / {n} 個目：{kind}（{KIND_NAMES.get(kind, "")}）を運んでいます'
        return f'piece {k} / {n}: moving {kind}'
    return f'これから {n} 個を置きます{extra}' if japanese else f'ready to place {n} pieces{extra}'


def _mix(color, weight):
    """色を背景に混ぜる（weight = 1 で元の色）."""
    return tuple(int(c * weight + b * (1 - weight)) for c, b in zip(color, BACKGROUND))


def draw_board(draw, plan, left, top, size, font, blink):
    """盤面を (left, top) から一辺 size [px] で描く."""
    rows, cols = plan['rows'], plan['cols']
    cell = size / max(rows, cols)
    width, height = cell * cols, cell * rows

    def box(r, c, pad=0.0):
        x0, y0 = left + c * cell, top + r * cell
        return [x0 + pad, y0 + pad, x0 + cell - pad, y0 + cell - pad]

    # 空きマス
    for r in range(rows):
        for c in range(cols):
            draw.rectangle(box(r, c, 1), fill=(48, 51, 58))
    owner = {}
    for i, (_, cells) in enumerate(plan['pieces']):
        for rc in cells:
            owner[rc] = i
    for i, (kind, cells) in enumerate(plan['pieces']):
        color = COLORS.get(kind, (200, 200, 200))
        placed = i < plan['done']
        current = i == plan['current'] and plan['phase'] in ('working', 'stopped')
        # まだのピースは塗りを暗くし、縁と番号をピースの色で描く（暗く混ぜると色が濁るため）
        fill = color if placed else _mix(color, 0.75 if current else 0.18)
        for rc in cells:
            draw.rectangle(box(*rc, 1), fill=fill)
            # ピースの外周だけに線を引く（同じピースのマスの間には引かない）
            x0, y0, x1, y1 = box(*rc)
            r, c = rc
            edge = (20, 20, 20) if placed or current else color
            for (dr, dc), seg in (((-1, 0), (x0, y0, x1, y0)), ((1, 0), (x0, y1, x1, y1)),
                                  ((0, -1), (x0, y0, x0, y1)), ((0, 1), (x1, y0, x1, y1))):
                if owner.get((r + dr, c + dc)) != i:
                    draw.line(seg, fill=edge, width=3)
        if current:
            outline = (255, 255, 255) if blink or plan['phase'] == 'stopped' else (120, 120, 120)
            if plan['phase'] == 'stopped':
                outline = (255, 70, 70)
            for rc in cells:
                x0, y0, x1, y1 = box(*rc)
                r, c = rc
                for (dr, dc), seg in (((-1, 0), (x0, y0, x1, y0)), ((1, 0), (x0, y1, x1, y1)),
                                      ((0, -1), (x0, y0, x0, y1)), ((0, 1), (x1, y0, x1, y1))):
                    if owner.get((r + dr, c + dc)) != i:
                        draw.line(seg, fill=outline, width=6)
        # 置く順番の番号（ピースのマスの重心にいちばん近いマスの中心）
        cr = sum(r for r, _ in cells) / len(cells)
        cc = sum(c for _, c in cells) / len(cells)
        r, c = min(cells, key=lambda rc: (rc[0] - cr) ** 2 + (rc[1] - cc) ** 2)
        x0, y0, x1, y1 = box(r, c)
        label = str(i + 1)
        color_text = (20, 20, 20) if placed or current else color
        draw.text(((x0 + x1) / 2, (y0 + y1) / 2), label, font=font, fill=color_text, anchor='mm')
    draw.rectangle([left - 3, top - 3, left + width + 3, top + height + 3],
                   outline=(220, 220, 220), width=3)


def render(plan, camera_bgr=None, height=480, panel_width=440, blink=True, seen=None,
           map_height=0):
    """デモの画面（BGR の numpy 配列）を作る. plan は parse_plan() の結果か None.

    map_height > 0 のとき、カメラの画像の下に認識したピースの地図（seen は parse_seen() の結果）を描く
    """
    title_font, japanese = load_font(26)
    text_font, _ = load_font(20)
    number_font, _ = load_font(22)

    # 左：認識の画像（高さをそろえる）
    if camera_bgr is not None:
        h, w = camera_bgr.shape[:2]
        cam = Image.fromarray(camera_bgr[:, :, ::-1].copy()).resize(
            (max(1, int(w * height / h)), height))
    else:
        cam = Image.new('RGB', (int(height * 4 / 3), height), (60, 60, 60))
        d = ImageDraw.Draw(cam)
        d.text((cam.width / 2, height / 2), 'カメラの画像を待っています' if japanese
               else 'waiting for the camera image', font=text_font, fill=SUBTEXT, anchor='mm')

    total = height + map_height
    out = Image.new('RGB', (cam.width + panel_width, total), BACKGROUND)
    out.paste(cam, (0, 0))
    draw = ImageDraw.Draw(out)
    if map_height > 0:
        small_font, _ = load_font(16)
        draw_map(draw, seen, plan, 0, height, cam.width, map_height, text_font, small_font,
                 japanese, blink)
    height = total
    x = cam.width + 20

    draw.text((x, 16), '認識した画像 ← → ソルバーの解' if japanese else 'recognition | solution',
              font=text_font, fill=SUBTEXT)
    if plan is not None:
        size_text = f'{plan["rows"]}×{plan["cols"]}'
        before_start = plan['phase'] == 'waiting' or (
            plan['prefilled'] and plan['prefilled'] == len(plan['pieces']))
        if before_start:
            title = (f'{size_text}：人が置いたピース {len(plan["pieces"])} 個' if japanese
                     else f'{size_text}: {len(plan["pieces"])} pieces put by hand')
        else:
            title = (f'{size_text} を {len(plan["pieces"])} 個で埋める' if japanese
                     else f'fill {size_text} with {len(plan["pieces"])} pieces')
        draw.text((x, 44), title, font=title_font, fill=TEXT)
        reason = panel_reason(plan, japanese)
        board = min(panel_width - 40, height - 190 - (110 if reason else 0))
        draw_board(draw, plan, x, 92, board, number_font, blink)
        # 置く順番の一覧（色の四角と種類）
        y = 92 + board + 16
        waiting = before_start
        label = ('置いたピース' if waiting else '置く順番') if japanese else \
            ('put by hand' if waiting else 'order')
        draw.text((x, y), label, font=text_font, fill=SUBTEXT)
        cx = x + int(draw.textlength(label, font=text_font)) + 16
        n = len(plan['pieces'])
        step = min(28, (out.width - 20 - cx) // max(1, n))  # 全部が 1 行に入る間隔
        chip = max(8, step - 4)
        chip_font, _ = load_font(min(20, chip))
        for i, (kind, _) in enumerate(plan['pieces']):
            color = COLORS.get(kind, (200, 200, 200))
            done = i < plan['done']
            draw.rectangle([cx, y + 2, cx + chip, y + 2 + chip],
                           fill=color if done else _mix(color, 0.18), outline=color, width=2)
            draw.text((cx + chip / 2, y + 2 + chip / 2), kind, font=chip_font,
                      fill=(20, 20, 20) if done else color, anchor='mm')
            cx += step
    status = status_text(plan, japanese)
    phase = plan['phase'] if plan else ''
    color = (120, 230, 120) if phase == 'done' else (255, 110, 110) if phase == 'stopped' else TEXT
    reason = panel_reason(plan, japanese) if plan else None
    # 待っている理由は黄色（解けるときは緑）、止まった理由は赤
    why_color = (255, 150, 150) if phase == 'stopped' else (120, 230, 120) \
        if plan and plan.get('wait') in ('checking', 'ok') else (255, 220, 110)
    y_status = height - 46
    if reason:
        # 止まった理由：理由（赤）、どうすればよいか、元のログ（英語、小さく）を下から積む
        small_font, _ = load_font(14)
        width = panel_width - 30
        why = wrap_text(draw, reason[0], text_font, width)[:3]
        hint = wrap_text(draw, ('→ ' + reason[1]) if reason[1] else '', text_font, width)[:2]
        raw = wrap_text(draw, reason[2], small_font, width)[:2]
        y = height - 10 - 18 * len(raw)
        for i, line in enumerate(raw):
            draw.text((x, y + 18 * i), line, font=small_font, fill=SUBTEXT)
        y -= 26 * len(hint) + 4
        for i, line in enumerate(hint):
            draw.text((x, y + 26 * i), line, font=text_font, fill=TEXT)
        y -= 26 * len(why)
        for i, line in enumerate(why):
            draw.text((x, y + 26 * i), line, font=text_font, fill=why_color)
        y_status = y - 36
    fits = draw.textlength(status, font=title_font) <= panel_width - 30
    draw.text((x, y_status), status, font=title_font if fits else text_font, fill=color)
    return np.asarray(out)[:, :, ::-1].copy()
