# デモの画面を描く（ROS に依存しない部分。demo_view.py から使う。テストは test/test_demo_board.py）
#
# 左に認識の画像（piece_tf_node.py の ~/image）、右にソルバーの解の盤面を並べた 1 枚の画像を作る。
# - 盤面：テトリスの色。置いたピースは濃く、今運んでいるピースは白い太枠、まだのピースは薄く描き、
#   各ピースに置く順番の番号を書く
# - 盤面の向き：行 0 が上、列 0 が左。撮影姿勢 B のカメラ画像（画像の下 = ロボットの前、
#   画像の右 = ロボットの左）と同じ向き
# - 日本語のフォント（Noto Sans CJK）がなければ、英語で書く

import json
import os

import numpy as np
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
        }
    except (ValueError, KeyError, TypeError):
        return None


def status_text(plan, japanese):
    if plan is None:
        return '解を待っています' if japanese else 'waiting for the plan'
    # 数はロボットが置くピースだけで数える（最初から置いたピースは除く）
    pre = plan.get('prefilled', 0)
    n, done, phase = len(plan['pieces']) - pre, plan['done'] - pre, plan['phase']
    extra = (f'（最初から {pre} 個）' if japanese else f' ({pre} pre-placed)') if pre else ''
    if phase == 'done':
        if pre:
            return (f'完成！ ロボットが {n} 個置きました{extra}' if japanese
                    else f'Done! the robot placed {n} pieces{extra}')
        return f'完成！ {n} 個とも置きました' if japanese else f'Done! all {n} pieces placed'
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


def render(plan, camera_bgr=None, height=480, panel_width=440, blink=True):
    """デモの画面（BGR の numpy 配列）を作る. plan は parse_plan() の結果か None."""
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

    out = Image.new('RGB', (cam.width + panel_width, height), BACKGROUND)
    out.paste(cam, (0, 0))
    draw = ImageDraw.Draw(out)
    x = cam.width + 20

    draw.text((x, 16), '認識した画像 ← → ソルバーの解' if japanese else 'recognition | solution',
              font=text_font, fill=SUBTEXT)
    if plan is not None:
        size_text = f'{plan["rows"]}×{plan["cols"]}'
        draw.text((x, 44), f'{size_text} を {len(plan["pieces"])} 個で埋める' if japanese
                  else f'fill {size_text} with {len(plan["pieces"])} pieces',
                  font=title_font, fill=TEXT)
        board = min(panel_width - 40, height - 190)
        draw_board(draw, plan, x, 92, board, number_font, blink)
        # 置く順番の一覧（色の四角と種類）
        y = 92 + board + 16
        draw.text((x, y), '置く順番' if japanese else 'order', font=text_font, fill=SUBTEXT)
        cx = x + (100 if japanese else 70)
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
    draw.text((x, height - 46), status, font=title_font if len(status) < 18 else text_font,
              fill=color)
    return np.asarray(out)[:, :, ::-1].copy()
