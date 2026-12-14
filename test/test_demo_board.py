# demo_board.py（デモの画面を描く）のテスト

import json
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src'))
from demo_board import load_font, parse_plan, render, status_text  # noqa: E402, I100

PLAN = {
    'rows': 4, 'cols': 4,
    'pieces': [
        {'kind': 'L', 'cells': [[1, 0], [2, 0], [3, 0], [3, 1]]},
        {'kind': 'S', 'cells': [[1, 1], [2, 1], [2, 2], [3, 2]]},
        {'kind': 'L', 'cells': [[1, 2], [1, 3], [2, 3], [3, 3]]},
        {'kind': 'I', 'cells': [[0, 0], [0, 1], [0, 2], [0, 3]]},
    ],
    'current': 1, 'done': 1, 'phase': 'working',
}


def test_parse_plan():
    plan = parse_plan(json.dumps(PLAN))
    assert plan['rows'] == 4 and plan['cols'] == 4
    assert [k for k, _ in plan['pieces']] == ['L', 'S', 'L', 'I']
    assert plan['pieces'][3][1] == [(0, 0), (0, 1), (0, 2), (0, 3)]
    assert plan['current'] == 1 and plan['done'] == 1 and plan['phase'] == 'working'
    assert parse_plan('not json') is None
    assert parse_plan('{"rows": 4}') is None


def test_status_text():
    plan = parse_plan(json.dumps(PLAN))
    assert '2 / 4' in status_text(plan, True)
    assert 'S' in status_text(plan, True)
    assert 'piece 2 / 4' in status_text(plan, False)
    assert '完成' in status_text(dict(plan, phase='done', current=-1, done=4), True)
    assert '2 個目で止まりました' in status_text(dict(plan, phase='stopped'), True)
    assert status_text(None, True) == '解を待っています'


def test_render_sizes():
    plan = parse_plan(json.dumps(PLAN))
    camera = np.zeros((480, 640, 3), np.uint8)
    image = render(plan, camera, height=480, panel_width=440)
    assert image.shape == (480, 640 + 440, 3)
    # カメラの画像がない・解がないときも描ける
    assert render(None, None, height=360).shape[0] == 360
    for phase in ('ready', 'done', 'stopped'):
        assert render(dict(plan, phase=phase), camera).shape == image.shape


def test_render_colors_placed_piece():
    """置いた L（1 個目、マス (1, 0)）は L の色（オレンジ）で塗られる."""
    plan = parse_plan(json.dumps(PLAN))
    image = render(plan, np.zeros((480, 640, 3), np.uint8), height=480, panel_width=440)
    # 盤面は左上 (640 + 20, 92)、一辺 min(440 - 40, 480 - 190) = 290 px、1 マス 72.5 px
    cell = 290 / 4
    x = int(640 + 20 + 0.3 * cell)
    y = int(92 + 1.3 * cell)
    b, g, r = image[y, x]
    assert r > 200 and 100 < g < 180 and b < 80


def test_font_fallback_is_usable():
    font, _ = load_font(20)
    assert font is not None


def test_status_text_with_prefilled_pieces():
    """先頭の 2 個を最初から置いたときは、ロボットが置く数だけで数える."""
    plan = parse_plan(json.dumps(dict(PLAN, current=2, done=2, prefilled=2)))
    assert plan['prefilled'] == 2
    assert '1 / 2 個目' in status_text(plan, True)
    assert 'ロボットが 2 個置きました（最初から 2 個）' in status_text(
        dict(plan, phase='done', current=-1, done=4), True)
    assert '最初から 2 個' in status_text(dict(plan, phase='ready', current=-1), True)


SEEN = {
    'case': {'x': 0.14, 'y': -0.08, 'yaw': 0.0, 'cell': 0.02, 'cells': 4},
    'pieces': [{'kind': 'L', 'x': 0.2, 'y': 0.15, 'yaw': 0.3, 'pose': 'A'},
               {'kind': 'O', 'x': 0.25, 'y': -0.15, 'yaw': 0.0, 'pose': 'A2'}],
    'target': {'kind': 'L', 'x': 0.2, 'y': 0.15}, 'observed': ['A', 'A2'],
}


def test_parse_seen_and_map():
    from demo_board import parse_seen, piece_polygons
    seen = parse_seen(json.dumps(SEEN))
    assert [p[0] for p in seen['pieces']] == ['L', 'O']
    assert seen['target'] == ('L', 0.2, 0.15)
    assert parse_seen('not json') is None
    # O は 2×2 マス、取っ手（重心）のまわりに 1 マスずつ
    quads = piece_polygons('O', 0.0, 0.0, 0.0)
    xs = [x for q in quads for x, _ in q]
    assert min(xs) == pytest.approx(-0.02) and max(xs) == pytest.approx(0.02)
    plan = parse_plan(json.dumps(PLAN))
    image = render(plan, np.zeros((480, 640, 3), np.uint8), seen=seen, map_height=400)
    assert image.shape == (880, 640 + 440, 3)
    # 地図が空のときも描ける
    assert render(plan, None, seen=None, map_height=400).shape[0] == 880
