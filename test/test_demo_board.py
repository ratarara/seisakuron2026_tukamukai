# demo_board.py（デモの画面を描く）のテスト

import json
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src'))
from demo_board import (  # noqa: E402, I100
    load_font, parse_plan, render, status_text, stop_reason, wait_reason)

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


# ---- 止まった理由（2026-12-19） ----

def test_parse_plan_errors():
    plan = parse_plan(json.dumps(dict(PLAN, phase='stopped', errors=['a', 'b'])))
    assert plan['errors'] == ['a', 'b']
    assert parse_plan(json.dumps(PLAN))['errors'] == []


@pytest.mark.parametrize('errors, expected', [
    (['[fill] the case was not found within 6.0 s. Is the whole case in view?'],
     'ケースが見つからなかった'),
    (['[fill] no Z piece found outside the case within 6.0 s at 6 observation poses.'],
     'ピースが見つからなかった'),
    (['[pick_move] stopped at piece L (0.1, 0.2): grasp check failed, finger angle 0 deg',
      '[fill] stopped at piece 2 (L)'], '空振り'),
    # どの動きで失敗したか ＋ 経路の探し直しの理由。前に別のやり方でやり直せた失敗があっても使わない
    (['[pick_move] move sideways : FAILED', '[move] attempt 3/3 failed: PLANNING_FAILED',
      '[pick_move] move above the piece : FAILED', '[fill] stopped at piece 5 (T)'],
     'ピースの真上へ動けなかった：腕の動き方（経路）が見つからなかった'),
    (['[move] attempt 3/3 failed: GOAL_STATE_INVALID',
      '[fill] could not move to the observation pose A'], '撮影姿勢に動けなかった：目標の姿勢に腕が届かない'),
    (['something unexpected happened'], 'エラーで止まった'),
])
def test_stop_reason(errors, expected):
    reason, hint, raw = stop_reason(errors)
    assert expected in reason
    assert raw in errors


def test_stop_reason_none():
    assert stop_reason([]) is None
    assert stop_reason(None) is None


@pytest.mark.parametrize('map_height', [0, 260])
def test_render_stopped_with_reason(map_height):
    """止まった理由を描いても、画面の大きさは変わらず、理由の文字（赤）が描かれる."""
    plan = parse_plan(json.dumps(dict(
        PLAN, phase='stopped',
        errors=['[move] attempt 3/3 failed: PLANNING_FAILED',
                '[pick_move] move above the piece : FAILED', '[fill] stopped at piece 2 (S)'])))
    camera = np.zeros((480, 640, 3), np.uint8)
    image = render(plan, camera, height=480, panel_width=440, map_height=map_height)
    assert image.shape == (480 + map_height, 640 + 440, 3)
    panel = image[:, 640:]
    red_text = (panel[:, :, 2] > 230) & (panel[:, :, 1] > 130) & (panel[:, :, 1] < 170)
    assert red_text[-200:].sum() > 50


WAITING = {
    'rows': 8, 'cols': 8, 'prefilled': 2, 'done': 2, 'current': -1, 'phase': 'waiting',
    'pieces': [
        {'kind': 'O', 'cells': [[0, 0], [0, 1], [1, 0], [1, 1]]},
        {'kind': 'T', 'cells': [[3, 3], [3, 4], [3, 5], [4, 4]]},
    ],
}


@pytest.mark.parametrize('wait, extra, expected', [
    ('count', {'seen_count': 2, 'expected': 3}, 'ケースの中に 2 個あります（3 個置いてください）'),
    ('unsolvable', {}, 'この置き方では、残りのピースで埋められません'),
    ('not_on_grid', {}, 'マス目に合っていないピースがあります'),
    ('overlap', {}, 'ピースが重なって見えます'),
    ('too_many', {'kinds': 'O'}, 'O が持っている数より多く見えます'),
    ('checking', {}, '解けます！ 確かめています'),
])
def test_wait_reason(wait, extra, expected):
    plan = parse_plan(json.dumps(dict(WAITING, wait=wait, **extra)))
    assert wait_reason(plan)[0] == expected
    assert status_text(plan, True) == '置いたピースを読んでいます'


@pytest.mark.parametrize('error, expected', [
    ('[fill] player_prefill: could not start within 120 s: the pieces put by hand leave no '
     'solution', '人が置いたピースのままでは、残りで埋められなかった'),
    ('[fill] player_prefill: could not start within 120 s: pieces in the case could not be '
     'read: O at (0.2, 0.1) is not on the grid;', 'マス目に合っていないピースがあった'),
    ('[fill] player_prefill: could not start within 120 s: pieces in the case could not be '
     'read: O at (0.2, 0.1) overlaps another piece;', 'ケースの中のピースが重なって見えた'),
    ('[fill] player_prefill: could not start within 120 s: 2 pieces in the case '
     '(player_prefill_count 3)', 'ケースの中のピースの数が違った'),
])
def test_stop_reason_player_prefill(error, expected):
    assert stop_reason([error])[0] == expected
    # 人が置いたピースだけで止まったら、何個目かではなく「始める前」
    plan = parse_plan(json.dumps(dict(WAITING, phase='stopped', errors=[error])))
    assert status_text(plan, True) == '始める前に止まりました'


def test_render_waiting():
    """ピースを読んでいる画面：大きさは変わらず、理由（黄色）が描かれる."""
    plan = parse_plan(json.dumps(dict(WAITING, wait='unsolvable')))
    camera = np.zeros((480, 640, 3), np.uint8)
    image = render(plan, camera, height=480, panel_width=440)
    assert image.shape[1] == 640 + 440

    def yellow(img):
        panel = img[:, 640:]
        mask = (panel[:, :, 2] > 230) & (panel[:, :, 1] > 200) & (panel[:, :, 0] < 140)
        return mask[-200:].sum()

    # O のピース（黄色）も描かれるので、理由のない画面より黄色が多いことで確かめる
    ready = render(parse_plan(json.dumps(dict(WAITING, phase='ready'))), camera, height=480,
                   panel_width=440)
    assert yellow(image) > yellow(ready) + 50
