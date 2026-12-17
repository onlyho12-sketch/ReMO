"""게이트 회피: 색 + 라이다 AND, 오른쪽 50 → 왼쪽 100 → 뒤, 도는 동안 판단 안 함."""
import math

import numpy as np

from remo_nav.config import load_config
from remo_nav.gate import CRUISE, FAIL, TURN, GateNav


def wall_at(heading_deg, dist_mm, yaw, half_l=160.0, width=160.0):
    """로봇 (0,0) 에서 world 방향 heading 쪽 dist(범퍼 기준) 에 있는 폭 width(소화기 ≈160mm) 물체 → 로봇 좌표 점."""
    a = math.radians(heading_deg)
    cx, cy = (half_l + dist_mm) * math.cos(a), (half_l + dist_mm) * math.sin(a)
    px, py = -math.sin(a), math.cos(a)
    pts = np.array([[cx + t * px, cy + t * py] for t in np.linspace(-width / 2, width / 2, 9)])
    c, s = math.cos(-yaw), math.sin(-yaw)
    return pts @ np.array([[c, s], [-s, c]])


def run(obstacles, color_on=True, steps=400, dt=0.1):
    """obstacles: [(world 방향 deg, 거리 mm)] 고정. 로봇은 제자리(회전만) — 판단 순서 확인용."""
    g = GateNav(load_config())
    yaw, t = 0.0, 0.0
    log, turning_checks = [], 0
    for _ in range(steps):
        pts = [wall_at(h, d, yaw) for h, d in obstacles]
        lid = np.vstack(pts) if pts else np.zeros((0, 2))
        col = lid if color_on else np.zeros((0, 2))
        before = g.state
        cmd = g.step(lid, col, yaw, t)
        if before == TURN and cmd.state == TURN:
            turning_checks += 0          # TURN 중엔 blocked() 를 안 부름 (아래 monkeypatch 테스트로 확인)
        log.append((round(math.degrees(yaw)), cmd.state))
        yaw = (yaw + cmd.w * dt + math.pi) % (2 * math.pi) - math.pi
        t += dt
        if cmd.state == CRUISE and cmd.v > 0 and g.H is not None and abs(math.degrees(g.H)) > 1:
            break
        if cmd.state == FAIL:
            break
    return g, math.degrees(yaw), log


def test_right_first():
    g, yaw, _ = run([(0, 200)])                       # 정면만 막힘 → 오른쪽 50
    assert g.state == CRUISE and abs(math.degrees(g.H) + 50) < 6


def test_right_blocked_goes_left_50():
    g, yaw, _ = run([(0, 200), (-50, 200)])           # 정면 + 오른쪽 막힘 → 왼쪽으로 100 = 처음 기준 왼쪽 50
    assert g.state == CRUISE and abs(math.degrees(g.H) - 50) < 6


def test_both_blocked_turns_back():
    g, yaw, _ = run([(0, 200), (50, 200), (-50, 200)])
    assert g.state == CRUISE and abs(abs(math.degrees(g.H)) - 180) < 6


def test_all_blocked_stops():
    g, yaw, _ = run([(0, 200), (50, 200), (-50, 200), (180, 200)])
    assert g.state == FAIL


def test_and_gate_needs_color():
    g, yaw, log = run([(0, 200)], color_on=False, steps=20)
    assert g.state == CRUISE and abs(yaw) < 1            # 색 없으면 회피 안 함
    g2 = GateNav(load_config())
    cmd = g2.step(wall_at(0, 100, 0.0), np.zeros((0, 2)), 0.0, 0.0)
    assert cmd.v == 0                                     # 너무 가까우면(lidar_stop) 직진만 멈춤


def test_no_obstacle_check_while_turning(monkeypatch):
    g = GateNav(load_config())
    g.step(wall_at(0, 200, 0.0), wall_at(0, 200, 0.0), 0.0, 0.0)
    assert g.state == TURN
    calls = []
    monkeypatch.setattr(g, "blocked", lambda *a: calls.append(1) or True)
    monkeypatch.setattr(g, "color_front", lambda *a: calls.append(1) or True)
    for k in range(5):                                    # 도는 중: 장애물이 보여도 판단 안 함
        cmd = g.step(wall_at(0, 100, -0.15 * k), wall_at(0, 100, -0.15 * k), -0.15 * k, 0.1 * (k + 1))
        assert cmd.state == TURN and cmd.w < 0           # 오른쪽 회전
    assert calls == []


def test_new_heading_is_new_base():
    g, _, _ = run([(0, 200)])
    assert abs(math.degrees(g.H) + 50) < 6
    yaw = g.H
    g.step(wall_at(-50, 200, yaw), wall_at(-50, 200, yaw), yaw, 100.0)   # 새 방향에서 또 막힘
    assert g.state == TURN and abs(math.degrees(g.target) + 100) < 1     # 새 방향 기준 오른쪽 50
