"""색 장애물 + 라이다 AND 게이트 회피 (규칙 기반, 자율주행 AUTO 에서 planner 대신 씀).

장애물 = 웹캠에 색 물체(파랑·주황)가 정면에 보이고  AND  라이다 정면 거리가 trigger_mm 이하.

    CRUISE   지금 방향(H)을 IMU yaw 로 유지하며 직진
             AND 게이트가 켜지면 → 기준 B = H 로 잡고 오른쪽 60° 회전
    TURN     목표 각도까지 제자리 회전. ※ 도는 동안은 장애물 판단 안 함 (판단이 꼬이지 않게)
    SETTLE   멈춰서 settle_s 동안 웹캠·라이다가 새 방향을 보게 기다림
    CHECK    새 방향 정면이 막혔나? (AND 게이트, 거리 check_mm)
             비었으면 → 그 방향이 새 H → CRUISE  (방향이 바뀌어도 다음 장애물에 같은 규칙)
             막혔으면 → 다음 후보로 회전:  B-60(오른쪽) → B+60(왼쪽으로 120) → B+180(왼쪽으로 120 더 = 뒤로)
             세 방향 다 막힘 → 정지 (FAIL)

안전망: 색과 상관없이 라이다 정면이 lidar_stop_mm 이하면 직진만 멈추고 기다림 (색 없는 벽에 박지 않게).
"""
from __future__ import annotations

import math

import numpy as np

from .opencr_link import MODE_NORMAL, MODE_STOP
from .perception import FAR, corridor_clearance
from .planner import Command

CRUISE, TURN, SETTLE, CHECK, FAIL = "GATE_CRUISE", "GATE_TURN", "GATE_SETTLE", "GATE_CHECK", "GATE_FAIL"


def _wrap(a: float) -> float:
    return (a + math.pi) % (2 * math.pi) - math.pi


def _get(ns, key, default):
    return getattr(ns, key, default) if ns is not None else default


class GateNav:
    def __init__(self, cfg):
        g = getattr(cfg, "gate", None)
        self.trigger_mm = float(_get(g, "trigger_mm", 250))      # 라이다가 이만큼 가까워지면 (범퍼 기준)
        self.check_mm = float(_get(g, "check_mm", 400))          # 돈 뒤 '막혔나' 볼 거리
        self.color_mm = float(_get(g, "color_mm", 800))          # 웹캠 색 물체를 정면으로 인정하는 거리
        self.color_side_mm = float(_get(g, "color_side_mm", 80))  # 통로 폭 + 이만큼 옆까지 색 물체 인정
        self.lidar_stop_mm = float(_get(g, "lidar_stop_mm", 120))
        steps = _get(g, "turn_steps_deg", [-60, 60, 180])        # 기준 방향 대비 후보 (+ = 왼쪽, - = 오른쪽)
        self.steps = [math.radians(float(a)) for a in steps]
        self.turn_w = float(_get(g, "turn_w", 0.9))              # 회전 속도 rad/s
        self.min_w = float(_get(g, "min_turn_w", 0.45))          # 목표 근처에서도 이 이상 (스키드 회전 멈춤 방지)
        self.tol = math.radians(float(_get(g, "turn_tol_deg", 5)))
        self.settle_s = float(_get(g, "settle_s", 0.7))
        self.cruise_v = float(_get(g, "cruise_mm_s", 200))
        self.k_head = float(_get(g, "heading_gain", 2.0))
        self.turn_timeout_extra = float(_get(g, "turn_timeout_s", 4.0))
        self.half_l = cfg.robot.length_mm / 2
        self.half_w = cfg.robot.width_mm / 2 + cfg.safety.side_margin_mm

        self.state = CRUISE
        self.H = None          # 지금 진행 방향 (yaw, rad)
        self.base = None       # 회피 시작할 때 방향
        self.k = 0             # 몇 번째 후보 회전 중인지
        self.target = None
        self.t_state = 0.0
        self.turn_deadline = 0.0
        self.events = []       # mission 이 로그로 옮김

    # ---------------------------------------------------------------- 판단 재료
    def lidar_front(self, lidar_pts) -> float:
        pts = np.asarray(lidar_pts, float).reshape(-1, 2)
        return corridor_clearance(pts, 0.0, self.half_w, self.half_l) if pts.size else FAR

    def color_front(self, color_pts) -> bool:
        pts = np.asarray(color_pts if color_pts is not None else [], float).reshape(-1, 2)
        if pts.size == 0:
            return False
        m = (pts[:, 0] > 0) & (pts[:, 0] - self.half_l <= self.color_mm) & \
            (np.abs(pts[:, 1]) <= self.half_w + self.color_side_mm)
        return bool(m.any())

    def blocked(self, lidar_pts, color_pts, dist_mm) -> bool:
        """AND 게이트: 색 물체가 정면에 있고 그리고 라이다 정면 거리가 dist_mm 이하."""
        return self.lidar_front(lidar_pts) <= dist_mm and self.color_front(color_pts)

    # ---------------------------------------------------------------- 상태 전환
    def _go(self, state, now):
        self.state = state
        self.t_state = now

    def _start_turn(self, now, yaw):
        self.target = _wrap(self.base + self.steps[self.k])
        err = abs(_wrap(self.target - yaw))
        self.turn_deadline = now + err / max(self.min_w, 0.1) + self.turn_timeout_extra
        side = "왼쪽" if _wrap(self.target - yaw) > 0 else "오른쪽"
        self.events.append(("info", f"게이트: {side}으로 {math.degrees(err):.0f}° 회전 (후보 {self.k + 1}/{len(self.steps)})"))
        self._go(TURN, now)

    # ---------------------------------------------------------------- 한 주기
    def step(self, lidar_pts, color_pts, yaw: float, now: float) -> Command:
        if self.H is None:
            self.H = yaw

        if self.state == CRUISE:
            front = self.lidar_front(lidar_pts)
            if front <= self.trigger_mm and self.color_front(color_pts):
                self.base, self.k = self.H, 0
                self.events.append(("warn", f"게이트: 색 장애물 + 라이다 {front:.0f}mm → 회피 시작"))
                self._start_turn(now, yaw)
                return self.step(lidar_pts, color_pts, yaw, now)
            w = float(np.clip(self.k_head * _wrap(self.H - yaw), -self.turn_w, self.turn_w))
            if front <= self.lidar_stop_mm:
                return Command(0.0, 0.0, MODE_NORMAL, CRUISE, note=f"라이다 {front:.0f}mm — 색 없는 물체, 멈춰서 대기")
            return Command(self.cruise_v, w, MODE_NORMAL, CRUISE, note="직진 (방향 유지)")

        if self.state == TURN:                       # 도는 동안 장애물 판단 안 함
            err = _wrap(self.target - yaw)
            if abs(err) <= self.tol:
                self._go(SETTLE, now)
                return Command(0.0, 0.0, MODE_NORMAL, SETTLE, note="회전 끝 — 새 방향 확인 대기")
            if now > self.turn_deadline:
                self.events.append(("error", "게이트: 회전이 시간 안에 안 끝남 → 정지 (yaw_sign·바퀴 확인)"))
                self._go(FAIL, now)
                return Command(0.0, 0.0, MODE_STOP, FAIL, note="회전 실패")
            w = math.copysign(max(self.min_w, min(self.turn_w, self.k_head * abs(err))), err)
            return Command(0.0, w, MODE_NORMAL, TURN, note=f"회전 중 (남은 {math.degrees(err):+.0f}°)")

        if self.state == SETTLE:
            if now - self.t_state < self.settle_s:
                return Command(0.0, 0.0, MODE_NORMAL, SETTLE, note="새 방향 확인 대기")
            self._go(CHECK, now)

        if self.state == CHECK:
            if not self.blocked(lidar_pts, color_pts, self.check_mm):
                self.H = self.target
                self.events.append(("info", "게이트: 비어 있음 → 이 방향으로 진행"))
                self._go(CRUISE, now)
                return Command(0.0, 0.0, MODE_NORMAL, CRUISE, note="새 방향으로 출발")
            self.k += 1
            if self.k >= len(self.steps):
                self.events.append(("error", "게이트: 모든 방향 막힘 → 정지"))
                self._go(FAIL, now)
                return Command(0.0, 0.0, MODE_STOP, FAIL, note="모든 방향 막힘")
            self.events.append(("warn", "게이트: 이 방향도 막힘"))
            self._start_turn(now, yaw)
            return Command(0.0, 0.0, MODE_NORMAL, TURN, note="다음 방향으로 회전")

        return Command(0.0, 0.0, MODE_STOP, FAIL, note="정지")
