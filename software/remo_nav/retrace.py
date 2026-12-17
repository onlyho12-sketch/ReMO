"""출발점 복귀 = 왔던 경로 되짚기 (물건 전달 후 복귀 시나리오).

    TURN    제자리에서 180° 돌기 (도는 동안 장애물 판단 안 함)
    FOLLOW  자율주행 때 기록한 경로를 거꾸로 따라감 (pure pursuit, 앞쪽 lookahead 점을 향해)
            라이다 정면이 stop_mm 이하면 멈춰서 기다림 (경로가 정해져 있어서 돌아가지 않음)
    도착 판단은 mission 이 함 (출발점 arrive_mm 안)

위치는 IMU yaw + 이동 거리 추정이라, 갈 때·올 때 같은 방식으로 재서 속도 오차는 대부분 상쇄된다.
엔코더가 붙으면 더 정확해짐.
"""
from __future__ import annotations

import math

import numpy as np

from .opencr_link import MODE_NORMAL, MODE_STOP
from .perception import FAR
from .planner import Command

TURN, FOLLOW, FAIL = "RET_TURN", "RET_FOLLOW", "RET_FAIL"


def _wrap(a: float) -> float:
    return (a + math.pi) % (2 * math.pi) - math.pi


def _get(ns, key, default):
    return getattr(ns, key, default) if ns is not None else default


class Retrace:
    def __init__(self, cfg, path, home):
        r = getattr(cfg, "retrace", None)
        g = getattr(cfg, "gate", None)
        self.turn_first = bool(_get(r, "turn_180", True))
        self.lookahead = float(_get(r, "lookahead_mm", 250))
        self.cruise_v = float(_get(r, "cruise_mm_s", 180))
        self.k_head = float(_get(r, "heading_gain", 2.0))
        self.stop_mm = float(_get(r, "stop_mm", 200))
        self.turn_w = float(_get(r, "turn_w", _get(g, "turn_w", 0.9)))
        self.min_w = float(_get(r, "min_turn_w", _get(g, "min_turn_w", 0.45)))
        self.tol = math.radians(float(_get(r, "turn_tol_deg", 5)))
        self.timeout_extra = float(_get(r, "turn_timeout_s", 4.0))
        self.half_l = cfg.robot.length_mm / 2
        self.body_half_w = cfg.robot.width_mm / 2
        # 되짚을 점: 기록 경로를 거꾸로 + 마지막은 출발점
        self.wps = [tuple(p) for p in reversed(list(path))] + [tuple(home)]
        self.i = 0
        self.state = None
        self.target = None
        self.deadline = 0.0
        self.events = []

    def _lidar_front(self, lidar_pts) -> float:
        """범퍼 앞쪽(차체 옆은 빼고) 차체 폭 통로에서 가장 가까운 라이다 점까지 거리.

        경로를 되짚을 땐 갈 때 옆으로 비켜 지나간 장애물이 차체 바로 옆에 오므로, 옆에 있는 건 막힘으로 안 봄.
        """
        pts = np.asarray(lidar_pts if lidar_pts is not None else [], float).reshape(-1, 2)
        if pts.size == 0:
            return FAR
        m = (pts[:, 0] > self.half_l) & (np.abs(pts[:, 1]) <= self.body_half_w + 30)
        return float(pts[m, 0].min() - self.half_l) if m.any() else FAR

    def _turn_cmd(self, err):
        w = math.copysign(max(self.min_w, min(self.turn_w, self.k_head * abs(err))), err)
        return Command(0.0, w, MODE_NORMAL, TURN, note=f"복귀: 180° 돌기 (남은 {math.degrees(err):+.0f}°)")

    def step(self, pose, lidar_pts, now) -> Command:
        x, y, yaw = pose
        if self.state is None:
            if self.turn_first:
                self.target = _wrap(yaw + math.pi)
                self.deadline = now + math.pi / max(self.min_w, 0.1) + self.timeout_extra
                self.state = TURN
                self.events.append(("info", "복귀: 제자리 180° 회전"))
            else:
                self.state = FOLLOW

        if self.state == TURN:                      # 도는 동안 장애물 판단 안 함
            err = _wrap(self.target - yaw)
            if abs(err) > self.tol:
                if now > self.deadline:
                    self.events.append(("error", "복귀: 180° 회전이 시간 안에 안 끝남 → 정지 (바퀴·yaw 확인)"))
                    self.state = FAIL
                    return Command(0.0, 0.0, MODE_STOP, FAIL, note="회전 실패")
                return self._turn_cmd(err)
            self.state = FOLLOW
            self.events.append(("info", f"복귀: 왔던 길 되짚기 시작 (점 {len(self.wps)}개)"))

        if self.state == FOLLOW:
            last = len(self.wps) - 1
            while self.i < last and math.hypot(self.wps[self.i][0] - x, self.wps[self.i][1] - y) < self.lookahead:
                self.i += 1
            tx, ty = self.wps[self.i]
            err = _wrap(math.atan2(ty - y, tx - x) - yaw)
            w = float(np.clip(self.k_head * err, -self.turn_w, self.turn_w))
            if abs(err) > math.radians(60):         # 많이 틀어졌으면 제자리에서 방향부터
                return Command(0.0, math.copysign(max(self.min_w, abs(w)), err), MODE_NORMAL, FOLLOW,
                               note="복귀: 경로 쪽으로 방향 맞추기")
            front = self._lidar_front(lidar_pts)
            if front <= self.stop_mm:
                return Command(0.0, 0.0, MODE_NORMAL, FOLLOW, note=f"복귀: 앞 {front:.0f}mm 막힘 — 비켜줄 때까지 대기")
            v = self.cruise_v * max(0.3, math.cos(err))
            left = len(self.wps) - self.i
            return Command(v, w, MODE_NORMAL, FOLLOW, note=f"복귀: 왔던 길 되짚는 중 (남은 점 {left})")

        return Command(0.0, 0.0, MODE_STOP, FAIL, note="정지")
