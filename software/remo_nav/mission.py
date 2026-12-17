"""미션 제어기 — 모드 전환 · 출발점 복귀 · 오류 복구.

판단(planner.py) 위에 한 층을 더 얹는다. 노트북 UI 명령을 받아 모드를 바꾸고,
센서·통신·바퀴 상태를 보고 감속 / 일시 정지 / 복구 동작 / 복귀를 결정한다.

모드
  IDLE     대기 (정지)
  AUTO     자율주행: 출발할 때 바라본 방향으로 진행, 넘을 수 있으면 넘고 못 넘으면 우회
  MANUAL   수동 조종: UI에서 누르고 있는 동안만 움직임 (0.6초 입력 없으면 정지)
  RETURN   출발점 복귀: 출발점 방향을 목표로 같은 판단(우회·턱 넘기)을 쓰며 돌아옴
  ESTOP    비상 정지: '해제'를 누르기 전까지 어떤 명령도 안 받음
AUTO · RETURN 위에 겹치는 상태
  일시 정지 (hold)  통신 끊김 · OpenCR 끊김 · 라이다와 카메라 모두 끊김 → 해결되면 자동 재개
  복구 중 (recover) 끼임 · 막힘 → 후진 → 빈 쪽으로 회전 → 다시 시도 (최대 N회)

위치(출발점까지 거리·방향)는 명령 속도 + IMU yaw 적분이다. 엔코더 오도메트리가
없으므로 오래 달리면 오차가 쌓인다. OpenCR가 엔코더 값을 보내주면 정확해진다.
"""
from __future__ import annotations

import math
import queue
import time
from collections import deque

import numpy as np

from .opencr_link import MODE_NORMAL, MODE_STOP
from .planner import ESCAPE, Command, Planner, wrap
from .gate import GateNav
from .retrace import Retrace

IDLE, AUTO, MANUAL, RETURN, ESTOP = "IDLE", "AUTO", "MANUAL", "RETURN", "ESTOP"
MODE_LABEL = {IDLE: "대기", AUTO: "자율주행", MANUAL: "수동 조종", RETURN: "출발점 복귀", ESTOP: "비상 정지"}
WHEELS = ("앞왼쪽(FL)", "앞오른쪽(FR)", "뒤왼쪽(RL)", "뒤오른쪽(RR)")
SENSOR_LABEL = {"lidar": "라이다", "camera": "웹캠", "tof": "ToF", "opencr": "OpenCR"}


def _get(ns, key, default):
    return getattr(ns, key, default) if ns is not None else default


class StuckDetector:
    """'명령은 전진인데 실제로는 안 움직임'(끼임)을 라이다로 감지한다.

    엔코더가 없으므로, 차체 폭 통로 정면에서 가장 가까운 라이다 점까지 거리를 추적한다.
    직진 명령으로 X mm 갔어야 하는데 그 거리가 X의 30%도 안 줄었으면 끼인 것으로 본다.
    - 정면 2.5m 안에 아무것도 없으면 (빈 복도) 비교 기준이 없어 판단하지 않는다
    - 추적하던 장애물이 통로를 벗어나 다른 물체로 바뀌면 (거리가 튀면) 처음부터 다시 잰다
    제자리 회전은 IMU yaw로 본다: 회전 명령만큼 yaw가 20%도 안 바뀌면 끼인 것.
    """

    MAX_RANGE = 2500.0

    def __init__(self, window_s=3.0, min_travel_mm=150.0, half_w=180.0, front_x=160.0):
        self.window_s = window_s
        self.min_travel = min_travel_mm
        self.half_w = half_w
        self.front_x = front_x
        self.hist = deque()
        self.rot = deque()   # (t, w, 누적 yaw)
        self._yaw_prev = None
        self._yaw_acc = 0.0

    def reset(self):
        self.hist.clear()
        self.rot.clear()

    def _rot_stuck(self, now, w, yaw) -> bool:
        if self._yaw_prev is not None:
            self._yaw_acc += wrap(yaw - self._yaw_prev)
        self._yaw_prev = yaw
        if abs(w) < 0.5 or (self.rot and self.rot[-1][1] * w < 0):
            self.rot.clear()
            if abs(w) < 0.5:
                return False
        self.rot.append((now, w, self._yaw_acc))
        while self.rot and now - self.rot[0][0] > self.window_s:
            self.rot.popleft()
        if len(self.rot) < 5 or now - self.rot[0][0] < self.window_s * 0.9:
            return False
        expected = sum(abs(self.rot[i][1]) * (self.rot[i][0] - self.rot[i - 1][0]) for i in range(1, len(self.rot)))
        return abs(self.rot[-1][2] - self.rot[0][2]) < 0.2 * expected

    def front_ref(self, pts):
        if pts is None or len(pts) == 0:
            return None
        sel = pts[(np.abs(pts[:, 1]) < self.half_w) & (pts[:, 0] > self.front_x)]
        if len(sel) == 0:
            return None
        r = float(sel[:, 0].min())
        return r if r < self.MAX_RANGE else None

    def update(self, now, v, w, lidar_pts, yaw=None) -> bool:
        if yaw is not None and self._rot_stuck(now, w, yaw):
            self.rot.clear()
            return True
        if v < 50 or abs(w) > 0.25:
            self.hist.clear()
            return False
        ref = self.front_ref(lidar_pts)
        if ref is None:
            self.hist.clear()
            return False
        if self.hist:
            t0, v0, r0 = self.hist[-1]
            if abs(ref - r0) > v0 * (now - t0) * 3 + 60:  # 다른 물체로 바뀜
                self.hist.clear()
        self.hist.append((now, v, ref))
        while self.hist and now - self.hist[0][0] > self.window_s:
            self.hist.popleft()
        if len(self.hist) < 5 or now - self.hist[0][0] < self.window_s * 0.9:
            return False
        travel = sum(self.hist[i][1] * (self.hist[i][0] - self.hist[i - 1][0]) for i in range(1, len(self.hist)))
        if travel < self.min_travel:
            return False
        return (self.hist[0][2] - self.hist[-1][2]) < 0.3 * travel


class Mission:
    def __init__(self, cfg, autostart=False, comm_watch=False):
        self.cfg = cfg
        mc, cc, rc = getattr(cfg, "mission", None), getattr(cfg, "comm", None), getattr(cfg, "recovery", None)
        self.auto_max = _get(mc, "auto_max_distance_mm", 6000)
        self.arrive_mm = _get(mc, "arrive_mm", 200)
        self.man_v = _get(mc, "manual_max_speed", 200)
        self.man_w = _get(mc, "manual_max_turn", 1.0)
        self.man_timeout = _get(mc, "manual_timeout_s", 0.6)
        # 속도 단계 1~10: 자율주행·복귀·복구·수동 모든 명령에 곱함 (10 = 설정값 그대로)
        self.speed_levels = 10
        self.speed_level = int(min(10, max(1, _get(mc, "speed_level", 5))))
        self.comm_stop_s = _get(cc, "stop_s", 1.5)
        self.comm_return_s = _get(cc, "return_s", 10.0)
        self.resume_on_reconnect = _get(cc, "resume_on_reconnect", True)
        self.blocked_s = _get(rc, "blocked_s", 8.0)
        self.back_speed = _get(rc, "back_speed", 80)
        self.back_s = _get(rc, "back_s", 1.5)
        self.turn_deg = _get(rc, "turn_deg", 70)
        self.max_attempts = _get(rc, "max_attempts", 3)
        self.attempt_window = _get(rc, "attempt_window_s", 60)
        self.sensor_lost_s = _get(getattr(cfg, "sensors", None), "lost_s", 1.0)
        self.half_l = cfg.robot.length_mm / 2
        self.half_w = cfg.robot.width_mm / 2 + cfg.safety.side_margin_mm
        self.stuck = StuckDetector(_get(rc, "stuck_window_s", 3.0), _get(rc, "stuck_min_travel_mm", 150),
                                   half_w=cfg.robot.width_mm / 2, front_x=self.half_l)

        self.mode = IDLE
        self.planner = Planner(cfg)
        # gate.enabled: AUTO 를 '색 + 라이다 AND 게이트 → 왼쪽 60 / 오른쪽 120' 규칙으로 (planner 대신)
        self.gate_on = bool(getattr(getattr(cfg, "gate", None), "enabled", False))
        self.gate = None
        # 복귀 = 왔던 경로 되짚기 (retrace.enabled). 자율주행 중 지나간 점을 기록해 뒀다가 180° 돌아서 거꾸로 따라감
        rt = getattr(cfg, "retrace", None)
        self.retrace_on = bool(getattr(rt, "enabled", False))
        self.retrace_level = bool(getattr(rt, "level_on", True))   # 복귀 시작할 때 수평 유지 켜기 (lv on)
        self.path = []          # 자율주행 때 지나간 점 (world, mm)
        self.retrace = None
        self.ocr_out = []       # OpenCR 에 보낼 줄 (메인 루프가 backend.opencr_text 로 보냄)
        self.home = None
        self.pose = (0.0, 0.0, 0.0)
        self.trail = deque(maxlen=4000)
        self.events = deque(maxlen=80)
        self.cmds = queue.Queue()
        self.manual = (0.0, 0.0, -math.inf)   # v, w, 받은 시각(벽시계)
        self.comm_watch = comm_watch
        self.comm_ever = False
        self.last_hb = -math.inf
        self.comm_lost = False
        self.hold = {}                        # 이유 키 → 설명
        self.recover = None                   # 진행 중인 복구 동작 [(종류, 끝 시각, v, w), ...]
        self.recover_reason = ""
        self.attempts = deque()
        self.escape_since = None
        self.sensor_ok = {}
        self.wheel_mask = 0
        self.last_cmd = Command(0, 0, MODE_STOP, IDLE)
        self.started_t = None
        if autostart:
            self._pending_autostart = True
        else:
            self._pending_autostart = False
        self.log("info", "준비 완료 — 대기 중" if not autostart else "자율주행 시작 (자동)")

    # ------------------------------------------------------------------ 외부(UI) 입력
    def log(self, level, msg):
        self.events.append({"time": time.strftime("%H:%M:%S"), "level": level, "msg": msg})

    def heartbeat(self):
        """노트북 UI가 살아 있다는 신호 (웹 서버 스레드에서 호출)."""
        self.last_hb = time.monotonic()
        self.comm_ever = True

    def submit(self, cmd: dict):
        """UI 명령 (웹 서버 스레드에서 호출). 실제 처리는 제어 루프에서."""
        self.heartbeat()
        self.cmds.put(cmd)

    def comm_age(self):
        return time.monotonic() - self.last_hb if self.comm_ever else math.inf

    # ------------------------------------------------------------------ 모드 전환
    def _set_mode(self, mode, msg=None, level="info"):
        if mode != self.mode:
            self.mode = mode
            self.recover = None
            self.hold.clear()
            self.stuck.reset()
            self.escape_since = None
            if mode in (AUTO, RETURN):
                self.planner = Planner(self.cfg)
            self.gate = GateNav(self.cfg) if (mode == AUTO and self.gate_on) else None
            self.retrace = None
            if mode == RETURN and self.retrace_on and len(self.path) >= 2 and self.home is not None:
                self.retrace = Retrace(self.cfg, self.path, self.home)
                if self.retrace_level:
                    self.ocr_out.append("lv on")
                    self.log("info", "복귀: 수평 유지 ON")
        if msg:
            self.log(level, msg)

    @property
    def speed_factor(self):
        return self.speed_level / self.speed_levels

    def _scale(self, cmd):
        """속도 단계 적용. 회전은 너무 느려지면 제자리 회전이 안 되니 최소 30% 는 유지."""
        f = self.speed_factor
        cmd.v *= f
        cmd.w *= max(f, 0.3)
        return cmd

    def _handle(self, c, st):
        name = c.get("cmd")
        if name == "speed":   # 비상 정지 중에도 바꿀 수 있음
            lv = int(min(self.speed_levels, max(1, int(c.get("level", self.speed_level)))))
            if lv != self.speed_level:
                self.speed_level = lv
                self.log("info", f"속도 {lv}단계 (최고 {self.cfg.motion.cruise_speed * self.speed_factor:.0f}mm/s)")
            return
        x, y, yaw = self.pose
        if name == "estop":
            self._set_mode(ESTOP, "비상 정지", "error")
        elif name == "reset":
            if self.mode == ESTOP:
                self._set_mode(IDLE, "비상 정지 해제 → 대기")
            self.attempts.clear()
        elif self.mode == ESTOP:
            if name != "manual":
                self.log("warn", "비상 정지 중 — 먼저 '해제'를 누르세요")
        elif name == "stop":
            self._set_mode(IDLE, "정지 → 대기")
        elif name == "start":
            if bin(self.wheel_mask & 0xF).count("1") >= 2:
                self.log("error", "바퀴 2개 이상 고장 — 자율주행을 시작할 수 없음")
                return
            if self.home is None:
                self.home = (x, y)
                self.path = [(x, y)]
                self.log("info", "현재 위치를 출발점으로 저장")
            self._set_mode(AUTO, "자율주행 시작")
            self.planner.goal_yaw = st.yaw_rad
            self.started_t = None
        elif name == "return":
            if self.home is None:
                self.log("warn", "출발점이 없음 — 먼저 '자율주행 시작' 또는 '출발점 지정'")
                return
            self._set_mode(RETURN, f"출발점 복귀 시작 (남은 거리 {self.dist_home():.0f}mm)")
        elif name == "set_home":
            self.home = (x, y)
            self.path = [(x, y)]
            self.trail.clear()
            self.log("info", "현재 위치를 출발점으로 지정")
        elif name == "manual":
            v = float(np.clip(c.get("v", 0.0), -1, 1)) * self.man_v
            w = float(np.clip(c.get("w", 0.0), -1, 1)) * self.man_w
            self.manual = (v, w, time.monotonic())
            if self.mode != MANUAL and (v or w):
                self._set_mode(MANUAL, "수동 조종으로 전환")
        elif name == "manual_release":
            self.manual = (0.0, 0.0, -math.inf)

    def dist_home(self):
        if self.home is None:
            return math.nan
        return math.hypot(self.home[0] - self.pose[0], self.home[1] - self.pose[1])

    # ------------------------------------------------------------------ 상태 감시
    def _watch_wheels(self, st):
        mask = st.fault_mask & 0xF
        if mask != self.wheel_mask:
            new = mask & ~self.wheel_mask
            for i in range(4):
                if new >> i & 1:
                    self.log("warn", f"바퀴 고장: {WHEELS[i]} → 속도 {self.cfg.motion.fault_speed}mm/s 제한, 턱 넘기 금지")
            if self.wheel_mask and not mask:
                self.log("info", "바퀴 고장 해제")
            self.wheel_mask = mask
        n = bin(mask).count("1")
        if n >= 2 and self.mode in (AUTO, RETURN, MANUAL):
            self._set_mode(IDLE, f"바퀴 {n}개 고장 — 주행 중지 (3점 지지로 정지 유지)", "error")

    def _watch_sensors(self, health):
        for name, h in health.items():
            if not h.get("enabled", True):
                continue
            ok = h.get("age", math.inf) < self.sensor_lost_s
            prev = self.sensor_ok.get(name)
            if prev is None and not ok:
                self.log("warn", f"{SENSOR_LABEL.get(name, name)} 연결 대기 중")
            elif prev and not ok:
                self.log("warn", f"{SENSOR_LABEL.get(name, name)} 끊김 — 재연결 시도 중")
            elif prev is False and ok:
                self.log("info", f"{SENSOR_LABEL.get(name, name)} 연결됨")
            self.sensor_ok[name] = ok

        def bad(n):
            return n in health and health[n].get("enabled", True) and not self.sensor_ok.get(n, False)

        # 라이다 없음 → 감속 / ToF 없음 → 높이 확인 불가라 턱 넘기 금지
        self.planner.speed_limit = self.cfg.motion.slow_speed if bad("lidar") else None
        # ToF 를 안 쓰면(센서 두 개 모드) 라이다가 높이 기준 → 라이다가 끊기면 턱 넘기 금지
        tof_on = "tof" in health and health["tof"].get("enabled", True)
        self.planner.climb_allowed = not bad("tof") if tof_on else not bad("lidar")
        lidar_or_off = bad("lidar") or "lidar" not in health or not health["lidar"].get("enabled", True)
        cam_or_off = bad("camera") or "camera" not in health or not health["camera"].get("enabled", True)
        if lidar_or_off and cam_or_off and health:
            self.hold["sensor"] = "라이다·웹캠 모두 없음"
        else:
            self.hold.pop("sensor", None)

    def _watch_comm(self):
        if not (self.comm_watch and self.comm_ever):
            return
        age = self.comm_age()
        lost = age > self.comm_stop_s
        if lost and not self.comm_lost:
            self.comm_lost = True
            self.log("warn", f"노트북 통신 끊김 ({age:.1f}초)")
        elif not lost and self.comm_lost:
            self.comm_lost = False
            self.log("info", "노트북 통신 복구")
        if self.mode == MANUAL and lost:
            self._set_mode(IDLE, "통신 끊김 — 수동 조종 중지", "warn")
        elif self.mode == AUTO:
            if lost and age > self.comm_return_s and self.home is not None:
                self._set_mode(RETURN, f"통신이 {self.comm_return_s:.0f}초 넘게 끊김 → 출발점으로 자동 복귀", "warn")
            elif lost:
                self.hold["comm"] = "통신 끊김"
            elif "comm" in self.hold:
                del self.hold["comm"]
                if not self.resume_on_reconnect:
                    self._set_mode(IDLE, "통신 복구 — 대기 (재개하려면 시작)")
                else:
                    self.log("info", "통신 복구 → 자율주행 재개")
        else:
            self.hold.pop("comm", None)

    # ------------------------------------------------------------------ 복구 동작
    def _rear_clear(self, pts):
        if pts is None or len(pts) == 0:
            return True
        sel = (pts[:, 0] < -self.half_l) & (pts[:, 0] > -self.half_l - 250) & (np.abs(pts[:, 1]) < self.half_w)
        return not sel.any()

    def _start_recover(self, why, now, all_pts, lidar_pts):
        while self.attempts and now - self.attempts[0] > self.attempt_window:
            self.attempts.popleft()
        self.attempts.append(now)
        if len(self.attempts) > self.max_attempts:
            self._set_mode(IDLE, f"복구 {self.max_attempts}회 실패 ({why}) — 수동 조종으로 빼주세요", "error")
            return
        side = self.planner._escape_side(all_pts)
        turn_w = 0.8 * side
        steps = []
        if self._rear_clear(lidar_pts):
            steps.append(("후진", now + self.back_s, -self.back_speed, 0.0))
        steps.append(("회전", (steps[-1][1] if steps else now) + math.radians(self.turn_deg) / abs(turn_w), 0.0, turn_w))
        self.recover = steps
        self.recover_reason = why
        self.stuck.reset()
        self.escape_since = None
        self.log("warn", f"{why} → 복구 {len(self.attempts)}/{self.max_attempts}: "
                         + " → ".join(s[0] for s in steps) + " 후 재시도")

    def _run_recover(self, now):
        while self.recover and now >= self.recover[0][1]:
            self.recover.pop(0)
        if not self.recover:
            self.recover = None
            self.planner = Planner(self.cfg) if self.mode == RETURN else self._fresh_auto_planner()
            self.log("info", "복구 동작 완료 → 다시 진행")
            return None
        kind, _, v, w = self.recover[0]
        return Command(v, w, MODE_NORMAL, "RECOVER", note=f"복구: {kind} ({self.recover_reason})")

    def _fresh_auto_planner(self):
        p = Planner(self.cfg)
        p.goal_yaw = self.planner.goal_yaw
        return p

    # ------------------------------------------------------------------ 한 주기
    def step(self, scene, st, health, opencr_alive, pose, lidar_pts, now, stationary=False) -> Command:
        self.pose = pose
        if self._pending_autostart:
            self._pending_autostart = False
            self._handle({"cmd": "start"}, st)
        while True:
            try:
                c = self.cmds.get_nowait()
            except queue.Empty:
                break
            self._handle(c, st)

        x, y, _ = pose
        if not self.trail or math.hypot(x - self.trail[-1][0], y - self.trail[-1][1]) > 50:
            self.trail.append((x, y))
        if self.mode == AUTO and (not self.path or math.hypot(x - self.path[-1][0], y - self.path[-1][1]) > 50):
            self.path.append((x, y))       # 복귀 때 되짚을 경로

        self._watch_wheels(st)
        self._watch_sensors(health)
        if opencr_alive:
            if self.hold.pop("opencr", None):
                self.log("info", "OpenCR 응답 복구")
        elif self.mode in (AUTO, RETURN) and "opencr" not in self.hold:
            self.hold["opencr"] = "OpenCR 응답 없음"
            self.log("warn", "OpenCR 응답 없음 — 정지 후 재연결 대기")
        self._watch_comm()

        cmd = self._decide(scene, st, now, lidar_pts, stationary, opencr_alive)
        self.last_cmd = cmd
        return cmd

    def _decide(self, scene, st, now, lidar_pts, stationary, opencr_alive):
        mode = self.mode
        if mode == ESTOP:
            return Command(0, 0, MODE_STOP, ESTOP, note="비상 정지")
        if mode == IDLE:
            return Command(0, 0, MODE_STOP, IDLE, note="대기")
        if mode == MANUAL:
            if not opencr_alive:
                return Command(0, 0, MODE_STOP, MANUAL, note="OpenCR 응답 없음")
            v, w, stamp = self.manual
            if time.monotonic() - stamp > self.man_timeout:
                return Command(0, 0, MODE_NORMAL, MANUAL, note="입력 대기")
            note = "수동 조종"
            if v > 0 and scene.front_tall_mm < self.cfg.safety.stop_distance_mm:
                v, note = 0.0, "앞에 장애물 — 전진 막음"
            if self.wheel_mask:
                v = float(np.clip(v, -self.cfg.motion.fault_speed, self.cfg.motion.fault_speed))
            return self._scale(Command(v, w, MODE_NORMAL, MANUAL, note=note))

        # ---- AUTO / RETURN ----
        if self.hold:
            self.stuck.reset()
            return Command(0, 0, MODE_STOP, "HOLD", note="일시 정지: " + ", ".join(self.hold.values()))
        if self.recover:
            cmd = self._run_recover(now)
            if cmd is not None:
                return self._scale(cmd)

        d_home = self.dist_home()
        if mode == RETURN:
            if d_home < self.arrive_mm:
                self.path = [self.home]        # 다음 배달은 여기서부터 새로 기록
                self._set_mode(IDLE, f"출발점 도착 (오차 추정 {d_home:.0f}mm)")
                return Command(0, 0, MODE_STOP, IDLE, note="출발점 도착")
            if self.retrace is not None:
                r = self.retrace
                cmd = r.step(self.pose, lidar_pts, now)
                for lv, msg in r.events:
                    self.log(lv, msg)
                r.events.clear()
                if cmd.state == "RET_FAIL":
                    self._set_mode(IDLE, "복귀 멈춤 → 대기 (로그 확인)", "warn")
                cmd.v *= self.speed_factor          # 직진 속도만 단계 적용
                return cmd
            x, y, _ = self.pose
            self.planner.goal_yaw = math.atan2(self.home[1] - y, self.home[0] - x)
        elif mode == AUTO and self.auto_max and d_home > self.auto_max:
            self._set_mode(IDLE, f"자율주행 최대 거리 {self.auto_max / 1000:.1f}m 도달 → 정지")
            return Command(0, 0, MODE_STOP, IDLE, note="최대 거리 도달")

        if mode == AUTO and self.gate is not None:
            g = self.gate
            cmd = g.step(lidar_pts if lidar_pts is not None else np.zeros((0, 2)), scene.color_pts, st.yaw_rad, now)
            for lv, msg in g.events:
                self.log(lv, msg)
            g.events.clear()
            if cmd.state == "GATE_FAIL":
                self._set_mode(IDLE, "게이트 회피 멈춤 → 대기 (로그 확인)", "warn")
            cmd.v *= self.speed_factor          # 직진 속도만 단계 적용 (회전은 그대로: 느리면 스키드 회전이 안 됨)
            return cmd

        cmd = self._scale(self.planner.step(scene, st, now))   # 끼임 감지보다 먼저 (실제 명령 속도로 판단)
        if mode == RETURN and cmd.v > 0:
            cmd.v = min(cmd.v, max(self.cfg.motion.slow_speed * 0.5, d_home * 0.8))

        # ---- 막힘: 빈 방향을 못 찾고 제자리 회전만 오래 지속 ----
        if cmd.state == ESCAPE:
            self.escape_since = now if self.escape_since is None else self.escape_since
            if now - self.escape_since > self.blocked_s:
                self._start_recover(f"{self.blocked_s:.0f}초째 길을 못 찾음(막힘)", now, scene.all_pts, lidar_pts)
                return Command(0, 0, MODE_NORMAL, "RECOVER", note="복구 준비")
        else:
            self.escape_since = None
        # ---- 끼임: 전진 명령인데 정면 장애물까지 거리가 안 줄어듦 ----
        if not stationary and self.stuck.update(now, cmd.v, cmd.w, lidar_pts, st.yaw_rad):
            self._start_recover("명령대로 안 움직임(끼임)", now, scene.all_pts, lidar_pts)
            return Command(0, 0, MODE_NORMAL, "RECOVER", note="복구 준비")
        return cmd

    # ------------------------------------------------------------------ 표시용
    @property
    def display_state(self):
        if self.mode in (AUTO, RETURN):
            if self.hold:
                return "HOLD", "일시 정지"
            if self.recover:
                return "RECOVER", "복구 중"
        return self.mode, MODE_LABEL[self.mode]
