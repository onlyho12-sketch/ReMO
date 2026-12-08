"""remo_nav ↔ OpenCR 펌웨어 remo_drive_ecc5 (ecc5+pi / ecc5+pi2) 연결.

예전 opencr_link.OpenCRLink ($CMD/$STA) 와 겉모양이 같아서 나머지 코드는 그대로 쓴다:
    status() / age() / alive() / send(v_mm_s, w_rad_s, mode) / close()
    connected / error / reconnects
속은 ReMO_UI 와 같은 remo_link.RemoLink (lr 왼 오 / st / id / 워치독).

바꾸는 것
  - v(mm/s), w(rad/s, 좌회전 +)  →  좌우 PWM  (opencr.drive 보정값. 엔코더 붙기 전까지는 근사)
  - ST 상태              →  OpenCRStatus (roll/pitch/yaw/고장 마스크)
      yaw: 펌웨어 ecc5+pi2 부터 ST 끝에 IMU yaw 가 옴. 처음 받은 값을 0 으로 잡음.
           없으면(ecc5+pi) 보낸 회전 명령을 적분해서 추정 (부정확: 미끄러짐 반영 안 됨)
      고장: 편심 하드웨어 에러 / 응답 없음 / 안전 잠금(토크 OFF·창 밖) 인 바퀴
  - MODE_CLIMB (턱 넘기)  →  펌웨어에 아직 편심 턱 넘기 순서가 없어서, 지금은
      'climb.drive_s 초 동안 받은 속도(climb_speed)로 저속 주행' 으로 흉내만 냄.
      실제 편심 동작 순서가 정해지면 _climb_* 부분만 바꾸면 됨.
"""
from __future__ import annotations

import logging
import math
import time
from collections import deque

from .opencr_link import MODE_CLIMB, MODE_NORMAL, MODE_STOP, OpenCRStatus
from .remo_link import RemoLink

log = logging.getLogger("remo.ecc5")


def _get(ns, name, default):
    v = getattr(ns, name, default) if ns is not None else default
    return default if v is None else v


def _wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


class Ecc5Link:
    STATUS_HZ = 10.0

    def __init__(self, ocfg):
        d = getattr(ocfg, "drive", None)
        self.max_mm_s = float(_get(d, "max_mm_s", 300.0))      # PWM 255 로 직진할 때 실제 속도
        self.min_pwm = int(_get(d, "min_pwm", 40))              # 바퀴가 겨우 도는 PWM (이 아래는 안 돌아서 건너뜀)
        self.max_pwm = int(_get(d, "max_pwm", 255))             # 안전 상한
        self.track_eff = float(_get(d, "track_eff_mm", 450.0))  # 제자리 회전 보정용 유효 윤거 (미끄러짐 때문에 실제보다 큼)
        self.yaw_sign = float(_get(ocfg, "yaw_sign", 1))
        # 코드 안에서 pitch + = 앞이 숙여짐(코 내려감), roll + = 왼쪽이 내려감. 펌웨어 부호가 반대면 -1
        self.pitch_sign = float(_get(ocfg, "pitch_sign", 1))
        self.roll_sign = float(_get(ocfg, "roll_sign", 1))
        c = getattr(ocfg, "climb", None)
        self.climb_drive_s = float(_get(c, "drive_s", 4.0))

        port = _get(ocfg, "port", None)
        if str(port).lower() in ("", "auto", "none"):
            port = None
        self.reconnects = 0
        self.error = ""
        self.lines = deque(maxlen=50)          # OpenCR 가 보낸 글자 (화면 표시·디버그용)
        self._yaw0 = None
        self._yaw_est = 0.0
        self._last_send = None
        self._climbing = False
        self._climb_until = 0.0
        self.last_pwm = (0, 0)
        self.link = RemoLink(port=port, baud=int(_get(ocfg, "baud", 115200)), rate_hz=10.0,
                             status_hz=self.STATUS_HZ, vel_timeout=0.5,
                             on_line=self._on_line, on_connection=self._on_conn,
                             on_status=self._on_status)
        self.link.start()

    # ---------------- 콜백 ----------------
    def _on_line(self, line: str):
        self.lines.append(line)
        if line.startswith(("WD,", "ERR,", "!!")):
            log.warning("[OpenCR] %s", line)
        else:
            log.info("[OpenCR] %s", line)

    def _on_status(self, st):
        # yaw 0점 = 처음 받은 값 (status() 를 언제 처음 부르든 상관없이)
        if self._yaw0 is None and st.yaw_raw is not None:
            self._yaw0 = st.yaw_raw

    def _on_conn(self, ok: bool, msg: str):
        if ok:
            self.error = ""
        else:
            self.error = msg
            self.reconnects += 1

    # ---------------- OpenCRLink 와 같은 겉모양 ----------------
    @property
    def connected(self) -> bool:
        return self.link.connected

    def age(self) -> float:
        a = self.link.status_age()
        return math.inf if a is None else a

    def alive(self, timeout_s: float = 0.5) -> bool:
        return self.link.connected and self.age() < timeout_s

    def status(self) -> OpenCRStatus:
        s = self.link.status
        if s is None:
            return OpenCRStatus(yaw_rad=self._yaw_est)
        if s.yaw_raw is not None and self._yaw0 is not None:
            yaw = _wrap(math.radians(self.yaw_sign * (s.yaw_raw - self._yaw0)))
        else:
            yaw = self._yaw_est
        fault = 0
        for i in range(4):
            if s.ecc_error[i] or not s.ecc_online[i] or not s.ecc_safe[i]:
                fault |= 1 << i
        mode = MODE_CLIMB if time.monotonic() < self._climb_until else MODE_NORMAL
        return OpenCRStatus(mode=mode, fault_mask=fault,
                            roll_deg=self.roll_sign * (s.roll or 0.0), pitch_deg=self.pitch_sign * (s.pitch or 0.0), yaw_rad=yaw,
                            ultrasonic_mm=[0, 0, 0], stamp=s.received_at, odo_mm=None)

    def wheel_pwm(self, v_mm_s: float, w_rad_s: float):
        """스키드 조향: 왼쪽 = v - w·T/2, 오른쪽 = v + w·T/2 (w + = 좌회전). 한쪽이 넘치면 같은 비율로 줄임."""
        half = self.track_eff / 2
        vl, vr = v_mm_s - w_rad_s * half, v_mm_s + w_rad_s * half
        m = max(abs(vl), abs(vr))
        if m > self.max_mm_s:
            vl, vr = vl * self.max_mm_s / m, vr * self.max_mm_s / m

        def pwm(x):
            if abs(x) < 1.0:
                return 0
            p = self.min_pwm + abs(x) / self.max_mm_s * (255 - self.min_pwm)
            return int(math.copysign(min(round(p), self.max_pwm), x))

        return pwm(vl), pwm(vr)

    def send(self, v_mm_s: float, w_rad_s: float, mode: int):
        now = time.monotonic()
        dt = 0.0 if self._last_send is None else min(now - self._last_send, 0.5)
        self._last_send = now
        if mode == MODE_STOP:
            v_mm_s = w_rad_s = 0.0
        # ---- 턱 넘기 (임시: 저속 주행만) ----
        if mode == MODE_CLIMB:
            if not self._climbing:
                self._climbing = True
                self._climb_until = now + self.climb_drive_s
                log.warning("턱 넘기 시작 (임시: %.1f초 저속 주행, 편심 동작 없음)", self.climb_drive_s)
        else:
            self._climbing = False
            self._climb_until = 0.0
        # yaw 가 안 오는 펌웨어면 명령 회전으로 추정
        if self.link.status is None or self.link.status.yaw_raw is None:
            self._yaw_est = _wrap(self._yaw_est + w_rad_s * dt)
        l, r = self.wheel_pwm(v_mm_s, w_rad_s)
        self.last_pwm = (l, r)
        self.link.set_vel(l, r)

    def close(self):
        self.link.close()
