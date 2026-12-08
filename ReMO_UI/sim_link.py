"""
가짜 OpenCR (ecc5 흉내).  RemoLink 와 똑같이 쓰지만 시리얼 대신 프로그램 안에서 로봇을 흉내냄.
하드웨어 없이 노트북(Windows 포함)에서 UI 를 돌려볼 때:  python server.py --sim

흉내 내는 것
 - lr 왼 오 : 램프(10ms 마다 5) 적용된 PWM
 - t / h / e / lv : 펌웨어와 같은 식으로 편심 각도 계산, 편심은 약 66도/초로 따라감
 - 바닥 기울기가 천천히 바뀜 -> 측정 pitch/roll = 바닥 + 명령 자세. lv on 이면 0 으로 맞춰감
 - on / off / r : 안전 잠금 흉내
 - 워치독 0.5초
상태 줄은 진짜 펌웨어와 같은 'ST,...' 형식으로 만들어 RemoLink 파서를 그대로 거침.
"""

from __future__ import annotations

import math
import threading
import time

from remo_link import RemoLink

ECC_E, WHEELBASE, TRACK = 30.0, 280.0, 300.0
SX, SY = [1, 1, -1, -1], [1, -1, 1, -1]
ECC_MIN, ECC_MAX = -20.0, 170.0
LV_KI, LV_DB = 1.5, 0.5


def pose_to_theta(pitch, roll, auto_h=True, d0=30.0):
    tp, tr = math.tan(math.radians(pitch)), math.tan(math.radians(roll))
    delta = [SX[i] * WHEELBASE / 2 * tp + SY[i] * TRACK / 2 * tr for i in range(4)]
    base = -min(delta) if auto_h else d0
    th, sat = [], False
    for i in range(4):
        d = base + delta[i]
        if d < 0:
            d, sat = 0.0, True
        if d > 2 * ECC_E:
            d, sat = 2 * ECC_E, True
        th.append(math.degrees(math.acos(max(-1.0, min(1.0, 1 - d / ECC_E)))))
    return th, sat


class SimLink(RemoLink):
    def __init__(self, **kw):
        kw.pop("port", None)
        super().__init__(port="sim", **kw)
        self._lock = threading.Lock()
        self.t0 = time.monotonic()
        self.tgt, self.cur = [0, 0], [0, 0]
        self.cmd_p = self.cmd_r = 0.0
        self.auto_h, self.d0 = True, 30.0
        self.lv = False
        self.ecc_goal = [0.0] * 4
        self.ecc_pos = [0.0] * 4
        self.safe = [True] * 4
        self.host = False
        self.last_host = 0.0
        self.imu_off = [0.0, 0.0]

    # 시리얼에 쓰는 대신 여기서 해석
    def _write(self, line: str) -> bool:
        if not self.connected and line != "id":
            return False
        with self._lock:
            self._handle(line.strip())
        return True

    def _say(self, msg: str):
        self._dispatch(msg)

    def _ground(self, t):
        return 4.0 * math.sin(t / 8.0), 3.0 * math.sin(t / 11.0 + 1.0)

    def _measured(self, t):
        gp, gr = self._ground(t)
        # 편심이 실제로 간 만큼의 자세 (명령 자세 대신 편심 각도로 역산하면 복잡하니 근사)
        return gp + self.cmd_p - self.imu_off[0], gr + self.cmd_r - self.imu_off[1]

    def _apply_pose(self, p, r, verbose=True):
        th, sat = pose_to_theta(p, r, self.auto_h, self.d0)
        self.cmd_p, self.cmd_r = p, r
        for i in range(4):
            if self.safe[i]:
                self.ecc_goal[i] = th[i]
        if verbose:
            self._say(f"POSE pitch {p:.1f} roll {r:.1f} -> " + "  ".join(
                f"{n} {th[i]:.1f}" for i, n in enumerate(["FL", "FR", "RL", "RR"]))
                + ("  <- 한계 넘어서 잘림!" if sat else ""))
        return sat

    def _handle(self, s: str):
        now = time.monotonic()
        if self.host:
            self.last_host = now
        if s == "id":
            self._say("ID,ReMO,sim")
        elif s == "hb":
            self.host, self.last_host = True, now
        elif s.startswith("lr "):
            self.host, self.last_host = True, now
            try:
                l, r = (int(x) for x in s.split()[1:3])
                self.tgt = [max(-255, min(255, l)), max(-255, min(255, r))]
            except ValueError:
                self._say("ERR,v 형식")
        elif s == "st":
            pass                                   # 루프에서 주기적으로 보냄
        elif s.startswith("t "):
            self.lv = False
            p = s.split()
            try:
                self._apply_pose(float(p[1]), float(p[2]) if len(p) > 2 else 0.0)
            except (ValueError, IndexError):
                self._say("형식: t pitch roll")
        elif s.startswith("h "):
            a = s[2:].strip()
            if a == "auto":
                self.auto_h = True
            else:
                self.auto_h, self.d0 = False, max(0.0, min(60.0, float(a or 0)))
            self._apply_pose(self.cmd_p, self.cmd_r)
        elif s == "lv on":
            self.lv = True
            self._say("수평 유지 ON (현재 명령 자세에서 시작)")
        elif s == "lv off":
            self.lv = False
            self._say("수평 유지 OFF (지금 자세 유지)")
        elif s == "lz":
            gp, gr = self._ground(now - self.t0)
            self.imu_off = [gp + self.cmd_p, gr + self.cmd_r]
            self._say(f"IMU 0점 저장: pitch off {self.imu_off[0]:.2f} / roll off {self.imu_off[1]:.2f}")
        elif s == "on":
            self.safe = [True] * 4
            self._say("ECC torque ON : FL=OK FR=OK RL=OK RR=OK")
        elif s == "off":
            self.lv = False
            self.safe = [False] * 4
            self._say("ECC torque OFF (손으로 돌릴 수 있음)")
        elif s == "r":
            for n in ["FL", "FR", "RL", "RR"]:
                self._say(f"ECC {n} reboot ... OK")
            self.safe = [True] * 4
        elif s.startswith("e"):
            self.lv = False
            head, _, arg = s.partition(" ")
            try:
                deg = max(ECC_MIN, min(ECC_MAX, float(arg)))
            except ValueError:
                self._say("각도를 숫자로 줘. 예) e 30")
                return
            idx = range(4) if head == "e" else [int(head[1]) - 1] if head[1:] in "1234" and len(head) == 2 else []
            for i in idx:
                if self.safe[i]:
                    self.ecc_goal[i] = deg
                    self._say(f"ECC {['FL','FR','RL','RR'][i]} -> {deg:.1f} deg")
                else:
                    self._say(f"ECC {['FL','FR','RL','RR'][i]} -> 안전 잠금 상태 (토크 OFF / 위치 미확인) -> on 먼저")
        elif s == "host off":
            self.host = False
            self._say("OK,host off (워치독 끔)")
        elif s in ("f", "b", "s") or s.lstrip("-").isdigit():
            v = {"f": 100, "b": -100, "s": 0}.get(s, None)
            v = int(s) if v is None else v
            self.tgt = [v, v]
        elif s in ("p", "i"):
            for i, n in enumerate(["FL", "FR", "RL", "RR"]):
                self._say(f"ECC {n} (ID {i+1}) : {self.ecc_pos[i]:.1f} deg" + ("" if self.safe[i] else "  [잠금: on 필요]"))
        else:
            self.tgt = [0, 0]                       # 진짜 펌웨어처럼 모르는 줄 = 정지

    def _st_line(self, now) -> str:
        t = now - self.t0
        mp, mr = self._measured(t)
        ecc = ",".join(f"{e:.1f}" for e in self.ecc_pos)
        safe = sum(1 << i for i in range(4) if self.safe[i])
        return (f"ST,{int(t*1000)},{self.cur[0]},{self.cur[1]},{self.tgt[0]},{self.tgt[1]},"
                f"{mp:.2f},{mr:.2f},{self.cmd_p:.2f},{self.cmd_r:.2f},{int(self.lv)},"
                f"{ecc},{safe},15,0,{int(self.host)}")

    def _run(self) -> None:
        self.firmware, self.port_in_use = "sim", "가짜 OpenCR"
        self._ser = object()                        # connected 처리용 (실제로 안 씀)
        self._set_connected(True, "가짜 OpenCR 연결됨 (시뮬레이션)")
        self._say("ReMO ready sim")
        next_tx = next_st = next_ramp = next_lv = 0.0
        last = time.monotonic()
        while not self._stop.is_set():
            now = time.monotonic()
            dt, last = now - last, now
            with self._lock:
                if now >= next_tx:                  # RemoLink 처럼 하트비트 겸 v 전송
                    l, r = self._effective_vel(now)
                    self._handle(f"lr {l} {r}")
                    next_tx = now + 1 / self.rate_hz
                if self.host and now - self.last_host > 0.5:
                    if any(self.tgt):
                        self._say("WD,STOP (파이 응답 끊김 -> 정지)")
                    self.tgt = [0, 0]
                    self.last_host = now
                if now >= next_ramp:
                    for k in range(2):
                        d = self.tgt[k] - self.cur[k]
                        self.cur[k] += max(-5, min(5, d))
                    next_ramp = now + 0.01
                if self.lv and now >= next_lv:
                    mp, mr = self._measured(now - self.t0)
                    np_, nr = self.cmd_p, self.cmd_r
                    if abs(mp) > LV_DB:
                        np_ -= LV_KI * mp * 0.05
                    if abs(mr) > LV_DB:
                        nr -= LV_KI * mr * 0.05
                    th, sat = pose_to_theta(np_, nr, self.auto_h, self.d0)
                    if not sat:
                        self.cmd_p, self.cmd_r = np_, nr
                        for i in range(4):
                            if self.safe[i]:
                                self.ecc_goal[i] = th[i]
                    next_lv = now + 0.05
                for i in range(4):                  # 편심이 목표로 따라감 (약 66도/초)
                    if self.safe[i]:
                        d = self.ecc_goal[i] - self.ecc_pos[i]
                        self.ecc_pos[i] += max(-66 * dt, min(66 * dt, d))
                st_due = self.status_hz and now >= next_st
                if st_due:
                    line = self._st_line(now)
                    next_st = now + 1 / self.status_hz
            if st_due:
                self._dispatch(line)
            time.sleep(0.01)
        self._set_connected(False, "가짜 OpenCR 종료")
