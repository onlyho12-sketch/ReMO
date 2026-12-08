"""실행
  python3 -m remo_nav --web                     실제 로봇 + 노트북 브라우저 UI (Pi에서, 시작은 UI 버튼)
  python3 -m remo_nav                           실제 로봇, 바로 자율주행 (UI 없음)
  python3 -m remo_nav --dry-run --web           OpenCR 없이 센서 + 판단만 (모터 안 움직임)
  python3 -m remo_nav --sim course --web        하드웨어 없이 시뮬레이션 + 브라우저 UI (노트북)
  python3 -m remo_nav --sim course --plot a.png 시뮬레이션 경로 그림
"""
from __future__ import annotations

import argparse
import csv
import math
import signal
import time
from pathlib import Path

import numpy as np

from .config import load_config
from .mission import Mission
from .opencr_link import MODE_STOP, OpenCRStatus
from .perception import Perception


class DryOpenCR:
    """OpenCR 없이 센서·판단만 시험할 때 쓰는 가짜 OpenCR.

    항상 '정상, 수평, 고장 없음' 상태를 돌려주고, 받은 명령은 기억만 한다 (모터는 안 움직임).
    """

    connected = True
    error = ""
    reconnects = 0

    def __init__(self):
        self.last = (0.0, 0.0, MODE_STOP)

    def status(self):
        return OpenCRStatus(stamp=time.monotonic())

    def age(self):
        return 0.0

    def alive(self):
        return True

    def send(self, v, w, mode):
        self.last = (v, w, mode)

    def close(self):
        pass


class RealBackend:
    """실제 센서들을 묶는다. 꺼진 센서는 빈 값을 돌려준다. 끊긴 센서는 각 드라이버가 재연결한다."""

    def __init__(self, cfg, dry_run=False):
        self.cfg = cfg
        self.is_sim = False
        # 드라이런이면 로봇이 실제로 안 움직이므로, 단기 기억·위치를 이동시키지 않는다
        self.stationary = dry_run
        if dry_run:
            self.opencr = DryOpenCR()
        elif str(getattr(cfg.opencr, "protocol", "legacy")).lower() == "ecc5":
            # 지금 펌웨어 remo_drive_ecc5 (ecc5+pi): lr / st 통신 (ReMO_UI 와 같은 remo_link)
            from .ecc5_link import Ecc5Link
            self.opencr = Ecc5Link(cfg.opencr)
        else:
            # 예전 $CMD/$STA 프로토콜 (그 펌웨어는 아직 없음)
            from .opencr_link import OpenCRLink
            self.opencr = OpenCRLink(cfg.opencr)
        self.lidar = self.tof = self.cam = None
        if cfg.lidar.enabled:
            from .lidar_ld19 import LD19Reader
            self.lidar = LD19Reader(cfg.lidar, cfg.robot)
        if cfg.tof.enabled:
            try:
                from .tof import ToFSensor
                self.tof = ToFSensor(cfg.tof)
            except ImportError as e:  # Windows 등 I2C 라이브러리 없음
                print(f"ToF 사용 안 함: {e}")
        if cfg.camera.enabled:
            try:
                from .vision import FloorVision
                self.cam = FloorVision(cfg.camera)
                self.cam.pitch_fn = lambda: self.opencr.status().pitch_deg   # 차체 기울기 보정
            except ImportError as e:
                print(f"웹캠 사용 안 함 (opencv 없음): {e}")
        self._next = time.monotonic()

    def lidar_points(self):
        pts = self.lidar.points() if self.lidar else np.zeros((0, 2))
        return self._floor_filter(pts)

    def _floor_filter(self, pts):
        """차체가 기울면 라이다 스캔면도 기울어 바닥을 찍음 → 그 점을 장애물로 착각하지 않게 버림.

        스캔면 높이  z = h - dx·tan(pitch) - dy·tan(roll)   (pitch + = 앞 숙임, roll + = 왼쪽 내려감)
        z 가 거의 0 이하인 점 = 바닥. 라이다를 낮게(넘을 수 있는 높이에) 달수록 중요함.
        """
        lc = self.cfg.lidar
        if pts.size == 0 or not getattr(lc, "floor_filter", True):
            return pts
        st = self.opencr.status()
        tp, tr = math.tan(math.radians(st.pitch_deg)), math.tan(math.radians(st.roll_deg))
        if abs(tp) < 1e-3 and abs(tr) < 1e-3:
            return pts
        h = float(lc.height_mm)
        z = h - (pts[:, 0] - lc.x_mm) * tp - (pts[:, 1] - lc.y_mm) * tr
        return pts[z > 0.15 * h]

    def tof_mm(self):
        return self.tof.distance_mm() if self.tof else None

    def vision_points(self):
        return self.cam.points() if self.cam else np.zeros((0, 2))

    def camera_debug(self):
        """(축소 영상, 바닥 아님 마스크) — 화면 표시용. 카메라가 없으면 None."""
        frame = self.camera_frame()
        if frame is None:
            return None
        from .vision import obstacle_mask
        return obstacle_mask(frame, self.cfg.camera, self.cam.cv2)

    def camera_frame(self):
        return self.cam.frame() if self.cam else None

    def health(self):
        """센서별 상태: enabled, age(마지막 데이터 이후 초), connected, error, reconnects."""
        out = {}
        for name, dev, enabled in (("lidar", self.lidar, self.cfg.lidar.enabled),
                                   ("camera", self.cam, self.cfg.camera.enabled),
                                   ("tof", self.tof, self.cfg.tof.enabled),
                                   ("opencr", self.opencr, True)):
            if not enabled:
                out[name] = {"enabled": False}
            elif dev is None:
                out[name] = {"enabled": True, "age": math.inf, "connected": False, "error": "드라이버 없음"}
            else:
                out[name] = {"enabled": True, "age": dev.age(), "connected": dev.connected,
                             "error": dev.error, "reconnects": dev.reconnects}
        out["opencr"]["dry_run"] = self.stationary
        return out

    def status(self):
        return self.opencr.status()

    # ---- 자세·편심·IMU (펌웨어 ecc5 텍스트 명령 그대로) — 웹 UI '자세 · 편심' 카드용 ----
    def opencr_text(self, line: str) -> bool:
        link = getattr(self.opencr, "link", None)
        return bool(link and link.send(line))

    def opencr_detail(self):
        link = getattr(self.opencr, "link", None)
        s = getattr(link, "status", None)
        if s is None:
            return None
        return {"fw": link.firmware, "cmd_pitch": round(s.cmd_pitch, 1), "cmd_roll": round(s.cmd_roll, 1),
                "level": s.level_on, "ecc": [None if d is None else round(d, 1) for d in s.ecc_deg],
                "safe": s.ecc_safe, "online": s.ecc_online, "err": s.ecc_error,
                "pwm": [s.cur_l, s.cur_r], "yaw_ok": s.yaw_raw is not None,
                "lines": list(getattr(self.opencr, "lines", []))[-8:]}

    def alive(self):
        return self.opencr.alive()

    def send(self, v, w, mode):
        self.opencr.send(v, w, mode)

    def tick(self, dt):
        self._next += dt
        delay = self._next - time.monotonic()
        if delay < -1.0:  # 크게 밀렸으면 (디버거 등) 일정을 다시 잡는다
            self._next = time.monotonic()
        time.sleep(max(0.0, delay))

    def close(self):
        for dev in (self.lidar, self.tof, self.cam, self.opencr):
            if dev:
                dev.close()


def run(cfg, backend, max_time=None, verbose=True, log_path=None, view=None, view_every=2,
        mission=None, server=None, exit_on_done=True):
    """제어 루프. mission이 없으면 바로 자율주행을 시작하는 미션을 만든다 (UI 없이 실행할 때)."""
    mission = mission or Mission(cfg, autostart=True)
    perception = Perception(cfg)
    last_v = 0.0
    dt = 1.0 / cfg.loop_hz
    t = 0.0
    last_print = -1.0
    writer = None
    stationary = getattr(backend, "stationary", False)
    pub_every = max(1, round(cfg.loop_hz / getattr(getattr(cfg, "web", None), "stream_hz", 5)))
    step = 0
    if log_path:
        Path(log_path).parent.mkdir(parents=True, exist_ok=True)
        f = open(log_path, "w", newline="", encoding="utf-8")
        writer = csv.writer(f)
        writer.writerow(["t", "mission", "state", "v", "w", "mode", "heading_deg", "front_tall", "front_any",
                         "class", "roll", "pitch", "yaw_deg", "fault", "x", "y", "note"])
    stop = {"flag": False}
    try:
        signal.signal(signal.SIGINT, lambda *_: stop.update(flag=True))
    except ValueError:  # 메인 스레드가 아닐 때 (테스트 등)
        pass
    try:
        while not stop["flag"]:
            st = backend.status()
            lidar, tof, vision = backend.lidar_points(), backend.tof_mm(), backend.vision_points()
            scene = perception.update(lidar, tof, vision, st, 0.0 if stationary else last_v, dt, t)
            health = backend.health() if hasattr(backend, "health") else {}
            odo = perception.odo
            cmd = mission.step(scene, st, health, backend.alive(), (odo.x, odo.y, odo.yaw), lidar, t, stationary)
            while mission.ocr_out:                       # 미션이 OpenCR 에 보낼 줄 (복귀 때 lv on 등)
                line = mission.ocr_out.pop(0)
                if hasattr(backend, "opencr_text") and not getattr(backend, "stationary", False):
                    backend.opencr_text(line)
            backend.send(cmd.v, cmd.w, cmd.mode)
            last_v = cmd.v if cmd.mode != MODE_STOP else 0.0
            if writer:
                writer.writerow([f"{t:.2f}", mission.display_state[0], cmd.state, f"{cmd.v:.0f}", f"{cmd.w:.3f}",
                                 cmd.mode, f"{math.degrees(cmd.heading):.0f}", f"{min(scene.front_tall_mm, 9999):.0f}",
                                 f"{min(scene.front_any_mm, 9999):.0f}", scene.front_class,
                                 f"{st.roll_deg:.1f}", f"{st.pitch_deg:.1f}", f"{math.degrees(st.yaw_rad):.1f}",
                                 st.fault_mask, f"{odo.x:.0f}", f"{odo.y:.0f}", cmd.note])
            if verbose and t - last_print >= 0.5:
                print(f"[{t:6.1f}s] {mission.display_state[1]:<6} {cmd.state:<12} v={cmd.v:4.0f} w={cmd.w:+.2f} "
                      f"정면(넘을수없음)={min(scene.front_tall_mm, 9999):4.0f} 정면(전체)={min(scene.front_any_mm, 9999):4.0f} "
                      f"{scene.front_class:<5} {cmd.note}")
                last_print = t
            if server is not None and step % pub_every == 0:
                server.publish(scene=scene, st=st, cmd=cmd, lidar=lidar, vision=vision, tof=tof,
                               health=health, t=t)
            if view is not None and step % view_every == 0:
                cam = backend.camera_debug() if hasattr(backend, "camera_debug") else None
                view.update(lidar, tof, vision, scene, cmd, cam)
                if not view.alive():  # 창을 닫으면 종료
                    break
            step += 1
            backend.tick(dt)
            t += dt
            if exit_on_done and hasattr(backend, "done") and backend.done():
                break
            if max_time is not None and t >= max_time:
                break
    finally:
        backend.send(0, 0, MODE_STOP)
        backend.close()
        if server is not None:
            server.stop()
        if writer:
            f.close()
    return t


def apply_override(cfg, item: str):
    """'lidar.port=COM5' 형식으로 설정 하나를 덮어쓴다. 값은 YAML로 해석 (false → False, 0 → 0)."""
    import yaml

    if "=" not in item:
        raise SystemExit(f"--set 형식 오류: {item!r} (KEY=VALUE)")
    key, val = item.split("=", 1)
    *path, last = key.strip().split(".")
    obj = cfg
    for k in path:
        if not hasattr(obj, k):
            raise SystemExit(f"--set: 설정에 '{k}' 항목이 없습니다 ({key})")
        obj = getattr(obj, k)
    if not hasattr(obj, last):
        raise SystemExit(f"--set: 설정에 '{key}' 항목이 없습니다")
    setattr(obj, last, yaml.safe_load(val))


def main():
    ap = argparse.ArgumentParser(description="ReMO 자율주행 — 넘을 수 있으면 넘고, 못 넘으면 돌아간다")
    ap.add_argument("--config", default=None, help="설정 파일 (기본: software/config.yaml)")
    ap.add_argument("--sim", metavar="SCENARIO", help="시뮬레이션: tall_box | low_step | mid_box | course")
    ap.add_argument("--plot", help="시뮬레이션 경로 그림 저장 경로 (.png)")
    ap.add_argument("--live", action="store_true", help="시연용 애니메이션 창 띄우기 (--sim과 함께)")
    ap.add_argument("--video", help="시연용 애니메이션 동영상 저장 (.mp4 또는 .gif)")
    ap.add_argument("--max-time", type=float, default=None, help="최대 실행 시간 (초)")
    ap.add_argument("--quiet", action="store_true")
    ap.add_argument("--web", action="store_true",
                    help="노트북 브라우저 UI 켜기 (모니터링·명령). 시작은 UI의 '자율주행 시작' 버튼")
    ap.add_argument("--port", type=int, default=None, help="웹 UI 포트 (기본 config web.port = 8000)")
    ap.add_argument("--dry-run", action="store_true",
                    help="OpenCR 없이 실행: 센서·판단만 돌리고 모터 명령은 화면에만 표시")
    ap.add_argument("--view", action="store_true", help="실제 센서 실시간 창 (matplotlib, 로봇에 모니터 연결 시)")
    ap.add_argument("--set", action="append", default=[], metavar="KEY=VALUE",
                    help="설정 덮어쓰기, 여러 번 가능. 예: --set lidar.port=COM5 --set tof.enabled=false")
    args = ap.parse_args()

    cfg = load_config(args.config)
    for item in args.set:
        apply_override(cfg, item)
    log_path = None
    if cfg.log.enabled:
        log_path = Path(cfg.log.dir) / time.strftime("run_%Y%m%d_%H%M%S.csv")

    if args.sim and not args.web and (args.live or args.video):
        from .viz import animate
        sim = animate(cfg, args.sim, live=args.live, video=args.video)
        print(f"목표 도달={sim.done()} · 충돌={sim.collisions} · 턱 넘기={sim.climbed}")
        return

    if args.sim:
        from .sim import SimBackend
        backend = SimBackend(cfg, args.sim)
    else:
        backend = RealBackend(cfg, dry_run=args.dry_run)

    mission = server = None
    if args.web:
        from .server import WebServer
        backend.realtime = True  # 시뮬레이션도 실제 시간 속도로
        mission = Mission(cfg, autostart=False, comm_watch=True)
        server = WebServer(cfg, mission, backend, port=args.port)
        server.start()
    view = None
    if args.view:
        from .live_view import LiveView
        view = LiveView(cfg)

    if args.sim and not args.web:
        t = run(cfg, backend, max_time=args.max_time or 90, verbose=not args.quiet, log_path=log_path)
        print(f"\n시뮬레이션 종료 {t:.1f}s · 목표 도달={backend.done()} · 충돌={backend.collisions} · 턱 넘기={backend.climbed}")
        if args.plot:
            backend.plot(args.plot, f"{args.sim} — {t:.1f}s, 충돌 {backend.collisions}, 턱 넘기 {backend.climbed}")
        return

    kind = "시뮬레이션" if args.sim else ("드라이런 — OpenCR 없음, 모터 안 움직임" if args.dry_run else "실제 주행")
    print(f"ReMO 시작 [{kind}] (Ctrl+C로 종료)")
    run(cfg, backend, max_time=args.max_time, verbose=not args.quiet, log_path=log_path, view=view,
        mission=mission, server=server, exit_on_done=not args.web)


if __name__ == "__main__":
    main()
