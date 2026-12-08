"""노트북 브라우저 UI용 웹 서버 (Python 표준 라이브러리만 사용, 추가 설치 없음).

  GET  /              UI 페이지 (remo_nav/web/index.html)
  GET  /api/stream    상태 스트림 (Server-Sent Events, 초당 5회)
  POST /api/cmd       명령 {"cmd": "start" | "stop" | "estop" | "reset" | "return" | "set_home"
                             | "manual" (v, w: -1~1) | "manual_release" | "hb" | "sim_fault" (name, on)
                             | 자세·편심: "pose" (pitch, roll) | "level" (on) | "height" (mm|null) | "torque" (on)
                               | "reboot_ecc" | "imu_zero" | "imu_cal" | "settings" | "ecc" (deg, motor?) | "raw" (line)}
  GET  /video.mjpg    웹캠 영상 (바닥이 아닌 부분 빨갛게 표시, opencv 필요)
  GET  /app.js, /scene3d.js, /vendor/*, /model/*   화면 파일 (three.js r170, 3D 모델)

Pi와 노트북이 같은 Wi-Fi에 있으면 노트북 브라우저에서 http://<Pi 주소>:8000 으로 접속한다.
주의: 비밀번호가 없으므로 같은 Wi-Fi의 누구나 접속할 수 있다. 시연은 휴대폰 핫스팟 등 전용망에서.
"""
from __future__ import annotations

import json
import math
import socket
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import numpy as np

from .mission import MODE_LABEL, SENSOR_LABEL

WEB_DIR = Path(__file__).resolve().parent / "web"
OCR_CMDS = ("pose", "level", "height", "torque", "reboot_ecc", "imu_zero", "imu_cal", "settings", "ecc", "raw")
STATIC_TYPES = {".js": "text/javascript; charset=utf-8", ".json": "application/json; charset=utf-8",
                ".bin": "application/octet-stream", ".txt": "text/plain; charset=utf-8", ".css": "text/css; charset=utf-8"}


def static_file(url_path: str):
    """web/ 안의 파일만 돌려준다 (../ 로 바깥 파일 접근 차단). 없으면 None."""
    rel = url_path.lstrip("/")
    try:
        f = (WEB_DIR / rel).resolve()
        f.relative_to(WEB_DIR)
    except (ValueError, OSError):
        return None
    if f.suffix not in STATIC_TYPES or not f.is_file():
        return None
    return f


def _world(pts, pose, step=1):
    """로봇 좌표 점 → 월드 좌표 [[x, y], ...] (mm 정수)."""
    pts = np.asarray(pts, float).reshape(-1, 2)[::step]
    if not len(pts):
        return []
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    wx = x + c * pts[:, 0] - s * pts[:, 1]
    wy = y + s * pts[:, 0] + c * pts[:, 1]
    return np.column_stack([wx, wy]).round().astype(int).tolist()


def _num(v, nd=0):
    if v is None or (isinstance(v, float) and not math.isfinite(v)):
        return None
    return round(float(v), nd) if nd else int(round(float(v)))


def local_addresses():
    ips = set()
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.connect(("10.255.255.255", 1))  # 실제로 보내지는 않음, 기본 경로의 내 IP를 알아내는 용도
        ips.add(s.getsockname()[0])
        s.close()
    except OSError:
        pass
    try:
        for info in socket.getaddrinfo(socket.gethostname(), None, socket.AF_INET):
            ips.add(info[4][0])
    except OSError:
        pass
    return sorted(ip for ip in ips if not ip.startswith("127."))


class WebServer:
    def __init__(self, cfg, mission, backend, port=None):
        self.cfg = cfg
        self.mission = mission
        self.backend = backend
        web = getattr(cfg, "web", None)
        self.port = port or getattr(web, "port", 8000)
        self.video_fps = getattr(web, "video_fps", 8)
        self._cond = threading.Condition()
        self._snap = b"{}"
        self._seq = 0
        self._httpd = None
        self._running = True
        self.clients = 0

    # ------------------------------------------------------------------ 상태 만들기
    def publish(self, scene, st, cmd, lidar, vision, tof, health, t):
        m = self.mission
        pose = m.pose
        lidar = np.asarray(lidar, float).reshape(-1, 2)
        step = max(1, len(lidar) // 400)
        trail = list(m.trail)
        if len(trail) > 600:
            trail = trail[:: len(trail) // 600 + 1] + [trail[-1]]
        disp, disp_label = m.display_state
        tof_pt = None
        if tof is not None:
            tof_pt = _world([[self.cfg.tof.x_mm + tof, self.cfg.tof.y_mm]], pose)[0]
        snap = {
            "t": round(t, 2),
            "seq": self._seq + 1,
            "mode": m.mode, "mode_label": MODE_LABEL[m.mode],
            "speed": {"level": m.speed_level, "max": _num(self.cfg.motion.cruise_speed * m.speed_factor)},
            "display": disp, "display_label": disp_label,
            "hold": list(m.hold.values()),
            "recover": m.recover_reason if m.recover else None,
            "attempts": len(m.attempts), "max_attempts": m.max_attempts,
            "cmd": {"v": _num(cmd.v), "w": _num(cmd.w, 2), "state": cmd.state, "note": cmd.note,
                    "heading": _num(math.degrees(cmd.heading)), "climb": cmd.mode == 1},
            "pose": {"x": _num(pose[0]), "y": _num(pose[1]), "yaw": _num(math.degrees(pose[2]), 1)},
            "home": None if m.home is None else [_num(m.home[0]), _num(m.home[1])],
            "dist_home": _num(m.dist_home()),
            "front": {"cls": scene.front_class, "tall": _num(min(scene.front_tall_mm, 99999)),
                      "any": _num(min(scene.front_any_mm, 99999))},
            "imu": {"roll": _num(st.roll_deg, 1), "pitch": _num(st.pitch_deg, 1),
                    "yaw": _num(math.degrees(st.yaw_rad), 1)},
            "ocr": self.backend.opencr_detail() if hasattr(self.backend, "opencr_detail") else None,
            "us": list(st.ultrasonic_mm),
            "wheels": [bool(st.fault_mask >> i & 1) for i in range(4)],
            "health": {k: {"label": SENSOR_LABEL.get(k, k), "enabled": h.get("enabled", True),
                           "ok": h.get("enabled", True) and h.get("age", math.inf) < m.sensor_lost_s,
                           "age": _num(min(h.get("age", math.inf), 999), 1), "error": h.get("error", ""),
                           "reconnects": h.get("reconnects", 0), "dry_run": h.get("dry_run", False)}
                       for k, h in health.items()},
            "comm_age": _num(min(m.comm_age(), 999), 1),
            "lidar": _world(lidar, pose, step),
            "vision": _world(vision, pose),
            "tof": tof_pt,
            "trail": [[_num(a), _num(b)] for a, b in trail],
            "events": list(m.events)[-40:],
            "sim": {"faults": sorted(self.backend.faults)} if getattr(self.backend, "is_sim", False) else None,
        }
        data = json.dumps(snap, ensure_ascii=False, separators=(",", ":")).encode()
        with self._cond:
            self._snap = data
            self._seq += 1
            self._cond.notify_all()

    def wait_snapshot(self, last_seq, timeout=1.0):
        with self._cond:
            if self._seq == last_seq:
                self._cond.wait(timeout)
            return self._seq, self._snap

    def info(self):
        c = self.cfg
        faults = {}
        if getattr(self.backend, "is_sim", False):
            from .sim import SIM_FAULTS
            faults = SIM_FAULTS
        return {
            "robot": {"width": c.robot.width_mm, "length": c.robot.length_mm},
            "sim": getattr(self.backend, "is_sim", False),
            "scenario": getattr(self.backend, "scenario", None),
            "sim_boxes": [[b.x0, b.y0, b.x1, b.y1, b.h, b.name] for b in getattr(self.backend, "boxes", [])],
            "sim_faults": faults,
            "dry_run": getattr(self.backend, "stationary", False),
            "camera": hasattr(self.backend, "camera_frame") and c.camera.enabled,
            "climb_limit": c.robot.climb_limit_mm,
            "lidar_h": c.lidar.height_mm, "tof_h": c.tof.height_mm,
            "model": (WEB_DIR / "model" / "remo.json").is_file(),
            "comm": {"stop_s": self.mission.comm_stop_s, "return_s": self.mission.comm_return_s},
            "manual": {"v": self.mission.man_v, "w": self.mission.man_w},
            "ocr": hasattr(self.backend, "opencr_text") and not getattr(self.backend, "stationary", False),
            "ecc_range": [-20, 170],
        }

    # ------------------------------------------------------------------ 명령
    def command(self, c: dict):
        name = c.get("cmd")
        if name == "hb":
            self.mission.heartbeat()
            return {"ok": True}
        if name == "sim_fault":
            b = self.backend
            if not getattr(b, "is_sim", False):
                return {"ok": False, "error": "시뮬레이션에서만 가능"}
            ok = b.set_fault(str(c.get("name")), bool(c.get("on")))
            self.mission.heartbeat()
            if ok:
                from .sim import SIM_FAULTS
                self.mission.log("info", f"[시뮬레이션] 고장 주입 {'켬' if c.get('on') else '끔'}: {SIM_FAULTS[c['name']]}")
            return {"ok": ok}
        if name in OCR_CMDS:
            return self._ocr(name, c)
        if name not in ("start", "stop", "estop", "reset", "return", "set_home", "manual", "manual_release", "speed"):
            return {"ok": False, "error": f"모르는 명령: {name}"}
        self.mission.submit(c)
        return {"ok": True}

    # ------------------------------------------------------------------ 자세·편심·IMU (OpenCR 텍스트 명령)
    def _ocr(self, name, c):
        b = self.backend
        if not hasattr(b, "opencr_text") or getattr(b, "stationary", False):
            return {"ok": False, "error": "실제 로봇(OpenCR 연결)에서만 됨 — 시뮬레이션·드라이런에선 없음"}

        def num(key, lo, hi):
            v = float(c.get(key))
            if v != v:
                raise ValueError(f"{key} 값이 숫자가 아님")
            return max(lo, min(hi, v))

        if name == "pose":
            line = f"t {num('pitch', -12, 12):.1f} {num('roll', -11, 11):.1f}"
        elif name == "level":
            line = "lv on" if c.get("on") else "lv off"
        elif name == "height":
            line = "h auto" if c.get("mm") is None else f"h {num('mm', 0, 59):.0f}"
        elif name == "torque":
            line = "on" if c.get("on") else "off"
        elif name == "reboot_ecc":
            line = "r"
        elif name == "imu_zero":
            line = "lz"
        elif name == "imu_cal":   # ecc6+ : IMU 축·부호 자동 맞추기 (약 13초, 끝나면 OpenCR에 자동 저장)
            if self.mission.mode in ("AUTO", "RETURN", "MANUAL"):
                return {"ok": False, "error": "주행 중엔 안 됨 — 정지한 뒤 평지에서"}
            line = "cal"
        elif name == "settings":  # ecc6+ : OpenCR에 저장된 홈·IMU 축·0점 보기 (결과는 OpenCR 로그)
            line = "ee"
        elif name == "ecc":
            m = c.get("motor")
            deg = num("deg", -20, 170)
            line = f"e {deg:.1f}" if m in (None, "", 0) else f"e{int(m)} {deg:.1f}"
        else:  # raw
            line = str(c.get("line", "")).strip()
            if not line or len(line) > 40 or "\n" in line:
                return {"ok": False, "error": "명령이 비었거나 너무 김"}
            if line in ("f", "b", "s", "a", "d", "aa", "dd") or line.startswith(("m ", "v ", "lr ")) \
                    or line.lstrip("-").isdigit():
                return {"ok": False, "error": "구동은 '명령' 카드 / 자율주행으로 (파이가 계속 덮어씀)"}
            if line in ("hb", "st", "id", "host off"):
                return {"ok": False, "error": "통신용 명령은 파이가 알아서 보냄"}
        ok = b.opencr_text(line)
        self.mission.log("info", f"OpenCR ← {line}")
        return {"ok": True} if ok else {"ok": False, "error": "OpenCR 연결 안 됨"}

    # ------------------------------------------------------------------ 영상
    def jpeg(self):
        b = self.backend
        if not hasattr(b, "camera_frame"):
            return None
        frame = b.camera_frame()
        if frame is None:
            return None
        import cv2

        from .vision import obstacle_mask
        small, mask = obstacle_mask(frame, self.cfg.camera, cv2)
        h, w = frame.shape[:2]
        big = cv2.resize(mask, (w, h), interpolation=cv2.INTER_NEAREST).astype(bool)
        out = frame.copy()
        out[big] = (out[big] * 0.45 + np.array([30, 30, 230]) * 0.55).astype(np.uint8)   # 장애물로 본 곳 = 빨강
        from .vision import detect_colors
        colors = detect_colors(self.cfg.camera)
        if colors:
            cv2.putText(out, " + ".join(colors).upper() + " ONLY", (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 120, 0), 2)
        else:
            y0 = int(h * (1 - 12 / 120))
            cv2.rectangle(out, (w // 3, y0), (2 * w // 3, h - 1), (0, 220, 255), 2)   # 바닥 색 기준 자리
        ok, buf = cv2.imencode(".jpg", out, [cv2.IMWRITE_JPEG_QUALITY, 70])
        return buf.tobytes() if ok else None

    # ------------------------------------------------------------------ 서버
    def start(self):
        server = self

        class Handler(BaseHTTPRequestHandler):
            protocol_version = "HTTP/1.1"

            def log_message(self, *a):  # 콘솔에 요청 로그 안 찍기
                pass

            def _send(self, code, body: bytes, ctype="application/json; charset=utf-8"):
                self.send_response(code)
                self.send_header("Content-Type", ctype)
                self.send_header("Content-Length", str(len(body)))
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(body)

            def do_GET(self):
                path = self.path.split("?")[0]
                if path in ("/", "/index.html"):
                    self._send(200, (WEB_DIR / "index.html").read_bytes(), "text/html; charset=utf-8")
                elif path == "/api/info":
                    self._send(200, json.dumps(server.info(), ensure_ascii=False).encode())
                elif path == "/api/stream":
                    self._stream()
                elif path == "/video.mjpg":
                    self._video()
                elif (f := static_file(path)) is not None:
                    self._send(200, f.read_bytes(), STATIC_TYPES[f.suffix])
                else:
                    self._send(404, b'{"error":"not found"}')

            def do_POST(self):
                if self.path.split("?")[0] != "/api/cmd":
                    self._send(404, b'{"error":"not found"}')
                    return
                try:
                    n = int(self.headers.get("Content-Length", 0))
                    c = json.loads(self.rfile.read(n) or b"{}")
                    res = server.command(c)
                except (ValueError, KeyError, TypeError) as e:
                    res = {"ok": False, "error": str(e)}
                self._send(200, json.dumps(res, ensure_ascii=False).encode())

            def _stream(self):
                self.send_response(200)
                self.send_header("Content-Type", "text/event-stream; charset=utf-8")
                self.send_header("Cache-Control", "no-store")
                self.send_header("Connection", "close")
                self.end_headers()
                self.close_connection = True
                server.clients += 1
                seq = -1
                try:
                    while server._running:
                        new_seq, data = server.wait_snapshot(seq)
                        if new_seq == seq:
                            self.wfile.write(b": ping\n\n")  # 연결 유지
                        else:
                            seq = new_seq
                            self.wfile.write(b"data: " + data + b"\n\n")
                        self.wfile.flush()
                except (BrokenPipeError, ConnectionResetError, OSError):
                    pass
                finally:
                    server.clients -= 1

            def _video(self):
                if not hasattr(server.backend, "camera_frame") or not server.cfg.camera.enabled:
                    self._send(404, b'{"error":"no camera"}')
                    return
                self.send_response(200)
                self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                self.send_header("Cache-Control", "no-store")
                self.send_header("Connection", "close")
                self.end_headers()
                self.close_connection = True
                period = 1.0 / max(1, server.video_fps)
                try:
                    while server._running:
                        t0 = time.monotonic()
                        jpg = server.jpeg()
                        if jpg:
                            self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: "
                                             + str(len(jpg)).encode() + b"\r\n\r\n" + jpg + b"\r\n")
                            self.wfile.flush()
                        time.sleep(max(0.0, period - (time.monotonic() - t0)))
                except (BrokenPipeError, ConnectionResetError, OSError):
                    pass

        class Server(ThreadingHTTPServer):
            daemon_threads = True
            allow_reuse_address = True

        try:
            self._httpd = Server(("0.0.0.0", self.port), Handler)
        except OSError as e:
            raise SystemExit(f"웹 서버를 {self.port}번 포트로 열 수 없습니다 ({e}). --port 로 다른 번호를 쓰세요")
        threading.Thread(target=self._httpd.serve_forever, daemon=True).start()
        host = socket.gethostname()
        print("=" * 60)
        print(" 노트북 브라우저에서 접속:")
        print(f"   http://{host}.local:{self.port}")
        for ip in local_addresses():
            print(f"   http://{ip}:{self.port}")
        print(f"   (이 컴퓨터에서는 http://localhost:{self.port})")
        print("=" * 60)

    def stop(self):
        self._running = False
        with self._cond:
            self._cond.notify_all()
        if self._httpd:
            self._httpd.shutdown()
            self._httpd.server_close()
