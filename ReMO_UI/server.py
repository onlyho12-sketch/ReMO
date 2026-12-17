#!/usr/bin/env python3
"""
ReMO_UI 웹 서버 — 폰(또는 노트북) 브라우저로 로봇 수동 조종 + 상태 보기.
파이썬 표준 라이브러리 + pyserial 만 씀.

    python3 server.py              # 파이 5 에서: OpenCR 자동 연결
    python3 server.py --sim        # 노트북에서: 가짜 OpenCR 로 UI 만 시험 (Windows 도 됨)
    python3 server.py --port 8080 --serial /dev/ttyACM0

  GET  /              폰 화면 (web/index.html)
  GET  /api/info      고정 정보 (시뮬레이션 여부, 한계값)
  GET  /api/stream    상태 스트림 (Server-Sent Events, 초당 5회)
  POST /api/cmd       명령 (JSON) — 아래 command() 참고

안전
 - 조이스틱 명령(drive)이 0.5초 안 오면 파이가 0 을 보냄 (폰 와이파이 끊김 대비)
 - 파이 프로그램이 죽으면 OpenCR 워치독(0.5초)이 정지
 - 비상 정지(estop): 구동 0 + 수평유지 끔. '해제' 전까지 주행 명령 거부. 편심은 지금 자세 유지
 - 비밀번호 없음: 같은 와이파이의 누구나 조종 가능 -> 시연은 폰 핫스팟 같은 전용망에서
"""

from __future__ import annotations

import argparse
import json
import logging
import socket
import threading
import time
from collections import deque
from dataclasses import asdict
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

HERE = Path(__file__).resolve().parent
WEB_DIR = HERE / "web"
STATIC_TYPES = {
    ".html": "text/html; charset=utf-8", ".js": "text/javascript; charset=utf-8",
    ".json": "application/json; charset=utf-8", ".bin": "application/octet-stream",
    ".txt": "text/plain; charset=utf-8", ".css": "text/css; charset=utf-8",
    ".png": "image/png", ".svg": "image/svg+xml",
}

# 한계값 (펌웨어와 맞춤)
PITCH_MAX, ROLL_MAX = 12.0, 11.0          # 자세 명령 (deg) — 펌웨어가 넘으면 잘라냄
ECC_MIN, ECC_MAX = -20.0, 170.0           # 편심 허용 창 (팀원 ecc5: -20 ~ 170)
TURN_GAIN = 0.7                           # 조이스틱 좌우를 회전 PWM 으로 바꿀 때 비율
DRIVE_RAW = ("f", "b", "s", "a", "d", "aa", "dd")   # raw 로 오면 거부할 구동 명령 (파이가 0.1초마다 lr 로 덮어써서 의미 없음)
DRIVE_RAW_PREFIX = ("m ", "v ", "lr ")

log = logging.getLogger("remo.ui")


def static_file(url_path: str):
    """web/ 안 파일만 돌려줌 (../ 차단)"""
    try:
        f = (WEB_DIR / url_path.lstrip("/")).resolve()
        f.relative_to(WEB_DIR)
    except (ValueError, OSError):
        return None
    if f.suffix not in STATIC_TYPES or not f.is_file():
        return None
    return f


def local_addresses():
    ips = set()
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.connect(("10.255.255.255", 1))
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


def _num(c, key, lo, hi, default=None):
    v = c.get(key, default)
    if v is None:
        raise ValueError(f"{key} 값이 없음")
    v = float(v)
    if v != v:
        raise ValueError(f"{key} 값이 숫자가 아님")
    return max(lo, min(hi, v))


class UIServer:
    def __init__(self, link, port=8000, sim=False):
        self.link = link
        self.port = port
        self.sim = sim
        self.estop = False
        self.events = deque(maxlen=60)
        self.drive_cmd = {"v": 0.0, "w": 0.0, "scale": 0.6}
        self._cond = threading.Condition()
        self._snap = b"{}"
        self._seq = 0
        self._running = True
        self._httpd = None
        self.clients = 0
        # 링크 콜백 (link.start() 전에 연결해야 첫 메시지부터 받음)
        link.on_line = self._on_line
        link.on_connection = self._on_conn

    # ---------------- 이벤트 ----------------
    def log(self, level: str, msg: str):
        self.events.append({"time": time.strftime("%H:%M:%S"), "level": level, "msg": msg})

    def _on_line(self, line: str):
        if line.startswith("ID,"):
            return
        lvl = "info"
        if line.startswith(("WD,", "ERR,")) or any(k in line for k in ("실패", "에러", "잠금", "응답 없음", "잘림", "창(")):
            lvl = "warn"
        if any(k in line for k in ("과부하", "과열", "전압이상", "전기충격")):
            lvl = "error"
        self.log(lvl, line)

    def _on_conn(self, ok: bool, msg: str):
        self.log("info" if ok else "error", msg)

    # ---------------- 상태 ----------------
    def snapshot(self) -> dict:
        L = self.link
        st = L.status
        age = L.status_age()
        sd = None
        if st is not None:
            sd = asdict(st)
            sd.pop("received_at", None)
        return {
            "t": round(time.monotonic(), 2),
            "link": {"connected": L.connected, "port": L.port_in_use, "fw": L.firmware},
            "status": sd,
            "status_age": None if age is None else round(age, 2),
            "estop": self.estop,
            "drive": self.drive_cmd,
            "events": list(self.events)[-40:],
            "clients": self.clients,
        }

    def info(self) -> dict:
        return {
            "sim": self.sim,
            "model": (WEB_DIR / "model" / "remo.json").is_file(),
            "robot": {"length": 400, "width": 360},     # 임시 모델 치수 (mm)
            "limits": {"pitch": PITCH_MAX, "roll": ROLL_MAX, "ecc_min": ECC_MIN, "ecc_max": ECC_MAX,
                       "height_max": 60},
        }

    def _publisher(self):
        while self._running:
            data = json.dumps(self.snapshot(), ensure_ascii=False, separators=(",", ":")).encode()
            with self._cond:
                self._snap = data
                self._seq += 1
                self._cond.notify_all()
            time.sleep(0.2)

    def wait_snapshot(self, last_seq, timeout=1.0):
        with self._cond:
            if self._seq == last_seq:
                self._cond.wait(timeout)
            return self._seq, self._snap

    # ---------------- 명령 ----------------
    def command(self, c: dict) -> dict:
        """
        drive  {v, w, scale}  v,w: -1~1 (조이스틱), scale: 0.1~1 (최대 속도 비율)
        stop | estop | reset
        pose   {pitch, roll}     height {mm | null(auto)}     level {on}
        torque {on}  imu_zero  imu_cal  settings  reboot_ecc  ecc {deg, motor?(1~4)}
        raw    {line}            OpenCR 명령 그대로 (개발자용)
        """
        L = self.link
        name = c.get("cmd")
        if name == "drive":
            if self.estop:
                L.stop_drive()
                return {"ok": False, "error": "비상 정지 중 — 해제 후 조종"}
            v = _num(c, "v", -1, 1, 0)
            w = _num(c, "w", -1, 1, 0)
            k = _num(c, "scale", 0.1, 1.0, 0.6) * 255
            self.drive_cmd = {"v": round(v, 2), "w": round(w, 2), "scale": round(k / 255, 2)}
            L.drive(v * k, w * k * TURN_GAIN)
            return {"ok": True}
        if name == "stop":
            L.stop_drive()
            self.drive_cmd = {**self.drive_cmd, "v": 0.0, "w": 0.0}
            return {"ok": True}
        if name == "estop":
            L.stop_drive()
            L.send("s")
            L.level(False)
            self.estop = True
            self.drive_cmd = {**self.drive_cmd, "v": 0.0, "w": 0.0}
            self.log("error", "비상 정지 (구동 0, 수평유지 끔, 편심은 지금 자세 유지)")
            return {"ok": True}
        if name == "reset":
            self.estop = False
            self.log("info", "비상 정지 해제")
            return {"ok": True}

        if not L.connected:
            return {"ok": False, "error": "OpenCR 연결 안 됨"}

        if name == "pose":
            p = _num(c, "pitch", -PITCH_MAX, PITCH_MAX)
            r = _num(c, "roll", -ROLL_MAX, ROLL_MAX)
            ok = L.pose(p, r)
        elif name == "height":
            mm = c.get("mm")
            ok = L.height(None if mm is None else _num(c, "mm", 0, 60))
        elif name == "level":
            if self.estop and c.get("on"):
                return {"ok": False, "error": "비상 정지 중"}
            ok = L.level(bool(c.get("on")))
        elif name == "torque":
            ok = L.torque(bool(c.get("on")))
        elif name == "imu_zero":
            ok = L.imu_zero()
        elif name == "imu_cal":
            if abs(self.drive_cmd.get("v", 0)) > 0.01 or abs(self.drive_cmd.get("w", 0)) > 0.01:
                return {"ok": False, "error": "주행 중엔 안 됨 — 정지한 뒤 평지에서"}
            ok = L.imu_cal()
        elif name == "settings":
            ok = L.show_settings()
        elif name == "reboot_ecc":
            ok = L.reboot_ecc()
        elif name == "ecc":
            deg = _num(c, "deg", ECC_MIN, ECC_MAX)
            m = c.get("motor")
            ok = L.ecc(deg, None if m in (None, "", 0) else int(m))
        elif name == "raw":
            line = str(c.get("line", "")).strip()
            if not line or len(line) > 40 or "\n" in line:
                return {"ok": False, "error": "명령이 비었거나 너무 김"}
            if line in DRIVE_RAW or line.startswith(DRIVE_RAW_PREFIX) or line.lstrip("-").isdigit():
                return {"ok": False, "error": "구동은 조이스틱으로 (파이가 0.1초마다 덮어씀)"}
            if line in ("hb", "host off", "st", "id"):
                return {"ok": False, "error": "통신용 명령은 파이가 알아서 보냄"}
            ok = L.send(line)
            self.log("info", f"> {line}")
        else:
            return {"ok": False, "error": f"모르는 명령: {name}"}
        return {"ok": bool(ok)} if ok else {"ok": False, "error": "보내기 실패"}

    # ---------------- HTTP ----------------
    def start(self):
        server = self

        class Handler(BaseHTTPRequestHandler):
            protocol_version = "HTTP/1.1"

            def log_message(self, *a):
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
                    self._send(200, (WEB_DIR / "index.html").read_bytes(), STATIC_TYPES[".html"])
                elif path == "/api/info":
                    self._send(200, json.dumps(server.info(), ensure_ascii=False).encode())
                elif path == "/api/stream":
                    self._stream()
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
                    res = server.command(c) if isinstance(c, dict) else {"ok": False, "error": "JSON 객체 아님"}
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
                            self.wfile.write(b": ping\n\n")
                        else:
                            seq = new_seq
                            self.wfile.write(b"data: " + data + b"\n\n")
                        self.wfile.flush()
                except (BrokenPipeError, ConnectionResetError, OSError):
                    pass
                finally:
                    server.clients -= 1

        class Server(ThreadingHTTPServer):
            daemon_threads = True
            allow_reuse_address = True

        try:
            self._httpd = Server(("0.0.0.0", self.port), Handler)
        except OSError as e:
            raise SystemExit(f"{self.port}번 포트를 열 수 없음 ({e}). --port 로 다른 번호를 써")
        threading.Thread(target=self._httpd.serve_forever, daemon=True).start()
        threading.Thread(target=self._publisher, daemon=True).start()
        host = socket.gethostname()
        print("=" * 56)
        print(" 폰 브라우저에서 접속 (같은 와이파이/핫스팟):")
        print(f"   http://{host}.local:{self.port}")
        for ip in local_addresses():
            print(f"   http://{ip}:{self.port}")
        print(f"   (이 컴퓨터에서는 http://localhost:{self.port})")
        print("=" * 56)

    def stop(self):
        self._running = False
        with self._cond:
            self._cond.notify_all()
        if self._httpd:
            self._httpd.shutdown()
            self._httpd.server_close()


def main():
    ap = argparse.ArgumentParser(description="ReMO_UI 웹 서버")
    ap.add_argument("--sim", action="store_true", help="가짜 OpenCR (하드웨어 없이 UI 시험)")
    ap.add_argument("--serial", default=None, help="OpenCR 포트 (기본: 자동 탐색)")
    ap.add_argument("--port", type=int, default=8000, help="웹 포트 (기본 8000)")
    ap.add_argument("-v", "--verbose", action="store_true")
    a = ap.parse_args()
    logging.basicConfig(level=logging.INFO if a.verbose else logging.WARNING,
                        format="%(asctime)s %(levelname)s %(message)s", datefmt="%H:%M:%S")

    if a.sim:
        from sim_link import SimLink
        link = SimLink(vel_timeout=0.5)
    else:
        from remo_link import RemoLink
        link = RemoLink(port=a.serial, vel_timeout=0.5)

    ui = UIServer(link, port=a.port, sim=a.sim)
    link.start()
    ui.start()
    try:
        while True:
            time.sleep(1)
    except KeyboardInterrupt:
        pass
    finally:
        print("정지 보내고 종료")
        link.close()
        ui.stop()


if __name__ == "__main__":
    main()
