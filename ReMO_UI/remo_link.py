"""
ReMO  라즈베리파이 5  <->  OpenCR  시리얼 링크
================================================

OpenCR 펌웨어 remo_drive_ecc5 (ecc5+pi, 팀원 ecc5 + 파이 통신) 와 짝으로 씀.

    from remo_link import RemoLink
    link = RemoLink()            # 포트 자동 탐색 (/dev/opencr -> USB ID -> /dev/ttyACM*)
    link.start()                 # 백그라운드 스레드: 연결 / 재연결 / 하트비트 / 상태 요청
    link.wait_connected(10)
    link.set_vel(80, 80)         # 왼쪽, 오른쪽 (-255 ~ 255)
    link.pose(5, 0)              # 앞으로 5도 숙이기  (= OpenCR 't 5 0')
    print(link.status)           # 최신 상태 (Status)
    link.close()                 # 정지 명령 보내고 종료

안전 동작
 - 이 스레드가 0.1초마다 'lr 왼 오' 를 보냄 = 하트비트.
   파이 프로그램이 죽거나 USB 가 빠지면 OpenCR 워치독(0.5초)이 구동모터를 세움.
 - vel_timeout 을 주면 set_vel 이 그 시간 동안 안 불릴 때 자동으로 0 을 보냄
   (폰 UI 처럼 '계속 명령이 와야 하는' 쪽에서 쓰기. 폰 연결 끊김 대비)
 - 연결/재연결 직후 속도는 항상 0 에서 시작.
"""

from __future__ import annotations

import glob
import logging
import os
import threading
import time
from dataclasses import dataclass, field
from typing import Callable, List, Optional

import serial
from serial.tools import list_ports

log = logging.getLogger("remo")

OPENCR_VID = 0x0483   # OpenCR USB (STM32 가상 COM)
OPENCR_PID = 0x5740
MAX_PWM = 255


# --------------------------------------------------------------------------
#  상태 (OpenCR 'st' 응답 한 줄)
# --------------------------------------------------------------------------
ST_FIELDS = (19, 20)   # 'ST' 포함 콤마로 나눈 개수. 20 = 끝에 yaw 추가된 펌웨어(ecc5+pi2). printStatus() 와 맞출 것


def _f(s: str) -> Optional[float]:
    try:
        v = float(s)
    except ValueError:
        return None
    return None if v != v else v          # nan -> None


def _mask(m: int) -> List[bool]:
    return [bool(m & (1 << i)) for i in range(4)]


@dataclass
class Status:
    ms: int                      # OpenCR millis()
    cur_l: int                   # 지금 나가는 PWM (램프 적용 후)
    cur_r: int
    tgt_l: int                   # 목표 PWM
    tgt_r: int
    pitch: Optional[float]       # IMU 로봇 pitch (deg, 앞 숙임 +)
    roll: Optional[float]        # IMU 로봇 roll  (deg, 왼쪽 내려감 +)
    cmd_pitch: float             # 명령 중인 자세
    cmd_roll: float
    level_on: bool               # 수평 유지 켜짐
    ecc_deg: List[Optional[float]]   # 편심 각도 FL, FR, RL, RR (읽기 실패 = None)
    ecc_safe: List[bool]         # 안전 OK (False = 잠금, 'on' 필요)
    ecc_online: List[bool]       # 응답 있음
    ecc_error: List[bool]        # 하드웨어 에러 (과부하 등 -> 'r')
    host_mode: bool              # OpenCR 워치독 켜짐
    yaw_raw: Optional[float] = None   # IMU yaw raw (deg, ±180). ecc5+pi2 부터. 부호·0점은 쓰는 쪽에서
    received_at: float = field(default_factory=time.monotonic)

    @classmethod
    def parse(cls, line: str) -> Optional["Status"]:
        p = line.strip().split(",")
        if len(p) not in ST_FIELDS or p[0] != "ST":
            return None
        try:
            return cls(
                ms=int(p[1]),
                cur_l=int(p[2]), cur_r=int(p[3]),
                tgt_l=int(p[4]), tgt_r=int(p[5]),
                pitch=_f(p[6]), roll=_f(p[7]),
                cmd_pitch=float(p[8]), cmd_roll=float(p[9]),
                level_on=p[10] == "1",
                ecc_deg=[_f(x) for x in p[11:15]],
                ecc_safe=_mask(int(p[15])),
                ecc_online=_mask(int(p[16])),
                ecc_error=_mask(int(p[17])),
                host_mode=p[18] == "1",
                yaw_raw=_f(p[19]) if len(p) > 19 else None,
            )
        except ValueError:
            return None


# --------------------------------------------------------------------------
#  포트 찾기
# --------------------------------------------------------------------------
def find_port() -> Optional[str]:
    """1) udev 심볼릭 링크 /dev/opencr  2) USB ID 0483:5740  3) 첫 번째 /dev/ttyACM*"""
    if os.path.exists("/dev/opencr"):
        return "/dev/opencr"
    for p in list_ports.comports():
        if p.vid == OPENCR_VID and p.pid == OPENCR_PID:
            return p.device
    acm = sorted(glob.glob("/dev/ttyACM*"))
    return acm[0] if acm else None


def _clamp(v: float) -> int:
    return int(max(-MAX_PWM, min(MAX_PWM, round(v))))


# --------------------------------------------------------------------------
#  링크
# --------------------------------------------------------------------------
class RemoLink:
    def __init__(
        self,
        port: Optional[str] = None,
        baud: int = 115200,
        rate_hz: float = 10.0,
        status_hz: float = 5.0,
        vel_timeout: Optional[float] = None,
        rx_timeout: float = 5.0,
        on_line: Optional[Callable[[str], None]] = None,
        on_status: Optional[Callable[[Status], None]] = None,
        on_connection: Optional[Callable[[bool, str], None]] = None,
    ):
        """
        port        : None 이면 자동 탐색 (재연결 때마다 다시 찾음)
        rate_hz     : 'lr 왼 오' 전송 주기 (= 하트비트). OpenCR 워치독 0.5초보다 충분히 빠르게
        status_hz   : 'st' 요청 주기. 0 이면 안 함 (편심 4개 읽느라 OpenCR 버스를 조금 씀)
        vel_timeout : 초. set_vel 이 이 시간 안 오면 0 으로. None = 마지막 값 유지
        rx_timeout  : 초. 연결 중 이 시간 동안 OpenCR 에서 아무 줄도 안 오면 끊고 재연결
        on_line     : ST 외의 줄(한글 메시지, WD, ERR 등) 콜백. 기본은 로그 출력
        """
        self.port = port
        self.baud = baud
        self.rate_hz = rate_hz
        self.status_hz = status_hz
        self.vel_timeout = vel_timeout
        self.rx_timeout = rx_timeout
        self.on_line = on_line
        self.on_status = on_status
        self.on_connection = on_connection

        self.firmware: Optional[str] = None
        self.port_in_use: Optional[str] = None

        self._ser: Optional[serial.Serial] = None
        self._tx_lock = threading.Lock()
        self._stop = threading.Event()
        self._connected = threading.Event()
        self._thread: Optional[threading.Thread] = None
        self._rxbuf = b""
        self._last_rx = 0.0

        self._vel_lock = threading.Lock()
        self._vel = (0, 0)
        self._vel_t = time.monotonic()

        self._status: Optional[Status] = None

    # ---------------- 수명 ----------------
    def start(self) -> "RemoLink":
        if self._thread and self._thread.is_alive():
            return self
        self._stop.clear()
        self._thread = threading.Thread(target=self._run, name="remo-link", daemon=True)
        self._thread.start()
        return self

    def close(self) -> None:
        """구동 0 보내고 스레드 종료"""
        self.set_vel(0, 0)
        if self.connected:
            self._write("lr 0 0")
            time.sleep(0.05)
        self._stop.set()
        if self._thread:
            self._thread.join(timeout=2)

    def __enter__(self):
        return self.start()

    def __exit__(self, *exc):
        self.close()

    @property
    def connected(self) -> bool:
        return self._connected.is_set()

    def wait_connected(self, timeout: Optional[float] = None) -> bool:
        return self._connected.wait(timeout)

    # ---------------- 상태 ----------------
    @property
    def status(self) -> Optional[Status]:
        return self._status

    def status_age(self) -> Optional[float]:
        s = self._status
        return None if s is None else time.monotonic() - s.received_at

    # ---------------- 명령 ----------------
    def set_vel(self, left: float, right: float) -> None:
        """구동 PWM (-255 ~ 255, 양수 = 전진). 바로 한 번 보내고, 이후 주기적으로 계속 보냄"""
        l, r = _clamp(left), _clamp(right)
        with self._vel_lock:
            self._vel = (l, r)
            self._vel_t = time.monotonic()
        if self.connected:
            self._write(f"lr {l} {r}")

    def drive(self, speed: float, turn: float = 0.0) -> None:
        """speed: 전후 (-255~255), turn: + = 왼쪽으로 돎. 스키드 조향"""
        self.set_vel(speed - turn, speed + turn)

    def stop_drive(self) -> None:
        self.set_vel(0, 0)

    def send(self, cmd: str) -> bool:
        """OpenCR 텍스트 명령 그대로 보냄 (e 30, t 5 0, lv on, on, off, i, r ...)"""
        cmd = cmd.strip()
        if not cmd or "\n" in cmd or "\r" in cmd:
            return False
        return self._write(cmd)

    # 자주 쓰는 것들 (OpenCR 명령 그대로 감싼 것)
    def ecc(self, deg: float, motor: Optional[int] = None) -> bool:
        """편심 각도. motor = None 이면 4개 모두, 1~4 면 그 바퀴만 (1=FL 2=FR 3=RL 4=RR)"""
        if motor is None:
            return self.send(f"e {deg:.1f}")
        if motor not in (1, 2, 3, 4):
            raise ValueError("motor 는 1~4")
        return self.send(f"e{motor} {deg:.1f}")

    def pose(self, pitch: float, roll: float = 0.0) -> bool:
        return self.send(f"t {pitch:.2f} {roll:.2f}")

    def height(self, mm: Optional[float]) -> bool:
        """None = auto(최고 높이), 숫자 = 기준 높이 mm (0~60)"""
        return self.send("h auto" if mm is None else f"h {mm:.0f}")

    def level(self, on: bool) -> bool:
        return self.send("lv on" if on else "lv off")

    def torque(self, on: bool) -> bool:
        return self.send("on" if on else "off")

    def imu_zero(self) -> bool:
        return self.send("lz")

    def imu_cal(self) -> bool:
        """IMU 축·부호 자동 맞추기 (펌웨어 ecc6+, 약 13초, 끝나면 OpenCR에 자동 저장)."""
        return self.send("cal")

    def show_settings(self) -> bool:
        """OpenCR에 저장된 홈·IMU 축·0점 출력 (펌웨어 ecc6+, 결과는 로그 줄로 옴)."""
        return self.send("ee")

    def reboot_ecc(self) -> bool:
        return self.send("r")

    # ---------------- 내부 ----------------
    def _write(self, line: str) -> bool:
        with self._tx_lock:
            ser = self._ser
            if ser is None:
                return False
            try:
                ser.write((line + "\n").encode("utf-8"))
                return True
            except (serial.SerialException, OSError) as e:
                log.warning("쓰기 실패: %s", e)
                return False

    def _set_connected(self, on: bool, msg: str) -> None:
        if on == self.connected:
            return
        (self._connected.set if on else self._connected.clear)()
        log.info("%s", msg)
        if self.on_connection:
            try:
                self.on_connection(on, msg)
            except Exception:
                log.exception("on_connection 콜백 에러")

    def _effective_vel(self, now: float):
        with self._vel_lock:
            if self.vel_timeout is not None and now - self._vel_t > self.vel_timeout:
                self._vel = (0, 0)
            return self._vel

    def _read_lines(self, ser: serial.Serial) -> List[str]:
        data = ser.read(ser.in_waiting or 1)      # timeout 짧게 (0.02초)
        if not data:
            return []
        self._last_rx = time.monotonic()
        self._rxbuf += data
        if len(self._rxbuf) > 8192:               # 줄바꿈 없이 쓰레기만 오면 버림
            self._rxbuf = b""
            return []
        *lines, self._rxbuf = self._rxbuf.split(b"\n")
        return [l.decode("utf-8", "replace").strip() for l in lines if l.strip()]

    def _dispatch(self, line: str) -> None:
        if line.startswith("ST,"):
            st = Status.parse(line)
            if st is None:
                log.debug("ST 파싱 실패: %s", line)
                return
            self._status = st
            if self.on_status:
                try:
                    self.on_status(st)
                except Exception:
                    log.exception("on_status 콜백 에러")
            return
        if line.startswith("WD,"):
            log.warning("OpenCR 워치독: %s", line)
        if self.on_line:
            try:
                self.on_line(line)
            except Exception:
                log.exception("on_line 콜백 에러")
        else:
            log.info("[OpenCR] %s", line)

    def _run(self) -> None:
        while not self._stop.is_set():
            port = self.port or find_port()
            if not port:
                self._set_connected(False, "OpenCR 를 못 찾음 (USB 확인)")
                self._stop.wait(1.0)
                continue
            try:
                ser = serial.Serial(port, self.baud, timeout=0.02, write_timeout=0.5,
                                    exclusive=True)
            except (serial.SerialException, OSError) as e:
                log.warning("%s 열기 실패: %s", port, e)
                self._stop.wait(1.0)
                continue

            try:
                self._session(ser, port)
            except (serial.SerialException, OSError) as e:
                log.warning("연결 끊김: %s", e)
            finally:
                with self._tx_lock:
                    self._ser = None
                try:
                    ser.close()
                except Exception:
                    pass
                with self._vel_lock:              # 다시 붙으면 0 부터
                    self._vel = (0, 0)
                self._set_connected(False, "OpenCR 연결 끊김 -> 재연결 시도")
            self._stop.wait(1.0)

    def _session(self, ser: serial.Serial, port: str) -> None:
        self._rxbuf = b""
        ser.reset_input_buffer()
        with self._tx_lock:
            self._ser = ser

        # 1) 핸드셰이크: 'id' -> 'ID,ReMO,ecc5'. 보드가 막 켜지는 중이면 시간이 좀 걸림
        deadline = time.monotonic() + 6.0
        next_id = 0.0
        self.firmware = None
        while self.firmware is None:
            if self._stop.is_set():
                return
            now = time.monotonic()
            if now > deadline:
                raise serial.SerialException(
                    f"{port}: 'id' 응답 없음 -> OpenCR 펌웨어가 ecc5 이상인지 확인")
            if now >= next_id:
                self._write("id")
                next_id = now + 0.5
            for line in self._read_lines(ser):
                if line.startswith("ID,"):
                    parts = line.split(",")
                    self.firmware = parts[2] if len(parts) > 2 else "?"
                else:
                    self._dispatch(line)          # 부팅 메시지 등

        self.port_in_use = port
        with self._vel_lock:
            self._vel = (0, 0)
            self._vel_t = time.monotonic()
        self._last_rx = time.monotonic()
        self._set_connected(True, f"OpenCR 연결됨 ({port}, 펌웨어 {self.firmware})")

        # 2) 메인 루프: v 전송(하트비트) + st 요청 + 수신 처리
        tx_period = 1.0 / self.rate_hz
        st_period = 1.0 / self.status_hz if self.status_hz else None
        next_tx = next_st = 0.0
        while not self._stop.is_set():
            now = time.monotonic()
            if now >= next_tx:
                l, r = self._effective_vel(now)
                if not self._write(f"lr {l} {r}"):
                    raise serial.SerialException("쓰기 실패")
                next_tx = now + tx_period
            if st_period and now >= next_st:
                self._write("st")
                next_st = now + st_period
            for line in self._read_lines(ser):
                self._dispatch(line)
            # st 를 요청하는 경우에만 '조용함 = 죽음' 으로 판단 (v 는 응답이 없으니까)
            if st_period and now - self._last_rx > self.rx_timeout:
                raise serial.SerialException(f"{self.rx_timeout:.0f}초 동안 OpenCR 응답 없음")
