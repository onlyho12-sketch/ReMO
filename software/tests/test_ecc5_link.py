"""ecc5_link (remo_nav ↔ 펌웨어 ecc5+pi) 테스트. 가짜 OpenCR(pty)를 써서 리눅스/파이에서만 돌아감."""
import math
import os
import subprocess
import sys
import time
from types import SimpleNamespace

import pytest

pytestmark = pytest.mark.skipif(sys.platform != "linux", reason="pty 가짜 OpenCR 는 리눅스 전용")

from remo_nav.opencr_link import MODE_CLIMB, MODE_NORMAL, MODE_STOP  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
PORT = "/tmp/fake_opencr_nav"


@pytest.fixture
def link():
    p = subprocess.Popen([sys.executable, "-u", os.path.join(HERE, "fake_opencr_pty.py"), PORT],
                         stdout=subprocess.PIPE, text=True)
    assert p.stdout.readline().startswith("READY")
    from remo_nav.ecc5_link import Ecc5Link
    ocfg = SimpleNamespace(port=PORT, baud=115200, yaw_sign=1,
                           drive=SimpleNamespace(max_mm_s=300, min_pwm=40, max_pwm=255, track_eff_mm=450),
                           climb=SimpleNamespace(drive_s=0.6))
    L = Ecc5Link(ocfg)
    assert L.link.wait_connected(5)
    time.sleep(0.5)
    yield L, p
    L.close()
    p.kill()


def test_wheel_pwm_mapping():
    from remo_nav.ecc5_link import Ecc5Link
    L = Ecc5Link.__new__(Ecc5Link)
    L.max_mm_s, L.min_pwm, L.max_pwm, L.track_eff = 300.0, 40, 255, 450.0
    assert L.wheel_pwm(0, 0) == (0, 0)
    assert L.wheel_pwm(300, 0) == (255, 255)
    l, r = L.wheel_pwm(150, 0)
    assert l == r and 40 < l < 255
    l, r = L.wheel_pwm(0, 0.5)              # 제자리 좌회전: 왼쪽 뒤로, 오른쪽 앞으로
    assert l < 0 < r and l == -r
    l, r = L.wheel_pwm(300, 1.0)            # 넘치면 같은 비율로 줄여서 회전 유지
    assert r == 255 and 0 < l < r


def test_status_mapping(link):
    L, _ = link
    st = L.status()
    assert L.alive()
    # 가짜 ST: safe=11(1011) online=13(1101) err=4(0100) → FR(응답X), RL(잠금+에러) 고장 = 0110
    assert st.fault_mask == 0b0110
    assert st.pitch_deg == pytest.approx(1.25) and st.roll_deg == pytest.approx(-0.5)
    assert abs(st.yaw_rad) < 0.05                # 처음 받은 yaw 가 0
    assert st.mode == MODE_NORMAL


def test_send_turn_changes_yaw_and_stop(link):
    L, p = link
    for _ in range(15):                          # 좌회전 1.5초
        L.send(0, 0.8, MODE_NORMAL)
        time.sleep(0.1)
    assert L.last_pwm[0] < 0 < L.last_pwm[1]
    assert L.status().yaw_rad > 0.02             # 좌회전 → yaw 증가 (yaw_sign=1)
    L.send(100, 0, MODE_STOP)                    # STOP 이면 속도 무시
    assert L.last_pwm == (0, 0)


def test_climb_mode_is_reported_then_ends(link):
    L, _ = link
    L.send(80, 0, MODE_CLIMB)
    assert L.status().mode == MODE_CLIMB
    time.sleep(0.8)                              # drive_s = 0.6
    L.send(80, 0, MODE_CLIMB)                    # 계속 보내도 다시 시작하지 않음
    assert L.status().mode == MODE_NORMAL
    L.send(0, 0, MODE_NORMAL)
    L.send(80, 0, MODE_CLIMB)                    # 새 턱이면 다시 시작
    assert L.status().mode == MODE_CLIMB
