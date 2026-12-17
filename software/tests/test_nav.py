import math
import struct

import numpy as np
import pytest

from remo_nav.__main__ import run
from remo_nav.config import load_config
from remo_nav.lidar_ld19 import PKT_LEN, crc8, parse_packet
from remo_nav.opencr_link import checksum, encode_cmd, parse_status
from remo_nav.sim import SimBackend


@pytest.fixture
def cfg():
    """원래 설계(라이다 150mm + ToF 50mm, 턱 넘기 켬)를 시뮬레이션으로 검증.
    config.yaml 기본값(2026-12-04: 센서 두 개, 턱 넘기 끔)과 상관없이 고정."""
    c = load_config()
    c.log.enabled = False
    c.tof.enabled = True
    c.decision.climb_enabled = True
    c.mission.speed_level = 10   # 설계 속도 그대로 (시간 제한 있는 시나리오)
    c.decision.avoid_only_tall = False   # 원래 설계: 보이는 건 다 피하고 ToF 로 높이 확인
    return c


@pytest.fixture
def cfg2():
    """config.yaml 그대로 = 센서 두 개(라이다 + 웹캠), 턱 넘기 끔."""
    c = load_config()
    c.log.enabled = False
    c.mission.speed_level = 10
    return c


@pytest.mark.parametrize("scenario, climbs", [("tall_box", 0), ("low_step", 1), ("mid_box", 0), ("course", 1)])
def test_scenarios_reach_goal_without_collision(cfg, scenario, climbs):
    b = SimBackend(cfg, scenario)
    run(cfg, b, max_time=90, verbose=False)
    assert b.done(), f"{scenario}: 목표 미도달"
    assert b.collisions == 0, f"{scenario}: 충돌 {b.collisions}"
    assert b.climbed == climbs


def test_climb_disabled_when_wheel_fault(cfg):
    """바퀴 고장 시에는 턱을 넘지 않는다 (low_step은 우회도 불가 → 목표 미도달, 충돌 없음)."""
    b = SimBackend(cfg, "low_step")
    orig = b.status

    def faulty():
        st = orig()
        st.fault_mask = 0b0001
        return st

    b.status = faulty
    run(cfg, b, max_time=30, verbose=False)
    assert b.climbed == 0
    assert b.collisions == 0


def _make_packet(start_cdeg, end_cdeg, dists):
    body = struct.pack("<BBHH", 0x54, 0x2C, 3600, start_cdeg)
    for d in dists:
        body += struct.pack("<HB", d, 200)
    body += struct.pack("<HH", end_cdeg, 1234)
    return body + bytes([crc8(body)])


def test_ld19_packet_parse():
    pkt = _make_packet(35000, 900, list(range(100, 1300, 100)))
    assert len(pkt) == PKT_LEN
    start, pts = parse_packet(pkt)
    assert start == 350.0
    assert pts[0][0] == pytest.approx(350.0)
    assert pts[-1][0] == pytest.approx(9.0)  # 0° 넘어감 처리
    assert pts[3][1] == 400
    bad = bytearray(pkt)
    bad[10] ^= 0xFF
    assert parse_packet(bytes(bad)) is None


def test_opencr_protocol_roundtrip():
    assert encode_cmd(150, 0.5, 1).decode().startswith("$CMD,150,500,1*")
    body = "STA,1,2,150,-300,9000,400,0,1200"
    st = parse_status(f"${body}*{checksum(body)}\n")
    assert st.mode == 1 and st.fault_mask == 2
    assert st.pitch_deg == pytest.approx(-3.0)
    assert st.yaw_rad == pytest.approx(math.pi / 2)
    assert st.ultrasonic_mm == [400, 0, 1200]
    assert parse_status(f"${body}*00\n") is None


def test_vision_row_to_ground():
    from remo_nav.vision import row_to_ground_mm

    # 화면 중앙 행 = 광축 → 거리 = h / tan(tilt)
    assert row_to_ground_mm(60, 60, 100, 180, 30) == pytest.approx(180 / math.tan(math.radians(30)))
    assert row_to_ground_mm(0, 60, 100, 180, 30) is None  # 지평선 위


def test_status_optional_encoder_odometry():
    """$STA 끝에 엔코더 누적 거리(odo_mm)를 붙이면 위치 추정에 쓴다 (없어도 동작)."""
    from remo_nav.perception import Perception
    cfg = load_config()
    for body, odo in (("STA,0,0,0,0,0,0,0,0", None), ("STA,0,0,0,0,0,0,0,0,250", 250.0)):
        st = parse_status(f"${body}*{checksum(body)}")
        assert st.odo_mm == odo
    p = Perception(cfg)
    st = parse_status("$STA,0,0,0,0,0,0,0,0,100*" + checksum("STA,0,0,0,0,0,0,0,0,100"))
    p.update([], None, [], st, 999.0, 0.1, 0.0)        # 첫 값은 기준점
    st.odo_mm = 400.0
    p.update([], None, [], st, 999.0, 0.1, 0.1)        # 명령 속도(999)가 아니라 엔코더 300mm만큼
    assert p.odo.x == pytest.approx(300.0)


# ---------------- 센서 두 개 모드 (2026-12-04) ----------------
def test_two_sensor_classify(cfg2):
    from remo_nav.opencr_link import OpenCRStatus
    from remo_nav.perception import LOW, TALL, build_scene
    st = OpenCRStatus()
    front = cfg2.robot.length_mm / 2 + 300
    cam_only = np.array([[front, y] for y in range(-60, 61, 20)], float)
    assert build_scene(cfg2, np.zeros((0, 2)), None, cam_only, st).front_class == LOW   # 카메라만 → 낮은 턱
    assert build_scene(cfg2, cam_only, None, cam_only, st).front_class == TALL           # 라이다도 → 못 넘음


@pytest.mark.parametrize("scenario, climbs", [("tall_box", 0), ("low_step", 1)])
def test_two_sensor_avoid_only_tall(cfg2, scenario, climbs):
    """라이다 기준 모드: 라이다에 잡히는 상자는 돌아가고, 웹캠에만 보이는 낮은 턱은 넘음."""
    b = SimBackend(cfg2, scenario)
    run(cfg2, b, max_time=90, verbose=False)
    assert b.collisions == 0, f"{scenario}: 충돌 {b.collisions}"
    assert b.climbed == climbs
    assert b.done(), f"{scenario}: 목표 미도달"


def test_two_sensor_climb_off_avoids_all(cfg2):
    """턱 넘기를 끄면 낮은 턱도 넘지 않고 부딪히지도 않음."""
    cfg2.decision.climb_enabled = False
    b = SimBackend(cfg2, "low_step")
    run(cfg2, b, max_time=60, verbose=False)
    assert b.collisions == 0 and b.climbed == 0


def test_blue_only_scene():
    """blue 모드: 웹캠 파란 점은 돌아갈 장애물, 멀리 있는 라이다 점(벽 등)은 무시, 가까운 라이다 점만 안전망."""
    import numpy as np
    from remo_nav.config import load_config
    from remo_nav.perception import TALL, CLEAR, Perception
    cfg = load_config()
    cfg.camera.detect = "blue"
    p = Perception(cfg)
    far_wall = np.array([[900.0, y] for y in range(-300, 301, 50)])
    sc = p.update(far_wall, None, np.zeros((0, 2)), None, 0.0, 0.1, 0.0)
    assert sc.front_class == CLEAR and len(sc.tall_pts) == 0
    blue = np.array([[600.0, -40.0], [600.0, 0.0], [600.0, 40.0]])
    sc = p.update(far_wall, None, blue, None, 0.0, 0.1, 0.1)
    assert sc.front_class == TALL and len(sc.tall_pts) >= 3
    p2 = Perception(cfg)
    close = np.array([[cfg.robot.length_mm / 2 + 100.0, 0.0]])
    sc = p2.update(close, None, np.zeros((0, 2)), None, 0.0, 0.1, 0.0)
    assert sc.front_class == TALL                                     # 박기 직전 라이다 점은 봄
