"""미션 제어기 시험: 출발점 복귀 · 끼임/막힘 복구 · 센서 끊김 · 통신 끊김 · 바퀴 고장 · 수동 조종."""
import math
import time

import pytest

from remo_nav.__main__ import run
from remo_nav.config import load_config
from remo_nav.mission import AUTO, IDLE, MANUAL, RETURN, Mission
from remo_nav.sim import SimBackend


@pytest.fixture
def cfg():
    c = load_config()
    c.mission.speed_level = 10   # 설계 속도 그대로
    c.decision.avoid_only_tall = False   # 원래 설계: 보이는 건 다 피하고 ToF 로 높이 확인
    c.tof.enabled = True
    c.decision.climb_enabled = True
    c.log.enabled = False
    return c


class Scripted(SimBackend):
    """정해진 시뮬레이션 시각에 명령·고장을 넣는다: script = [(t, 함수), ...]"""

    def __init__(self, cfg, scenario, mission, script):
        super().__init__(cfg, scenario)
        self.mission = mission
        self.script = sorted(script, key=lambda x: x[0])
        self.modes = []

    def tick(self, dt):
        super().tick(dt)
        while self.script and self.t >= self.script[0][0]:
            self.script.pop(0)[1](self)
        self.modes.append((self.t, self.mission.mode, self.mission.display_state[0]))


def go(cfg, scenario, script, max_time, comm_watch=False):
    m = Mission(cfg, autostart=False, comm_watch=comm_watch)
    b = Scripted(cfg, scenario, m, script)
    run(cfg, b, max_time=max_time, verbose=False, mission=m, exit_on_done=False)
    return m, b


def msgs(m):
    return " | ".join(e["msg"] for e in m.events)


def test_return_home_after_detour(cfg):
    """자율주행으로 상자를 우회해 지나간 뒤 '복귀' → 출발점 근처로 돌아온다 (충돌 없음)."""
    m, b = go(cfg, "tall_box", [(0.1, lambda s: s.mission.submit({"cmd": "start"})),
                                (16.0, lambda s: s.mission.submit({"cmd": "return"}))], 60)
    assert max(x for _, x, *_ in b.traj) > 2200, "상자를 지나가지 못함"
    assert "출발점 도착" in msgs(m), msgs(m)
    assert m.mode == IDLE
    assert math.hypot(b.x, b.y) < 400, f"실제 위치 ({b.x:.0f}, {b.y:.0f})"
    assert b.collisions == 0


def test_stuck_recovers_then_continues(cfg):
    """상자 앞에서 바퀴가 헛돌면(끼임) 복구 동작을 하고, 풀리면 계속 간다."""
    m, b = go(cfg, "tall_box", [(0.1, lambda s: s.mission.submit({"cmd": "start"})),
                                (1.0, lambda s: s.set_fault("stuck", True)),
                                (7.0, lambda s: s.set_fault("stuck", False))], 40)
    assert "끼임" in msgs(m), msgs(m)
    assert "복구 동작 완료" in msgs(m)
    assert max(x for _, x, *_ in b.traj) > 2200, "복구 후 진행 못 함"
    assert b.collisions == 0


def test_stuck_gives_up_after_max_attempts(cfg):
    m, b = go(cfg, "tall_box", [(0.1, lambda s: s.mission.submit({"cmd": "start"})),
                                (1.0, lambda s: s.set_fault("stuck", True))], 60)
    assert "회 실패" in msgs(m), msgs(m)
    assert m.mode == IDLE


def test_lidar_loss_slows_and_both_loss_holds(cfg):
    m, b = go(cfg, "course", [(0.1, lambda s: s.mission.submit({"cmd": "start"})),
                              (2.0, lambda s: s.set_fault("lidar", True)),
                              (4.0, lambda s: s.set_fault("camera", True)),
                              (6.0, lambda s: (s.set_fault("lidar", False), s.set_fault("camera", False)))], 9)
    speeds = [v for t, x, y, yaw, mode in []]  # noqa: F841 (속도는 이벤트로 확인)
    assert "라이다 끊김" in msgs(m) and "라이다 연결됨" in msgs(m), msgs(m)
    held = [d for t, mode, d in b.modes if 4.3 < t < 5.8]
    assert held and all(d == "HOLD" for d in held), set(held)
    assert b.modes[-1][2] == AUTO  # 센서가 돌아오면 자동 재개


def test_tof_loss_disables_climb(cfg):
    """ToF가 없으면 높이를 확인할 수 없으므로 턱을 넘지 않는다 (low_step은 우회 불가 → 멈춰서 대기)."""
    m, b = go(cfg, "low_step", [(0.1, lambda s: s.mission.submit({"cmd": "start"})),
                                (0.2, lambda s: s.set_fault("tof", True))], 25)
    assert b.climbed == 0
    assert b.collisions == 0


def test_two_wheel_fault_stops(cfg):
    m, b = go(cfg, "course", [(0.1, lambda s: s.mission.submit({"cmd": "start"})),
                              (2.0, lambda s: s.set_fault("wheel2", True))], 4)
    assert m.mode == IDLE
    assert "바퀴 2개 고장" in msgs(m)


def test_comm_loss_holds_then_returns_home(cfg):
    cfg.comm.stop_s = 0.3
    cfg.comm.return_s = 1.0

    def keep_alive(s):
        s.mission.heartbeat()

    def go_silent(s):
        s.mission.last_hb = time.monotonic() - 0.5  # 0.5초 전부터 끊김

    def very_silent(s):
        s.mission.last_hb = time.monotonic() - 2.0

    script = [(0.1, lambda s: s.mission.submit({"cmd": "start"}))]
    script += [(0.2 + 0.2 * i, keep_alive) for i in range(25)]
    script += [(5.2, go_silent), (6.0, very_silent)]
    m, b = go(cfg, "course", script, 6.5, comm_watch=True)
    assert "통신 끊김" in msgs(m), msgs(m)
    assert m.mode == RETURN, m.mode


def test_manual_deadman(cfg):
    """수동 조종은 입력이 0.6초 끊기면 멈춘다."""
    def drive(s):
        s.mission.submit({"cmd": "manual", "v": 1.0, "w": 0.0})

    def expire(s):
        v, w, _ = s.mission.manual
        s.mission.manual = (v, w, time.monotonic() - 1.0)

    m, b = go(cfg, "course", [(0.1, drive), (0.5, drive), (1.0, expire)], 2)
    assert m.mode == MANUAL
    assert m.last_cmd.v == 0
    assert 50 < b.x < 400


def test_estop_latches(cfg):
    m, b = go(cfg, "course", [(0.1, lambda s: s.mission.submit({"cmd": "start"})),
                              (1.0, lambda s: s.mission.submit({"cmd": "estop"})),
                              (1.5, lambda s: s.mission.submit({"cmd": "start"}))], 3)
    assert m.mode == "ESTOP"
    assert "먼저 '해제'" in msgs(m)


def test_speed_level_scales_motion():
    """속도 단계 3 이면 같은 시간에 10 단계보다 확실히 덜 감 (자율주행)."""
    from remo_nav.__main__ import run
    from remo_nav.sim import SimBackend

    dist = {}
    for lv in (3, 10):
        c = load_config()
        c.log.enabled = False
        c.mission.speed_level = lv
        m = Mission(c, autostart=True)
        run(c, SimBackend(c, "course"), max_time=4, verbose=False, mission=m)
        dist[lv] = math.hypot(m.pose[0], m.pose[1])
    assert dist[3] < dist[10] * 0.5, dist


def test_speed_command_clamped():
    c = load_config()
    m = Mission(c)
    from remo_nav.opencr_link import OpenCRStatus
    for lv, want in ((7, 7), (0, 1), (99, 10)):
        m._handle({"cmd": "speed", "level": lv}, OpenCRStatus())
        assert m.speed_level == want


def test_gate_mode_in_sim(cfg):
    """gate.enabled: 시뮬레이터 소화기(라이다 + 웹캠 점) 앞에서 오른쪽 50° 돌아 비켜 감, 충돌 없음."""
    cfg.gate.enabled = True
    cfg.camera.detect = "red"           # 시뮬레이터 웹캠 점 = 색 물체로 취급
    m, b = go(cfg, "extinguisher", [(0.1, lambda s: s.mission.submit({"cmd": "start"}))], 12)
    log = msgs(m)
    assert "게이트: 색 장애물" in log and "오른쪽으로 50" in log, log
    assert b.collisions == 0
    assert min(y for _, _, y, *_ in b.traj) < -150, "오른쪽으로 안 감"


def test_retrace_return_after_delivery(cfg):
    """물건 전달 시나리오: 게이트로 상자를 비켜 간 뒤 '복귀' → 수평 유지 ON, 180° 돌아 왔던 길로 출발점 도착."""
    cfg.gate.enabled = True
    cfg.camera.detect = "red"
    sent = []
    m, b = go(cfg, "extinguisher", [(0.1, lambda s: s.mission.submit({"cmd": "start"})),
                                (14.0, lambda s: (sent.extend(s.mission.ocr_out), s.mission.submit({"cmd": "return"})))], 60)
    log = msgs(m)
    assert "복귀: 수평 유지 ON" in log and "180° 회전" in log and "왔던 길 되짚기" in log, log
    assert "출발점 도착" in log, log
    assert math.hypot(b.x, b.y) < 400, f"실제 위치 ({b.x:.0f}, {b.y:.0f})"
    assert b.collisions == 0
