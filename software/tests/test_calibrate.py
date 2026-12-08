"""tools/calibrate.py 계산 부분 (하드웨어 없이)."""
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "tools"))
from calibrate import front_object, solve_camera, suggest_offset, update_yaml  # noqa: E402


def test_lidar_offset_roundtrip():
    # 실제 정면 상자인데 라이다가 7.5° 돌아가 달려 있어서 +7.5° 로 보임
    ang = np.radians(np.linspace(-10, 10, 21) + 7.5)
    pts = np.column_stack([60 + 600 * np.cos(ang), 600 * np.sin(ang)])
    a, r, cx, cy = front_object(pts, 60, 0)
    assert abs(a - 7.5) < 0.6
    assert abs(suggest_offset(0.0, a) + 7.5) < 0.6
    assert suggest_offset(175.0, -10.0) == -175.0      # -180~180 정리


def test_camera_solve_roundtrip():
    h_true, tilt_true = 205.0, 24.0                   # 실제 장착
    h_cfg, tilt_cfg = 180.0, 30.0                     # 지금 설정 (틀림)
    D = np.array([520.0, 930.0])
    r = np.arctan(h_true / D) - math.radians(tilt_true)          # 화면 행 각도 (설정과 무관한 실제 값)
    d_now = h_cfg / np.tan(math.radians(tilt_cfg) + r)            # 지금 설정으로 잰 거리
    r_terms = np.arctan(h_cfg / d_now) - math.radians(tilt_cfg)   # 도구가 역산하는 값
    h, t, err = solve_camera(r_terms, D, h_measured=200.0)
    assert abs(h - h_true) <= 2 and abs(t - tilt_true) < 0.3 and err < 0.2


def test_update_yaml_keeps_comments(tmp_path):
    p = tmp_path / "c.yaml"
    p.write_text("lidar:\n  angle_offset_deg: 0      # 보정\n  clockwise: true  # 방향\ncamera:\n  tilt_deg: 30 # 숙임\n", encoding="utf-8")
    assert update_yaml(p, "lidar", "angle_offset_deg", -7.5)
    assert update_yaml(p, "lidar", "clockwise", False)
    assert update_yaml(p, "camera", "tilt_deg", 24.3)
    assert not update_yaml(p, "camera", "angle_offset_deg", 1)
    t = p.read_text(encoding="utf-8")
    assert "angle_offset_deg: -7.5      # 보정" in t and "clockwise: false  # 방향" in t and "tilt_deg: 24.3 # 숙임" in t


def test_front_object_background_and_full_circle():
    """라이다가 90° 돌아가 달려서 정면 상자가 +90° 로 보이고, 옆에 프로파일·벽이 있는 경우."""
    from types import SimpleNamespace
    from calibrate import ScanBackground
    lc = SimpleNamespace(x_mm=60.0, y_mm=0.0, angle_offset_deg=0.0, clockwise=True)
    ang = np.radians(np.linspace(-40, 40, 81) + 65)                     # 가까운 구조물 (예전엔 이걸 잡음)
    near = np.column_stack([60 + 250 * np.cos(ang), 250 * np.sin(ang)])
    wall = np.column_stack([np.full(60, 1200.0), np.linspace(-600, 600, 60)])
    bgpts = np.vstack([near, wall])
    bg = ScanBackground(bgpts, lc)
    box_ang = np.radians(np.linspace(-15, 15, 31) + 90)
    box = np.column_stack([60 + 550 * np.cos(box_ang), 550 * np.sin(box_ang)])
    pts = np.vstack([bgpts, box])
    a, r, *_ = front_object(pts, 60, 0, half_fov_deg=None, max_mm=1500, min_mm=100, background=bg.points(lc))
    assert abs(a - 90) < 1 and abs(r - 550) < 20
    # 오프셋을 고친 뒤에도 배경이 같이 돌아가서 계속 상자만 잡힘
    lc.angle_offset_deg = suggest_offset(0.0, a)
    rot = np.radians(lc.angle_offset_deg)
    R = np.array([[np.cos(rot), -np.sin(rot)], [np.sin(rot), np.cos(rot)]])
    pts2 = (pts - [60, 0]) @ R.T + [60, 0]
    a2, r2, *_ = front_object(pts2, 60, 0, half_fov_deg=None, max_mm=1500, min_mm=100, background=bg.points(lc))
    assert abs(a2) < 1 and abs(r2 - 550) < 20


def test_fov_filter_and_suggest(tmp_path):
    from types import SimpleNamespace
    from calibrate import suggest_fov
    from remo_nav.lidar_ld19 import LD19Reader
    # 옆 기둥(±100°, 25cm) → 정면 190° 미만 제안
    a = np.radians([100, 105, -100, -110])
    pts = np.column_stack([60 + 250 * np.cos(a), 250 * np.sin(a)])
    assert 180 <= suggest_fov(pts, 60, 0) <= 190
    assert suggest_fov(np.zeros((0, 2)), 60, 0) == 360
    # 리더: fov_deg 180 이면 뒤쪽 점 버림
    cfg = SimpleNamespace(x_mm=60, y_mm=0, self_filter_mm=30, fov_deg=180, clockwise=True, angle_offset_deg=0)
    rd = LD19Reader.__new__(LD19Reader)
    rd.cfg, rd.half_len, rd.half_w = cfg, 190, 160
    import threading
    rd._lock, rd._latest, rd._stamp = threading.Lock(), None, 0
    rd._publish([(1000.0, 0.0), (-1000.0, 0.0), (60.0, 800.0)])
    keep = rd._latest
    assert len(keep) == 2 and (keep[:, 0] > 0).all() or len(keep) == 2
    assert not ((keep[:, 0] < -500).any())
    # 설정 파일에 키 없으면 추가
    p = tmp_path / "c.yaml"
    p.write_text("lidar:\n  x_mm: 60\ncamera:\n  tilt_deg: 30\n", encoding="utf-8")
    from calibrate import update_yaml
    assert update_yaml(p, "lidar", "fov_deg", 180.0, add_missing=True)
    assert "lidar:\n  fov_deg: 180.0\n  x_mm: 60" in p.read_text(encoding="utf-8")


def test_visible_floor_targets():
    from types import SimpleNamespace
    from calibrate import box_targets, visible_floor
    cc = SimpleNamespace(hfov_deg=60, tilt_deg=30, height_mm=180, x_mm=120)
    near, far = visible_floor(cc, 160)
    assert 50 < near < 150 and 1300 < far < 1600
    t1, t2 = box_targets(near, far)
    assert near < t1 < t2 <= 1200
    cc.tilt_deg = 50                                   # 바닥 쪽으로 많이 숙임 → 먼 쪽 짧아짐
    near2, far2 = visible_floor(cc, 160)
    assert far2 < 500
    t1, t2 = box_targets(near2, far2)
    assert near2 < t1 < t2 and t2 - t1 >= 100


def test_pick_floor_thresh_speckled_floor():
    """점박이 바닥: 작은 점은 마스크에서 걸러지므로 낮은 임계값이 골라져야 함 (예전 p99.5×1.3 은 너무 높았음)."""
    import cv2
    from types import SimpleNamespace
    from calibrate import pick_floor_thresh
    from remo_nav.config import load_config
    from remo_nav.vision import floor_mask
    cc = load_config(Path(__file__).resolve().parent.parent / "config.yaml").camera
    rng = np.random.default_rng(0)
    img = np.full((240, 320, 3), 170, np.uint8)
    for _ in range(400):                                   # 테라조 같은 작은 돌 점
        y, x = rng.integers(0, 240), rng.integers(0, 320)
        cv2.circle(img, (int(x), int(y)), int(rng.integers(1, 3)), tuple(int(c) for c in rng.integers(40, 120, 3)), -1)
    thr = pick_floor_thresh([img], cc, lambda f: floor_mask(f, cc, cv2)[1])
    assert thr < 29
    box = img.copy()
    cv2.rectangle(box, (110, 60), (210, 150), (30, 30, 30), -1)   # 진한 상자
    cc.floor_thresh = thr
    assert floor_mask(box, cc, cv2)[1][35:70, 60:100].mean() > 0.5
