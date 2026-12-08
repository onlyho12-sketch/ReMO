"""웹캠 바닥 분할: 반사·노이즈는 무시하고 상자는 잡는지 (합성 영상). opencv 없으면 건너뜀."""
from types import SimpleNamespace

import numpy as np
import pytest

cv2 = pytest.importorskip("cv2")

from remo_nav.vision import BandConfirm, band_hits, keep_wide, points_from_bands  # noqa: E402

CFG = SimpleNamespace(floor_thresh=18.0, bands=16, hfov_deg=60, height_mm=180, tilt_deg=30,
                      min_range_mm=150, max_range_mm=1500, x_mm=120, glare_filter=True,
                      min_blob_px=100, min_rows=4, min_bands=2)


def floor(seed=0):
    rng = np.random.default_rng(seed)
    img = np.full((240, 320, 3), (150, 152, 155), np.uint8)           # 회색 테라조
    for _ in range(2500):
        x, y, c = int(rng.integers(0, 320)), int(rng.integers(0, 240)), int(rng.integers(90, 190))
        cv2.circle(img, (x, y), 1, (c, c, c), -1)
    return cv2.GaussianBlur(img, (3, 3), 0)


def n_pts(img):
    return len(points_from_bands(band_hits(img, CFG, cv2), CFG))


def test_empty_floor():
    assert n_pts(floor()) == 0


def test_glare_ignored():
    img = floor()
    glare = img.copy()
    cv2.circle(glare, (200, 170), 35, (250, 250, 252), -1)
    assert n_pts(cv2.addWeighted(img, 0.3, glare, 0.7, 0)) == 0


def test_small_spot_ignored_box_kept():
    spot = floor()
    cv2.circle(spot, (205, 170), 10, (30, 60, 170), -1)
    assert n_pts(spot) == 0
    box = floor()
    cv2.rectangle(box, (150, 140), (190, 215), (40, 90, 200), -1)
    assert n_pts(box) >= 2


def test_keep_wide():
    assert keep_wide([None, 1, None, 2, 3, None, 4], 2) == [None, None, None, 2, 3, None, None]
    assert keep_wide([1, None, 2], 1) == [1, None, 2]


def test_flicker_needs_confirmation():
    bc = BandConfirm(4, need=3, window=4)
    for i in range(4):
        bc.push([500.0, 400.0 if i == 2 else None, None, 300.0])   # 띠1은 한 번만 깜빡
    assert bc.confirmed() == [500.0, None, None, 300.0]


def test_pitch_compensation_distance():
    """차체가 앞으로 5° 숙여지면 같은 화면 행이 더 가까운 바닥 → 보정하면 실제 거리로 돌아옴."""
    import math
    from types import SimpleNamespace
    from remo_nav.vision import effective_tilt, row_to_ground_mm
    cfg = SimpleNamespace(tilt_deg=30.0, height_mm=180.0, pitch_comp=True, pitch_comp_max_deg=20.0)
    f, cy = 100.0, 60.0
    d_true = 500.0
    ang = math.atan(180.0 / d_true)                          # 실제 바닥점을 내려다보는 각
    row = cy + f * math.tan(ang - math.radians(30 + 5))      # 5° 숙인 웹캠 화면에서의 행
    flat = row_to_ground_mm(row, cy, f, 180.0, effective_tilt(cfg, 0.0))
    comp = row_to_ground_mm(row, cy, f, 180.0, effective_tilt(cfg, 5.0))
    assert flat > 600                                        # 보정 없으면 멀게 잘못 봄
    assert abs(comp - d_true) < 1
    assert effective_tilt(cfg, 45.0) == 50.0                 # 최대 20° 로 자름
    cfg.pitch_comp = False
    assert effective_tilt(cfg, 5.0) == 30.0


def test_floorvision_uses_pitch_fn(monkeypatch):
    import remo_nav.vision as V
    seen = []
    monkeypatch.setattr(V, "band_hits", lambda fr, cfg, cv2, pitch=0.0: seen.append(pitch) or [None] * cfg.bands)
    fv = V.FloorVision.__new__(V.FloorVision)
    import threading
    fv.cfg = CFG
    fv.cv2 = cv2
    fv._lock = threading.Lock()
    fv._frame = np.zeros((240, 320, 3), np.uint8)
    import time
    fv._stamp = time.monotonic()
    fv._last_stamp = None
    fv._confirm = V.BandConfirm(CFG.bands)
    fv.pitch_fn = lambda: 4.5
    fv.points()
    assert seen == [4.5]
