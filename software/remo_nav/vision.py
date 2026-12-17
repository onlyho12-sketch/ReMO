"""USB 웹캠 바닥 분할 기반 장애물 감지 (초기 버전).

원리
  1. 화면 맨 아래 가운데 영역을 "바닥 색" 기준으로 잡는다 (로봇 바로 앞은 비어 있다고 가정).
  2. Lab 색공간에서 바닥 색과 많이 다른 픽셀 = 장애물 후보.
  3. 화면을 세로 띠 N개로 나눠, 띠마다 아래에서 위로 올라가며 처음 만나는 장애물 행을 찾는다.
  4. 카메라 높이·숙인 각도로 그 행을 지면 거리로 바꾼다 (지면 평면 가정).

라이다(150mm 높이)와 ToF(50mm 높이)에 안 보이는 낮은 턱까지 잡는 역할.
높이는 모르므로, 높이 판단은 perception.py에서 라이다·ToF와 비교해 한다.
"""
from __future__ import annotations

import math
import threading
import time

import numpy as np


class FloorVision:
    """웹캠을 백그라운드에서 읽는다. 카메라가 없거나 빠지면 2초마다 다시 연다."""

    RETRY_S = 2.0
    MAX_FAILS = 20  # 연속 읽기 실패 이만큼이면 장치를 다시 연다

    def __init__(self, cfg):
        import cv2

        self.cv2 = cv2
        try:  # 카메라가 없을 때 재시도마다 쏟아지는 OpenCV 경고 끄기
            cv2.utils.logging.setLogLevel(cv2.utils.logging.LOG_LEVEL_SILENT)
        except AttributeError:
            pass
        self.cfg = cfg
        self.cap = None
        self.connected = False
        self.error = ""
        self.reconnects = 0
        self._frame = None
        self._stamp = 0.0
        self._last_stamp = None
        self.pitch_fn = None                   # 차체 피치(deg, + = 앞 숙임)를 돌려주는 함수. 없으면 보정 안 함
        self._confirm = BandConfirm(cfg.bands, int(getattr(cfg, "confirm_frames", 3)),
                                    int(getattr(cfg, "confirm_window", 4)))
        self._lock = threading.Lock()
        self._running = True
        self._th = threading.Thread(target=self._loop, daemon=True)
        self._th.start()

    def _open(self):
        cv2 = self.cv2
        cap = cv2.VideoCapture(self.cfg.device)
        if not cap.isOpened():
            cap.release()
            raise OSError(f"카메라 {self.cfg.device}번을 열 수 없음")
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.cfg.width)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.cfg.height)
        self.cap = cap
        self.connected = True
        self.error = ""

    def _drop(self, why):
        self.error = why
        self.connected = False
        try:
            if self.cap is not None:
                self.cap.release()
        except Exception:
            pass
        self.cap = None
        self.reconnects += 1

    def _loop(self):
        fails = 0
        while self._running:
            if self.cap is None:
                try:
                    self._open()
                    fails = 0
                except Exception as e:
                    self.error = str(e)
                    time.sleep(self.RETRY_S)
                    continue
            try:
                ok, frame = self.cap.read()
            except Exception:
                ok, frame = False, None
            if ok and frame is not None:
                fails = 0
                with self._lock:
                    self._frame = frame
                    self._stamp = time.monotonic()
            else:
                fails += 1
                if fails >= self.MAX_FAILS:
                    self._drop("프레임 수신 없음")
                time.sleep(0.05)

    def age(self) -> float:
        return time.monotonic() - self._stamp if self._stamp else math.inf

    def points(self) -> np.ndarray:
        with self._lock:
            if self._frame is None or time.monotonic() - self._stamp > 0.5:
                return np.zeros((0, 2))
            frame = self._frame.copy()
            stamp = self._stamp
        if stamp != self._last_stamp:          # 새 프레임만 기록
            self._last_stamp = stamp
            pitch = 0.0
            if self.pitch_fn is not None:
                try:
                    pitch = float(self.pitch_fn() or 0.0)
                except Exception:
                    pitch = 0.0
            self._confirm.push(band_hits(frame, self.cfg, self.cv2, pitch))
        return points_from_bands(self._confirm.confirmed(), self.cfg)

    def frame(self):
        """최신 원본 프레임 (화면 표시용). 없으면 None."""
        with self._lock:
            return None if self._frame is None else self._frame.copy()

    def close(self):
        self._running = False
        self._th.join(timeout=1)
        if self.cap is not None:
            self.cap.release()


def row_to_ground_mm(row: float, cy: float, f: float, cam_h: float, tilt_deg: float):
    """이미지 행 → 카메라 앞 지면 거리(mm). 지평선 위면 None."""
    ang = math.radians(tilt_deg) + math.atan((row - cy) / f)
    if ang <= math.radians(1.0):
        return None
    return cam_h / math.tan(ang)


def floor_mask(frame, cfg, cv2):
    """바닥 색과 다른 픽셀 = 1. 160×120으로 줄인 (영상, 마스크)를 돌려준다."""
    small = cv2.resize(frame, (160, 120))
    h, w = small.shape[:2]
    lab = cv2.cvtColor(cv2.GaussianBlur(small, (5, 5), 0), cv2.COLOR_BGR2LAB).astype(np.float32)

    ref = lab[h - 12:h, w // 3: 2 * w // 3].reshape(-1, 3)
    ref_mean = ref.mean(axis=0)
    diff = lab - ref_mean
    diff[..., 0] *= getattr(cfg, "light_weight", 0.5)  # 밝기(그림자·반사)에는 덜 민감하게
    dist = np.sqrt((diff ** 2).sum(axis=2))
    obstacle = dist > cfg.floor_thresh
    if getattr(cfg, "glare_filter", True):
        # 빛 반사 = 바닥보다 훨씬 밝고 색이 거의 없는(흰빛) 곳 → 바닥으로 봄
        # (OpenCV Lab: L 0~255, a·b 는 128 이 무채색)
        chroma = np.hypot(lab[..., 1] - 128.0, lab[..., 2] - 128.0)
        ref_chroma = float(np.hypot(ref_mean[1] - 128.0, ref_mean[2] - 128.0))
        glare = (lab[..., 0] > ref_mean[0] + getattr(cfg, "glare_dl", 20)) & \
                (chroma < ref_chroma + getattr(cfg, "glare_chroma", 10))
        obstacle &= ~glare
    return small, _clean(obstacle.astype(np.uint8), cfg, cv2)


def _clean(mask, cfg, cv2):
    """작은 점 지우기 + 작은 덩어리(노이즈) 제거: 160×120 에서 min_blob_px 픽셀보다 작으면 장애물 아님."""
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    min_px = int(getattr(cfg, "min_blob_px", 100))
    if min_px > 1:
        n, lab_img, stats, _ = cv2.connectedComponentsWithStats(mask, connectivity=8)
        small_ids = np.where(stats[1:, cv2.CC_STAT_AREA] < min_px)[0] + 1
        if small_ids.size:
            mask[np.isin(lab_img, small_ids)] = 0
    return mask


# 색 범위 기본값 (OpenCV HSV: H 0~180, S·V 0~255). config camera 에 <색>_h_min 등으로 덮어쓰기
COLOR_DEFAULTS = {
    "blue":   {"h_min": 95, "h_max": 130, "s_min": 90,  "v_min": 40},
    "orange": {"h_min": 5,  "h_max": 22,  "s_min": 120, "v_min": 80},
    # 빨강은 H 가 0 근처라 양쪽 끝(170~180, 0~8)에 걸침 → h_min > h_max 면 '둘러서' 봄
    "red":    {"h_min": 170, "h_max": 8,  "s_min": 120, "v_min": 70},
}


def detect_colors(cfg):
    """camera.detect → 색 이름 목록. 'floor' 면 [] (색 모드 아님). 예: 'blue,orange' / 'blue+orange'."""
    d = str(getattr(cfg, "detect", "floor")).lower().replace("+", ",")
    names = [x.strip() for x in d.split(",") if x.strip() and x.strip() != "floor"]
    return [n for n in names if n in COLOR_DEFAULTS]


def color_mask(frame, cfg, cv2, names=None):
    """지정한 색 픽셀 = 1 (색으로만 판단: 바닥 무늬·그림자·빛 반사·회색 무시). 160×120 (영상, 마스크).

    채도(S)가 낮은 회색·흰색·반사, 어두운 곳(V)은 제외.
    """
    names = names if names is not None else detect_colors(cfg)
    small = cv2.resize(frame, (160, 120))
    hsv = cv2.cvtColor(cv2.GaussianBlur(small, (5, 5), 0), cv2.COLOR_BGR2HSV)
    h, s, v = hsv[..., 0], hsv[..., 1], hsv[..., 2]
    m = np.zeros(h.shape, bool)
    for n in names:
        d = COLOR_DEFAULTS[n]
        g = lambda k: getattr(cfg, f"{n}_{k}", d[k])
        lo, hi = g("h_min"), g("h_max")
        hue = ((h >= lo) & (h <= hi)) if lo <= hi else ((h >= lo) | (h <= hi))   # 빨강: 0 을 넘어 둘러감
        m |= hue & (s >= g("s_min")) & (v >= g("v_min"))
    return small, _clean(m.astype(np.uint8), cfg, cv2)


def blue_mask(frame, cfg, cv2):
    return color_mask(frame, cfg, cv2, ["blue"])


def obstacle_mask(frame, cfg, cv2):
    """camera.detect 에 따라: floor = 바닥과 색이 다른 것 전부 / blue, orange, blue,orange = 그 색 물체만."""
    names = detect_colors(cfg)
    if names:
        return color_mask(frame, cfg, cv2, names)
    return floor_mask(frame, cfg, cv2)


def effective_tilt(cfg, pitch_deg: float = 0.0) -> float:
    """차체 피치(+ = 앞 숙임)를 웹캠 숙인 각에 더함. 너무 크면(턱 넘는 중 등) 최대값으로 자름."""
    if not getattr(cfg, "pitch_comp", True):
        return cfg.tilt_deg
    lim = float(getattr(cfg, "pitch_comp_max_deg", 20.0))
    return cfg.tilt_deg + max(-lim, min(lim, float(pitch_deg or 0.0)))


def band_hits(frame, cfg, cv2, pitch_deg: float = 0.0):
    """띠마다 장애물 밑동까지 지면 거리(mm). 장애물 없는 띠는 None. (길이 = cfg.bands)

    pitch_deg: 그 프레임 때 차체 피치(IMU, + = 앞 숙임). 편심 자세로 차체가 기울면 웹캠도 같이 기울어서 보정.
    """
    tilt = effective_tilt(cfg, pitch_deg)
    _, mask = obstacle_mask(frame, cfg, cv2)
    h, w = mask.shape[:2]
    f = (w / 2) / math.tan(math.radians(cfg.hfov_deg / 2))
    cy = h / 2
    band_w = w / cfg.bands
    min_rows = int(getattr(cfg, "min_rows", 4))
    out = []
    for b in range(cfg.bands):
        c0, c1 = int(b * band_w), int((b + 1) * band_w)
        frac = mask[:, c0:c1].mean(axis=1)
        hit = None
        run = 0
        for r in range(h - 1, -1, -1):
            run = run + 1 if frac[r] > 0.5 else 0
            if run >= min_rows:
                hit = r + run - 1  # 연속 구간의 가장 아래 행 = 장애물 밑동
                break
        d = None if hit is None else row_to_ground_mm(hit, cy, f, cfg.height_mm, tilt)
        if d is not None and not (cfg.min_range_mm <= d <= cfg.max_range_mm):
            d = None
        out.append(d)
    return out


def keep_wide(dists, min_bands):
    """옆 띠와 붙어서 min_bands 개 이상 이어진 것만 남김 (띠 하나짜리 = 좁은 얼룩·노이즈로 봄)."""
    if min_bands <= 1:
        return list(dists)
    out = [None] * len(dists)
    b = 0
    while b < len(dists):
        if dists[b] is None:
            b += 1
            continue
        e = b
        while e + 1 < len(dists) and dists[e + 1] is not None:
            e += 1
        if e - b + 1 >= min_bands:
            out[b:e + 1] = dists[b:e + 1]
        b = e + 1
    return out


def points_from_bands(dists, cfg, w=160) -> np.ndarray:
    """띠별 거리 → 로봇 좌표 점 (x 정면, y 왼쪽, mm). 너무 좁은 것(min_bands 미만)은 버림."""
    dists = keep_wide(dists, int(getattr(cfg, "min_bands", 2)))
    f = (w / 2) / math.tan(math.radians(cfg.hfov_deg / 2))
    band_w = w / cfg.bands
    pts = []
    for b, d in enumerate(dists):
        if d is None:
            continue
        bearing = -math.atan(((b + 0.5) * band_w - w / 2) / f)  # 왼쪽 +
        pts.append((cfg.x_mm + d, d * math.tan(bearing)))
    return np.asarray(pts, dtype=float).reshape(-1, 2)


def obstacle_points_from_frame(frame, cfg, cv2) -> np.ndarray:
    """한 프레임만으로 (확인 없이) 장애물 점. 테스트·단발 확인용."""
    return points_from_bands(band_hits(frame, cfg, cv2), cfg)


class BandConfirm:
    """최근 window 프레임 중 need 번 이상 같은 띠에서 장애물이 보여야 인정 (깜빡이는 노이즈 제거).

    거리는 그 띠의 최근 값들 중앙값. 새 프레임일 때만 기록 (같은 프레임을 여러 번 처리해도 한 번).
    """

    def __init__(self, bands, need=3, window=4):
        from collections import deque
        self.need, self.window = need, window
        self.hist = [deque(maxlen=window) for _ in range(bands)]

    def push(self, dists):
        for h, d in zip(self.hist, dists):
            h.append(d)

    def confirmed(self):
        out = []
        for h in self.hist:
            seen = [d for d in h if d is not None]
            out.append(float(np.median(seen)) if len(seen) >= self.need else None)
        return out
