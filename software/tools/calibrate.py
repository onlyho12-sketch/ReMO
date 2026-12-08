#!/usr/bin/env python3
"""
ReMO 센서 캘리브레이션 — 2D 라이다 + 웹캠 (파이에서 SSH 로 실행)

    cd ~/remo_v2
    python3 tools/calibrate.py            # 라이다 → 웹캠 순서로 전부
    python3 tools/calibrate.py lidar      # 라이다만
    python3 tools/calibrate.py camera     # 웹캠만
    python3 tools/calibrate.py check      # 맞춘 뒤 확인: 정면 물체 거리를 라이다·웹캠 둘 다 실시간 표시

준비물: 줄자, 상자 (색이 바닥과 확실히 다른 것, 높이 15cm 이상) 1개,
        낮은 물체 1개 (넘을 수 있다고 생각하는 높이, 예: 3~4cm 책)
※ 자율주행·ReMO_UI 는 끄고 실행 (라이다·웹캠을 같이 못 씀). 모터는 안 움직임.

맞추는 값 (config.yaml)
  lidar.angle_offset_deg  라이다 0° 가 로봇 정면과 어긋난 각도
  lidar.clockwise         라이다 각도 방향 (왼쪽 물체가 + 로 나와야 함)
  lidar.x_mm              라이다 앞뒤 장착 위치 (줄자 거리와 맞춤)
  lidar.height_mm         스캔면 높이 (줄자로 잰 값 입력) + 낮은/높은 물체로 '넘음/우회' 경계 확인
  camera.floor_thresh     빈 바닥이 빨갛게 안 뜨는 최소값
  camera.height_mm, camera.tilt_deg   상자 두 거리로 역산 → 웹캠 거리 정확도
"""
from __future__ import annotations

import math
import re
import shutil
import sys
import time
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from remo_nav.config import load_config  # noqa: E402

CONFIG = ROOT / "config.yaml"


# =====================================================================
#  계산 (하드웨어 없이 테스트 가능한 부분)
# =====================================================================
def front_object(pts: np.ndarray, x0: float, y0: float, half_fov_deg=70.0, max_mm=2000.0,
                 min_mm=0.0, background=None, bg_tol_mm=60.0):
    """라이다 점(로봇 좌표)에서 정면 쪽 가장 가까운 물체 → (각도 deg 왼쪽+, 라이다에서 거리 mm, 중심 x, 중심 y).

    half_fov_deg=None → 360° 전체에서 찾음.
    background → 물체 놓기 전 빈 스캔 점들. 그 점들 bg_tol_mm 안의 점(벽·책상다리·로봇 자기 부품)은 무시.
    """
    if pts.size == 0:
        return None
    if background is not None and len(background):
        d2 = ((pts[:, None, :] - background[None, :, :]) ** 2).sum(axis=2)
        pts = pts[d2.min(axis=1) > bg_tol_mm ** 2]
        if pts.size == 0:
            return None
    dx, dy = pts[:, 0] - x0, pts[:, 1] - y0
    ang = np.degrees(np.arctan2(dy, dx))
    rng = np.hypot(dx, dy)
    m = (rng <= max_mm) & (rng >= min_mm)
    if half_fov_deg is not None:
        m &= np.abs(ang) <= half_fov_deg
    if not m.any():
        return None
    p, a, r = pts[m], ang[m], rng[m]
    i = int(np.argmin(r))
    # 같은 물체 = 가장 가까운 점과 거리가 비슷하고(100mm 안) 각도도 가까운(30° 안) 점들 → 가운데
    da = (a - a[i] + 180.0) % 360.0 - 180.0
    near = (r - r[i] < 100) & (np.abs(da) < 30)
    cx, cy = float(p[near, 0].mean()), float(p[near, 1].mean())
    return float(np.degrees(math.atan2(cy - y0, cx - x0))), float(np.hypot(cx - x0, cy - y0)), cx, cy


class ScanBackground:
    """물체 놓기 전 빈 스캔을 라이다 원래 극좌표로 저장 → 설정(오프셋·방향·위치)이 바뀌어도 다시 계산."""

    def __init__(self, pts: np.ndarray, lc):
        dx, dy = pts[:, 0] - lc.x_mm, pts[:, 1] - lc.y_mm
        a = np.degrees(np.arctan2(dy, dx)) - lc.angle_offset_deg
        self.raw = -a if lc.clockwise else a
        self.dist = np.hypot(dx, dy)

    def points(self, lc) -> np.ndarray:
        a = -self.raw if lc.clockwise else self.raw
        th = np.radians(a + lc.angle_offset_deg)
        return np.column_stack([lc.x_mm + self.dist * np.cos(th), lc.y_mm + self.dist * np.sin(th)])


def suggest_offset(current_offset: float, measured_front_deg: float) -> float:
    """정면에 둔 물체가 measured 도로 보이면, 오프셋을 그만큼 빼야 0° 가 됨. -180~180 으로 정리."""
    return (current_offset - measured_front_deg + 180.0) % 360.0 - 180.0


def solve_camera(r_terms, d_cams, h_measured):
    """웹캠 높이·숙인 각 역산.

    각 측정 i: atan(h / D_i) = tilt + r_i   (r_i = 화면 행이 광축에서 아래로 벌어진 각, rad)
    두 거리 이상이면 h 를 50~600mm 에서 찾아 tilt 들이 가장 일치하는 값. 잘 안 맞으면 잰 높이 유지.
    → (h_mm, tilt_deg, 남은 오차 deg)
    """
    r = np.asarray(r_terms, float)
    D = np.asarray(d_cams, float)

    def tilts(h):
        return np.degrees(np.arctan(h / D) - r)

    if len(D) >= 2:
        hs = np.arange(50.0, 600.0, 1.0)
        spread = np.array([np.ptp(tilts(h)) for h in hs])
        h_best = float(hs[int(np.argmin(spread))])
        if spread.min() < 1.0 and abs(h_best - h_measured) < 80:   # 잰 값과 크게 다르면 잰 값을 믿음
            t = tilts(h_best)
            return h_best, float(t.mean()), float(np.ptp(t))
    t = tilts(h_measured)
    return float(h_measured), float(t.mean()), float(np.ptp(t)) if len(t) > 1 else 0.0


def update_yaml(path: Path, section: str, key: str, value, add_missing=False) -> bool:
    """config.yaml 의 section: 아래 key: 줄의 값만 바꿈 (주석·들여쓰기 유지). add_missing → 없으면 섹션 첫 줄에 추가."""
    lines = path.read_text(encoding="utf-8").split("\n")
    in_sec = False
    sec_line = None
    for i, line in enumerate(lines):
        if re.match(r"^\S", line):
            in_sec = line.startswith(f"{section}:")
            if in_sec:
                sec_line = i
            continue
        m = re.match(rf"^(\s+{re.escape(key)}:\s*)([^#\s][^#]*?)(\s*#.*)?$", line) if in_sec else None
        if m:
            v = ("true" if value else "false") if isinstance(value, bool) else value
            pad = m.group(3) or ""
            lines[i] = f"{m.group(1)}{v}{pad}"
            path.write_text("\n".join(lines), encoding="utf-8")
            return True
    if add_missing and sec_line is not None:
        v = ("true" if value else "false") if isinstance(value, bool) else value
        lines.insert(sec_line + 1, f"  {key}: {v}")
        path.write_text("\n".join(lines), encoding="utf-8")
        return True
    return False


# =====================================================================
#  대화형 진행
# =====================================================================
def ask(msg, default=None, cast=str):
    while True:
        s = input(f"{msg}{f' [{default}]' if default is not None else ''}: ").strip()
        if not s and default is not None:
            return default
        try:
            return cast(s)
        except ValueError:
            print("  숫자로 입력해 주세요")


def wait(msg):
    input(f"\n▶ {msg}\n  준비되면 Enter ")


def collect(fn, seconds=2.0):
    """seconds 동안 fn() 결과(None 제외)를 모음."""
    out, t0 = [], time.monotonic()
    while time.monotonic() - t0 < seconds:
        v = fn()
        if v is not None:
            out.append(v)
        time.sleep(0.1)
    return out


def lidar_steps(cfg, changes):
    from remo_nav.lidar_ld19 import LD19Reader
    lc = cfg.lidar
    print("\n================ 2D 라이다 ================")
    print(f"포트 {lc.port} 여는 중 ...")
    fov_saved = getattr(lc, "fov_deg", 360)
    lc.fov_deg = 360                      # 캘리브레이션 중엔 360° 다 봄
    rd = LD19Reader(lc, cfg.robot)
    t0 = time.monotonic()
    while rd.age() > 0.5 and time.monotonic() - t0 < 8:
        time.sleep(0.2)
    if rd.age() > 0.5:
        print(f"!! 라이다 데이터가 안 옴 ({rd.error}) — 포트·전원 확인 (ls /dev/ttyUSB*)")
        rd.close()
        return
    half_len = cfg.robot.length_mm / 2

    bg = None

    def look():
        # 빈 스캔과 비교해서 '새로 생긴 것'만, 360° 전체, 라이다에서 10cm~1.5m
        return front_object(rd.points(), lc.x_mm, lc.y_mm, half_fov_deg=None, max_mm=1500.0,
                            min_mm=100.0, background=None if bg is None else bg.points(lc))

    try:
        # 0) 빈 스캔 (벽·가구·로봇 자기 부품을 기억해 두고 무시)
        wait("로봇 주변 1.5m 안을 비워 주세요 (상자 치우고, 사람도 로봇에서 떨어져서)")
        scans = collect(lambda: p if (p := rd.points()).size else None, 1.5)
        if not scans:
            print("  스캔이 안 들어옴")
            return
        bg = ScanBackground(np.vstack(scans), lc)
        print(f"  빈 스캔 저장 ({sum(len(x) for x in scans)}점)")

        # 1) 정면 → 각도 오프셋
        wait("상자를 로봇 '정면' 50cm 쯤에 두세요 (로봇 가운데 줄 위, 앞 범퍼에서 잰 거리)")
        obs = collect(look)
        if not obs:
            print("  새로 생긴 물체가 안 보임 — 상자가 라이다 높이보다 높은지 확인")
            return
        a = float(np.median([o[0] for o in obs]))
        r_l = float(np.median([o[1] for o in obs]))
        print(f"  라이다에서 {r_l:.0f}mm 떨어진 물체가 지금 설정으로 {a:+.1f}° 에 보임 (0° 여야 정상)")
        if input("  이 거리가 라이다~상자 거리와 비슷한가요? (y/n) ").strip().lower() != "y":
            print("  → 다른 걸 잡은 것. 주변을 더 비우고 다시 실행해 주세요")
            return
        k = round(a / 90.0) * 90.0
        if abs(a - k) > 15:
            print(f"  ※ 라이다를 반듯하게 달았다면 보통 0/±90/180° 근처예요. 상자가 정확히 정면 가운데인지 한 번 더 봐 주세요")
        new_off = suggest_offset(lc.angle_offset_deg, a)
        if abs(a) > 2:
            print(f"  → angle_offset_deg {lc.angle_offset_deg} → {new_off:.1f}")
            changes[("lidar", "angle_offset_deg")] = round(new_off, 1)
            lc.angle_offset_deg = round(new_off, 1)
        else:
            print("  → 오프셋 OK")
        # 2) 거리 → x_mm
        tape = ask("  앞 범퍼에서 상자까지 줄자로 잰 거리(mm)", None, float)
        obs = collect(look)
        meas = float(np.median([o[2] for o in obs])) - half_len    # 상자 중심 x - 범퍼
        diff = tape - meas
        print(f"  라이다가 잰 범퍼 거리 {meas:.0f}mm (줄자 {tape:.0f}mm, 차이 {diff:+.0f}mm)")
        if abs(diff) > 20:
            nx = round(lc.x_mm + diff)
            print(f"  → x_mm {lc.x_mm} → {nx}  (라이다 장착 위치가 설정과 다름)")
            changes[("lidar", "x_mm")] = nx
            lc.x_mm = nx
        # 2.5) 보는 각도 (정면만)
        fov_steps(bg, lc, changes, fov_saved)
        # 3) 왼쪽 → 회전 방향
        wait("상자를 로봇 '왼쪽' 앞(대각선 45° 쯤)으로 옮기세요")
        obs = collect(look)
        if obs:
            a = float(np.median([o[0] for o in obs]))
            print(f"  {a:+.1f}° 에 보임 (왼쪽은 + 여야 정상)")
            if a < -10:
                print(f"  → clockwise {lc.clockwise} → {not lc.clockwise} (방향 반대) — 바꾼 뒤 정면 각도를 한 번 더 확인하세요")
                changes[("lidar", "clockwise")] = not lc.clockwise
                lc.clockwise = not lc.clockwise
            elif a > 10:
                print("  → 방향 OK")
            else:
                print("  ?? 각도가 애매함 — 상자를 더 왼쪽으로 두고 다시 실행해 보세요")
        # 4) 높이
        print("\n  스캔면 높이 = 라이다 몸통의 회전하는 창 가운데, 바닥에서 mm (줄자로)")
        h = ask("  잰 높이(mm)", lc.height_mm, float)
        if h != lc.height_mm:
            changes[("lidar", "height_mm")] = h
        print(f"  ※ 이 높이({h:.0f}mm)보다 높은 것 = 라이다에 보임 = '못 넘음 → 우회'")
        print(f"     더 낮은 것 = 웹캠만 봄 = '턱 → 넘기'. 실제로 넘을 수 있는 높이와 비슷해야 안전")
        wait("낮은 물체(넘을 수 있는 것)를 정면 40cm 에 두세요")
        seen = bool(collect(lambda: look() if (o := look()) and o[1] < 700 else None, 1.5))
        print("  → 라이다에 " + ("보임 = 우회함 (넘게 하려면 라이다를 더 높이 달아야)" if seen else "안 보임 = 넘음 ✔"))
        wait("높은 상자를 같은 자리에 두세요")
        seen = bool(collect(lambda: look() if (o := look()) and o[1] < 700 else None, 1.5))
        print("  → 라이다에 " + ("보임 = 우회함 ✔" if seen else "안 보임!! 상자가 스캔면보다 낮거나 라이다 높이가 너무 높음"))
    finally:
        rd.close()


def pick_floor_thresh(frames, cc, mask_fn, lo=10.0, hi=45.0, ok_ratio=0.005, margin=3.0):
    """빈 바닥 영상들에서, 실제 마스크(반사·작은 점 거르기 포함)의 빨간 비율이 ok_ratio 미만이 되는 가장 낮은 임계값 + margin."""
    saved = cc.floor_thresh
    try:
        t = lo
        while t <= hi:
            cc.floor_thresh = t
            if max(float(mask_fn(f)[60:].mean()) for f in frames) < ok_ratio:
                return round(t + margin, 1)
            t += 1.0
        return hi
    finally:
        cc.floor_thresh = saved


def visible_floor(cc, half_len: float):
    """지금 설정(높이·숙인 각·화각)으로 화면에 보이는 바닥 범위 → (범퍼에서 가까운 끝, 먼 끝) mm. 화면 4:3 가정."""
    vfov = 2 * math.degrees(math.atan(math.tan(math.radians(cc.hfov_deg / 2)) * 3 / 4))
    lo = math.radians(cc.tilt_deg + vfov / 2)              # 화면 맨 아래
    hi = math.radians(cc.tilt_deg - vfov / 2)              # 화면 맨 위
    near = cc.height_mm / math.tan(lo)
    far = cc.height_mm / math.tan(hi) if hi > math.radians(1) else 5000.0
    off = cc.x_mm - half_len                                # 웹캠 거리 → 범퍼 거리
    return near + off, min(far, 5000.0) + off


def box_targets(near: float, far: float):
    """보이는 바닥 안에서 상자 둘 거리 2개 (범퍼 기준 mm, 5cm 단위). 맨 아래 띠(바닥 색 기준)는 비워 둠."""
    far = min(far, 1200.0)
    span = far - near
    t1 = near + 0.35 * span
    t2 = near + 0.75 * span
    r = lambda x: max(100.0, round(x / 50.0) * 50.0)
    return r(t1), max(r(t2), r(t1) + 100.0)


def suggest_fov(bg_pts: np.ndarray, x0: float, y0: float, near_mm=400.0, margin_deg=5.0) -> float:
    """빈 스캔에서 라이다 가까이(near_mm 안) 늘 찍히는 것(기둥·웹캠 등)을 피하는 정면 보는 각도. 없으면 360."""
    if bg_pts.size == 0:
        return 360.0
    dx, dy = bg_pts[:, 0] - x0, bg_pts[:, 1] - y0
    near = np.hypot(dx, dy) < near_mm
    if not near.any():
        return 360.0
    a = np.abs(np.degrees(np.arctan2(dy[near], dx[near])))
    return float(max(60.0, min(360.0, 2 * (a.min() - margin_deg))))


def fov_steps(bg, lc, changes, current):
    pts = bg.points(lc)
    sug = suggest_fov(pts, lc.x_mm, lc.y_mm)
    dx, dy = pts[:, 0] - lc.x_mm, pts[:, 1] - lc.y_mm
    near = np.hypot(dx, dy) < 400
    if near.any():
        a = np.degrees(np.arctan2(dy[near], dx[near]))
        print(f"\n  빈 스캔에서 라이다 40cm 안에 늘 찍히는 것: {near.sum()}점, 각도 {a.min():+.0f}° ~ {a.max():+.0f}°"
              " (왼쪽 +). 옆 기둥·웹캠일 가능성")
    else:
        print("\n  라이다 40cm 안에 늘 찍히는 것 없음 (차체 안쪽 점은 이미 걸러짐)")
    print("  보는 각도 = 로봇 정면 기준 전체 각도. 180 이면 좌우 90°씩, 360 이면 전부.")
    print("  ※ 좁힐수록 제자리 회전할 때 옆을 못 봄 → 너무 좁게(120 미만) 하지 마세요")
    fov = ask("  보는 각도(deg)", round(sug) if sug < 360 else current, float)
    fov = max(60.0, min(360.0, fov))
    if fov != current:
        changes[("lidar", "fov_deg")] = fov


def camera_steps(cfg, changes):
    import cv2

    from remo_nav.vision import FloorVision, band_hits, floor_mask
    cc = cfg.camera
    print("\n================ 웹캠 ================")
    cam = FloorVision(cc)
    t0 = time.monotonic()
    while cam.frame() is None and time.monotonic() - t0 < 8:
        time.sleep(0.2)
    if cam.frame() is None:
        print(f"!! 웹캠 영상이 안 옴 ({cam.error}) — ls /dev/video* 확인")
        cam.close()
        return
    try:
        # 1) 빈 바닥 → floor_thresh
        wait("웹캠 앞을 '빈 바닥'만 보이게 치워 주세요 (평소 조명 그대로)")
        frames = []
        for _ in range(10):
            frames.append(cam.frame().copy())
            time.sleep(0.1)
        old_thr = cc.floor_thresh
        thr = pick_floor_thresh(frames, cc, lambda f: floor_mask(f, cc, cv2)[1])
        print(f"  floor_thresh {old_thr} → {thr}  (노이즈 거르기 후 빈 바닥이 깨끗한 가장 낮은 값 + 여유)")
        print("  ※ 점박이·무늬 바닥이라도 작은 점은 걸러지니까 값을 높게 잡을 필요 없어요. 높으면 상자·턱을 놓쳐요")
        changes[("camera", "floor_thresh")] = thr
        cc.floor_thresh = thr
        _, mask = floor_mask(cam.frame(), cc, cv2)
        print(f"  확인: 빈 바닥에서 빨간 비율 {mask[60:].mean() * 100:.1f}% (0~1% 면 정상)")

        # 2) 상자 두 거리 → 높이·숙인 각
        cam_h = ask("\n  웹캠 렌즈 높이(바닥에서 mm, 줄자)", cc.height_mm, float)
        half_len = cfg.robot.length_mm / 2
        r_terms, d_cams = [], []
        f_px = 80.0 / math.tan(math.radians(cc.hfov_deg / 2))          # 160 폭 기준 초점거리
        mid = slice(cc.bands // 2 - 2, cc.bands // 2 + 2)
        near, far = visible_floor(cc, half_len)
        print(f"\n  지금 설정으로 화면에 보이는 바닥: 범퍼에서 약 {max(near, 0) / 10:.0f} ~ {far / 10:.0f}cm"
              "  (웹캠이 많이 숙여져 있으면 먼 쪽이 짧아요)")
        print("  ※ 화면 맨 아래 가운데는 '바닥 색 기준' 자리 → 상자가 거기를 가리면 못 찾아요")
        for target in box_targets(near, far):
            wait(f"상자를 정면, 앞 범퍼에서 약 {target / 10:.0f}cm 에 두세요 (상자 앞면이 바닥에 닿게, "
                 "웹캠 화면 맨 아래에 걸리지 않게)")
            tape = ask("  범퍼에서 상자 앞면까지 줄자 거리(mm)", target, float)
            ds = []
            for _ in range(15):
                hits = [d for d in band_hits(cam.frame(), cc, cv2)[mid] if d is not None]
                if hits:
                    ds.append(float(np.median(hits)))
                time.sleep(0.1)
            if not ds:
                print("  상자가 안 보임 — 색이 바닥과 다른지, 화면 가운데에 있는지 확인")
                continue
            d_now = float(np.median(ds))                                  # 지금 설정으로 잰 지면 거리 (웹캠 기준)
            ang = math.atan(cc.height_mm / d_now)                         # = tilt + r
            r_terms.append(ang - math.radians(cc.tilt_deg))
            d_cams.append(tape + half_len - cc.x_mm)                      # 실제 웹캠~상자 지면 거리
            print(f"  지금 설정으로는 {d_now + cc.x_mm - half_len:.0f}mm 로 보임 (줄자 {tape:.0f}mm)")
        if r_terms:
            h_new, tilt_new, err = solve_camera(r_terms, d_cams, cam_h)
            print(f"  → height_mm {cc.height_mm} → {h_new:.0f},  tilt_deg {cc.tilt_deg} → {tilt_new:.1f}  (남은 오차 {err:.1f}°)")
            changes[("camera", "height_mm")] = round(h_new)
            changes[("camera", "tilt_deg")] = round(tilt_new, 1)
            cc.height_mm, cc.tilt_deg = round(h_new), round(tilt_new, 1)
            if err > 1.5:
                print("  ※ 오차가 큼: 상자 아래 바닥 경계가 잘 안 보였을 수 있음. 한 번 더 해보세요")
    finally:
        cam.close()


def live_check(cfg):
    """정면 물체 거리 (범퍼 기준) 라이다 vs 웹캠 실시간. Ctrl+C 로 끝."""
    import cv2

    from remo_nav.lidar_ld19 import LD19Reader
    from remo_nav.vision import FloorVision, band_hits
    rd = LD19Reader(cfg.lidar, cfg.robot)
    cam = FloorVision(cfg.camera)
    half_len = cfg.robot.length_mm / 2
    mid = slice(cfg.camera.bands // 2 - 2, cfg.camera.bands // 2 + 2)
    print("정면에 상자를 두고 앞뒤로 옮겨 보세요. 두 숫자가 비슷하면 OK (Ctrl+C 끝)")
    try:
        while True:
            o = front_object(rd.points(), cfg.lidar.x_mm, cfg.lidar.y_mm)
            lid = "-" if o is None else f"{o[2] - half_len:5.0f}mm ({o[0]:+5.1f}°)"
            f = cam.frame()
            camd = "-"
            if f is not None:
                hits = [d for d in band_hits(f, cfg.camera, cv2)[mid] if d is not None]
                if hits:
                    camd = f"{np.median(hits) + cfg.camera.x_mm - half_len:5.0f}mm"
            print(f"\r  라이다 {lid:>18}   웹캠 {camd:>8}   ", end="", flush=True)
            time.sleep(0.3)
    except KeyboardInterrupt:
        print()
    finally:
        rd.close()
        cam.close()


def main():
    what = sys.argv[1] if len(sys.argv) > 1 else "all"
    cfg = load_config(CONFIG)
    if what == "check":
        live_check(cfg)
        return
    changes = {}
    if what in ("all", "lidar"):
        lidar_steps(cfg, changes)
    if what in ("all", "camera"):
        camera_steps(cfg, changes)
    print("\n================ 결과 ================")
    if not changes:
        print("바꿀 값 없음")
        return
    for (sec, key), v in changes.items():
        print(f"  {sec}.{key}: {v}")
    if input("\nconfig.yaml 에 저장할까요? (y/N) ").strip().lower() == "y":
        shutil.copy(CONFIG, CONFIG.with_suffix(".yaml.bak"))
        for (sec, key), v in changes.items():
            if not update_yaml(CONFIG, sec, key, v, add_missing=(key == "fov_deg")):
                print(f"  !! {sec}.{key} 줄을 못 찾음 — 직접 고쳐 주세요")
        print("저장함 (이전 파일: config.yaml.bak). 확인: python3 tools/calibrate.py check")


if __name__ == "__main__":
    main()
