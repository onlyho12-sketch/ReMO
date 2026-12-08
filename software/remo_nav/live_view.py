"""실제 센서 실시간 보기 (--view).

왼쪽: 로봇을 위에서 본 그림 (위쪽 = 로봇 정면). 라이다·카메라·ToF 점과 현재 판단.
오른쪽: 웹캠 화면. 바닥이 아니라고 본 픽셀을 빨갛게 칠한다 (floor_thresh 튜닝용).
노트북이나 Pi 데스크톱(모니터·VNC)에서 띄운다. SSH 터미널만으로는 창이 안 뜬다.
"""
from __future__ import annotations

import numpy as np

CLASS_COLOR = {"clear": "#2e7d32", "low": "#ef6c00", "tall": "#c62828"}
CLASS_TEXT = {"clear": "비어 있음", "low": "낮은 턱 → 넘기", "tall": "넘을 수 없음 → 우회"}


def _top(pts):
    """로봇 좌표(전방 +x, 왼쪽 +y) → 그림 좌표(가로 = 오른쪽 +, 세로 = 전방)."""
    pts = np.asarray(pts, float).reshape(-1, 2)
    return np.column_stack([-pts[:, 1], pts[:, 0]])


class LiveView:
    def __init__(self, cfg, range_mm: float = 2000):
        import matplotlib.pyplot as plt

        from .sim import setup_korean_font

        setup_korean_font(plt)
        plt.ion()
        self.plt = plt
        self.cfg = cfg
        self.fig, (ax, cam_ax) = plt.subplots(1, 2, figsize=(12, 6.2), gridspec_kw={"width_ratios": [1, 1.15]})
        self.fig.canvas.manager.set_window_title("ReMO 센서 실시간 보기")
        self.ax, self.cam_ax = ax, cam_ax

        hw, hl = cfg.robot.width_mm / 2, cfg.robot.length_mm / 2
        ax.set_aspect("equal")
        ax.set_xlim(-range_mm * 0.7, range_mm * 0.7)
        ax.set_ylim(-hl - 100, range_mm)
        ax.grid(alpha=0.3)
        ax.set_xlabel("좌우 (mm, 오른쪽 +)")
        ax.set_ylabel("로봇 중심에서 전방 (mm)")
        ax.add_patch(plt.Rectangle((-hw, -hl), 2 * hw, 2 * hl, fc="#e0e0e0", ec="#555"))
        ax.annotate("", xy=(0, hl + 120), xytext=(0, hl), arrowprops=dict(arrowstyle="->", color="#555"))
        cw = hw + cfg.safety.side_margin_mm
        for x in (-cw, cw):
            ax.plot([x, x], [hl, range_mm], ls="--", c="#9e9e9e", lw=0.8)
        ax.axhline(hl + cfg.safety.stop_distance_mm, c="#c62828", lw=0.7, ls=":")
        ax.axhline(hl + cfg.safety.slow_distance_mm, c="#ef6c00", lw=0.7, ls=":")
        ax.text(cw + 20, hl + cfg.safety.stop_distance_mm, "정지 거리", fontsize=8, color="#c62828", va="bottom")
        ax.text(cw + 20, hl + cfg.safety.slow_distance_mm, "감속 거리", fontsize=8, color="#ef6c00", va="bottom")

        empty = np.zeros((0, 2))
        self.mem = ax.scatter(empty[:, 0], empty[:, 1], s=8, c="#bdbdbd", label="기억")
        self.lidar = ax.scatter(empty[:, 0], empty[:, 1], s=6, c="#1565c0", label=f"라이다 ({cfg.lidar.height_mm}mm 위)")
        self.vision = ax.scatter(empty[:, 0], empty[:, 1], s=40, c="#ef6c00", marker="s",
                                 label="카메라 (바닥 아님, 높이 모름)")
        (self.tof,) = ax.plot([], [], "x", c="#c62828", ms=13, mew=3, label=f"ToF ({cfg.tof.height_mm}mm 위)")
        ax.legend(loc="upper center", bbox_to_anchor=(0.5, -0.13), ncol=2, fontsize=8, frameon=False)
        ax.set_title("위에서 본 모습 (위쪽 = 로봇 정면)", loc="left", fontsize=10)
        self.title = self.fig.text(0.01, 0.985, "", ha="left", va="top", fontsize=11.5, fontweight="bold")
        self.fig.subplots_adjust(left=0.08, right=0.99, top=0.84, bottom=0.2, wspace=0.08)

        cam_ax.axis("off")
        cam_ax.set_title("웹캠 — 빨강 = 바닥이 아님, 노란 상자 = 바닥 색 기준 영역", fontsize=10)
        self.cam_img = None
        self.cam_msg = cam_ax.text(0.5, 0.5, "카메라 꺼짐 또는 프레임 없음", ha="center", va="center",
                                   transform=cam_ax.transAxes, color="#777")

    def alive(self) -> bool:
        return self.plt.fignum_exists(self.fig.number)

    def update(self, lidar, tof_mm, vision, scene, cmd, cam=None):
        cfg = self.cfg
        self.mem.set_offsets(_top(scene.all_pts))
        self.lidar.set_offsets(_top(lidar))
        self.vision.set_offsets(_top(vision))
        if tof_mm is not None:
            self.tof.set_data([-cfg.tof.y_mm], [cfg.tof.x_mm + tof_mm])
        else:
            self.tof.set_data([], [])

        cls = scene.front_class
        tof_txt = "없음" if tof_mm is None else f"{tof_mm:.0f}"
        self.title.set_text(
            f"{cmd.state}  v={cmd.v:.0f}mm/s  w={cmd.w:+.2f}  mode={cmd.mode}   {cmd.note}\n"
            f"정면: {CLASS_TEXT.get(cls, cls)}  ·  넘을 수 없음 {min(scene.front_tall_mm, 9999):.0f}mm"
            f"  ·  전체 {min(scene.front_any_mm, 9999):.0f}mm  ·  라이다 {len(lidar)}점  ToF {tof_txt}")
        self.title.set_color(CLASS_COLOR.get(cls, "black"))

        if cam is not None:
            small, mask = cam
            rgb = small[:, :, ::-1].astype(np.float32)
            m = mask.astype(bool)
            rgb[m] = rgb[m] * 0.45 + np.array([230, 30, 30]) * 0.55
            rgb = rgb.clip(0, 255).astype(np.uint8)
            if self.cam_img is None:
                self.cam_img = self.cam_ax.imshow(rgb)
                h, w = mask.shape[:2]
                self.cam_ax.add_patch(self.plt.Rectangle((w // 3, h - 12), w // 3, 11, fill=False, ec="yellow", lw=1.5))
                self.cam_msg.set_visible(False)
            else:
                self.cam_img.set_data(rgb)

        self.fig.canvas.draw_idle()
        self.plt.pause(0.001)
