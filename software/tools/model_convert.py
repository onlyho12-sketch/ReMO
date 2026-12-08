"""3D 모델 → 관제 화면용 파일 (remo_nav/web/model/remo.json + remo.bin).

입력
  - STEP (.stp/.step) — CATIA 등에서 내보낸 조립품. 부품 이름 유지 (tools/step_mesh.py, 외부 프로그램 없음)
  - GLB (glTF 바이너리) — 부품 이름·색 유지. STEP은 Online 3D Viewer(3dviewer.net)나 FreeCAD로 GLB 내보내기
  - STL (바이너리/ASCII). 여러 개를 주면 파일마다 부품 하나 (파일 이름으로 색을 고름)
  - occt-import-js 가 STEP을 변환한 JSON (부품 이름·색 유지)

예)
  python tools/model_convert.py remo.stp --forward x --up z
  python tools/model_convert.py remo.glb --forward x --up z
  python tools/model_convert.py parts/*.stl --forward x --up z
  python tools/model_convert.py remo_occt.json --forward -y --up z

좌표: --forward = 모델에서 로봇 정면 방향 축, --up = 위쪽 축 (CATIA 기본은 보통 --up z).
화면에서 앞뒤가 뒤집혀 보이면 --forward 부호를 바꿔서 다시 실행한다.
모델은 바퀴 바닥이 지면(높이 0)에, 앞뒤·좌우 중심이 로봇 중심에 오도록 옮긴다.
"""
from __future__ import annotations

import argparse
import json
import re
import struct
import sys
from pathlib import Path

import numpy as np

OUT_DIR = Path(__file__).resolve().parent.parent / "remo_nav" / "web" / "model"
AXES = {"x": (1, 0, 0), "y": (0, 1, 0), "z": (0, 0, 1)}

# 부품 이름 키워드 → 색 (0~1). 관제 화면 톤: 네이비 포인트 + 무채색
COLOR_RULES = [
    (r"바퀴|wheel|pololu|tire|타이어", (0.13, 0.13, 0.14)),
    (r"xl-?430|dynamixel|편심모터", (0.17, 0.18, 0.19)),
    (r"jgb", (0.74, 0.76, 0.79)),
    (r"프로파일|profile|메인프레임|frame|2020|레일|rail", (0.80, 0.82, 0.84)),
    (r"아크릴|acryl", (0.86, 0.90, 0.94)),
    (r"적재함|덮개|칸막이", (0.90, 0.89, 0.87)),
    (r"생수|bottle|ref_|500ml", (0.62, 0.80, 0.95)),
    (r"베어링|bearing|볼트|bolt|너트|nut|_축|^02_|shaft|허브|hub|어댑터|adapter", (0.58, 0.60, 0.63)),
    (r"라이다|lidar|카메라|camera|웹캠|tof", (0.20, 0.21, 0.23)),
]
DEFAULT_COLOR = (0.0, 0.17, 0.37)  # 네이비 (3D 프린팅 부품)


def color_for(name: str):
    for pat, col in COLOR_RULES:
        if re.search(pat, name, re.IGNORECASE):
            return col
    return DEFAULT_COLOR


def decode_step_name(s: str) -> str:
    """STEP 문자열의 \\X2\\....\\X0\\ (UTF-16 16진수) 를 한글로."""
    def rep(m):
        h = m.group(1)
        return "".join(chr(int(h[i:i + 4], 16)) for i in range(0, len(h), 4))
    return re.sub(r"\\X2\\([0-9A-Fa-f]+)\\X0\\", rep, s)


def read_stl(path: Path):
    data = path.read_bytes()
    if len(data) >= 84:
        n = struct.unpack_from("<I", data, 80)[0]
        if 84 + n * 50 == len(data):  # 바이너리
            rec = np.frombuffer(data, dtype=np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]), count=n, offset=84)
            return rec["v"].reshape(-1, 3).astype(np.float64)
    txt = data.decode("utf-8", errors="ignore")
    v = re.findall(r"vertex\s+([-+0-9.eE]+)\s+([-+0-9.eE]+)\s+([-+0-9.eE]+)", txt)
    if not v:
        raise SystemExit(f"STL을 읽을 수 없음: {path}")
    return np.array(v, dtype=np.float64)


def parts_from_stl(paths):
    parts = []
    for p in paths:
        tri = read_stl(p)
        parts.append({"name": p.stem, "pos": tri, "idx": None, "color": color_for(p.stem)})
    return parts


def _srgb(c):
    """glTF 색(선형) → 화면 색(sRGB)."""
    c = max(0.0, min(1.0, float(c)))
    return 12.92 * c if c <= 0.0031308 else 1.055 * c ** (1 / 2.4) - 0.055


def _quat_mat(q):
    x, y, z, w = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def parts_from_glb(path: Path):
    data = path.read_bytes()
    magic, ver, total = struct.unpack_from("<4sII", data, 0)
    if magic != b"glTF" or ver != 2:
        raise SystemExit(f"glTF 2.0 바이너리(GLB)가 아님: {path}")
    gltf, binchunk, off = None, b"", 12
    while off < len(data):
        clen, ctype = struct.unpack_from("<I4s", data, off)
        chunk = data[off + 8: off + 8 + clen]
        if ctype == b"JSON":
            gltf = json.loads(chunk.decode("utf-8"))
        elif ctype == b"BIN\0":
            binchunk = chunk
        off += 8 + clen
    if gltf is None:
        raise SystemExit("GLB에 JSON이 없음")
    COMP = {5120: "i1", 5121: "u1", 5122: "<i2", 5123: "<u2", 5125: "<u4", 5126: "<f4"}
    NCOMP = {"SCALAR": 1, "VEC2": 2, "VEC3": 3, "VEC4": 4}

    def accessor(i):
        a = gltf["accessors"][i]
        bv = gltf["bufferViews"][a["bufferView"]]
        if bv.get("buffer", 0) != 0:
            raise SystemExit("외부 버퍼를 쓰는 glTF는 지원 안 함 (GLB로 내보내기)")
        dt = np.dtype(COMP[a["componentType"]])
        n, k = a["count"], NCOMP[a["type"]]
        start = bv.get("byteOffset", 0) + a.get("byteOffset", 0)
        stride = bv.get("byteStride", 0) or dt.itemsize * k
        raw = np.frombuffer(binchunk, dtype=np.uint8, count=stride * (n - 1) + dt.itemsize * k, offset=start)
        rows = np.lib.stride_tricks.as_strided(raw, shape=(n, dt.itemsize * k), strides=(stride, 1))
        return np.ascontiguousarray(rows).view(dt).reshape(n, k) if k > 1 else np.ascontiguousarray(rows).view(dt).reshape(n)

    def local(node):
        M = np.eye(4)
        if "matrix" in node:
            return np.array(node["matrix"], dtype=np.float64).reshape(4, 4).T  # 열 우선
        S = np.diag(node.get("scale", [1, 1, 1]))
        R = _quat_mat(node.get("rotation", [0, 0, 0, 1]))
        M[:3, :3] = R @ S
        M[:3, 3] = node.get("translation", [0, 0, 0])
        return M

    parts = []
    mats = gltf.get("materials", [])

    def walk(i, parent, path_name):
        node = gltf["nodes"][i]
        M = parent @ local(node)
        name = node.get("name") or path_name
        if "mesh" in node:
            mesh = gltf["meshes"][node["mesh"]]
            mname = node.get("name") or mesh.get("name") or name or f"part{len(parts)}"
            for prim in mesh["primitives"]:
                if prim.get("mode", 4) != 4 or "POSITION" not in prim["attributes"]:
                    continue
                pos = accessor(prim["attributes"]["POSITION"]).astype(np.float64)
                pos = pos @ M[:3, :3].T + M[:3, 3]
                idx = accessor(prim["indices"]).astype(np.int64) if "indices" in prim else np.arange(len(pos))
                col = None
                if "material" in prim and prim["material"] < len(mats):
                    f = mats[prim["material"]].get("pbrMetallicRoughness", {}).get("baseColorFactor")
                    if f and not all(abs(v - 1.0) < 1e-6 for v in f[:3]):
                        col = tuple(round(_srgb(v), 4) for v in f[:3])
                parts.append({"name": decode_step_name(mname), "pos": pos, "idx": idx,
                              "color": col or color_for(decode_step_name(mname))})
        for c in node.get("children", []):
            walk(c, M, name)

    scene = gltf["scenes"][gltf.get("scene", 0)]
    for r in scene["nodes"]:
        walk(r, np.eye(4), "")
    return parts


def parts_from_occt(path: Path):
    res = json.loads(path.read_text(encoding="utf-8"))
    parts = []
    for i, m in enumerate(res.get("meshes", [])):
        name = decode_step_name(m.get("name") or f"part{i}")
        pos = np.asarray(m["attributes"]["position"]["array"], dtype=np.float64).reshape(-1, 3)
        idx = np.asarray(m["index"]["array"], dtype=np.int64)
        col = tuple(m["color"]) if m.get("color") else color_for(name)
        if max(col) > 1.0:
            col = tuple(c / 255 for c in col)
        parts.append({"name": name, "pos": pos, "idx": idx, "color": col})
    return parts


def axis(s: str):
    sign = -1.0 if s.startswith("-") else 1.0
    return sign * np.array(AXES[s.lstrip("+-")], dtype=np.float64)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("inputs", nargs="+", type=Path)
    ap.add_argument("--forward", default="x", help="모델에서 로봇 정면 축 (x, -x, y, -y, z, -z)")
    ap.add_argument("--up", default="z", help="모델에서 위쪽 축")
    ap.add_argument("--unit", default="auto", help="모델 단위 → m 배율 (mm면 0.001, m면 1). auto = 크기로 판단")
    ap.add_argument("--name", default="ReMO CAD 모델")
    ap.add_argument("--out", type=Path, default=OUT_DIR)
    args = ap.parse_args()

    if len(args.inputs) == 1 and args.inputs[0].suffix.lower() == ".json":
        parts = parts_from_occt(args.inputs[0])
    elif len(args.inputs) == 1 and args.inputs[0].suffix.lower() in (".stp", ".step"):
        import time

        from step_mesh import read_step
        t0 = time.time()
        raw, stats = read_step(args.inputs[0])
        parts = [{"name": p["name"], "pos": p["pos"], "idx": p["idx"], "color": color_for(p["name"])} for p in raw]
        print(f"STEP 변환 {time.time() - t0:.1f}초 · 면 종류: " + ", ".join(f"{k} {v}" for k, v in sorted(stats.items())))
    elif len(args.inputs) == 1 and args.inputs[0].suffix.lower() == ".glb":
        parts = parts_from_glb(args.inputs[0])
    else:
        bad = [p for p in args.inputs if p.suffix.lower() != ".stl"]
        if bad:
            raise SystemExit(f"STEP, GLB, STL 또는 occt JSON만 받습니다: {bad[0]}")
        parts = parts_from_stl(args.inputs)
    if not parts:
        raise SystemExit("부품이 없습니다")

    F, U = axis(args.forward), axis(args.up)
    if abs(F @ U) > 1e-9:
        raise SystemExit("--forward 와 --up 은 서로 다른 축이어야 합니다")
    Lft = np.cross(U, F)
    if args.unit == "auto":
        raw = np.vstack([p["pos"] for p in parts])
        extent = float((raw.max(0) - raw.min(0)).max())
        unit = 0.001 if extent > 20 else 1.0  # 로봇 크기 약 0.4m: 20보다 크면 mm로 봄
        print(f"단위 자동 판단: 가장 긴 변 {extent:.3g} → {'mm' if unit == 0.001 else 'm'}")
    else:
        unit = float(args.unit)
    # 모델 → three.js (x = 오른쪽, y = 위, z = 뒤), m 단위
    R = np.stack([-Lft, U, -F]) * unit
    allp = np.vstack([p["pos"] for p in parts]) @ R.T
    lo, hi = allp.min(0), allp.max(0)
    shift = np.array([-(lo[0] + hi[0]) / 2, -lo[1], -(lo[2] + hi[2]) / 2])

    blob = bytearray()
    meta = {"name": args.name, "bin": "remo.bin", "flat": False, "parts": []}
    tris = 0
    for p in parts:
        pos = (p["pos"] @ R.T + shift).astype("<f4")
        idx = p["idx"] if p["idx"] is not None else np.arange(len(pos))
        if p["idx"] is None:
            meta["flat"] = True  # STL은 꼭짓점을 공유하지 않으므로 면마다 평평하게 칠함
        idx16 = len(pos) < 65536
        idx = idx.astype("<u2" if idx16 else "<u4")
        while len(blob) % 4:
            blob += b"\0"
        po = len(blob); blob += pos.tobytes()
        while len(blob) % 4:
            blob += b"\0"
        io = len(blob); blob += idx.tobytes()
        meta["parts"].append({"name": p["name"], "color": [round(c, 4) for c in p["color"]],
                              "pos": [po, pos.size], "idx": [io, idx.size], "idx16": idx16})
        tris += idx.size // 3
    size = (hi - lo)
    meta["size_m"] = [round(float(size[0]), 4), round(float(size[1]), 4), round(float(size[2]), 4)]  # 폭, 높이, 길이

    args.out.mkdir(parents=True, exist_ok=True)
    (args.out / "remo.bin").write_bytes(bytes(blob))
    (args.out / "remo.json").write_text(json.dumps(meta, ensure_ascii=False, indent=1), encoding="utf-8")
    print(f"부품 {len(parts)}개 · 삼각형 {tris:,}개 · {len(blob) / 1e6:.1f} MB → {args.out}")
    print(f"크기: 폭 {size[0] * 1000:.0f} mm · 높이 {size[1] * 1000:.0f} mm · 길이 {size[2] * 1000:.0f} mm")
    if size[2] < size[0] * 0.6:
        print("※ 길이가 폭보다 많이 짧습니다. 정면 축(--forward)이 맞는지 확인하세요.", file=sys.stderr)
    if tris > 600_000:
        print("※ 삼각형이 많아 노트북에서 느릴 수 있습니다. CATIA STL 내보내기 정밀도(sag)를 키워 보세요.", file=sys.stderr)


if __name__ == "__main__":
    main()
