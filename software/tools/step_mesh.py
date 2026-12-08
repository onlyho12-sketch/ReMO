"""STEP(AP203/AP214) B-rep → 삼각형 메쉬. Python + numpy만 사용 (외부 CAD 커널 없음).

관제 화면에 보여 줄 용도라 정밀 가공용이 아니다.
  - 면: 평면 · 원통 · 원뿔 · 구 · 토러스는 정확한 곡면 위에 점을 놓고, 자유곡면(B-spline)은 근사
  - 모서리: 직선 · 원 · B-spline(유리 포함)
  - 조립: NEXT_ASSEMBLY_USAGE_OCCURRENCE + ITEM_DEFINED_TRANSFORMATION 배치를 따라감
사용은 model_convert.py 가 한다:  python tools/model_convert.py remo.stp
"""
from __future__ import annotations

import math
import re
from collections import defaultdict

import numpy as np

TWO_PI = 2 * math.pi
TOL_MM = 0.1  # 화면용 허용 오차: 곡선과 직선 조각 사이 거리


def step_angle(R):
    """반지름 R(mm)에서 허용 오차를 지키는 최대 각도 (10°~60°)."""
    if R <= TOL_MM:
        return math.radians(60)
    return min(math.radians(60), max(math.radians(10), 2 * math.acos(1 - TOL_MM / R)))


# ====================================================================== 파싱
class Ref(int):
    pass


class Enum(str):
    pass


_TOK = re.compile(r"""\s*(?:
    (?P<str>'(?:[^']|'')*') |
    (?P<ref>\#\d+) |
    (?P<enum>\.[A-Z_0-9]+\.) |
    (?P<num>[-+]?(?:\d+\.?\d*|\.\d+)(?:[eE][-+]?\d+)?) |
    (?P<kw>[A-Z_][A-Z_0-9]*) |
    (?P<sym>[(),$*])
)""", re.X)


def _tokens(s):
    pos, n = 0, len(s)
    while pos < n:
        m = _TOK.match(s, pos)
        if not m:
            if s[pos:].strip() == "":
                return
            raise ValueError(f"STEP 해석 오류 근처: {s[pos:pos + 40]!r}")
        pos = m.end()
        kind = m.lastgroup
        yield kind, m.group(kind)


def _parse_list(it):
    """'(' 다음부터 ')' 까지 값 목록."""
    out = []
    for kind, val in it:
        if kind == "sym":
            if val == ")":
                return out
            if val == "(":
                out.append(_parse_list(it))
            elif val == "$":
                out.append(None)
            elif val == "*":
                out.append("*")
            # ',' 는 건너뜀
        elif kind == "str":
            out.append(val[1:-1].replace("''", "'"))
        elif kind == "ref":
            out.append(Ref(int(val[1:])))
        elif kind == "enum":
            out.append(Enum(val[1:-1]))
        elif kind == "num":
            out.append(float(val) if any(c in val for c in ".eE") else int(val))
        elif kind == "kw":  # 형식 붙은 값: LENGTH_MEASURE(0.005)
            nk, nv = next(it)
            assert nv == "("
            out.append((val, _parse_list(it)))
    return out


def parse_step(text: str) -> dict:
    """id → {TYPE: args} (복합 엔티티는 타입이 여러 개)."""
    data = text[text.index("DATA;") + 5: text.rindex("ENDSEC;")]
    ents = {}
    # 문자열 안의 ; 를 피해서 문장 단위로 자르기
    stmts, buf, inq = [], [], False
    for ch in data:
        if ch == "'":
            inq = not inq
        if ch == ";" and not inq:
            stmts.append("".join(buf))
            buf = []
        else:
            buf.append(ch)
    for st in stmts:
        st = st.strip()
        if not st.startswith("#"):
            continue
        eq = st.index("=")
        eid = int(st[1:eq])
        body = st[eq + 1:].strip()
        it = _tokens(body)
        types = {}
        if body.startswith("("):
            next(it)
            while True:
                kind, val = next(it)
                if kind == "sym" and val == ")":
                    break
                nk, nv = next(it)
                types[val] = _parse_list(it)
        else:
            kind, val = next(it)
            next(it)
            types[val] = _parse_list(it)
        ents[eid] = types
    return ents


def decode_name(s: str) -> str:
    def rep(m):
        h = m.group(1)
        return "".join(chr(int(h[i:i + 4], 16)) for i in range(0, len(h), 4))
    return re.sub(r"\\X2\\([0-9A-Fa-f]+)\\X0\\", rep, s or "")


# ====================================================================== 기하
class Geo:
    def __init__(self, ents):
        self.e = ents
        self.edge_cache = {}

    def one(self, i, t=None):
        d = self.e[i]
        if t:
            return d[t]
        return next(iter(d.items()))

    def point(self, i):
        t, a = self.one(i)
        if t == "VERTEX_POINT":
            return self.point(a[1])
        return np.array(a[1], dtype=float)

    def direction(self, i):
        v = np.array(self.one(i, "DIRECTION")[1], dtype=float)
        return v / np.linalg.norm(v)

    def placement(self, i):
        a = self.one(i, "AXIS2_PLACEMENT_3D")
        o = self.point(a[1])
        z = self.direction(a[2]) if a[2] is not None else np.array([0, 0, 1.0])
        x = self.direction(a[3]) if len(a) > 3 and a[3] is not None else None
        if x is None or abs(x @ z) > 0.999:
            x = np.array([1.0, 0, 0]) if abs(z[0]) < 0.9 else np.array([0, 1.0, 0])
        x = x - (x @ z) * z
        x /= np.linalg.norm(x)
        return o, x, np.cross(z, x), z

    def matrix(self, i):
        o, x, y, z = self.placement(i)
        M = np.eye(4)
        M[:3, 0], M[:3, 1], M[:3, 2], M[:3, 3] = x, y, z, o
        return M

    # ------------------------------------------------------------ 곡선
    def bspline_curve(self, d):
        if "B_SPLINE_CURVE_WITH_KNOTS" in d and "B_SPLINE_CURVE" not in d:
            a = d["B_SPLINE_CURVE_WITH_KNOTS"]
            deg, cps, mults, knots = a[1], a[2], a[6], a[7]
            w = None
        else:
            b = d["B_SPLINE_CURVE"]
            deg, cps = b[0], b[1]
            k = d["B_SPLINE_CURVE_WITH_KNOTS"]
            mults, knots = k[0], k[1]
            w = np.array(d["RATIONAL_B_SPLINE_CURVE"][0], dtype=float) if "RATIONAL_B_SPLINE_CURVE" in d else None
        P = np.array([self.point(c) for c in cps])
        U = np.repeat(np.array(knots, dtype=float), mults)
        return deg, P, U, w

    @staticmethod
    def deboor(deg, P, U, w, ts):
        n = len(P)
        Pw = np.hstack([P * w[:, None], w[:, None]]) if w is not None else np.hstack([P, np.ones((n, 1))])
        out = []
        for t in ts:
            k = int(np.searchsorted(U, t, side="right") - 1)
            k = min(max(k, deg), n - 1)
            d = [Pw[j + k - deg].copy() for j in range(deg + 1)]
            for r in range(1, deg + 1):
                for j in range(deg, r - 1, -1):
                    den = U[j + 1 + k - r] - U[j + k - deg]
                    al = 0.0 if den == 0 else (t - U[j + k - deg]) / den
                    d[j] = (1 - al) * d[j - 1] + al * d[j]
            out.append(d[deg][:3] / d[deg][3])
        return np.array(out)

    def edge_poly(self, eid):
        """EDGE_CURVE 를 시작 꼭짓점 → 끝 꼭짓점 방향의 꺾은선으로."""
        if eid in self.edge_cache:
            return self.edge_cache[eid]
        a = self.one(eid, "EDGE_CURVE")
        p1, p2 = self.point(a[1]), self.point(a[2])
        cid, same = a[3], a[4] == "T"
        d = self.e[cid]
        if "LINE" in d:
            pts = np.array([p1, p2])
        elif "CIRCLE" in d:
            c = d["CIRCLE"]
            o, x, y, z = self.placement(c[1])
            R = float(c[2])
            ang = lambda p: math.atan2((p - o) @ y, (p - o) @ x)
            a1, a2 = ang(p1), ang(p2)
            if same:
                sweep = (a2 - a1) % TWO_PI
            else:
                sweep = -((a1 - a2) % TWO_PI)
            if abs(sweep) < 1e-9 or np.linalg.norm(p1 - p2) < 1e-6:
                sweep = TWO_PI if same else -TWO_PI
            n = max(1, int(math.ceil(abs(sweep) / step_angle(R))))
            t = a1 + np.linspace(0, sweep, n + 1)
            pts = o + R * (np.cos(t)[:, None] * x + np.sin(t)[:, None] * y)
            pts[0], pts[-1] = p1, p2
        elif "B_SPLINE_CURVE_WITH_KNOTS" in d:
            deg, P, U, w = self.bspline_curve(d)
            t0, t1 = U[deg], U[len(U) - deg - 1]
            span = float(np.sum(np.linalg.norm(np.diff(P, axis=0), axis=1)))  # 제어 다각형 길이 ≈ 곡선 길이 이상
            m = int(min(64, max(6, span / 1.5 + 4)))
            pts = self.deboor(deg, P, U, w, np.linspace(t0, t1, m))
            if not same:
                pts = pts[::-1]
            pts[0], pts[-1] = p1, p2
        else:  # 모르는 곡선은 직선으로
            pts = np.array([p1, p2])
        self.edge_cache[eid] = pts
        return pts

    def loop(self, lid):
        t, a = self.one(lid)
        if t == "VERTEX_LOOP":
            return np.array([self.point(a[1])])
        pts = []
        for oe in a[1]:
            o = self.one(oe, "ORIENTED_EDGE")
            poly = self.edge_poly(o[3])
            if o[4] != "T":
                poly = poly[::-1]
            pts.append(poly if not pts else poly[1:])
        pts = np.vstack(pts)
        if len(pts) > 2 and np.linalg.norm(pts[0] - pts[-1]) < 1e-6:
            pts = pts[:-1]
        return pts


# ====================================================================== 2D 삼각분할 (귀 자르기 + 구멍 잇기)
def _area(p):
    x, y = p[:, 0], p[:, 1]
    return 0.5 * float(np.dot(x, np.roll(y, -1)) - np.dot(np.roll(x, -1), y))


def _cross(o, a, b):
    return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])


def _in_tri(p, a, b, c, eps=1e-12):
    return (_cross(a, b, p) >= -eps) and (_cross(b, c, p) >= -eps) and (_cross(c, a, p) >= -eps)


def _bridge(poly, P, hole):
    """poly: 꼭짓점 번호 목록(반시계), hole: 구멍 꼭짓점 번호(시계). 오른쪽 끝에서 잇는 다리."""
    hm = max(range(len(hole)), key=lambda i: P[hole[i], 0])
    M = P[hole[hm]]
    best, bx, bi = None, math.inf, -1
    n = len(poly)
    for i in range(n):
        a, b = P[poly[i]], P[poly[(i + 1) % n]]
        if (a[1] - M[1]) * (b[1] - M[1]) > 0 or a[1] == b[1]:
            continue
        t = (M[1] - a[1]) / (b[1] - a[1])
        x = a[0] + t * (b[0] - a[0])
        if x >= M[0] - 1e-12 and x < bx:
            bx, best = x, (i, (i + 1) % n)
    if best is None:
        bi = min(range(n), key=lambda i: np.sum((P[poly[i]] - M) ** 2))
    else:
        i, j = best
        bi = i if P[poly[i], 0] > P[poly[j], 0] else j
        I = np.array([bx, M[1]])
        Pc = P[poly[bi]]
        # 삼각형 M-I-Pc 안의 오목 꼭짓점이 있으면 그중 각도가 가장 작은 것
        cand = []
        for k in range(n):
            q = P[poly[k]]
            if k == bi:
                continue
            tri = (M, I, Pc) if _cross(M, I, Pc) > 0 else (M, Pc, I)
            if _in_tri(q, *tri, eps=-1e-12):
                prev, nxt = P[poly[k - 1]], P[poly[(k + 1) % n]]
                if _cross(prev, q, nxt) <= 0:
                    d = q - M
                    cand.append((abs(d[1]) / (np.hypot(*d) + 1e-12), np.hypot(*d), k))
        if cand:
            bi = min(cand)[2]
    hole_seq = hole[hm:] + hole[:hm] + [hole[hm]]
    return poly[:bi + 1] + hole_seq + poly[bi:]


def triangulate(outer, holes=()):
    """outer: (n,2), holes: [(m,2)…] → 삼각형 (k,3) 꼭짓점 번호 (outer, holes 순서로 이어 붙인 번호)."""
    pts = [np.asarray(outer, float)] + [np.asarray(h, float) for h in holes]
    P = np.vstack(pts)
    offs = np.cumsum([0] + [len(p) for p in pts])
    poly = list(range(offs[0], offs[1]))
    if _area(P[poly]) < 0:
        poly.reverse()
    hl = []
    for k in range(1, len(pts)):
        h = list(range(offs[k], offs[k + 1]))
        if len(h) < 3:
            continue
        if _area(P[h]) > 0:
            h.reverse()
        hl.append(h)
    for h in sorted(hl, key=lambda h: -P[h, 0].max()):
        poly = _bridge(poly, P, h)
    Q = [(float(x), float(y)) for x, y in P]
    V = poly[:]
    tris = []

    def cross(i, j, k):
        (ax, ay), (bx, by), (cx, cy) = Q[i], Q[j], Q[k]
        return (bx - ax) * (cy - ay) - (by - ay) * (cx - ax)

    i, stall = 0, 0
    while len(V) > 3:
        n = len(V)
        i %= n
        a, b, c = V[i - 1], V[i], V[(i + 1) % n]
        ok = cross(a, b, c) > 1e-14
        if ok:
            (ax, ay), (bx, by), (cx, cy) = Q[a], Q[b], Q[c]
            for k in range(n):
                q = V[k]
                if q == a or q == b or q == c or Q[q] == Q[a] or Q[q] == Q[b] or Q[q] == Q[c]:
                    continue
                if cross(V[k - 1], q, V[(k + 1) % n]) > 0:  # 볼록 꼭짓점은 귀를 막지 않음
                    continue
                px, py = Q[q]
                if ((bx - ax) * (py - ay) - (by - ay) * (px - ax) >= 0 and
                        (cx - bx) * (py - by) - (cy - by) * (px - bx) >= 0 and
                        (ax - cx) * (py - cy) - (ay - cy) * (px - cx) >= 0):
                    ok = False
                    break
        if ok:
            tris.append((a, b, c))
            del V[i]
            stall = 0
            continue
        i += 1
        stall += 1
        if stall > n:  # 한 바퀴 돌도록 귀가 없음: 가장 납작한 꼭짓점을 잘라 냄
            k = min(range(n), key=lambda k: abs(cross(V[k - 1], V[k], V[(k + 1) % n])))
            if abs(cross(V[k - 1], V[k], V[(k + 1) % n])) > 1e-9:
                tris.append((V[k - 1], V[k], V[(k + 1) % n]))
            del V[k]
            stall = 0
    if len(V) == 3:
        tris.append(tuple(V))
    return np.array(tris, dtype=np.int64).reshape(-1, 3)


# ====================================================================== 곡면
class Surface:
    """(u, v) ↔ 3D. u는 축 둘레 각도 (구·토러스는 v도 각도)."""

    def __init__(self, geo, sid):
        self.kind, a = geo.one(sid)
        self.ok = True
        if self.kind == "PLANE":
            self.o, self.x, self.y, self.z = geo.placement(a[1])
        elif self.kind in ("CYLINDRICAL_SURFACE", "CONICAL_SURFACE", "SPHERICAL_SURFACE", "TOROIDAL_SURFACE"):
            self.o, self.x, self.y, self.z = geo.placement(a[1])
            self.R = float(a[2])
            self.r2 = float(a[3]) if len(a) > 3 and a[3] is not None else 0.0  # 원뿔: 반각, 토러스: 관 반지름
        else:
            self.ok = False

    def to_uv(self, p):
        l = p - self.o
        lx, ly, lz = l @ self.x, l @ self.y, l @ self.z
        u = np.arctan2(ly, lx)
        if self.kind in ("CYLINDRICAL_SURFACE", "CONICAL_SURFACE"):
            v = lz
        elif self.kind == "SPHERICAL_SURFACE":
            v = np.arcsin(np.clip(lz / self.R, -1, 1))
        else:  # 토러스
            rho = np.hypot(lx, ly) - self.R
            v = np.arctan2(lz, rho)
        return np.column_stack([u, v])

    def radius(self, v):
        if self.kind == "CONICAL_SURFACE":
            return self.R + v * math.tan(self.r2)
        return self.R

    def eval(self, uv):
        u, v = uv[:, 0], uv[:, 1]
        cu, su = np.cos(u)[:, None], np.sin(u)[:, None]
        if self.kind in ("CYLINDRICAL_SURFACE", "CONICAL_SURFACE"):
            r = self.radius(v)[:, None] if self.kind == "CONICAL_SURFACE" else self.R
            return self.o + r * (cu * self.x + su * self.y) + v[:, None] * self.z
        if self.kind == "SPHERICAL_SURFACE":
            cv, sv = np.cos(v)[:, None], np.sin(v)[:, None]
            return self.o + self.R * cv * (cu * self.x + su * self.y) + self.R * sv * self.z
        cv, sv = np.cos(v)[:, None], np.sin(v)[:, None]
        return self.o + (self.R + self.r2 * cv) * (cu * self.x + su * self.y) + self.r2 * sv * self.z

    def scale(self):
        """(u, v) → 곡면 위 실제 길이 비율 (삼각분할할 때 모양이 찌그러지지 않게)."""
        if self.kind == "CYLINDRICAL_SURFACE":
            return np.array([self.R, 1.0])
        if self.kind == "CONICAL_SURFACE":
            return np.array([max(abs(self.R), 1.0), 1.0])
        if self.kind == "SPHERICAL_SURFACE":
            return np.array([self.R, self.R])
        return np.array([self.R + self.r2, self.r2])

    @property
    def angular_v(self):
        return self.kind in ("SPHERICAL_SURFACE", "TOROIDAL_SURFACE")


MAX_ANGLE = math.radians(15)


def _refine(sf, uv, xyz, tris):
    """곡면 삼각형의 각도 폭이 15°를 넘으면 그 변을 반으로 나누고 곡면 위 점을 추가.
    원통·원뿔은 둘레(u) 방향만 휘므로 u만 본다 — 길이 방향으로는 쪼개지 않음."""
    uv, xyz = [np.asarray(x, float) for x in uv], list(xyz)
    out, mids, stack = [], {}, [tuple(t) for t in tris]
    av = sf.angular_v
    lim = step_angle(sf.R if sf.kind != "TOROIDAL_SURFACE" else sf.R + sf.r2)
    while stack:
        a, b, c = stack.pop()
        ed = ((a, b, c), (b, c, a), (c, a, b))
        ext = []
        for i, j, _ in ed:
            d = np.abs(uv[i] - uv[j])
            ext.append(max(d[0], d[1]) if av else d[0])
        k = int(np.argmax(ext))
        if ext[k] <= lim or len(uv) > 20000:
            out.append((a, b, c))
            continue
        i, j, o = ed[k]
        key = (min(i, j), max(i, j))
        m = mids.get(key)
        if m is None:
            mu = (uv[i] + uv[j]) / 2
            uv.append(mu)
            xyz.append(sf.eval(mu[None])[0])
            m = mids[key] = len(uv) - 1
        stack.append((i, m, o))
        stack.append((m, j, o))
    return np.array(xyz), np.array(out, dtype=np.int64).reshape(-1, 3)


def _strip(sf, loops_uv, n_u):
    """u가 한 바퀴 도는 고리 두 개 사이를 띠로 잇기. 고리 하나면 꼭짓점(원뿔 끝·구 극)으로 부채꼴."""
    us = np.linspace(-math.pi, math.pi, n_u + 1)
    rows = []
    for luv in loops_uv:
        u = (luv[:, 0] + math.pi) % TWO_PI - math.pi
        order = np.argsort(u)
        uu, vv = u[order], luv[order, 1]
        uu = np.concatenate([uu - TWO_PI, uu, uu + TWO_PI])
        vv = np.concatenate([vv, vv, vv])
        rows.append(np.column_stack([us, np.interp(us, uu, vv)]))
    if len(rows) == 1:
        if sf.kind == "CONICAL_SURFACE" and abs(math.tan(sf.r2)) > 1e-9:
            v_apex = -sf.R / math.tan(sf.r2)
        elif sf.kind == "SPHERICAL_SURFACE":
            v_apex = math.copysign(math.pi / 2, rows[0][:, 1].mean() or 1)
        else:
            return None
        rows.append(np.column_stack([us, np.full_like(us, v_apex)]))
    A, B = rows
    uv = np.vstack([A, B])
    xyz = sf.eval(uv)
    n = len(us)
    tris = []
    for i in range(n - 1):
        tris.append((i, i + 1, n + i + 1))
        tris.append((i, n + i + 1, n + i))
    return xyz, np.array(tris, dtype=np.int64)


def _pca_triangulate(loops):
    P = np.vstack(loops)
    c = P.mean(0)
    _, _, vt = np.linalg.svd(P - c)
    x, y = vt[0], vt[1]
    two = [np.column_stack([(l - c) @ x, (l - c) @ y]) for l in loops]
    return P, triangulate(two[0], two[1:])


def face_mesh(geo, fid, stats):
    a = geo.one(fid, "ADVANCED_FACE")
    bounds, sid, same = a[1], a[2], a[3] == "T"
    loops, outer_i = [], None
    for b in bounds:
        t, ba = geo.one(b)
        pts = geo.loop(ba[1])
        if ba[2] != "T":
            pts = pts[::-1]
        if t == "FACE_OUTER_BOUND":
            outer_i = len(loops)
        loops.append(pts)
    sf = Surface(geo, sid)
    stats[sf.kind if sf.ok else "기타 곡면"] += 1
    try:
        if not sf.ok:
            big = [l for l in loops if len(l) >= 3]
            if not big:
                return None
            return _pca_triangulate(big)
        if sf.kind == "PLANE":
            valid = [i for i, l in enumerate(loops) if len(l) >= 3]
            if not valid:
                return None
            two = {i: np.column_stack([(loops[i] - sf.o) @ sf.x, (loops[i] - sf.o) @ sf.y]) for i in valid}
            oi = outer_i if outer_i in valid else max(valid, key=lambda i: abs(_area(two[i])))
            order = [oi] + [i for i in valid if i != oi]
            P = np.vstack([loops[i] for i in order])
            tris = triangulate(two[oi], [two[i] for i in order[1:]])
            if not same:
                tris = tris[:, ::-1]
            return P, tris
        # 곡면: (u, v)로 펼치기
        uvs, wraps = [], []
        for l in loops:
            uv = sf.to_uv(l)
            if sf.kind == "SPHERICAL_SURFACE":
                pass
            u = np.unwrap(np.append(uv[:, 0], uv[0, 0]))
            wraps.append(abs(u[-1] - u[0]) > math.pi)
            uv[:, 0] = u[:-1]
            if sf.kind == "TOROIDAL_SURFACE":
                uv[:, 1] = np.unwrap(uv[:, 1])
            uvs.append(uv)
        nw = sum(wraps)
        if nw == 0:
            big = [i for i in range(len(loops)) if len(loops[i]) >= 3]
            if not big:
                return None
            oi = outer_i if outer_i in big else max(big, key=lambda i: abs(_area(uvs[i] * sf.scale())))
            ref = uvs[oi][:, 0].mean()
            for i in big:  # 구멍을 바깥 고리와 같은 2π 구간으로
                if i != oi:
                    uvs[i][:, 0] += TWO_PI * round((ref - uvs[i][:, 0].mean()) / TWO_PI)
            order = [oi] + [i for i in big if i != oi]
            sc = sf.scale()
            tris = triangulate(uvs[oi] * sc, [uvs[i] * sc for i in order[1:]])
            uv = np.vstack([uvs[i] for i in order])
            xyz = np.vstack([loops[i] for i in order])
            xyz, tris = _refine(sf, uv, xyz, tris)
            return xyz, tris
        wl = [uvs[i] for i in range(len(uvs)) if wraps[i]]
        if nw <= 2:
            res = _strip(sf, wl, max(8, int(math.ceil(TWO_PI / step_angle(abs(sf.R) if sf.kind != "TOROIDAL_SURFACE" else sf.R + sf.r2)))))
            if res is not None:
                return res
        stats["근사 처리"] += 1
        big = [l for l in loops if len(l) >= 3]
        return _pca_triangulate(big) if big else None
    except Exception as e:  # 한 면 실패가 전체를 막지 않게
        stats["실패한 면"] += 1
        stats.setdefault("_err", str(e))
        return None


# ====================================================================== 조립
def read_step(path):
    """STEP 파일 → 부품 목록 [{name, pos (mm, 조립 최상위 좌표), idx}], 통계."""
    text = open(path, encoding="latin-1").read()
    ents = parse_step(text)
    geo = Geo(ents)
    by_type = defaultdict(list)
    for i, d in ents.items():
        for t in d:
            by_type[t].append(i)

    # 표현(representation) → 제품 이름
    rep_name = {}
    for sdr in by_type["SHAPE_DEFINITION_REPRESENTATION"]:
        pds, rep = geo.one(sdr, "SHAPE_DEFINITION_REPRESENTATION")
        pd = ents[pds]["PRODUCT_DEFINITION_SHAPE"][2]
        pdt, pda = geo.one(pd)
        if not pdt.startswith("PRODUCT_DEFINITION"):
            continue
        pdf = pda[2]
        prod = geo.one(pdf)[1][2]
        rep_name[rep] = decode_name(geo.one(prod, "PRODUCT")[0])

    # 표현끼리의 관계: 같은 좌표(형상 연결) / 배치 변환(부모 ← 자식)
    same_links = defaultdict(set)
    children = defaultdict(list)
    for i, d in ents.items():
        if "REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION" in d:
            r1, r2 = d["REPRESENTATION_RELATIONSHIP"][2], d["REPRESENTATION_RELATIONSHIP"][3]
            tr = d["REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION"][0]
            idt = geo.one(tr, "ITEM_DEFINED_TRANSFORMATION")
            it1, it2 = idt[2], idt[3]
            items_r1 = set(geo.one(r1)[1][1])
            # 자식 → 부모 변환: 부모 쪽 배치 · 자식 쪽 배치의 역
            child, parent = r1, r2
            pc, pp = (it1, it2) if it1 in items_r1 else (it2, it1)
            T = geo.matrix(pp) @ np.linalg.inv(geo.matrix(pc))
            children[parent].append((child, T))
        elif "SHAPE_REPRESENTATION_RELATIONSHIP" in d and "REPRESENTATION_RELATIONSHIP" not in d:
            a = d["SHAPE_REPRESENTATION_RELATIONSHIP"]
            same_links[a[2]].add(a[3])
            same_links[a[3]].add(a[2])

    def solids_of(rep):
        """이 표현(과 같은 좌표로 묶인 표현들)에 든 솔리드·면 모델."""
        seen, todo, out = {rep}, [rep], []
        while todo:
            r = todo.pop()
            t, a = geo.one(r)
            for it in a[1]:
                if isinstance(it, Ref) and any(k in ents[it] for k in ("MANIFOLD_SOLID_BREP", "SHELL_BASED_SURFACE_MODEL", "BREP_WITH_VOIDS")):
                    out.append(it)
            for s in same_links[r]:
                if s not in seen:
                    seen.add(s)
                    todo.append(s)
        return out

    def faces_of(solid):
        t, a = geo.one(solid)
        shells = [a[1]] if t in ("MANIFOLD_SOLID_BREP", "BREP_WITH_VOIDS") else a[1]
        out = []
        for sh in shells:
            st, sa = geo.one(sh)
            out += sa[1]
        return out

    is_child = {c for p in children for c, _ in children[p]}
    roots = [r for r in rep_name if r not in is_child and (children[r] or solids_of(r))]
    stats = defaultdict(int)
    face_cache = {}
    parts = []

    def emit(rep, M):
        name = rep_name.get(rep) or next((rep_name[s] for s in same_links[rep] if s in rep_name), "part")
        pos, idx, base = [], [], 0
        for so in solids_of(rep):
            for f in faces_of(so):
                if f not in face_cache:
                    face_cache[f] = face_mesh(geo, f, stats)
                r = face_cache[f]
                if r is None or len(r[1]) == 0:
                    continue
                P, T = r
                pos.append(P)
                idx.append(T + base)
                base += len(P)
        if pos:
            P = np.vstack(pos)
            P = P @ M[:3, :3].T + M[:3, 3]
            parts.append({"name": name, "pos": P, "idx": np.vstack(idx)})
        for c, T in children[rep]:
            emit(c, M @ T)

    for r in roots:
        emit(r, np.eye(4))
    stats.pop("_err", None)
    return parts, dict(stats)
