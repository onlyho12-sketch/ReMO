// ReMO 3D 장면 — three.js r170 (MIT, vendor/)
// 좌표: 로봇 월드(mm, x = 출발 시 정면, y = 왼쪽, z = 위) → three(m, x = 오른쪽, y = 위, z = 뒤)
import * as THREE from "three";
import { OrbitControls } from "/vendor/OrbitControls.js";

export const C = {
  bg: 0xf5f4f2, ground: 0xefedea, line: 0xe3e1de, ink: 0x111111, sub: 0x555452,
  navy: 0x002c5f, navySoft: 0xe9edf2, gas: 0x8a8178, muted: 0xbdb8b2,
  amber: 0xe58a00, red: 0xd14343, green: 0x12a37a,
};
const W = (x, y, z = 0) => new THREE.Vector3(-y / 1000, z / 1000, -x / 1000);
const setW = (arr, i, x, y, z) => { arr[i * 3] = -y / 1000; arr[i * 3 + 1] = z / 1000; arr[i * 3 + 2] = -x / 1000; };

function std(color, extra = {}) { return new THREE.MeshStandardMaterial({ color, roughness: 0.55, metalness: 0.05, ...extra }); }

// ------------------------------------------------------------------ 임시 모델 (CAD 모델이 없을 때)
// 부품 리스트 v3 기준: 알루미늄 프레임 + 편심 링크(e=30) + XL430 + JGB37 + Ø100 바퀴, 라이다·웹캠·ToF
function placeholderRobot(L, Wd) {
  const g = new THREE.Group();
  const m = (geo, mat, x, y, z, cast = true) => { const o = new THREE.Mesh(geo, mat); o.position.copy(W(x, y, z)); o.castShadow = cast; o.receiveShadow = true; g.add(o); return o; };
  const alu = std(0xc9ccd1, { metalness: 0.6, roughness: 0.35 });
  const navy = std(C.navy, { roughness: 0.45 });
  const dark = std(0x26282c, { roughness: 0.6 });
  const tire = std(0x1b1c1e, { roughness: 0.9 });
  const fw = Wd - 70, fl = L - 40;
  // 프레임 (2020 프로파일 사각틀)
  for (const s of [-1, 1]) {
    m(new THREE.BoxGeometry(0.02, 0.02, fl / 1000), alu, 0, s * (fw / 2 - 10), 95);
    m(new THREE.BoxGeometry(fw / 1000, 0.02, 0.02), alu, s * (fl / 2 - 10), 0, 95);
  }
  // 적재판 (아크릴)
  m(new THREE.BoxGeometry((fw - 10) / 1000, 0.005, (fl - 10) / 1000),
    std(0xdfe7ef, { transparent: true, opacity: 0.55, roughness: 0.1 }), 0, 0, 108, false);
  // 상자 (적재 3kg)
  m(new THREE.BoxGeometry(0.12, 0.08, 0.16), std(0xd8c3a0, { roughness: 0.9 }), -30, 0, 151);
  const wheels = [];
  const wx = fl / 2 - 45, wy = Wd / 2 - 12;
  for (const [sx, sy] of [[1, 1], [1, -1], [-1, 1], [-1, -1]]) {
    // XL430 (편심모터) + 편심 링크
    m(new THREE.BoxGeometry(0.034, 0.05, 0.028), dark, sx * wx, sy * (fw / 2 - 30), 80);
    const link = m(new THREE.BoxGeometry(0.012, 0.03, 0.05), navy, sx * wx, sy * (fw / 2 + 2), 66);
    link.rotation.x = 0.0;
    // JGB37 구동모터
    const mot = m(new THREE.CylinderGeometry(0.0185, 0.0185, 0.06, 24), alu, sx * wx, sy * (wy - 34), 50);
    mot.rotation.z = Math.PI / 2;
    // 바퀴 Ø100 × 24
    const wg = new THREE.Group();
    const t = new THREE.Mesh(new THREE.CylinderGeometry(0.05, 0.05, 0.024, 40), tire); t.rotation.z = Math.PI / 2; t.castShadow = true;
    const hub = new THREE.Mesh(new THREE.CylinderGeometry(0.03, 0.03, 0.026, 24), navy); hub.rotation.z = Math.PI / 2;
    const spoke = new THREE.Mesh(new THREE.BoxGeometry(0.027, 0.075, 0.008), std(0xffffff)); // 회전이 보이도록
    wg.add(t, hub, spoke); wg.position.copy(W(sx * wx, sy * wy, 50)); g.add(wg); wheels.push(wg);
  }
  // 센서: 라이다 (지면 150mm), 웹캠 (180mm, 30° 아래), ToF (앞 범퍼 50mm)
  m(new THREE.CylinderGeometry(0.03, 0.034, 0.035, 32), dark, 60, 0, 132);
  m(new THREE.CylinderGeometry(0.026, 0.026, 0.012, 32), std(0x3a3d42), 60, 0, 155);
  const cam = m(new THREE.BoxGeometry(0.07, 0.03, 0.025), dark, 125, 0, 180); cam.rotation.x = -0.52;
  m(new THREE.BoxGeometry(0.03, 0.012, 0.012), std(C.navy), L / 2, 0, 50);
  g.userData.wheels = wheels;
  return g;
}

// ------------------------------------------------------------------ CAD 모델 (model/remo.json + remo.bin)
async function loadModel() {
  const meta = await (await fetch("/model/remo.json")).json();
  const bin = await (await fetch("/model/" + meta.bin)).arrayBuffer();
  const g = new THREE.Group();
  for (const p of meta.parts) {
    const geo = new THREE.BufferGeometry();
    geo.setAttribute("position", new THREE.BufferAttribute(new Float32Array(bin, p.pos[0], p.pos[1]), 3));
    geo.setIndex(new THREE.BufferAttribute(p.idx16 ? new Uint16Array(bin, p.idx[0], p.idx[1]) : new Uint32Array(bin, p.idx[0], p.idx[1]), 1));
    geo.computeVertexNormals();
    const mesh = new THREE.Mesh(geo, std(new THREE.Color().setRGB(...p.color, THREE.SRGBColorSpace), { side: THREE.DoubleSide, flatShading: !!meta.flat }));
    mesh.castShadow = true; mesh.receiveShadow = true; mesh.name = p.name;
    g.add(mesh);
  }
  g.userData.wheels = [];
  return { group: g, meta };
}

// ------------------------------------------------------------------ 글자 라벨 (화면 좌표로 DOM 배치)
class Labels {
  constructor(container) { this.el = container; this.items = []; }
  add(text, cls = "") {
    const d = document.createElement("div"); d.className = "lbl " + cls; d.textContent = text; this.el.appendChild(d);
    const it = { d, pos: new THREE.Vector3(), visible: true }; this.items.push(it); return it;
  }
  clear() { for (const it of this.items) it.d.remove(); this.items = []; }
  update(camera, w, h) {
    const v = new THREE.Vector3();
    for (const it of this.items) {
      v.copy(it.pos).project(camera);
      const show = it.visible && v.z < 1 && Math.abs(v.x) < 1.1 && Math.abs(v.y) < 1.1;
      it.d.style.display = show ? "" : "none";
      if (show) it.d.style.transform = `translate(-50%,-100%) translate(${(v.x + 1) / 2 * w}px,${(1 - v.y) / 2 * h}px)`;
    }
  }
}

export class Scene3D {
  constructor(container, info) {
    this.el = container; this.info = info;
    const r = (this.renderer = new THREE.WebGLRenderer({ antialias: true }));
    r.setPixelRatio(Math.min(devicePixelRatio, 2));
    r.setClearColor(C.bg);
    r.shadowMap.enabled = true; r.shadowMap.type = THREE.PCFSoftShadowMap;
    r.outputColorSpace = THREE.SRGBColorSpace;
    container.appendChild(r.domElement);
    const lab = document.createElement("div"); lab.className = "labels"; container.appendChild(lab);
    this.labels = new Labels(lab);

    const s = (this.scene = new THREE.Scene());
    s.fog = new THREE.Fog(C.bg, 9, 22);
    this.camera = new THREE.PerspectiveCamera(38, 1, 0.02, 200);
    this.camera.position.set(1.5, 1.2, 1.9);
    s.add(new THREE.HemisphereLight(0xffffff, 0xd8d4ce, 2.2));
    const sun = (this.sun = new THREE.DirectionalLight(0xffffff, 2.0));
    sun.position.set(2, 4, 1.5); sun.castShadow = true;
    sun.shadow.mapSize.set(2048, 2048);
    Object.assign(sun.shadow.camera, { left: -2, right: 2, top: 2, bottom: -2, near: 0.5, far: 12 });
    sun.shadow.bias = -0.0005;
    s.add(sun, sun.target);

    const ground = new THREE.Mesh(new THREE.PlaneGeometry(80, 80), new THREE.MeshStandardMaterial({ color: C.ground, roughness: 1 }));
    ground.rotation.x = -Math.PI / 2; ground.receiveShadow = true; s.add(ground);
    const grid = new THREE.GridHelper(80, 160, 0xdcd9d4, 0xe6e3df); grid.position.y = 0.0005; s.add(grid);

    // 로봇: robot(위치·yaw) → body(피치·롤) → 모델
    this.robot = new THREE.Group(); this.body = new THREE.Group(); this.robot.add(this.body); s.add(this.robot);
    this.model = placeholderRobot(info.robot.length, info.robot.width);
    this.body.add(this.model);
    this.modelKind = "임시 모델";
    this.heading = new THREE.ArrowHelper(new THREE.Vector3(0, 0, -1), new THREE.Vector3(0, 0.02, 0), 0.7, C.navy, 0.09, 0.06);
    this.heading.line.material.transparent = true; this.heading.line.material.opacity = 0.5;
    s.add(this.heading);

    // 센서 점
    const pts = (n, color, size) => {
      const geo = new THREE.BufferGeometry(); geo.setAttribute("position", new THREE.BufferAttribute(new Float32Array(n * 3), 3)); geo.setDrawRange(0, 0);
      const p = new THREE.Points(geo, new THREE.PointsMaterial({ color, size, sizeAttenuation: true })); p.frustumCulled = false; s.add(p); return p;
    };
    this.lidar = pts(2000, C.navy, 0.03);
    this.vision = pts(200, C.amber, 0.06);
    this.tof = new THREE.Mesh(new THREE.SphereGeometry(0.022, 16, 12), std(C.red)); this.tof.visible = false; s.add(this.tof);
    const tg = new THREE.BufferGeometry(); tg.setAttribute("position", new THREE.BufferAttribute(new Float32Array(6000 * 3), 3)); tg.setDrawRange(0, 0);
    this.trail = new THREE.Line(tg, new THREE.LineBasicMaterial({ color: C.navy, transparent: true, opacity: 0.7 })); this.trail.frustumCulled = false; s.add(this.trail);

    // 출발점
    this.home = new THREE.Group();
    const ring = new THREE.Mesh(new THREE.RingGeometry(0.17, 0.2, 48), new THREE.MeshBasicMaterial({ color: C.navy, transparent: true, opacity: 0.8 }));
    ring.rotation.x = -Math.PI / 2; ring.position.y = 0.002;
    const disc = new THREE.Mesh(new THREE.CircleGeometry(0.17, 48), new THREE.MeshBasicMaterial({ color: C.navySoft, transparent: true, opacity: 0.8 }));
    disc.rotation.x = -Math.PI / 2; disc.position.y = 0.001;
    const pole = new THREE.Mesh(new THREE.CylinderGeometry(0.005, 0.005, 0.32, 8), std(C.ink)); pole.position.y = 0.16;
    const flag = new THREE.Mesh(new THREE.PlaneGeometry(0.1, 0.06), new THREE.MeshStandardMaterial({ color: C.navy, side: THREE.DoubleSide })); flag.position.set(0.05, 0.29, 0);
    this.home.add(disc, ring, pole, flag); this.home.visible = false; s.add(this.home);
    this.homeLabel = this.labels.add("출발점", "home");

    // 시뮬레이션 장애물 (실제 위치·높이)
    if (info.sim) for (const [x0, y0, x1, y1, h, name] of info.sim_boxes) {
      const wall = name === "벽", hh = wall ? 300 : h;
      const mesh = new THREE.Mesh(new THREE.BoxGeometry(Math.abs(y1 - y0) / 1000, hh / 1000, Math.abs(x1 - x0) / 1000),
        std(wall ? 0xd9d5cf : h > info.climb_limit ? 0x9a8f84 : 0xc9b79c, { transparent: wall, opacity: wall ? 0.5 : 1 }));
      mesh.position.copy(W((x0 + x1) / 2, (y0 + y1) / 2, hh / 2)); mesh.castShadow = !wall; mesh.receiveShadow = true; s.add(mesh);
      if (!wall) { const l = this.labels.add(name, "box"); l.pos.copy(W((x0 + x1) / 2, (y0 + y1) / 2, hh + 40)); }
    }

    this.controls = new OrbitControls(this.camera, r.domElement);
    Object.assign(this.controls, { enableDamping: true, dampingFactor: 0.12, maxPolarAngle: Math.PI * 0.49, minDistance: 0.35, maxDistance: 25 });
    this.view = "orbit";
    this.target = { pos: new THREE.Vector3(), yaw: 0, pitch: 0, roll: 0 };
    this.cur = { pos: new THREE.Vector3(), yaw: 0, pitch: 0, roll: 0 };
    this.topH = 4.0; this.wheelAngle = 0; this.speed = 0;
    r.domElement.addEventListener("wheel", (e) => { if (this.view === "top") { this.topH = Math.min(25, Math.max(0.8, this.topH * (e.deltaY > 0 ? 1.12 : 1 / 1.12))); e.preventDefault(); } }, { passive: false });
    new ResizeObserver(() => this.resize()).observe(container);
    this.resize();
    this.clock = new THREE.Clock();
    r.setAnimationLoop(() => this.frame());
    loadModel().then(({ group, meta }) => {
      this.body.remove(this.model); this.model = group; this.body.add(group); this.modelKind = meta.name || "CAD 모델";
      this.onModel && this.onModel(this.modelKind);
    }).catch(() => {});
  }

  resize() {
    const w = this.el.clientWidth, h = this.el.clientHeight;
    if (!w || !h) return;
    this.renderer.setSize(w, h, false); this.camera.aspect = w / h; this.camera.updateProjectionMatrix();
  }

  setView(v) {
    this.view = v;
    this.controls.enabled = v === "orbit";
    if (v === "orbit") {
      const p = this.cur.pos;
      this.camera.up.set(0, 1, 0);
      this.camera.position.set(p.x + 1.5, 1.2, p.z + 1.9); this.controls.target.copy(p);
    }
  }

  update(S) {
    const t = this.target;
    t.pos.copy(W(S.pose.x, S.pose.y));
    t.yaw = S.pose.yaw * Math.PI / 180; t.pitch = (S.imu.pitch || 0) * Math.PI / 180; t.roll = (S.imu.roll || 0) * Math.PI / 180;
    this.speed = S.cmd.v || 0; this.turn = S.cmd.w || 0;
    this.headingDeg = S.cmd.heading || 0; this.moving = !!(S.cmd.v || S.cmd.w);
    const fill = (obj, list, z) => {
      const a = obj.geometry.attributes.position.array, n = Math.min(list.length, a.length / 3);
      for (let i = 0; i < n; i++) setW(a, i, list[i][0], list[i][1], z);
      obj.geometry.setDrawRange(0, n); obj.geometry.attributes.position.needsUpdate = true;
    };
    fill(this.lidar, S.lidar, this.info.lidar_h || 150);
    fill(this.vision, S.vision, 20);
    const tr = S.trail.concat([[S.pose.x, S.pose.y]]);
    fill(this.trail, tr, 8);
    if (S.tof) { this.tof.visible = true; this.tof.position.copy(W(S.tof[0], S.tof[1], this.info.tof_h || 50)); } else this.tof.visible = false;
    if (S.home) { this.home.visible = true; this.home.position.copy(W(S.home[0], S.home[1])); this.homeLabel.pos.copy(W(S.home[0], S.home[1], 360)); }
    this.homeLabel.visible = !!S.home;
  }

  frame() {
    const dt = Math.min(this.clock.getDelta(), 0.1), k = 1 - Math.exp(-dt * 8);
    const c = this.cur, t = this.target;
    const prev = c.pos.clone();
    c.pos.lerp(t.pos, k);
    let dy = t.yaw - c.yaw; dy = Math.atan2(Math.sin(dy), Math.cos(dy)); c.yaw += dy * k;
    c.pitch += (t.pitch - c.pitch) * k; c.roll += (t.roll - c.roll) * k;
    this.robot.position.copy(c.pos); this.robot.rotation.y = c.yaw;
    this.body.rotation.set(c.pitch, 0, -c.roll, "YXZ");  // 피치 + = 앞이 들림, 롤 + = 오른쪽이 내려감
    // 바퀴 회전 (임시 모델)
    this.wheelAngle -= (this.speed / 1000) / 0.05 * dt;
    for (const w of this.model.userData.wheels || []) w.rotation.x = this.wheelAngle;
    // 진행 방향 화살표
    this.heading.visible = this.moving;
    const h = c.yaw + this.headingDeg * Math.PI / 180;
    this.heading.position.set(c.pos.x, 0.02, c.pos.z);
    this.heading.setDirection(new THREE.Vector3(-Math.sin(h), 0, -Math.cos(h)));
    // 그림자 카메라가 로봇을 따라감
    this.sun.position.set(c.pos.x + 2, 4, c.pos.z + 1.5); this.sun.target.position.copy(c.pos);
    // 시점
    const cam = this.camera, d = c.pos.clone().sub(prev);
    if (this.view === "orbit") {
      cam.position.add(d); this.controls.target.add(d); this.controls.update();
    } else if (this.view === "chase") {
      const back = new THREE.Vector3(Math.sin(c.yaw), 0, Math.cos(c.yaw));
      const want = c.pos.clone().addScaledVector(back, 1.25).add(new THREE.Vector3(0, 0.75, 0));
      cam.up.set(0, 1, 0); cam.position.lerp(want, 1 - Math.exp(-dt * 4));
      cam.lookAt(c.pos.clone().addScaledVector(back, -0.6).add(new THREE.Vector3(0, 0.1, 0)));
    } else if (this.view === "top") {
      cam.up.set(0, 0, -1); cam.position.set(c.pos.x, this.topH, c.pos.z + 0.0001); cam.lookAt(c.pos);
    }
    this.renderer.render(this.scene, cam);
    this.labels.update(cam, this.el.clientWidth, this.el.clientHeight);
  }
}
