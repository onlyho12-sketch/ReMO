// ReMO_UI 3D — 로봇 자세만 보여줌 (remo_nav/web/scene3d.js 에서 라이다·경로·출발점 빼고 정리)
// three.js r170 (MIT, vendor/)  ·  CAD 모델: model/remo.json + remo.bin (없으면 임시 모델)
// 좌표: 로봇(mm, x = 정면, y = 왼쪽, z = 위) → three(m, x = 오른쪽, y = 위, z = 뒤)
// 자세 부호는 펌웨어 기준: pitch + = 앞이 숙여짐, roll + = 왼쪽이 내려감
import * as THREE from "three";
import { OrbitControls } from "/vendor/OrbitControls.js";

const C = { bg: 0xf5f4f2, ground: 0xefedea, navy: 0x002c5f };
const W = (x, y, z = 0) => new THREE.Vector3(-y / 1000, z / 1000, -x / 1000);
const std = (color, extra = {}) => new THREE.MeshStandardMaterial({ color, roughness: 0.55, metalness: 0.05, ...extra });

function placeholderRobot(L, Wd) {
  const g = new THREE.Group();
  const m = (geo, mat, x, y, z) => { const o = new THREE.Mesh(geo, mat); o.position.copy(W(x, y, z)); o.castShadow = true; o.receiveShadow = true; g.add(o); return o; };
  const alu = std(0xc9ccd1, { metalness: 0.6, roughness: 0.35 });
  const navy = std(C.navy, { roughness: 0.45 });
  const dark = std(0x26282c, { roughness: 0.6 });
  const tire = std(0x1b1c1e, { roughness: 0.9 });
  const fw = Wd - 70, fl = L - 40;
  for (const s of [-1, 1]) {
    m(new THREE.BoxGeometry(0.02, 0.02, fl / 1000), alu, 0, s * (fw / 2 - 10), 95);
    m(new THREE.BoxGeometry(fw / 1000, 0.02, 0.02), alu, s * (fl / 2 - 10), 0, 95);
  }
  m(new THREE.BoxGeometry((fw - 10) / 1000, 0.005, (fl - 10) / 1000), std(0xdfe7ef, { transparent: true, opacity: 0.55, roughness: 0.1 }), 0, 0, 108);
  m(new THREE.BoxGeometry(0.03, 0.012, 0.012), navy, L / 2, 0, 60);   // 앞 표시
  const wheels = [];
  const wx = fl / 2 - 45, wy = Wd / 2 - 12;
  for (const [sx, sy] of [[1, 1], [1, -1], [-1, 1], [-1, -1]]) {
    m(new THREE.BoxGeometry(0.034, 0.05, 0.028), dark, sx * wx, sy * (fw / 2 - 30), 80);
    m(new THREE.BoxGeometry(0.012, 0.03, 0.05), navy, sx * wx, sy * (fw / 2 + 2), 66);
    const wg = new THREE.Group();
    const t = new THREE.Mesh(new THREE.CylinderGeometry(0.05, 0.05, 0.024, 40), tire); t.rotation.z = Math.PI / 2; t.castShadow = true;
    const hub = new THREE.Mesh(new THREE.CylinderGeometry(0.03, 0.03, 0.026, 24), navy); hub.rotation.z = Math.PI / 2;
    const spoke = new THREE.Mesh(new THREE.BoxGeometry(0.027, 0.075, 0.008), std(0xffffff));
    wg.add(t, hub, spoke); wg.position.copy(W(sx * wx, sy * wy, 50)); wg.userData.left = sy > 0; g.add(wg); wheels.push(wg);
  }
  g.userData.wheels = wheels;
  return g;
}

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
    mesh.castShadow = true; mesh.receiveShadow = true;
    g.add(mesh);
  }
  g.userData.wheels = [];
  return { group: g, meta };
}

export class Scene3D {
  constructor(container, info) {
    this.el = container;
    const r = (this.renderer = new THREE.WebGLRenderer({ antialias: true }));
    r.setPixelRatio(Math.min(devicePixelRatio, 2));
    r.setClearColor(C.bg);
    r.shadowMap.enabled = true; r.shadowMap.type = THREE.PCFSoftShadowMap;
    r.outputColorSpace = THREE.SRGBColorSpace;
    container.appendChild(r.domElement);

    const s = (this.scene = new THREE.Scene());
    this.camera = new THREE.PerspectiveCamera(38, 1, 0.02, 50);
    this.camera.position.set(0.75, 0.55, 0.85);
    s.add(new THREE.HemisphereLight(0xffffff, 0xd8d4ce, 2.2));
    const sun = new THREE.DirectionalLight(0xffffff, 2.0);
    sun.position.set(1.2, 2.5, 0.9); sun.castShadow = true;
    sun.shadow.mapSize.set(1024, 1024);
    Object.assign(sun.shadow.camera, { left: -0.6, right: 0.6, top: 0.6, bottom: -0.6, near: 0.3, far: 6 });
    sun.shadow.bias = -0.0005;
    s.add(sun);
    const ground = new THREE.Mesh(new THREE.PlaneGeometry(6, 6), new THREE.MeshStandardMaterial({ color: C.ground, roughness: 1 }));
    ground.rotation.x = -Math.PI / 2; ground.receiveShadow = true; s.add(ground);
    const grid = new THREE.GridHelper(6, 60, 0xdcd9d4, 0xe6e3df); grid.position.y = 0.0005; s.add(grid);
    // 정면 화살표
    const arrow = new THREE.ArrowHelper(new THREE.Vector3(0, 0, -1), new THREE.Vector3(0, 0.003, -0.25), 0.18, C.navy, 0.05, 0.035);
    s.add(arrow);

    this.body = new THREE.Group(); s.add(this.body);
    this.model = placeholderRobot(info.robot.length, info.robot.width);
    this.body.add(this.model);

    this.controls = new OrbitControls(this.camera, r.domElement);
    Object.assign(this.controls, { enableDamping: true, dampingFactor: 0.12, maxPolarAngle: Math.PI * 0.49, minDistance: 0.3, maxDistance: 4, enablePan: false });
    this.controls.target.set(0, 0.06, 0);
    this.cur = { pitch: 0, roll: 0 }; this.tgt = { pitch: 0, roll: 0 };
    this.wl = 0; this.wr = 0; this.al = 0; this.ar = 0;
    new ResizeObserver(() => this.resize()).observe(container);
    this.resize();
    this.clock = new THREE.Clock();
    r.setAnimationLoop(() => this.frame());
    loadModel().then(({ group, meta }) => {
      this.body.remove(this.model); this.model = group; this.body.add(group);
      this.onModel && this.onModel(meta.name || "CAD 모델");
    }).catch(() => {});
  }

  // 시점: orbit(비스듬히) / side(옆에서 = pitch 보기) / front(앞에서 = roll 보기)
  setView(v) {
    const P = { orbit: [0.75, 0.55, 0.85], side: [0.95, 0.12, 0.0001], front: [0.0001, 0.12, -0.95] }[v] || [0.75, 0.55, 0.85];
    this.camera.position.set(...P); this.controls.target.set(0, 0.06, 0); this.controls.update();
  }

  resize() {
    const w = this.el.clientWidth, h = this.el.clientHeight;
    if (!w || !h) return;
    this.renderer.setSize(w, h, false); this.camera.aspect = w / h; this.camera.updateProjectionMatrix();
  }

  // pitch/roll: deg (펌웨어 부호), left/right: 지금 PWM (-255~255)
  update(pitch, roll, left, right) {
    this.tgt.pitch = (pitch || 0) * Math.PI / 180;
    this.tgt.roll = (roll || 0) * Math.PI / 180;
    this.wl = left || 0; this.wr = right || 0;
  }

  frame() {
    const dt = Math.min(this.clock.getDelta(), 0.1), k = 1 - Math.exp(-dt * 8);
    const c = this.cur, t = this.tgt;
    c.pitch += (t.pitch - c.pitch) * k; c.roll += (t.roll - c.roll) * k;
    // 앞 숙임(+) = 앞이 아래로 -> three x축 회전은 반대 부호 / 왼쪽 내려감(+) = z축 + 회전
    this.body.rotation.set(-c.pitch, 0, c.roll, "YXZ");
    // 바퀴 돌리기 (임시 모델만): PWM 255 ≈ 1 바퀴/초 정도로 보이게
    this.al -= this.wl / 255 * 6 * dt; this.ar -= this.wr / 255 * 6 * dt;
    for (const w of this.model.userData.wheels || []) w.rotation.x = w.userData.left ? this.al : this.ar;
    this.controls.update();
    this.renderer.render(this.scene, this.camera);
  }
}
