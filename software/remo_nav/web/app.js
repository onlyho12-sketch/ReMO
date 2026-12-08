// ReMO 관제 화면 로직: 상태 스트림 수신 · 명령 전송 · 수동 조종 · 화면 갱신
import { Scene3D } from "/scene3d.js";

const $ = (id) => document.getElementById(id);
const MODE_STYLE = {   // [배지 글자색, 배지 배경]
  IDLE: ["#555452", "#F0EEEB"], AUTO: ["#FFFFFF", "#002C5F"], RETURN: ["#002C5F", "#E9EDF2"], MANUAL: ["#555452", "#F0EEEB"],
  HOLD: ["#A35F00", "#FDF3E3"], RECOVER: ["#A35F00", "#FDF3E3"], ESTOP: ["#FFFFFF", "#D14343"],
};
const CLS = { clear: ["비어 있음", "#12A37A"], low: ["낮은 턱 → 넘기", "#E58A00"], tall: ["넘을 수 없음 → 우회", "#D14343"] };
const WHEEL = ["FL 앞왼쪽", "FR 앞오른쪽", "RL 뒤왼쪽", "RR 뒤오른쪽"];
let info = null, S = null, lastMsg = 0, scene = null;

// ---------------------------------------------------------------- 명령 전송
async function post(body) {
  try {
    const r = await fetch("/api/cmd", { method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify(body) });
    const j = await r.json();
    if (!j.ok) toast(j.error || "명령 실패");
    return j;
  } catch (e) { if (body.cmd !== "hb" && body.cmd !== "manual") toast("명령을 보내지 못했습니다 (연결 끊김)"); }
}
function toast(msg) { const t = $("toast"); t.textContent = msg; t.style.display = "block"; clearTimeout(toast._t); toast._t = setTimeout(() => (t.style.display = "none"), 2500); }
document.querySelectorAll("[data-cmd]").forEach((b) => b.addEventListener("click", () => {
  let cmd = b.dataset.cmd;
  if (cmd === "estop" && S && S.mode === "ESTOP") cmd = "reset";
  post({ cmd });
}));
setInterval(() => post({ cmd: "hb" }), 400);   // 노트북이 살아 있다는 신호 (끊기면 로봇이 멈춤)

// ---------------------------------------------------------------- 수동 조종
const keys = new Set(); let padVec = null, manTimer = null;
function manualVec() {
  if (padVec) return padVec;
  let v = 0, w = 0;
  if (keys.has("ArrowUp") || keys.has("KeyW")) v += 1;
  if (keys.has("ArrowDown") || keys.has("KeyS")) v -= 1;
  if (keys.has("ArrowLeft") || keys.has("KeyA")) w += 1;
  if (keys.has("ArrowRight") || keys.has("KeyD")) w -= 1;
  return v || w ? [v, w] : null;
}
function manualTick() {
  const vec = manualVec();   // 속도는 서버의 속도 단계가 곱해짐
  if (vec) post({ cmd: "manual", v: vec[0], w: vec[1] });
  else { clearInterval(manTimer); manTimer = null; post({ cmd: "manual_release" }); }
}
function manualStart() { if (!manTimer) { manualTick(); manTimer = setInterval(manualTick, 150); } }
document.querySelectorAll("#pad button").forEach((b) => {
  const on = (e) => { e.preventDefault(); padVec = [+b.dataset.v, +b.dataset.w]; b.classList.add("on"); manualStart(); };
  const off = () => { if (padVec) { padVec = null; b.classList.remove("on"); } };
  b.addEventListener("pointerdown", on);
  ["pointerup", "pointerleave", "pointercancel"].forEach((ev) => b.addEventListener(ev, off));
});
const DRIVE_KEYS = ["ArrowUp", "ArrowDown", "ArrowLeft", "ArrowRight", "KeyW", "KeyA", "KeyS", "KeyD"];
window.addEventListener("keydown", (e) => {
  if ((e.target.tagName === "INPUT" && !["range", "checkbox"].includes(e.target.type)) || e.target.tagName === "SELECT") return;
  if (e.code === "Escape") { post({ cmd: "estop" }); e.preventDefault(); return; }
  if (e.code === "Space") { post({ cmd: "stop" }); e.preventDefault(); return; }
  if (DRIVE_KEYS.includes(e.code)) { keys.add(e.code); manualStart(); e.preventDefault(); return; }
  if (/^Digit[0-9]$/.test(e.code)) { const d = +e.code.slice(5); setSpeed(d === 0 ? 10 : d); e.preventDefault(); return; }
  if (e.code === "Minus" || e.code === "NumpadSubtract") { setSpeed((speedLv || 5) - 1); e.preventDefault(); return; }
  if (e.code === "Equal" || e.code === "NumpadAdd") { setSpeed((speedLv || 5) + 1); e.preventDefault(); }
});
window.addEventListener("keyup", (e) => keys.delete(e.code));
window.addEventListener("blur", () => { keys.clear(); padVec = null; });
// ---------------------------------------------------------------- 속도 단계 1~10
$("steps").innerHTML = Array.from({ length: 10 }, (_, i) => `<button data-lv="${i + 1}" title="${i + 1}단계">${i + 1}</button>`).join("");
let speedLv = null;
function setSpeed(lv) {
  lv = Math.max(1, Math.min(10, lv));
  speedLv = lv; drawSpeed(lv, null);
  post({ cmd: "speed", level: lv });
}
function drawSpeed(lv, maxMm) {
  document.querySelectorAll("#steps button").forEach((b) => {
    const n = +b.dataset.lv;
    b.className = n <= lv ? (lv >= 8 ? "hot" : "on") : "";
  });
  $("speedV").innerHTML = `${lv}<small style="font-weight:500;color:var(--sub)"> / 10${maxMm != null ? ` · 최고 ${maxMm}mm/s` : ""}</small>`;
}
document.querySelectorAll("#steps button").forEach((b) => b.addEventListener("click", () => setSpeed(+b.dataset.lv)));
$("spDown").addEventListener("click", () => setSpeed((speedLv || 5) - 1));
$("spUp").addEventListener("click", () => setSpeed((speedLv || 5) + 1));

// ---------------------------------------------------------------- 자세 · 편심 · IMU (OpenCR 명령)
const OCR_SIMPLE = {
  torque_on: () => post({ cmd: "torque", on: true }),
  torque_off: () => confirm("편심 토크를 끄면 차체가 내려앉을 수 있어요. 끌까요?") && post({ cmd: "torque", on: false }),
  reboot_ecc: () => confirm("편심모터 4개를 재부팅할까요? (과부하 등 에러 풀기)") && post({ cmd: "reboot_ecc" }),
  imu_zero: () => confirm("평평한 바닥에서만 누르세요. 지금 자세를 IMU 0점으로 잡을까요?") && post({ cmd: "imu_zero" }),
  imu_cal: () => confirm("IMU 축·부호 맞추기(cal)\n평평한 바닥에서, 바퀴가 땅에 닿고 멈춘 상태여야 해요.\n약 13초 동안 편심이 앞·왼쪽으로 조금 움직이고, 그동안 OpenCR 연결이 잠깐 끊겼다 붙어요.\n로봇을 건드리지 말고 진행할까요?") && post({ cmd: "imu_cal" }),
  settings: () => post({ cmd: "settings" }),
};
document.querySelectorAll("[data-ocr]").forEach((b) => b.addEventListener("click", () => OCR_SIMPLE[b.dataset.ocr]()));
const fmtDeg = (v) => ((+v >= 0 ? "+" : "") + (+v).toFixed(1) + "°");
let poseTouched = 0;
for (const id of ["pitch", "roll"]) {
  const el = $(id), out = $(id === "pitch" ? "pV" : "rV");
  el.addEventListener("input", () => { out.textContent = fmtDeg(el.value); poseTouched = Date.now(); });
  el.addEventListener("change", () => { poseTouched = Date.now(); post({ cmd: "pose", pitch: +$("pitch").value, roll: +$("roll").value }); });
}
$("poseZero").addEventListener("click", () => {
  $("pitch").value = 0; $("roll").value = 0; $("pV").textContent = $("rV").textContent = "+0.0°"; poseTouched = Date.now();
  post({ cmd: "pose", pitch: 0, roll: 0 });
});
$("lvBtn").addEventListener("click", () => post({ cmd: "level", on: !(S && S.ocr && S.ocr.level) }));
document.querySelectorAll("#hSeg button").forEach((b) => b.addEventListener("click", () => {
  const auto = b.dataset.h === "auto";
  document.querySelectorAll("#hSeg button").forEach((x) => x.classList.toggle("on", x === b));
  $("height").disabled = auto;
  $("hV").textContent = auto ? "auto" : $("height").value + " mm";
  post({ cmd: "height", mm: auto ? null : +$("height").value });
}));
$("height").addEventListener("input", () => ($("hV").textContent = $("height").value + " mm"));
$("height").addEventListener("change", () => post({ cmd: "height", mm: +$("height").value }));
$("eSend").addEventListener("click", () => {
  const deg = parseFloat($("eDeg").value);
  if (!isFinite(deg)) return toast("각도를 숫자로 입력");
  post({ cmd: "ecc", deg, motor: $("eMotor").value ? +$("eMotor").value : null });
});
$("rawForm").addEventListener("submit", (e) => {
  e.preventDefault();
  const line = $("raw").value.trim();
  if (!line) return;
  if (line === "z" && !confirm("z = 지금 자세를 편심 홈(0°)으로 저장합니다.\n바퀴 4개가 아래 + 배선이 안 꼬인 상태인가요?")) return;
  post({ cmd: "raw", line }).then((j) => j && j.ok && ($("raw").value = ""));
});
function renderOcr() {
  $("oTilt").innerHTML = `${S.imu.roll}° <small>/</small> ${S.imu.pitch}°`;
  const o = S.ocr;
  $("oYaw").innerHTML = S.imu.yaw == null ? "-" : `${S.imu.yaw}°${o && !o.yaw_ok ? "<small>추정</small>" : ""}`;
  if (!o) { $("eccTiles").innerHTML = ""; $("ocrFw").textContent = "OpenCR 응답 없음"; return; }
  $("ocrFw").textContent = `펌웨어 ${o.fw || "?"}`;
  const lv = $("lvBtn"); lv.textContent = o.level ? "수평 유지 ON" : "수평 유지 OFF"; lv.classList.toggle("on", o.level);
  if (Date.now() - poseTouched > 1500 && !o.level) {
    $("pitch").value = o.cmd_pitch; $("roll").value = o.cmd_roll;
    $("pV").textContent = fmtDeg(o.cmd_pitch); $("rV").textContent = fmtDeg(o.cmd_roll);
  }
  $("eccTiles").innerHTML = [0, 1, 2, 3].map((i) => {
    const bad = o.err[i] || !o.online[i], lock = !bad && !o.safe[i];
    const c = bad ? "var(--err)" : lock ? "var(--warn)" : "var(--ok)";
    const val = !o.online[i] ? "응답X" : o.err[i] ? "에러" : o.ecc[i] == null ? "-" : `${o.ecc[i]}°${lock ? " 잠금" : ""}`;
    return `<div class="wheel ${bad ? "bad" : lock ? "lock" : ""}"><span class="dot" style="background:${c}"></span>${WHEEL[i].slice(0, 2)} 편심<b>${val}</b></div>`;
  }).join("");
  const esc = (t) => t.replace(/[&<>]/g, (ch) => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;" }[ch]));
  $("ocrLog").innerHTML = o.lines.length ? esc(o.lines.join("\n")) : "OpenCR 메시지 없음";
}

// ---------------------------------------------------------------- 3D 시점
document.querySelectorAll("#views button").forEach((b) => b.addEventListener("click", () => {
  document.querySelectorAll("#views button").forEach((x) => x.classList.toggle("on", x === b));
  scene && scene.setView(b.dataset.v);
}));

// ---------------------------------------------------------------- 화면 갱신
const fmtMm = (v) => (v == null ? "-" : v >= 9999 ? "없음" : v >= 1000 ? (v / 1000).toFixed(2) + "<small>m</small>" : v + "<small>mm</small>");
function render() {
  if (!S) return;
  $("clock").textContent = `t ${S.t.toFixed(1)} s`;
  const [fg, bg] = MODE_STYLE[S.display] || MODE_STYLE.IDLE;
  const badge = $("modeBadge"); badge.textContent = S.display === S.mode ? S.mode : `${S.mode_label} 중`; badge.style.color = fg; badge.style.background = bg;
  $("mode").textContent = S.display_label;
  $("mode").style.color = S.display === "ESTOP" ? "#D14343" : "#111111";
  $("note").textContent = S.cmd.note && S.cmd.note !== S.display_label ? S.cmd.note : "";
  let alert = "", kind = "warn";
  if (S.mode === "ESTOP") { alert = "비상 정지 상태입니다. 안전을 확인한 뒤 '비상 정지 해제'를 누르세요."; kind = "err"; }
  else if (S.hold.length) alert = "일시 정지 — " + S.hold.join(", ") + ". 해결되면 자동으로 다시 움직입니다.";
  else if (S.recover) alert = `복구 동작 ${S.attempts}/${S.max_attempts} — ${S.recover}`;
  const a = $("alert"); a.style.display = alert ? "block" : "none"; a.textContent = alert;
  a.style.background = kind === "err" ? "var(--err-soft)" : "var(--warn-soft)"; a.style.color = kind === "err" ? "var(--err)" : "#7A4700";
  const est = $("estop"); const latched = S.mode === "ESTOP";
  est.className = "btn full " + (latched ? "reset" : "danger");
  est.innerHTML = latched ? "비상 정지 해제" : "비상 정지 <kbd>Esc</kbd>";

  $("mV").innerHTML = `${S.cmd.v}<small>mm/s</small>`;
  $("mW").innerHTML = `${S.cmd.w.toFixed(2)}<small>rad/s</small>`;
  $("mHome").innerHTML = S.home ? fmtMm(S.dist_home) : "<small>미지정</small>";
  $("mTall").innerHTML = fmtMm(S.front.tall);
  $("mAny").innerHTML = fmtMm(S.front.any);
  $("mTilt").innerHTML = `${S.imu.roll}° <small>/</small> ${S.imu.pitch}°`;
  const [cl, cc] = CLS[S.front.cls] || ["-", "#9A9895"];
  $("frontBox").innerHTML = `정면 <b style="color:${cc}">${cl}</b>${S.cmd.climb ? ' · <b style="color:#E58A00">턱 넘는 중</b>' : ""}`;
  $("poseInfo").innerHTML = `x ${(S.pose.x / 1000).toFixed(2)} m · y ${(S.pose.y / 1000).toFixed(2)} m · 방향 ${S.pose.yaw.toFixed(0)}°<br>위치는 명령 속도 + IMU로 추정`;

  $("sensors").innerHTML = ["lidar", "camera", "tof", "opencr"].filter((k) => S.health[k]).map((k) => {
    const h = S.health[k];
    let txt, c;
    if (!h.enabled) { txt = "사용 안 함"; c = "var(--muted)"; }
    else if (h.dry_run) { txt = "드라이런 (가짜)"; c = "var(--warn)"; }
    else if (h.ok) { txt = "정상"; c = "var(--ok)"; }
    else { txt = h.reconnects ? `끊김 · 재연결 시도 ${h.reconnects}회` : "끊김 · 연결 시도 중"; c = "var(--err)"; }
    return `<div class="rowi" title="${(h.error || "").replace(/"/g, "'")}"><span class="dot" style="background:${c}"></span>${h.label}<span class="st">${txt}</span></div>`;
  }).join("");
  $("wheels").innerHTML = S.wheels.map((b, i) => `<div class="wheel ${b ? "bad" : ""}"><span class="dot" style="background:${b ? "var(--err)" : "var(--ok)"}"></span>${WHEEL[i]}${b ? " 고장" : ""}</div>`).join("");
  $("evList").innerHTML = S.events.slice().reverse().map((e) => `<li class="${e.level}"><span class="tm">${e.time}</span><span class="msg">${e.msg}</span></li>`).join("");
  if (S.sim) document.querySelectorAll("#faults input").forEach((c) => (c.checked = S.sim.faults.includes(c.value)));
  if (S.speed) { speedLv = S.speed.level; drawSpeed(S.speed.level, S.speed.max); }
  if (info && info.ocr) renderOcr();
  scene && scene.update(S);
}

function connect() {
  const es = new EventSource("/api/stream");
  es.onmessage = (e) => { S = JSON.parse(e.data); lastMsg = Date.now(); render(); };
  es.onerror = () => { es.close(); setTimeout(connect, 1000); };
}
setInterval(() => {
  const ok = Date.now() - lastMsg < 2000;
  const l = $("link");
  l.querySelector(".dot").style.background = ok ? "var(--ok)" : "var(--err)";
  l.lastElementChild.textContent = ok ? "로봇 연결됨" : "연결 끊김";
  $("linkLost").style.display = ok || !lastMsg ? "none" : "block";
}, 500);

// ---------------------------------------------------------------- 웹캠
function startCam() {
  const box = $("cam");
  if (!info.camera) { box.textContent = info.sim ? "시뮬레이션에는 웹캠 영상이 없습니다" : "웹캠이 꺼져 있습니다 (config camera.enabled)"; return; }
  const img = new Image();
  img.onload = () => { if (!box.contains(img)) { box.textContent = ""; box.appendChild(img); } };
  img.onerror = () => { box.textContent = "웹캠 영상 없음 — 다시 연결하는 중"; setTimeout(startCam, 3000); };
  img.src = "/video.mjpg?" + Date.now();
}

const j = await (await fetch("/api/info")).json();
info = j;
$("kind").textContent = j.sim ? `시뮬레이션 · ${j.scenario}` : j.dry_run ? "드라이런 · 모터 안 움직임" : "실제 로봇";
if (j.sim) {
  $("simCard").style.display = "";
  $("faults").innerHTML = Object.entries(j.sim_faults).map(([k, v]) => `<label><input type="checkbox" value="${k}">${v}</label>`).join("");
  document.querySelectorAll("#faults input").forEach((c) => c.addEventListener("change", () => post({ cmd: "sim_fault", name: c.value, on: c.checked })));
}
try {
  scene = new Scene3D($("view3d"), info);
  scene.onModel = (name) => ($("modelKind").textContent = name);
  $("modelKind").textContent = "임시 모델 (CAD 변환 전)";
} catch (e) {
  $("view3d").innerHTML = `<div style="padding:60px;text-align:center;color:#9A9895">이 브라우저에서 3D(WebGL)를 쓸 수 없습니다<br>${e.message}</div>`;
}
if (!j.ocr) { $("ocrBody").style.display = "none"; $("ocrOff").style.display = ""; }
startCam();
connect();
