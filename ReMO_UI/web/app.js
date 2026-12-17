// ReMO_UI 화면 로직: 상태 스트림 · 명령 전송 · 수동 조종 · 화면 갱신
import { Scene3D } from "/scene3d.js";

const $ = (id) => document.getElementById(id);
const NAMES = ["FL 앞왼쪽", "FR 앞오른쪽", "RL 뒤왼쪽", "RR 뒤오른쪽"];
let info = null, S = null, lastMsg = 0, scene = null;

// ---------------------------------------------------------------- 명령 전송
async function post(body, quiet = false) {
  try {
    const r = await fetch("/api/cmd", { method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify(body) });
    const j = await r.json();
    if (!j.ok && !quiet) toast(j.error || "명령 실패");
    return j;
  } catch (e) { if (!quiet) toast("명령을 보내지 못했습니다 (연결 끊김)"); }
}
function toast(msg) { const t = $("toast"); t.textContent = msg; t.style.display = "block"; clearTimeout(toast._t); toast._t = setTimeout(() => (t.style.display = "none"), 2500); }

const SIMPLE = {
  stop: () => post({ cmd: "stop" }),
  torque_on: () => post({ cmd: "torque", on: true }),
  torque_off: () => confirm("편심 토크를 끄면 차체가 내려앉을 수 있어요. 끌까요?") && post({ cmd: "torque", on: false }),
  reboot_ecc: () => confirm("편심모터 4개를 재부팅할까요? (과부하 등 에러 풀기)") && post({ cmd: "reboot_ecc" }),
  imu_zero: () => confirm("평평한 바닥에 있을 때만 누르세요. 지금 자세를 IMU 0점으로 잡을까요?") && post({ cmd: "imu_zero" }),
  imu_cal: () => confirm("IMU 축·부호 맞추기(cal)\n평평한 바닥에서, 바퀴가 땅에 닿고 멈춘 상태여야 해요.\n약 13초 동안 편심이 앞·왼쪽으로 조금 움직이고, 그동안 OpenCR 연결이 잠깐 끊겼다 붙어요.\n로봇을 건드리지 말고 진행할까요?") && post({ cmd: "imu_cal" }),
  settings: () => post({ cmd: "settings" }),
};
document.querySelectorAll("[data-cmd]").forEach((b) => b.addEventListener("click", () => SIMPLE[b.dataset.cmd] && SIMPLE[b.dataset.cmd]()));
const estop = () => post({ cmd: S && S.estop ? "reset" : "estop" });
$("estop").addEventListener("click", estop);
$("estopM").addEventListener("click", estop);

// ---------------------------------------------------------------- 수동 조종 (누르는 동안만)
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
  const vec = manualVec(), k = $("speed").value / 100;
  if (vec) post({ cmd: "drive", v: vec[0], w: vec[1], scale: k }, true).then((j) => j && !j.ok && toast(j.error));
  else { clearInterval(manTimer); manTimer = null; post({ cmd: "stop" }, true); }
}
// 서버는 0.5초 동안 drive 가 안 오면 스스로 0 -> 0.15초마다 다시 보냄
function manualStart() { if (!manTimer) { manualTick(); manTimer = setInterval(manualTick, 150); } }
document.querySelectorAll("#pad button").forEach((b) => {
  const on = (e) => { e.preventDefault(); b.setPointerCapture?.(e.pointerId); padVec = [+b.dataset.v, +b.dataset.w]; b.classList.add("on"); manualStart(); };
  const off = () => { if (padVec) { padVec = null; b.classList.remove("on"); } };
  b.addEventListener("pointerdown", on);
  ["pointerup", "pointercancel", "lostpointercapture"].forEach((ev) => b.addEventListener(ev, off));
  b.addEventListener("contextmenu", (e) => e.preventDefault());   // 폰 길게 누르기 메뉴 막기
});
const DRIVE_KEYS = ["ArrowUp", "ArrowDown", "ArrowLeft", "ArrowRight", "KeyW", "KeyA", "KeyS", "KeyD"];
window.addEventListener("keydown", (e) => {
  if (["INPUT", "SELECT", "TEXTAREA"].includes(e.target.tagName) && !["range"].includes(e.target.type)) return;
  if (e.code === "Escape") { estop(); e.preventDefault(); return; }
  if (e.code === "Space") { post({ cmd: "stop" }); e.preventDefault(); return; }
  if (DRIVE_KEYS.includes(e.code)) { keys.add(e.code); manualStart(); e.preventDefault(); }
});
window.addEventListener("keyup", (e) => keys.delete(e.code));
window.addEventListener("blur", () => { keys.clear(); padVec = null; document.querySelectorAll("#pad button").forEach((x) => x.classList.remove("on")); });
document.addEventListener("visibilitychange", () => { if (document.hidden) { keys.clear(); padVec = null; } });
$("speed").addEventListener("input", () => ($("speedV").textContent = $("speed").value + "%"));

// ---------------------------------------------------------------- 자세
const fmtDeg = (v) => (v >= 0 ? "+" : "") + (+v).toFixed(1) + "°";
let poseTouched = 0;   // 사용자가 슬라이더 만지는 중엔 서버 값으로 덮어쓰지 않음
for (const id of ["pitch", "roll"]) {
  const el = $(id), out = $(id === "pitch" ? "pV" : "rV");
  el.addEventListener("input", () => { out.textContent = fmtDeg(el.value); poseTouched = Date.now(); });
  el.addEventListener("change", () => { poseTouched = Date.now(); post({ cmd: "pose", pitch: +$("pitch").value, roll: +$("roll").value }); });
}
$("poseZero").addEventListener("click", () => {
  $("pitch").value = 0; $("roll").value = 0; $("pV").textContent = $("rV").textContent = "+0.0°"; poseTouched = Date.now();
  post({ cmd: "pose", pitch: 0, roll: 0 });
});
$("lvBtn").addEventListener("click", () => post({ cmd: "level", on: !(S && S.status && S.status.level_on) }));
let hMode = "auto";
document.querySelectorAll("#hSeg button").forEach((b) => b.addEventListener("click", () => {
  hMode = b.dataset.h;
  document.querySelectorAll("#hSeg button").forEach((x) => x.classList.toggle("on", x === b));
  $("height").disabled = hMode === "auto";
  $("hV").textContent = hMode === "auto" ? "auto" : $("height").value + " mm";
  post({ cmd: "height", mm: hMode === "auto" ? null : +$("height").value });
}));
$("height").addEventListener("input", () => ($("hV").textContent = $("height").value + " mm"));
$("height").addEventListener("change", () => post({ cmd: "height", mm: +$("height").value }));

// ---------------------------------------------------------------- 편심 · 개발자
$("eSend").addEventListener("click", () => {
  const deg = parseFloat($("eDeg").value);
  if (!isFinite(deg)) return toast("각도를 숫자로 입력");
  const m = $("eMotor").value;
  post({ cmd: "ecc", deg, motor: m ? +m : null });
});
$("rawForm").addEventListener("submit", (e) => {
  e.preventDefault();
  const line = $("raw").value.trim();
  if (!line) return;
  if (line === "z" && !confirm("z = 지금 자세를 편심 홈(0°)으로 저장합니다.\n바퀴 4개가 아래 + 배선이 안 꼬인 상태인가요?")) return;
  post({ cmd: "raw", line }).then((j) => j && j.ok && ($("raw").value = ""));
});

// ---------------------------------------------------------------- 3D 시점
document.querySelectorAll("#views button").forEach((b) => b.addEventListener("click", () => {
  document.querySelectorAll("#views button").forEach((x) => x.classList.toggle("on", x === b));
  scene && scene.setView(b.dataset.v);
}));

// ---------------------------------------------------------------- 화면 갱신
const num = (v, d = 1) => (v == null ? "-" : (+v).toFixed(d));
function setBadge(text, fg, bg) { const b = $("modeBadge"); b.textContent = text; b.style.color = fg; b.style.background = bg; }

function render() {
  if (!S) return;
  const st = S.status, L = S.link;
  // 헤더
  $("clock").textContent = L.connected ? `OpenCR ${L.fw || "?"}` : "OpenCR -";
  // 히어로
  let mode, note = "", alert = "", kind = "warn";
  const moving = st && (st.cur_l || st.cur_r);
  if (S.estop) { mode = "비상 정지"; setBadge("ESTOP", "#FFFFFF", "#D14343"); alert = "구동이 막혀 있습니다. 안전을 확인한 뒤 '비상 정지 해제'를 누르세요."; kind = "err"; }
  else if (!L.connected) { mode = "OpenCR 연결 안 됨"; setBadge("OFFLINE", "#555452", "#F0EEEB"); alert = "USB 케이블 · OpenCR 전원 · 펌웨어(ecc5) 확인. 자동으로 다시 연결합니다."; kind = "err"; }
  else if (moving) { mode = "주행 중"; setBadge("DRIVE", "#FFFFFF", "#002C5F"); }
  else if (st && st.level_on) { mode = "수평 유지 중"; setBadge("LEVEL", "#002C5F", "#E9EDF2"); }
  else { mode = "대기"; setBadge("READY", "#555452", "#F0EEEB"); }
  if (st && !alert) {
    const err = st.ecc_error.map((b, i) => b && NAMES[i].slice(0, 2)).filter(Boolean);
    const lock = st.ecc_online.map((o, i) => o && !st.ecc_safe[i] && NAMES[i].slice(0, 2)).filter(Boolean);
    const off = st.ecc_online.map((o, i) => !o && NAMES[i].slice(0, 2)).filter(Boolean);
    if (err.length) { alert = `편심 하드웨어 에러: ${err.join(", ")} → '재부팅'`; kind = "err"; }
    else if (lock.length) alert = `편심 잠금: ${lock.join(", ")} → 바퀴를 홈 쪽으로 두고 '토크 ON'`;
    else if (off.length) alert = `편심 응답 없음: ${off.join(", ")} (배선 · 배터리 전원 확인)`;
  }
  if (L.connected) note = `${L.port || ""} · 펌웨어 ${L.fw || "?"}${info && info.sim ? " · 시뮬레이션" : ""}`;
  $("mode").textContent = mode; $("mode").style.color = S.estop ? "#D14343" : "#111111";
  $("note").textContent = note;
  const a = $("alert"); a.style.display = alert ? "block" : "none"; a.textContent = alert;
  a.style.background = kind === "err" ? "var(--err-soft)" : "var(--warn-soft)"; a.style.color = kind === "err" ? "var(--err)" : "#7A4700";
  for (const id of ["estop", "estopM"]) {
    const e = $(id);
    e.className = "btn " + (S.estop ? "reset" : "danger");
    e.innerHTML = S.estop ? "비상 정지 해제" : id === "estop" ? "비상 정지 <kbd>Esc</kbd>" : "비상 정지";
  }
  document.querySelectorAll("#pad button").forEach((b) => (b.disabled = S.estop || !L.connected));

  // 지표
  if (st) {
    $("mL").innerHTML = `${st.cur_l}<small>/ ${st.tgt_l}</small>`;
    $("mR").innerHTML = `${st.cur_r}<small>/ ${st.tgt_r}</small>`;
    $("mTilt").innerHTML = `${num(st.pitch)}° <small>/</small> ${num(st.roll)}°`;
    $("mCmd").innerHTML = `${num(st.cmd_pitch)}° <small>/</small> ${num(st.cmd_roll)}°`;
    $("stAge").textContent = S.status_age != null ? `${Math.round(S.status_age * 1000)} ms 전` : "";
    $("tiltBox").innerHTML = `피치 <b>${num(st.pitch)}°</b> · 롤 <b>${num(st.roll)}°</b>`;
    const lv = $("lvBtn"); lv.textContent = st.level_on ? "수평 유지 ON" : "수평 유지 OFF"; lv.classList.toggle("on", st.level_on);
    if (Date.now() - poseTouched > 1500 && !st.level_on) {   // 슬라이더를 실제 명령 자세에 맞춤
      $("pitch").value = st.cmd_pitch; $("roll").value = st.cmd_roll;
      $("pV").textContent = fmtDeg(st.cmd_pitch); $("rV").textContent = fmtDeg(st.cmd_roll);
    }
    scene && scene.update(st.pitch, st.roll, st.cur_l, st.cur_r);
  } else {
    for (const id of ["mL", "mR", "mTilt", "mCmd"]) $(id).textContent = "-";
  }

  // 연결 · 편심
  const rows = [
    ["폰 ↔ 파이", Date.now() - lastMsg < 2000, "정상", "끊김"],
    ["파이 ↔ OpenCR", L.connected, L.port || "연결됨", "연결 시도 중"],
    ["OpenCR 워치독", st && st.host_mode, "켜짐 (0.5초)", "꺼짐"],
  ];
  $("links").innerHTML = rows.map(([k, ok, y, n]) =>
    `<div class="rowi"><span class="dot" style="background:${ok ? "var(--ok)" : "var(--err)"}"></span>${k}<span class="st">${ok ? y : n}</span></div>`).join("");
  $("wheels").innerHTML = [0, 1, 2, 3].map((i) => {
    if (!st) return `<div class="wheel"><span class="dot"></span>${NAMES[i]}<b>-</b></div>`;
    const on = st.ecc_online[i], safe = st.ecc_safe[i], err = st.ecc_error[i];
    const cls = err || !on ? "bad" : !safe ? "lock" : "";
    const c = err || !on ? "var(--err)" : !safe ? "var(--warn)" : "var(--ok)";
    const val = !on ? "응답X" : err ? "에러" : st.ecc_deg[i] == null ? "-" : `${num(st.ecc_deg[i])}°${safe ? "" : " 잠금"}`;
    return `<div class="wheel ${cls}"><span class="dot" style="background:${c}"></span>${NAMES[i].slice(0, 2)}<b>${val}</b></div>`;
  }).join("");

  // 이벤트
  const esc = (s) => s.replace(/[&<>]/g, (c) => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;" }[c]));
  $("evList").innerHTML = S.events.slice().reverse().map((e) => `<li class="${e.level}"><span class="tm">${e.time}</span><span class="msg">${esc(e.msg)}</span></li>`).join("");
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
  l.lastElementChild.textContent = ok ? "파이 연결됨" : "연결 끊김";
  $("linkLost").style.display = ok || !lastMsg ? "none" : "block";
}, 500);

info = await (await fetch("/api/info")).json();
$("kind").textContent = info.sim ? "시뮬레이션" : "실제 로봇";
try {
  scene = new Scene3D($("view3d"), info);
  scene.onModel = (name) => ($("modelKind").textContent = name);
} catch (e) {
  $("view3d").innerHTML = `<div style="padding:60px 20px;text-align:center;color:#9A9895">이 브라우저에서 3D(WebGL)를 쓸 수 없습니다<br>${e.message}</div>`;
}
connect();
