// Browser side of the teleop. Mirrors keyboard_teleop.py's input model:
// while a key (or button) is held, the corresponding axis is in `heldAxes`,
// and we POST that set to /api/held ~10x/sec. The server's 30 Hz loop
// integrates whatever it last received into the TCP target pose. If we
// stop posting, the server's deadman timer clears everything.

const KEY_TO_AXIS = {
  w: "yp", s: "yn", a: "xn", d: "xp", q: "zp", e: "zn",
  i: "rxp", k: "rxn", j: "ryp", l: "ryn", u: "rzp", o: "rzn",
};

const heldAxes = new Set();
const axisToButton = new Map();
let currentSpeed = 3;
let cameraConnected = false;
let isHoming = false;

// ---------- held set helpers ----------
function setHeld(axis, isHeld) {
  if (!axis) return;
  if (isHeld) heldAxes.add(axis); else heldAxes.delete(axis);
  const btn = axisToButton.get(axis);
  if (btn) btn.classList.toggle("held", isHeld);
}

function releaseAll() {
  heldAxes.clear();
  axisToButton.forEach((btn) => btn.classList.remove("held"));
}

// ---------- pad button bindings ----------
// Pointer events unify mouse + touch + pen. Releasing on pointerleave gives
// a "dead-man's switch" feel: drag off the button and motion stops.
function bindButton(btn) {
  const axis = btn.dataset.axis;
  axisToButton.set(axis, btn);

  const press = (e) => { e.preventDefault(); setHeld(axis, true); };
  const release = (e) => { if (e) e.preventDefault(); setHeld(axis, false); };

  btn.addEventListener("pointerdown", press);
  btn.addEventListener("pointerup", release);
  btn.addEventListener("pointerleave", release);
  btn.addEventListener("pointercancel", release);
  btn.addEventListener("contextmenu", (e) => e.preventDefault());
  // Prevent the button keeping focus and re-firing on Space/Enter.
  btn.addEventListener("click", (e) => { e.preventDefault(); btn.blur(); });
}
document.querySelectorAll("[data-axis]").forEach(bindButton);

// ---------- keyboard bindings ----------
document.addEventListener("keydown", (e) => {
  if (e.repeat) return; // OS auto-repeat, we don't need it
  if (e.target && (e.target.tagName === "INPUT" || e.target.tagName === "TEXTAREA")) return;
  const k = e.key.toLowerCase();

  if (KEY_TO_AXIS[k]) {
    setHeld(KEY_TO_AXIS[k], true);
    e.preventDefault();
    return;
  }
  if (k === " " || e.key === "Spacebar") {
    e.preventDefault();
    toggleGripper();
    return;
  }
  if (k === "r") { resetTarget(); return; }
  if (k >= "1" && k <= "9") { setSpeed(parseInt(k, 10)); return; }
  if (k === "+" || k === "=") { setSpeed(currentSpeed + 1); return; }
  if (k === "-" || k === "_") { setSpeed(currentSpeed - 1); return; }
  if (k === "x") { stopAll(); return; }
  if (k === "c") { takeSnapshot(); return; }
});

document.addEventListener("keyup", (e) => {
  const k = e.key.toLowerCase();
  if (KEY_TO_AXIS[k]) {
    setHeld(KEY_TO_AXIS[k], false);
    e.preventDefault();
  }
});

// If the user alt-tabs or switches windows, drop all held axes so the arm
// doesn't keep moving after focus is lost.
window.addEventListener("blur", releaseAll);
document.addEventListener("visibilitychange", () => {
  if (document.hidden) releaseAll();
});

// ---------- heartbeat ----------
async function sendHeld() {
  try {
    await fetch("/api/held", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ axes: [...heldAxes] }),
    });
  } catch (_) { /* transient errors are ignored; deadman will stop motion */ }
}
setInterval(sendHeld, 100);

// ---------- state polling ----------
async function pollState() {
  try {
    const r = await fetch("/api/state");
    if (!r.ok) throw new Error(r.status);
    updateUI(await r.json());
  } catch (_) {
    const conn = document.getElementById("conn");
    conn.textContent = "no server";
    conn.className = "badge bad";
  }
}

function fmt(n) { return (n >= 0 ? " " : "") + n.toFixed(3); }

function updateUI(s) {
  const conn = document.getElementById("conn");
  if (s.connected) {
    conn.textContent = "connected";
    conn.className = "badge ok";
  } else {
    conn.textContent = "simulation (no robot)";
    conn.className = "badge sim";
  }

  if (s.target) {
    document.getElementById("target-xyz").textContent =
      `${fmt(s.target.x)} ${fmt(s.target.y)} ${fmt(s.target.z)}`;
    document.getElementById("target-rpy").textContent =
      `${fmt(s.target.rx)} ${fmt(s.target.ry)} ${fmt(s.target.rz)}`;
  }
  if (s.actual) {
    document.getElementById("actual-xyz").textContent =
      `${fmt(s.actual.x)} ${fmt(s.actual.y)} ${fmt(s.actual.z)}`;
    document.getElementById("actual-rpy").textContent =
      `${fmt(s.actual.rx)} ${fmt(s.actual.ry)} ${fmt(s.actual.rz)}`;
  }

  currentSpeed = s.speed;
  document.getElementById("speed-val").textContent = Math.round(s.speed);
  document.querySelectorAll(".speed-row button").forEach((b) => {
    b.classList.toggle("active", parseInt(b.dataset.speed, 10) === Math.round(s.speed));
  });

  const g = document.getElementById("gripper-val");
  g.textContent = s.gripper_open ? "OPEN" : "CLOSED";
  g.classList.toggle("open", s.gripper_open);
  g.classList.toggle("closed", !s.gripper_open);

  cameraConnected = !!s.camera_connected;
  const camWarm = !!s.camera_warmed_up;
  const camErr = s.camera_warmup_error;
  const camState = document.getElementById("camera-state");
  if (!cameraConnected) {
    camState.textContent = "offline";
  } else if (camWarm) {
    camState.textContent = "ready";
  } else if (camErr) {
    camState.textContent = "warmup failed";
    camState.title = camErr;
  } else {
    camState.textContent = "warming up…";
  }
  document.getElementById("snapshot").disabled = !(cameraConnected && camWarm);

  isHoming = !!s.homing;
  const homeBtn = document.getElementById("return-home");
  homeBtn.disabled = isHoming;
  homeBtn.classList.toggle("busy", isHoming);
}
setInterval(pollState, 200);
pollState();

// ---------- speed buttons ----------
const speedRow = document.getElementById("speed-buttons");
for (let i = 1; i <= 9; i++) {
  const b = document.createElement("button");
  b.textContent = i;
  b.dataset.speed = i;
  b.addEventListener("click", () => setSpeed(i));
  speedRow.appendChild(b);
}

async function setSpeed(v) {
  v = Math.max(1, Math.min(9, v));
  try {
    await fetch("/api/speed", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ value: v }),
    });
  } catch (_) {}
}

async function toggleGripper() {
  try { await fetch("/api/gripper/toggle", { method: "POST" }); } catch (_) {}
}
async function resetTarget() {
  try { await fetch("/api/reset-target", { method: "POST" }); } catch (_) {}
}
async function returnHome() {
  releaseAll();
  try { await fetch("/api/return-home", { method: "POST" }); } catch (_) {}
}
async function stopAll() {
  releaseAll();
  try { await fetch("/api/stop", { method: "POST" }); } catch (_) {}
}

document.getElementById("gripper-toggle").addEventListener("click", toggleGripper);
document.getElementById("reset-target").addEventListener("click", resetTarget);
document.getElementById("return-home").addEventListener("click", returnHome);
document.getElementById("stop").addEventListener("click", stopAll);

// ---------- snapshot ----------
// On click: POST to /api/snapshot, server returns the JPEG inline as a data
// URL. We swap that into the preview <img>. No background polling.
const previewImg = document.getElementById("preview-img");
const previewPlaceholder = document.getElementById("preview-placeholder");
const snapshotName = document.getElementById("snapshot-name");

async function takeSnapshot() {
  const btn = document.getElementById("snapshot");
  if (btn.disabled) return;
  const origHTML = btn.innerHTML;
  btn.disabled = true;
  btn.textContent = "Capturing…";
  try {
    const r = await fetch("/api/snapshot", { method: "POST" });
    const data = await r.json().catch(() => ({}));
    if (r.ok && data.ok && data.image) {
      previewImg.src = data.image;
      previewPlaceholder.classList.add("hidden");
      snapshotName.textContent = `saved: ${data.name}`;
    } else {
      snapshotName.textContent = data.error || "failed";
    }
  } catch (_) {
    snapshotName.textContent = "request error";
  } finally {
    btn.innerHTML = origHTML;
    // Leave actual enable/disable to the next /api/state poll, which knows
    // about both camera_connected and camera_warmed_up.
  }
}

document.getElementById("snapshot").addEventListener("click", takeSnapshot);
