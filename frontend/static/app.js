// Exoglove web supervision interface: polls /api/state and sends the user actions.
"use strict";

const POLL_MS = window.EXOGLOVE_POLL_MS || 500;
const SETPOINT_SEND_MS = 150; // max rate of setpoint updates while dragging a slider
const REPEAT_MS = window.EXOGLOVE_REPEAT_MS || 200; // resend period of a held command button
const STOP_COMMAND = "0000";

const $ = (id) => document.getElementById(id);
const roleViews = {}; // role key -> {root, slider, ...}
let lastState = null;
let online = false;

async function api(path, body) {
  const options = body === undefined ? {} : {
    method: "POST",
    headers: { "Content-Type": "application/json" },
    body: JSON.stringify(body),
  };
  const response = await fetch(path, options);
  const data = await response.json().catch(() => ({}));
  if (data.state) render(data.state);
  return { ok: response.ok && data.ok !== false, data };
}

// --- setpoints ---------------------------------------------------------------
function sendSetpoint(view, force) {
  const now = Date.now();
  if (!force && now - view.lastSent < SETPOINT_SEND_MS) {
    clearTimeout(view.pending);
    view.pending = setTimeout(() => sendSetpoint(view, true), SETPOINT_SEND_MS);
    return;
  }
  clearTimeout(view.pending);
  view.lastSent = now;
  api("/api/setpoint", { role: view.key, value: Number(view.slider.value) }).catch(setOffline);
}

// --- manual commands (simulated BLE master) ------------------------------------
let held = null; // {button, code, timer} of the command button being held

function sendCommand(code) {
  return api("/api/command", { command: code }).catch(setOffline);
}

function releaseCommand() {
  if (!held) return;
  clearInterval(held.timer);
  held.button.classList.remove("held");
  held = null;
  sendCommand(STOP_COMMAND);
}

function holdCommand(button, code) {
  if (button.disabled || held) return;
  button.classList.add("held");
  held = { button, code, timer: null };
  sendCommand(code);
  // repeat faster than the watchdog of the Pi, which stops the motors without commands
  held.timer = setInterval(() => {
    if (!held || held.button.disabled) releaseCommand();
    else sendCommand(held.code);
  }, REPEAT_MS);
}

function createCommandButton(command) {
  const button = document.createElement("button");
  button.className = "btn btn-command";
  button.type = "button";
  button.textContent = `${command.label} (${command.code})`;
  button.title = `${command.name}: hold to move, release to stop`;
  button.addEventListener("pointerdown", (event) => {
    event.preventDefault();
    button.setPointerCapture(event.pointerId); // the release arrives even outside the button
    holdCommand(button, command.code);
  });
  for (const type of ["pointerup", "pointercancel", "lostpointercapture"]) {
    button.addEventListener(type, releaseCommand);
  }
  button.addEventListener("keydown", (event) => {
    if ((event.key === " " || event.key === "Enter") && !event.repeat) {
      event.preventDefault();
      holdCommand(button, command.code);
    }
  });
  button.addEventListener("keyup", (event) => {
    if (event.key === " " || event.key === "Enter") releaseCommand();
  });
  button.addEventListener("blur", releaseCommand);
  return button;
}

window.addEventListener("blur", releaseCommand);
document.addEventListener("visibilitychange", () => { if (document.hidden) releaseCommand(); });

function createRoleView(role) {
  const fragment = $("role-template").content.cloneNode(true);
  const root = fragment.querySelector(".role");
  const view = {
    key: role.role,
    root,
    dot: root.querySelector(".dot"),
    name: root.querySelector(".role-name"),
    motor: root.querySelector(".role-motor"),
    status: root.querySelector(".role-status"),
    title: root.querySelector(".slider-title"),
    slider: root.querySelector(".slider"),
    value: root.querySelector(".slider-value"),
    barFill: root.querySelector(".bar-fill"),
    barZero: root.querySelector(".bar-zero"),
    unit: role.unit,
    commands: [],
    dragging: false,
    lastSent: 0,
    pending: null,
  };
  view.slider.min = role.min;
  view.slider.max = role.max;
  view.slider.value = role.setpoint;
  view.slider.addEventListener("pointerdown", () => { view.dragging = true; });
  view.slider.addEventListener("input", () => {
    showSetpoint(view);
    sendSetpoint(view, false);
  });
  view.slider.addEventListener("change", () => {
    view.dragging = false;
    sendSetpoint(view, true);
  });
  const group = root.querySelector(".manual-buttons");
  for (const command of role.commands) {
    const button = createCommandButton(command);
    group.appendChild(button);
    view.commands.push(button);
  }
  $("roles").appendChild(root);
  roleViews[role.role] = view;
  return view;
}

// --- rendering ---------------------------------------------------------------
function setPill(element, text, kind) { // status lamp: ok / warn / off (alarm) / neutral
  element.textContent = text;
  element.className = `ind ind-${kind}`;
}

// numeric readout and bar of the setpoint; the bar grows from 0 (or from the minimum)
function showSetpoint(view) {
  const min = Number(view.slider.min);
  const max = Number(view.slider.max);
  const value = Number(view.slider.value);
  const position = (v) => (max > min ? ((Math.min(Math.max(v, min), max) - min) / (max - min)) * 100 : 0);
  const origin = position(Math.min(Math.max(0, min), max));
  const end = position(value);
  view.value.textContent = `${value.toFixed(2)} ${view.unit}`;
  view.barFill.style.left = `${Math.min(origin, end)}%`;
  view.barFill.style.width = `${Math.abs(end - origin)}%`;
  view.barZero.style.left = `calc(${origin}% - 1px)`;
}

const ALARM_WORDS = /error|fail|disconnect|lost|cut|not available|exception|timeout/i;
const WARN_WORDS = /calibrating|re-arming|swapping|warning/i;

function severity(text) {
  if (ALARM_WORDS.test(text)) return "sev-alarm";
  if (WARN_WORDS.test(text)) return "sev-warn";
  return "sev-info";
}

function render(state) {
  lastState = state;
  $("status").textContent = state.status;
  if (state.odrive_connected) {
    setPill($("odrive-badge"), "Connected", "ok");
  } else if (state.odrive_lost) {
    setPill($("odrive-badge"), "Power cut - re-arm needed", "off");
  } else {
    setPill($("odrive-badge"), "Not connected", "off");
  }
  $("calib-badge").hidden = !state.calibrating;
  $("seq-idle").hidden = state.calibrating;
  $("calib-badge").textContent = state.rearming ? "Re-arming…" : "Calibrating…";
  const source = state.last_msg_source === "UI" ? "Interface" : "BLE";
  setPill($("ble-badge"), state.last_ble_msg ? `${source}: ${state.last_ble_msg}` : "No command yet",
          state.last_ble_msg && state.last_ble_msg !== STOP_COMMAND ? "ok" : "neutral");
  $("mapping").textContent = state.roles.map((r) => `${r.name}→${r.motor}`).join("  ");
  setPill($("emg-badge"), state.emg.stopping ? "Finishing…" : state.emg.recording ? "Recording" : "Stopped",
          state.emg.stopping ? "warn" : state.emg.recording ? "ok" : "neutral");
  setPill($("ingest-badge"), state.ingest.running ? "Running" : "Idle", state.ingest.running ? "ok" : "neutral");

  for (const role of state.roles) {
    const view = roleViews[role.role] || createRoleView(role);
    view.dot.className = `dot ${role.color}`;
    view.name.textContent = role.name;
    view.motor.textContent = role.motor;
    view.status.textContent = role.status;
    view.title.textContent =
      `${role.label} - Dynamic ${role.mode} setpoint {${role.min} - ${role.max}} ${role.unit}`;
    if (!view.dragging && document.activeElement !== view.slider) {
      view.slider.value = role.setpoint; // do not fight the user while dragging
    }
    showSetpoint(view);
    for (const button of view.commands) button.disabled = !role.manual_available;
  }

  $("swap-btn").disabled = !state.swap_available;
  $("rearm-btn").disabled = !state.rearm_available;
  $("emg-start-btn").disabled = state.emg.recording || state.emg.stopping;
  $("emg-stop-btn").disabled = !state.emg.recording || state.emg.stopping;
  $("ingest-btn").disabled = state.ingest.running;

  const log = $("log");
  log.replaceChildren(...state.log.slice().reverse().map((entry) => {
    const item = document.createElement("li");
    item.className = severity(entry.text);
    const time = document.createElement("time");
    time.textContent = entry.time;
    item.append(time, document.createTextNode(entry.text));
    return item;
  }));
  $("log-count").textContent = String(state.log.length);
}

// --- connection --------------------------------------------------------------
function setOnline() {
  if (!online) setPill($("connection"), "Pi link OK", "ok");
  online = true;
}

function setOffline() {
  online = false;
  setPill($("connection"), "Pi link lost (is the server / SSH tunnel running?)", "off");
  for (const id of ["swap-btn", "rearm-btn", "emg-start-btn", "emg-stop-btn", "ingest-btn"]) $(id).disabled = true;
  for (const view of Object.values(roleViews)) {
    for (const button of view.commands) button.disabled = true; // the watchdog of the Pi stops the motor
  }
}

async function poll() {
  try {
    const response = await fetch("/api/state", { cache: "no-store" });
    if (!response.ok) throw new Error(`HTTP ${response.status}`);
    render(await response.json());
    setOnline();
  } catch (error) {
    setOffline();
  } finally {
    setTimeout(poll, POLL_MS);
  }
}

// --- actions -----------------------------------------------------------------
function action(buttonId, path, confirmText) {
  $(buttonId).addEventListener("click", async () => {
    if (confirmText && !window.confirm(confirmText(lastState))) return;
    $(buttonId).disabled = true; // re-enabled by the next state
    try {
      await api(path, {});
    } catch (error) {
      setOffline();
    }
  });
}

action("swap-btn", "/api/swap", (state) => {
  const [a, b] = state ? state.roles : [];
  const after = a && b ? `\n\nAfter the swap: ${a.name} -> ${b.motor}, ${b.name} -> ${a.motor}.` : "";
  return "Both motors will stop (IDLE) and the full calibration sequence will run again." + after;
});
action("rearm-btn", "/api/rearm", (state) => {
  const mapping = state ? ` (${state.roles.map((r) => `${r.name} -> ${r.motor}`).join(", ")})` : "";
  return "The relay will cut the ODrive power for a few seconds and power it again; then the board " +
    "is reconnected and the full calibration of both motors runs again" + mapping + ".\n\n" +
    "Check first that the cause of the cut (e.g. motor vibration) is solved and the glove is in a safe position.";
});
$("stop-btn").addEventListener("click", () => {
  releaseCommand();
  sendCommand(STOP_COMMAND);
});
action("emg-start-btn", "/api/emg/start");
action("emg-stop-btn", "/api/emg/stop");
action("ingest-btn", "/api/ingest");

function tick() {
  $("clock").textContent = new Date().toLocaleTimeString([], { hour12: false });
}
tick();
setInterval(tick, 1000);

poll();
