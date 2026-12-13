#pragma once
#include <Arduino.h>

// The web page of radar_web: HTML, style and script in one piece, nothing is loaded from anywhere else.
// It talks to the sketch over a WebSocket:
//   page -> sketch   text "name number number ...", see execute() in radar_web.ino
//   sketch -> page   JSON texts with t = state, data, esp, busy or result, and the raw bytes as binary messages (radar_tap.h)

const char PAGE[] PROGMEM = R"=====(<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>LD2410 radar</title>
<link rel="icon" href="data:,">
<style>
:root {
  color-scheme: light;
  --page: #eef0ec; --card: #ffffff; --line: #d5d9d1; --ink: #191b18; --soft: #5d635a;
  --moving: #f47230; --moving-track: #fbe3d6; --still: #257de0; --still-track: #d9e8fa;
  --good: #00752f; --bad: #b3261e; --warn: #fff1c9; --warn-ink: #5b4300;
  --button: #22261f; --button-ink: #ffffff; --term: #f8f9f6; --term-out: #8a4b00;
}
:root[data-theme="dark"] {
  color-scheme: dark;
  --page: #111310; --card: #191b18; --line: #343830; --ink: #eceee9; --soft: #a0a69b;
  --moving: #e76624; --moving-track: #3b2317; --still: #338ced; --still-track: #172b42;
  --good: #62c882; --bad: #ff8a80; --warn: #3d3211; --warn-ink: #f5dc97;
  --button: #e4e7e0; --button-ink: #191b18; --term: #0b0c0a; --term-out: #e8b15a;
}
* { box-sizing: border-box; }
body { margin: 0; background: var(--page); color: var(--ink); font: 15px/1.45 system-ui, "Segoe UI", Roboto, sans-serif; }
h1 { font-size: 18px; margin: 0; }
h2 { font-size: 15px; margin: 0; }
button, input, select { font: inherit; color: inherit; }
button { border: 1px solid var(--line); background: transparent; border-radius: 6px; padding: 6px 12px; cursor: pointer; }
button:hover:not(:disabled) { border-color: var(--soft); }
button.main { background: var(--button); color: var(--button-ink); border-color: var(--button); }
button:disabled, input:disabled, select:disabled { opacity: .45; cursor: default; }
input, select { background: var(--page); border: 1px solid var(--line); border-radius: 6px; padding: 6px 8px; min-width: 0; }
:focus-visible { outline: 2px solid var(--still); outline-offset: 2px; }
[hidden] { display: none !important; }

header { display: flex; flex-wrap: wrap; align-items: center; gap: 8px 16px; padding: 12px 20px; background: var(--card); border-bottom: 1px solid var(--line); }
header .space { flex: 1; }
#status { color: var(--soft); }
#status::before { content: ""; display: inline-block; width: 9px; height: 9px; border-radius: 50%; margin-right: 7px; background: var(--soft); }
#status.good::before { background: var(--good); }
#status.bad::before { background: var(--bad); }
#restartNote { display: flex; flex-wrap: wrap; align-items: center; gap: 8px 16px; padding: 8px 20px; background: var(--warn); color: var(--warn-ink); }

main { display: grid; grid-template-columns: minmax(0, 1fr) 340px; gap: 16px; padding: 16px 20px; max-width: 1400px; margin: 0 auto; align-items: start; }
.column { display: grid; gap: 16px; min-width: 0; }
.card { background: var(--card); border: 1px solid var(--line); border-radius: 8px; padding: 14px 16px; min-width: 0; }
.head { display: flex; flex-wrap: wrap; align-items: center; gap: 6px 14px; margin-bottom: 12px; }
.head h2 { margin-right: auto; }
.key { color: var(--soft); font-size: 13px; white-space: nowrap; }
.key::before { content: ""; display: inline-block; width: 10px; height: 10px; border-radius: 2px; margin-right: 6px; background: var(--soft); }
.key.moving::before { background: var(--moving); }
.key.still::before { background: var(--still); }
.note { color: var(--soft); font-size: 13px; margin: 0 0 12px; }

#now { display: grid; grid-template-columns: 2.2fr repeat(3, 1fr); gap: 14px 20px; }
#now .label { color: var(--soft); font-size: 13px; }
#now .value { font-size: 24px; font-weight: 600; line-height: 1.25; }
#now .more { color: var(--soft); font-size: 13px; }

#gates { display: grid; grid-template-columns: 34px repeat(9, minmax(0, 1fr)); gap: 0 8px; }
.scale { position: relative; height: 220px; color: var(--soft); font-size: 12px; text-align: right; }
.scale span { position: absolute; right: 2px; transform: translateY(50%); }
.gate { min-width: 0; text-align: center; }
.tracks { display: flex; justify-content: center; gap: 3px; height: 220px; }
.track { position: relative; flex: 1; max-width: 26px; cursor: ns-resize; border-radius: 4px 4px 0 0; }
.track.moving { background: var(--moving-track); }
.track.still { background: var(--still-track); }
.track.unused { opacity: .35; }
.track.locked { cursor: default; }
.fill { position: absolute; left: 0; right: 0; bottom: 0; height: 0; border-radius: 4px 4px 0 0; opacity: .5; }
.moving .fill { background: var(--moving); }
.still .fill { background: var(--still); }
.fill.over { opacity: 1; }
.limit { position: absolute; left: -3px; right: -3px; height: 3px; margin-bottom: -1px; background: var(--ink); border-radius: 2px; outline-offset: 4px; touch-action: none; }
.limit::before { content: ""; position: absolute; left: 0; right: 0; top: -16px; bottom: -16px; } /* easier to touch */
.limit::after { content: ""; position: absolute; left: 50%; top: -4px; width: 11px; height: 11px; margin-left: -6px; border-radius: 50%; background: var(--card); border: 3px solid var(--ink); }
.locked .limit { display: none; }
.saved { position: absolute; left: 0; right: 0; border-top: 2px dotted var(--ink); }
.gate .name { font-weight: 600; margin-top: 6px; }
.gate .far { color: var(--soft); font-size: 12px; white-space: nowrap; }
.gate input { width: 100%; max-width: 56px; padding: 3px 2px; margin-top: 4px; text-align: center; appearance: textfield; -moz-appearance: textfield; }
.gate input::-webkit-inner-spin-button { display: none; }
.gate input.moving { border-bottom: 2px solid var(--moving); }
.gate input.still { border-bottom: 2px solid var(--still); }
.changed { font-weight: 700; }

.actions { display: flex; flex-wrap: wrap; align-items: center; gap: 8px; margin-top: 14px; }
.pairs { display: grid; grid-template-columns: auto 1fr; }
.pairs button { white-space: nowrap; }
.message { font-size: 13px; color: var(--good); }
.message.bad { color: var(--bad); }
.row { display: grid; grid-template-columns: 1fr 130px; gap: 8px; align-items: center; margin-top: 8px; }
.row > span { color: var(--soft); }
.row > b { font-weight: 500; overflow-wrap: anywhere; text-align: right; }
.row input, .row select { width: 100%; }
.row.wide { grid-template-columns: 1fr; gap: 4px; }

#graph { position: relative; }
#graph canvas { display: block; width: 100%; height: 300px; }
#tip { position: absolute; pointer-events: none; background: var(--card); border: 1px solid var(--line); border-radius: 6px; padding: 6px 10px; font-size: 13px; white-space: nowrap; }
.choice { display: inline-flex; }
.choice button { border-radius: 0; margin-left: -1px; padding: 3px 10px; }
.choice button:first-child { border-radius: 6px 0 0 6px; }
.choice button:last-child { border-radius: 0 6px 6px 0; }
.choice button[aria-pressed="true"] { background: var(--button); color: var(--button-ink); }

#terminal { position: fixed; left: 0; right: 0; bottom: 0; z-index: 5; display: flex; flex-direction: column; background: var(--term); border-top: 1px solid var(--soft); }
#terminal .bar { display: flex; flex-wrap: wrap; align-items: center; gap: 4px 10px; padding: 5px 20px; border-bottom: 1px solid var(--line); background: var(--card); }
#terminal .bar button { padding: 3px 10px; }
#terminal .bar .space { flex: 1; }
#grip { height: 9px; margin-top: -5px; cursor: ns-resize; touch-action: none; }
#lines { flex: 1; min-height: 0; overflow: auto; margin: 0; padding: 6px 20px; font: 12.5px/1.5 ui-monospace, Consolas, "Cascadia Mono", Menlo, monospace; }
#lines div { white-space: pre-wrap; overflow-wrap: anywhere; padding-left: 21ch; text-indent: -21ch; }
#lines i { font-style: normal; color: var(--soft); }
#lines .sent { color: var(--term-out); }
#lines .other { color: var(--bad); }
#lines.hideSent .sent { display: none; }
#terminal.min #lines, #terminal.min .full { display: none; }

dialog { background: var(--card); color: var(--ink); border: 1px solid var(--line); border-radius: 8px; padding: 18px 20px; max-width: 420px; }
dialog::backdrop { background: rgba(0, 0, 0, .45); }
dialog p { margin: 0 0 16px; }
dialog div { display: flex; justify-content: flex-end; gap: 8px; }

@media (max-width: 980px) { main { grid-template-columns: minmax(0, 1fr); } }
@media (max-width: 620px) {
  header, main, #restartNote, #terminal .bar, #lines { padding-left: 12px; padding-right: 12px; }
  #now { grid-template-columns: repeat(2, 1fr); }
  #gates { grid-template-columns: repeat(9, minmax(0, 1fr)); gap: 0 4px; }
  .scale { display: none; }
  .card { padding: 12px; }
  .gate .far { font-size: 10px; letter-spacing: -.3px; }
  .gate input { font-size: 13px; }
}
</style>
</head>
<body>
<header>
  <h1>LD2410 radar</h1>
  <span id="status" role="status">Connecting...</span>
  <span class="space"></span>
  <button id="showTerminal" hidden>Show raw data</button>
  <button id="theme"></button>
</header>
<div id="restartNote" hidden>A changed setting takes effect after a restart of the radar. <button data-send="restart">Restart the radar</button></div>

<main>
<div class="column">
  <section class="card" id="now" aria-label="Detected now">
    <div><div class="label">Detected</div><div class="value" id="who">-</div><div class="more" id="distance"></div></div>
    <div><div class="label"><span class="key moving">Moving</span></div><div class="value" id="movingDistance">-</div><div class="more" id="movingEnergy"></div></div>
    <div><div class="label"><span class="key still">Stationary</span></div><div class="value" id="stillDistance">-</div><div class="more" id="stillEnergy"></div></div>
    <div><div class="label">Light level</div><div class="value" id="light">-</div><div class="more" id="out"></div></div>
  </section>

  <section class="card" data-card="sens">
    <div class="head"><h2>Distance gates</h2><span class="key moving">Moving</span><span class="key still">Stationary</span></div>
    <p class="note" id="gatesNote"></p>
    <div id="gates"></div>
    <div data-needs="moving">
      <div class="actions"><button class="main apply">Apply</button><button class="undo">Undo</button><span class="message" role="status"></span></div>
    </div>
  </section>

  <section class="card">
    <div class="head">
      <h2>Last minutes</h2>
      <span class="key moving">Moving</span><span class="key still">Stationary</span><span class="key" id="keyDetection">Detection distance</span>
      <span class="choice" id="span" role="group" aria-label="Time range"><button data-minutes="1">1 min</button><button data-minutes="2">2 min</button><button data-minutes="5">5 min</button></span>
      <button id="pauseGraph" aria-pressed="false" style="padding:3px 10px">Pause</button>
    </div>
    <div id="graph"><canvas id="canvas" aria-label="Distance and energy of the targets over time"></canvas><div id="tip" hidden></div></div>
  </section>
</div>

<div class="column">
  <section class="card">
    <div class="head"><h2>Module</h2></div>
    <div class="row"><span>Firmware</span><b id="firmware">-</b></div>
    <div class="row"><span>Protocol version</span><b id="protocol">-</b></div>
    <label class="row"><span>Baud rate</span><select id="baud"></select></label>
    <div class="actions pairs">
      <button id="setBaud">Change and restart</button>
      <button data-send="find" data-always>Search again</button>
      <button data-send="restart">Restart</button>
      <button data-send="reset" data-ask="Replace ALL the settings of the radar by the factory settings? This also restarts the radar." data-yes="Reset">Factory reset</button>
    </div>
    <div data-card="baud"><span class="message" role="status"></span></div>
    <div data-card="find"><span class="message" role="status"></span></div>
    <div data-card="restart"><span class="message" role="status"></span></div>
    <div data-card="reset"><span class="message" role="status"></span></div>
  </section>

  <section class="card" data-card="gates" data-needs="gates">
    <div class="head"><h2>Detection range</h2></div>
    <label class="row"><span>Moving targets up to</span><select id="maxMoving"></select></label>
    <label class="row"><span>Stationary targets up to</span><select id="maxStill"></select></label>
    <label class="row"><span>Report "nobody" after (s)</span><input id="duration" type="number" min="0" max="65535"></label>
    <div class="actions"><button class="main apply">Apply</button><button class="undo">Undo</button><span class="message" role="status"></span></div>
  </section>

  <section class="card" data-card="resolution" data-needs="resolution">
    <div class="head"><h2>Distance resolution</h2></div>
    <label class="row"><span>Depth of a gate</span><select id="resolution"><option value="0">0.75 m</option><option value="1">0.2 m</option></select></label>
    <div class="actions"><button class="main apply">Apply</button><button class="undo">Undo</button><span class="message" role="status"></span></div>
  </section>

  <section class="card" data-card="aux" data-needs="aux">
    <div class="head"><h2>Light-assisted OUT pin</h2></div>
    <label class="row wide"><span>The OUT pin signals a person</span>
      <select id="auxMode"><option value="0">always</option><option value="1">only when it is darker than the threshold</option><option value="2">only when it is brighter than the threshold</option></select></label>
    <label class="row"><span>Threshold (0 to 255)<br><small id="lightNow"></small></span><input id="auxThreshold" type="number" min="0" max="255"></label>
    <label class="row"><span>Level with a person</span><select id="auxLevel"><option value="0">high</option><option value="1">low</option></select></label>
    <div class="actions"><button class="main apply">Apply</button><button class="undo">Undo</button><span class="message" role="status"></span></div>
  </section>

  <section class="card" data-needs="mac">
    <div class="head"><h2>Bluetooth</h2></div>
    <div class="row"><span>Address</span><b id="mac"></b></div>
    <div data-card="bluetooth">
      <p class="note" style="margin-top:8px">The radar does not report whether Bluetooth is on.</p>
      <div class="actions" style="margin-top:0"><button data-send="bluetooth 1">Turn on</button>
        <button data-send="bluetooth 0" data-ask="Turn Bluetooth off? The phone app cannot connect to the radar until it is turned on again." data-yes="Turn off">Turn off</button><span class="message" role="status"></span></div>
    </div>
    <div data-card="password">
      <label class="row" style="margin-top:14px"><span>New password<br><small>exactly 6 characters</small></span><input id="password" maxlength="6" autocomplete="off" spellcheck="false" placeholder="HiLink"></label>
      <div class="actions"><button id="setPassword">Change password</button><span class="message" role="status"></span></div>
    </div>
  </section>

  <section class="card">
    <div class="head"><h2>ESP32</h2></div>
    <div class="row" id="signalRow"><span>Wi-Fi signal</span><b id="signal">-</b></div>
    <div class="row" id="dropsRow"><span>Wi-Fi connection lost</span><b id="drops">-</b></div>
    <div class="row"><span>Free memory</span><b id="heap">-</b></div>
    <div class="row"><span>Least free since the start</span><b id="least">-</b></div>
    <div class="row"><span>Running for</span><b id="up">-</b></div>
  </section>

  <section class="card" data-card="mode">
    <div class="head"><h2>Engineering mode</h2><span id="modeNow" class="note" style="margin:0"></span></div>
    <p class="note">Reports the energy of every gate, the light level and the OUT pin. The sketch turns it on again after a restart of the radar.</p>
    <div class="actions"><button id="modeButton"></button><span class="message" role="status"></span></div>
  </section>
</div>
</main>

<section id="terminal" aria-label="Raw data">
  <div id="grip" class="full" title="Drag to change the height"></div>
  <div class="bar">
    <h2>Raw data</h2><span id="rate" class="note" style="margin:0"></span>
    <span class="space"></span>
    <label class="full"><input type="checkbox" id="showSent" checked> commands sent</label>
    <button id="pauseLines" class="full" aria-pressed="false">Pause</button>
    <button id="clearLines" class="full">Clear</button>
    <button id="copyLines" class="full">Copy</button>
    <button id="minTerminal">Minimize</button>
    <button id="offTerminal">Turn off</button>
  </div>
  <div id="lines" tabindex="0"></div>
</section>

<dialog id="ask"><p id="askText"></p><div><button id="askNo">Cancel</button><button id="askYes" class="main"></button></div></dialog>

<script>
"use strict";
const $ = id => document.getElementById(id);
const all = (selector, from = document) => [...from.querySelectorAll(selector)];
const make = (tag, className, parent) => { const e = document.createElement(tag); e.className = className || ""; if (parent) parent.append(e); return e; };
const GATES = 9, MAX_LINES = 2000;
const BAUDS = [9600, 19200, 38400, 57600, 115200, 230400, 256000, 460800];

// what the page remembers
function remember(name, value) { try { localStorage.setItem("ld2410." + name, value); } catch (e) { } }
function recall(name, otherwise) { try { return localStorage.getItem("ld2410." + name) ?? otherwise; } catch (e) { return otherwise; } }

let socket = null;   // open WebSocket
let state = null;    // the settings, as last read from the radar
let busy = "";       // what the ESP32 is doing
let problem = "Connecting...";
let heardAt = 0;     // when the last message of any kind arrived
let last = null;     // last live data
let lastAt = 0;      // when they arrived
let arrivals = [];

// ------------------------------------------------------------ light / dark

const systemDark = matchMedia("(prefers-color-scheme: dark)");
let theme = recall("theme", "system");
function showTheme() {
  document.documentElement.dataset.theme = theme === "system" ? (systemDark.matches ? "dark" : "light") : theme;
  $("theme").textContent = "Look: " + theme;
  drawGraph();
}
$("theme").onclick = () => {
  theme = { system: "light", light: "dark", dark: "system" }[theme];
  remember("theme", theme);
  showTheme();
};
systemDark.addEventListener("change", showTheme);

// ------------------------------------------------------------ connection

async function connect() {
  const giveUp = new AbortController(), timer = setTimeout(() => giveUp.abort(), 6000);
  try {
    const answer = await fetch("token", { cache: "no-store", signal: giveUp.signal });
    if (!answer.ok) throw 0;
    const token = await answer.text();
    clearTimeout(timer);
    const ws = new WebSocket((location.protocol === "https:" ? "wss://" : "ws://") + location.host + "/ws?token=" + token);
    const opening = setTimeout(() => ws.close(), 8000); // also ends in onclose
    ws.binaryType = "arraybuffer";
    ws.onopen = () => { clearTimeout(opening); socket = ws; heardAt = performance.now(); problem = ""; sendRawWish(); showStatus(); };
    ws.onmessage = m => { heardAt = performance.now(); if (typeof m.data === "string") receive(JSON.parse(m.data)); else receiveRaw(m.data); };
    ws.onclose = e => {
      clearTimeout(opening);
      lost(e.code === 1013 ? "Too many pages are open, close one" : NO_CONNECTION, 2000);
    };
  } catch (e) {
    clearTimeout(timer);
    lost(NO_CONNECTION, 2000);
  }
}
const NO_CONNECTION = "No connection to the ESP32, trying again...";
function lost(why, wait) {
  socket = null;
  busy = "";
  problem = why;
  cutFrames(true); // the rest of an interrupted frame
  showStatus();
  setTimeout(connect, wait);
}
// The ESP32 sends something at least every second. When nothing arrives any more the connection is dead, but the browser
// may notice it only after minutes, so start a new one. During a longer action the ESP32 is silent.
setInterval(() => {
  if (!socket || performance.now() - heardAt < (busy || !state ? 15000 : 5000)) return;
  socket.onclose = socket.onmessage = null;
  socket.close();
  lost(NO_CONNECTION, 0);
}, 500);
function send(text) { if (socket) socket.send(text); }

function receive(m) {
  if (m.t === "data") showData(m);
  else if (m.t === "state") showState(m);
  else if (m.t === "esp") showHealth(m);
  else if (m.t === "busy") { busy = m.text; showStatus(); }
  else if (m.t === "result") {
    const card = document.querySelector('[data-card="' + m.card + '"]');
    if (!card) return;
    say(card, m.text, !m.ok);
    if (m.ok && forms[m.card]) forms[m.card].touched = false; // the new state follows, show it
    if (m.ok && m.card === "password") $("password").value = "";
  }
}
function showHealth(m) {
  const kb = bytes => Math.round(bytes / 1024) + " KB";
  $("signalRow").hidden = $("dropsRow").hidden = m.rssi === undefined; // only when joined to a network
  if (m.rssi !== undefined) $("signal").textContent = m.rssi + " dBm, " + (m.rssi >= -67 ? "good" : m.rssi >= -75 ? "fair" : "weak");
  $("drops").textContent = m.drops;
  $("heap").textContent = kb(m.heap) + ", largest block " + kb(m.block);
  $("least").textContent = kb(m.least);
  const s = m.up, two = n => String(n).padStart(2, "0");
  $("up").textContent = Math.floor(s / 3600) + ":" + two(Math.floor(s / 60) % 60) + ":" + two(s % 60);
}
function say(card, text, bad) {
  const e = card.querySelector(".message");
  e.textContent = text;
  e.classList.toggle("bad", !!bad);
  clearTimeout(e.timer);
  e.timer = setTimeout(() => e.textContent = "", bad ? 12000 : 5000);
}

function showStatus() {
  const quiet = performance.now() - lastAt > 2000;
  const rate = arrivals.length > 1 ? (arrivals.length - 1) * 1000 / (arrivals[arrivals.length - 1] - arrivals[0]) : 0;
  let text, kind = "";
  if (problem) { text = problem; kind = "bad"; }
  else if (busy) text = busy;
  else if (!state) text = "Waiting for the ESP32...";
  else if (performance.now() - heardAt > 2000) { text = "Waiting for the ESP32, the connection is slow or lost"; kind = "bad"; }
  else if (!state.baud) { text = "The radar was not found. Check the wiring and the power, then search again"; kind = "bad"; }
  else if (quiet) { text = "No data from the radar"; kind = "bad"; }
  else { text = "Reporting" + (rate ? ", " + rate.toFixed(1) + " frames per second" : ""); kind = "good"; }
  if ($("status").textContent !== text) $("status").textContent = text;
  $("status").className = kind;
  $("restartNote").hidden = !(state && state.restart) || !!problem;
  const ready = !problem && !busy && !!state;
  all("main button, main input, main select, #restartNote button").forEach(e => {
    if (e.closest("#span") || e.id === "pauseGraph") return;
    e.disabled = !ready || (!state.baud && !e.hasAttribute("data-always")) || e.hasAttribute("data-locked");
  });
  all(".apply, .undo").forEach(b => { const f = forms[b.closest("[data-card]").dataset.card]; if (!f.touched) b.disabled = true; });
}
setInterval(() => { if (performance.now() - lastAt > 2000) { arrivals = []; showStatus(); } }, 500);

// ------------------------------------------------------------ live data

const metres = cm => (cm / 100).toFixed(2) + " m";
function showData(m) {
  last = m;
  const wasQuiet = performance.now() - lastAt > 2000;
  lastAt = performance.now();
  arrivals.push(lastAt);
  if (arrivals.length > 30) arrivals.shift();
  $("who").textContent = m.moving && m.still ? "Moving and stationary" : m.moving ? "Moving" : m.still ? "Stationary" : "Nobody";
  $("distance").textContent = m.moving || m.still ? "detection distance " + metres(m.dd) : "";
  $("movingDistance").textContent = m.moving ? metres(m.md) : "-";
  $("movingEnergy").textContent = "energy " + m.me;
  $("stillDistance").textContent = m.still ? metres(m.sd) : "-";
  $("stillEnergy").textContent = "energy " + m.se;
  $("light").textContent = m.m ? m.light : "-";
  $("out").textContent = m.m ? "OUT pin: " + (m.out ? "person" : "nobody") : "only in engineering mode";
  $("lightNow").textContent = m.m ? "now " + m.light : "";
  showEnergies();
  addToGraph(m);
  if (wasQuiet || arrivals.length % 10 === 0) showStatus();
}

// ------------------------------------------------------------ distance gates

const tracks = { moving: [], still: [] };
const limits = { moving: Array(GATES).fill(0), still: Array(GATES).fill(0) }; // the thresholds as edited in the page
(function buildGates() {
  const scale = make("div", "scale", $("gates"));
  for (const v of [0, 25, 50, 75, 100]) { const s = make("span", "", scale); s.style.bottom = v + "%"; s.textContent = v; }
  for (let g = 0; g < GATES; g++) {
    const gate = make("div", "gate", $("gates"));
    const box = make("div", "tracks", gate);
    const name = make("div", "name", gate);
    name.textContent = g;
    const far = make("div", "far", gate);
    for (const kind of ["moving", "still"]) {
      const track = make("div", "track " + kind, box);
      const t = { track, far, fill: make("div", "fill", track), saved: make("div", "saved", track), limit: make("div", "limit", track), input: make("input", kind, gate) };
      const label = (kind === "moving" ? "Moving" : "Stationary") + " threshold of gate " + g;
      Object.assign(t.input, { type: "number", min: 0, max: 100, title: label });
      t.input.setAttribute("aria-label", label);
      t.limit.tabIndex = 0;
      t.limit.setAttribute("role", "slider");
      t.limit.setAttribute("aria-label", label);
      t.limit.setAttribute("aria-valuemin", 0);
      t.limit.setAttribute("aria-valuemax", 100);
      t.locked = kind === "still" && g < 2; // not settable according to the protocol document
      if (t.locked) {
        track.classList.add("locked");
        t.input.setAttribute("data-locked", "");
        t.input.title = t.limit.title = "Not settable";
        t.limit.tabIndex = -1;
      }
      const editable = () => !t.locked && state && state.moving && !busy && !problem;
      const set = v => { limits[kind][g] = Math.max(0, Math.min(100, Math.round(v))); forms.sens.edited(); };
      track.onpointerdown = e => {
        if (!editable() || (e.pointerType !== "mouse" && e.target !== t.limit)) return; // a finger beside the handle scrolls the page
        track.setPointerCapture(e.pointerId); track.onpointermove(e); t.limit.focus({ preventScroll: true }); e.preventDefault();
      };
      track.onpointermove = e => {
        if (!track.hasPointerCapture(e.pointerId) || !editable()) return;
        const r = track.getBoundingClientRect();
        set(100 * (r.bottom - e.clientY) / r.height);
      };
      t.limit.onkeydown = e => {
        const step = { ArrowUp: 1, ArrowRight: 1, ArrowDown: -1, ArrowLeft: -1, PageUp: 10, PageDown: -10 }[e.key];
        if (!step || !editable()) return;
        e.preventDefault();
        set(limits[kind][g] + step);
      };
      t.input.oninput = () => { if (t.input.value !== "") set(+t.input.value); };
      t.input.onblur = () => { t.input.value = limits[kind][g]; };
      tracks[kind].push(t);
    }
  }
})();

function gateDepth() { return state && state.resolution === 1 ? 0.2 : 0.75; }
function showEnergies() {
  const gates = last && last.m ? { moving: last.m, still: last.s } : null;
  for (const kind of ["moving", "still"])
    tracks[kind].forEach((t, g) => {
      const energy = gates ? gates[kind][g] : 0;
      t.fill.style.height = energy + "%";
      t.fill.classList.toggle("over", energy > limits[kind][g] && !t.locked);
      t.track.title = (kind === "moving" ? "Moving" : "Stationary") + ", gate " + g + ": energy " + energy + (t.locked ? "" : ", threshold " + limits[kind][g]);
    });
}
function showLimits() {
  const known = !!(state && state.moving);
  for (const kind of ["moving", "still"])
    tracks[kind].forEach((t, g) => {
      const v = limits[kind][g], changed = known && v !== state[kind][g];
      t.limit.style.bottom = v + "%";
      t.limit.hidden = !known;
      t.limit.setAttribute("aria-valuenow", v);
      t.saved.hidden = !changed;
      if (known) t.saved.style.bottom = state[kind][g] + "%";
      if (document.activeElement !== t.input || t.input.value === "" || +t.input.value !== v) t.input.value = known ? v : "";
      t.input.classList.toggle("changed", changed);
      t.input.hidden = !known;
      t.far.textContent = +(g * gateDepth()).toFixed(2) + " m";
      t.track.classList.toggle("unused", !!(state && state.gates) && g > state.gates[kind === "moving" ? 0 : 1]);
    });
  $("gatesNote").textContent = !state || state.eng ?
    "Energy now (bars) and threshold (handles). A target is detected when its energy is above the threshold, so a lower threshold is more sensitive. Drag a handle to change it."
    : "Turn the engineering mode on to see the energy of the gates.";
  showEnergies();
}

// ------------------------------------------------------------ settings

// A form keeps the edited values until they are applied or undone, new values from the radar do not overwrite them
const forms = {};
function form(name, fields, text) { // fields: id -> value in the state
  const card = document.querySelector('[data-card="' + name + '"]');
  const f = forms[name] = {
    touched: false,
    fill() { for (const id in fields) { const v = fields[id](state); if (v !== undefined) $(id).value = v; } },
    edited() { f.touched = Object.keys(fields).some(id => $(id).value !== String(fields[id](state))); showStatus(); },
    text: text || (() => Object.keys(fields).map(id => $(id).value).join(" ")),
    valid() { return Object.keys(fields).every(id => $(id).value !== "" && $(id).checkValidity() && !/[.e]/i.test($(id).value)); }
  };
  for (const id in fields) $(id).addEventListener("input", () => f.edited());
  card.querySelector(".apply").onclick = () => {
    if (f.valid()) send(name + " " + f.text());
    else say(card, "Please check the values", true);
  };
  card.querySelector(".undo").onclick = () => { f.touched = false; f.fill(); showStatus(); };
  return f;
}
form("gates", { maxMoving: s => s.gates && s.gates[0], maxStill: s => s.gates && s.gates[1], duration: s => s.gates && s.gates[2] });
form("resolution", { resolution: s => s.nextResolution });
form("aux", { auxMode: s => s.aux && s.aux[0], auxThreshold: s => s.aux && s.aux[1], auxLevel: s => s.aux && s.aux[2] });
Object.assign(form("sens", {}, () => limits.moving.concat(limits.still).join(" ")), {
  fill() { if (state.moving) { limits.moving = state.moving.slice(); limits.still = state.still.slice(); } showLimits(); },
  edited() { forms.sens.touched = ["moving", "still"].some(k => limits[k].some((v, g) => v !== state[k][g])); showLimits(); showStatus(); },
  valid() { return true; }
});

for (const b of BAUDS) { const o = make("option", "", $("baud")); o.value = b; o.textContent = b; }

function showState(s) {
  const before = state;
  state = s;
  all("[data-needs]").forEach(e => e.hidden = s[e.dataset.needs] === undefined);
  for (const id of ["maxMoving", "maxStill"]) { // the distances depend on the resolution
    const value = $(id).value;
    $(id).textContent = "";
    for (let g = 2; g < GATES; g++) { const o = make("option", "", $(id)); o.value = g; o.textContent = "gate " + g + ", " + +((g + 1) * gateDepth()).toFixed(2) + " m"; }
    $(id).value = value || 8;
  }
  for (const name in forms) if (!forms[name].touched) forms[name].fill();
  showLimits();
  $("firmware").textContent = s.firmware ? s.firmware + " (type " + s.type + ")" : "-";
  $("protocol").textContent = s.protocol || "-";
  $("mac").textContent = s.mac || "-";
  if (s.baud && (!before || before.baud !== s.baud)) $("baud").value = s.baud;
  $("modeNow").textContent = s.eng ? "on" : "off";
  $("modeButton").textContent = s.eng ? "Turn off" : "Turn on";
  showStatus();
}

function ask(text, yes, then) {
  $("askText").textContent = text;
  $("askYes").textContent = yes;
  $("askYes").onclick = () => { $("ask").close(); then(); };
  $("askNo").onclick = () => $("ask").close();
  $("ask").showModal();
}
all("[data-send]").forEach(b => b.onclick = () =>
  b.dataset.ask ? ask(b.dataset.ask, b.dataset.yes, () => send(b.dataset.send)) : send(b.dataset.send));
$("modeButton").onclick = () => send("mode " + (state.eng ? 0 : 1));
$("setPassword").onclick = () => {
  const password = $("password").value;
  if (/^[!-~]{6}$/.test(password)) ask("Change the Bluetooth password of the radar to " + password + " ?", "Change", () => send("password " + password));
  else say($("password").closest("[data-card]"), "Exactly 6 letters, digits or signs, no spaces", true);
};
$("setBaud").onclick = () => {
  const baud = +$("baud").value;
  if (baud === state.baud) say(document.querySelector('[data-card="baud"]'), "The radar already uses this baud rate");
  else ask("Change the baud rate of the radar to " + baud + "? The radar stores it, so your other sketches have to use it too.", "Change", () => send("baud " + baud));
};

// ------------------------------------------------------------ time graph

const canvas = $("canvas"), pen = canvas.getContext("2d");
let points = [], minutes = +recall("minutes", 1), frozenAt = 0, pointer = null;
function addToGraph(m) {
  if (points.length && m.ms < points[points.length - 1].ms) points = []; // the ESP32 has been restarted
  points.push(m);
  while (points[0].ms < m.ms - 5 * 60000 - 1000 && (!frozenAt || points[0].ms < frozenAt - 5 * 60000)) points.shift();
  if (!frozenAt) drawGraph();
}
function drawGraph() {
  const w = canvas.clientWidth, h = canvas.clientHeight, scale = devicePixelRatio || 1;
  if (!w) return;
  if (canvas.width !== Math.round(w * scale) || canvas.height !== Math.round(h * scale)) { canvas.width = Math.round(w * scale); canvas.height = Math.round(h * scale); }
  pen.setTransform(scale, 0, 0, scale, 0, 0);
  pen.clearRect(0, 0, w, h);
  const color = name => getComputedStyle(document.documentElement).getPropertyValue(name).trim();
  const soft = color("--soft"), line = color("--line");
  const end = frozenAt || (points.length ? points[points.length - 1].ms : 0), range = minutes * 60000;
  const left = 46, right = w - 8;
  const x = ms => right - (end - ms) * (right - left) / range;
  const far = Math.max(1, Math.ceil(GATES * gateDepth()));
  const panels = [
    { title: "Distance (m)", top: 22, bottom: h * 0.52, most: far, step: far > 4 ? 2 : 1,
      series: [["--soft", p => p.moving || p.still ? p.dd / 100 : null], ["--still", p => p.still ? p.sd / 100 : null], ["--moving", p => p.moving ? p.md / 100 : null]] },
    { title: "Energy", top: h * 0.52 + 34, bottom: h - 22, most: 100, step: 50,
      series: [["--still", p => p.se], ["--moving", p => p.me]] }];
  pen.font = "12px system-ui, sans-serif";
  pen.lineJoin = "round";
  const shown = points.filter(p => p.ms >= end - range && p.ms <= end);
  for (const panel of panels) {
    const y = v => panel.bottom - Math.min(v, panel.most) * (panel.bottom - panel.top) / panel.most;
    pen.fillStyle = soft;
    pen.textAlign = "left";
    pen.fillText(panel.title, left, panel.top - 8);
    pen.textAlign = "right";
    pen.strokeStyle = line;
    pen.lineWidth = 1;
    for (let v = 0; v <= panel.most; v += panel.step) {
      const at = Math.round(y(v)) + .5;
      pen.beginPath(); pen.moveTo(left, at); pen.lineTo(right, at); pen.stroke();
      pen.fillText(v, left - 8, at + 4);
    }
    pen.lineWidth = 2;
    for (const [name, value] of panel.series) {
      pen.strokeStyle = color(name);
      pen.beginPath();
      let previous = null;
      for (const p of shown) {
        const v = value(p);
        if (v === null) { previous = null; continue; }
        if (previous === null || p.ms - previous > 1500) { pen.moveTo(x(p.ms), y(v)); pen.lineTo(x(p.ms) + .1, y(v)); } // a gap in the data
        else pen.lineTo(x(p.ms), y(v));
        previous = p.ms;
      }
      pen.stroke();
    }
  }
  pen.fillStyle = soft;
  for (let i = 0; i <= 4; i++) {
    const ago = range * (4 - i) / 4;
    pen.textAlign = i === 4 ? "right" : i === 0 ? "left" : "center";
    pen.fillText(ago ? "-" + ago / 1000 + " s" : frozenAt ? "paused" : "now", x(end - ago), h - 5);
  }

  let near = null;
  if (pointer !== null && pointer >= left && shown.length) {
    const ms = end - (right - pointer) * range / (right - left);
    near = shown.reduce((a, b) => Math.abs(b.ms - ms) < Math.abs(a.ms - ms) ? b : a);
    if (Math.abs(near.ms - ms) > range / 40) near = null;
  }
  $("tip").hidden = !near;
  if (!near) return;
  const at = Math.round(x(near.ms)) + .5;
  pen.strokeStyle = soft;
  pen.lineWidth = 1;
  pen.beginPath(); pen.moveTo(at, panels[0].top); pen.lineTo(at, panels[1].bottom); pen.stroke();
  $("tip").textContent = "";
  for (const [text, kind] of [[((near.ms - end) / 1000).toFixed(1) + " s", null],
    ["Moving: " + (near.moving ? metres(near.md) + ", " : "") + "energy " + near.me, "key moving"],
    ["Stationary: " + (near.still ? metres(near.sd) + ", " : "") + "energy " + near.se, "key still"],
    ["Detection distance: " + (near.moving || near.still ? metres(near.dd) : "-"), "key"]])
    make("div", kind, $("tip")).textContent = text;
  const width = $("tip").offsetWidth;
  $("tip").style.left = (at + width + 12 > w ? at - width - 10 : at + 10) + "px";
  $("tip").style.top = "28px";
}
canvas.onpointermove = canvas.onpointerdown = e => { pointer = e.offsetX; drawGraph(); };
canvas.onpointerleave = () => { pointer = null; drawGraph(); };
addEventListener("resize", drawGraph);
function showSpan() { all("#span button").forEach(b => b.setAttribute("aria-pressed", +b.dataset.minutes === minutes)); drawGraph(); }
all("#span button").forEach(b => b.onclick = () => { minutes = +b.dataset.minutes; remember("minutes", minutes); showSpan(); });
$("pauseGraph").onclick = () => {
  frozenAt = frozenAt || !points.length ? 0 : points[points.length - 1].ms;
  $("pauseGraph").textContent = frozenAt ? "Continue" : "Pause";
  $("pauseGraph").setAttribute("aria-pressed", !!frozenAt);
  drawGraph();
};

// ------------------------------------------------------------ raw data window

let terminal = recall("terminal", innerWidth > 620 ? "open" : "min"); // open, min, off
let terminalHeight = +recall("terminalHeight", 220);
let waiting = [];         // lines not shown yet
let linesPaused = false;
let bytes = [];           // received bytes that are not a complete frame yet
let byteTimes = [];       // when they arrived, ms of the ESP32
let others = [];          // received bytes that do not belong to any frame
let othersAt = 0, rawAt = 0, rateBytes = 0;

const HEADS = [[0xF4, 0xF3, 0xF2, 0xF1], [0xFD, 0xFC, 0xFB, 0xFA]], FEET = [[0xF8, 0xF7, 0xF6, 0xF5], [4, 3, 2, 1]];
const hex = list => Array.from(list, b => b.toString(16).toUpperCase().padStart(2, "0")).join(" ");

function sendRawWish() { send("raw " + (terminal === "off" ? 0 : 1)); }
function addLine(ms, text, kind) { waiting.push([ms, text, kind]); if (waiting.length > MAX_LINES) waiting.shift(); }
function flushOthers() { if (others.length) addLine(othersAt, hex(others) + "  not a frame", "other"); others = []; }

// cuts the received bytes into frames, one line each; every byte is shown
function cutFrames(all) {
  while (bytes.length) {
    const kind = HEADS.findIndex(h => h.every((b, i) => i >= bytes.length || bytes[i] === b));
    if (kind >= 0) {
      const size = bytes.length >= 6 ? bytes[4] + 256 * bytes[5] + 10 : 0;
      if (!all && (bytes.length < 6 || (size <= 74 && bytes.length < size))) return; // wait for the rest
      if (size && size <= 74 && bytes.length >= size && FEET[kind].every((b, i) => bytes[size - 4 + i] === b)) {
        flushOthers();
        addLine(byteTimes[0], hex(bytes.slice(0, size)), kind ? "answer" : "");
        bytes.splice(0, size);
        byteTimes.splice(0, size);
        continue;
      }
    }
    if (!others.length) othersAt = byteTimes[0];
    others.push(bytes.shift());
    byteTimes.shift();
    if (others.length >= 32) flushOthers();
  }
  if (all) flushOthers();
}
function receiveRaw(buffer) {
  const data = new Uint8Array(buffer), view = new DataView(buffer);
  for (let i = 0; i + 6 <= data.length;) {
    const kind = data[i], size = data[i + 1], ms = view.getUint32(i + 2, true), part = data.subarray(i + 6, i + 6 + size);
    if (kind === 0) { for (const b of part) { bytes.push(b); byteTimes.push(ms); } cutFrames(false); rateBytes += size; }
    else {
      cutFrames(true); // the radar was interrupted
      if (kind === 1) addLine(ms, hex(part), "sent");
      else addLine(ms, view.getUint32(i + 6, true) + " bytes are missing, the connection is too slow", "other");
    }
    i += 6 + size;
  }
  rawAt = performance.now();
  showLines();
}
function showLines() {
  if (terminal !== "open" || linesPaused || !waiting.length) return;
  const box = $("lines"), atEnd = box.scrollHeight - box.scrollTop - box.clientHeight < 30;
  const fresh = document.createDocumentFragment();
  for (const [ms, text, kind] of waiting) {
    const line = make("div", kind, fresh);
    make("i", "", line).textContent = (ms / 1000).toFixed(3).padStart(10) + (kind === "sent" ? "  send     " : kind === "answer" ? "  answer   " : kind === "other" ? "  ?        " : "  data     ");
    line.append(text);
  }
  waiting = [];
  box.append(fresh);
  while (box.childElementCount > MAX_LINES) box.firstChild.remove();
  if (atEnd) box.scrollTop = box.scrollHeight;
}
setInterval(() => {
  if (performance.now() - rawAt > 400 && bytes.length + others.length) { cutFrames(true); showLines(); } // nothing more is coming
}, 200);
setInterval(() => { $("rate").textContent = terminal === "off" ? "" : rateBytes + " bytes/s"; rateBytes = 0; }, 1000);

function showTerminal() {
  remember("terminal", terminal);
  remember("terminalHeight", terminalHeight);
  $("terminal").hidden = terminal === "off";
  $("showTerminal").hidden = terminal !== "off";
  $("terminal").classList.toggle("min", terminal === "min");
  terminalHeight = Math.max(110, Math.min(innerHeight * 0.8, terminalHeight));
  $("terminal").style.height = terminal === "open" ? terminalHeight + "px" : "auto";
  $("minTerminal").textContent = terminal === "min" ? "Open" : "Minimize";
  document.body.style.paddingBottom = terminal === "off" ? 0 : $("terminal").offsetHeight + "px";
  showLines();
  if (terminal === "open") $("lines").scrollTop = $("lines").scrollHeight;
}
function setTerminal(to) {
  const off = terminal === "off" || to === "off";
  terminal = to;
  if (off) { bytes = []; byteTimes = []; others = []; sendRawWish(); }
  showTerminal();
}
$("showTerminal").onclick = () => setTerminal("open");
$("minTerminal").onclick = () => setTerminal(terminal === "min" ? "open" : "min");
$("offTerminal").onclick = () => setTerminal("off");
$("clearLines").onclick = () => { waiting = []; $("lines").textContent = ""; };
$("pauseLines").onclick = () => {
  linesPaused = !linesPaused;
  $("pauseLines").textContent = linesPaused ? "Continue" : "Pause";
  $("pauseLines").setAttribute("aria-pressed", linesPaused);
  showLines();
};
$("showSent").onchange = () => $("lines").classList.toggle("hideSent", !$("showSent").checked);
$("copyLines").onclick = () => { // the modern clipboard function works only with https
  const text = make("textarea", "", document.body);
  text.value = all("#lines > div").filter(e => e.offsetParent).map(e => e.textContent).join("\n");
  text.select();
  const ok = document.execCommand("copy");
  text.remove();
  $("copyLines").textContent = ok ? "Copied" : "Not possible";
  setTimeout(() => $("copyLines").textContent = "Copy", 1500);
};
$("grip").onpointerdown = e => { $("grip").setPointerCapture(e.pointerId); e.preventDefault(); };
$("grip").onpointermove = e => { if ($("grip").hasPointerCapture(e.pointerId)) { terminalHeight = innerHeight - e.clientY; showTerminal(); } };
addEventListener("resize", showTerminal);

// ------------------------------------------------------------

showTheme();
showSpan();
showTerminal();
showLimits();
showStatus();
connect();
</script>
</body>
</html>
)=====";
