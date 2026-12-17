/* SPDX-License-Identifier: Apache-2.0 */

#include "heavy_robot/telemetry.h"

namespace hr {

std::string_view TelemetryServer::DashboardHtml()
{
	static constexpr char page[] = R"HR_HTML(<!doctype html>
<html lang="zh-CN">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Heavy Robot</title>
<style>
:root {
  color-scheme: dark;
  --page: #0d0d0d;
  --surface: #1a1a19;
  --surface-2: #222220;
  --ink: #f0efec;
  --ink-2: #c3c2b7;
  --muted: #898781;
  --line: rgba(255,255,255,0.10);
  --grid: #2c2c2a;
  --baseline: #383835;
  --accent: #3987e5;
  --good: #0ca30c;
  --warn: #fab219;
  --serious: #ec835a;
  --crit: #d03b3b;
}
* { box-sizing: border-box; }
body {
  margin: 0;
  background: var(--page);
  color: var(--ink);
  font-family: system-ui, -apple-system, "Segoe UI", sans-serif;
  font-size: 14px;
  line-height: 1.4;
}
.top {
  position: sticky;
  top: 0;
  z-index: 10;
  display: flex;
  flex-wrap: wrap;
  align-items: center;
  justify-content: space-between;
  gap: 12px;
  padding: 14px 22px;
  background: rgba(13,13,13,0.92);
  backdrop-filter: blur(8px);
  border-bottom: 1px solid var(--line);
}
.brand { display: flex; align-items: baseline; gap: 12px; }
h1 { margin: 0; font-size: 18px; font-weight: 600; letter-spacing: 0.01em; }
.brand .sub { color: var(--muted); font-size: 12px; }
.topline { display: flex; flex-wrap: wrap; align-items: center; gap: 10px; }
.meta { color: var(--muted); font-size: 12px; }
.meta b { color: var(--ink-2); font-weight: 500; font-variant-numeric: tabular-nums; }
main { max-width: 1480px; margin: 0 auto; padding: 18px 22px 40px; }
.card {
  background: var(--surface);
  border: 1px solid var(--line);
  border-radius: 12px;
  padding: 18px 20px;
  margin-bottom: 18px;
}
.card.offline { border-color: rgba(208,59,59,0.5); }
#slaves .card { padding: 12px; margin-bottom: 10px; }
.card-head {
  display: flex;
  flex-wrap: wrap;
  align-items: flex-start;
  justify-content: space-between;
  gap: 6px 10px;
  margin-bottom: 7px;
}
.card-title h2 { margin: 0; font-size: 16px; font-weight: 600; }
.card-title .sub { color: var(--muted); font-size: 11px; margin-top: 1px; }
.pills { display: flex; flex-wrap: wrap; gap: 4px; }
#slaves .pill { font-size: 10px; padding: 2px 6px; gap: 3px; }
.pill {
  display: inline-flex;
  align-items: center;
  gap: 5px;
  padding: 3px 9px;
  border-radius: 999px;
  font-size: 11px;
  font-weight: 600;
  letter-spacing: 0.02em;
  border: 1px solid var(--line);
  color: var(--ink-2);
  background: transparent;
  white-space: nowrap;
}
.pill b { font-weight: 700; }
.pill.good { color: var(--good); border-color: rgba(12,163,12,0.42); background: rgba(12,163,12,0.10); }
.pill.warn { color: var(--warn); border-color: rgba(250,178,25,0.42); background: rgba(250,178,25,0.10); }
.pill.serious { color: var(--serious); border-color: rgba(236,131,90,0.45); background: rgba(236,131,90,0.10); }
.pill.crit { color: var(--crit); border-color: rgba(208,59,59,0.5); background: rgba(208,59,59,0.12); }
.stats {
  display: grid;
  grid-template-columns: repeat(auto-fill, minmax(116px, 1fr));
  gap: 5px;
  padding: 3px 0 8px;
  border-bottom: 1px solid var(--grid);
}
.stat {
  border: 1px solid var(--line);
  border-radius: 8px;
  padding: 4px 7px;
  min-width: 0;
}
.stat .k {
  display: block;
  color: var(--muted);
  font-size: 10px;
  text-transform: uppercase;
  letter-spacing: 0.05em;
}
.stat .v {
  display: block;
  color: var(--ink);
  font-size: 13px;
  font-variant-numeric: tabular-nums;
}
.stat .v i { font-style: normal; color: var(--muted); font-size: 11px; margin-left: 3px; }
.stat .v .pill { font-size: 11px; }
.sect { margin-top: 8px; }
.sect-head {
  display: flex;
  flex-wrap: wrap;
  align-items: baseline;
  justify-content: space-between;
  gap: 5px;
  margin-bottom: 5px;
}
.sect-head h3 {
  margin: 0;
  font-size: 12px;
  font-weight: 600;
  text-transform: uppercase;
  letter-spacing: 0.08em;
  color: var(--ink-2);
}
.hint { color: var(--muted); font-size: 11px; }
.hint.good-text { color: var(--good); }
.hint.warn-text { color: var(--warn); }
.motor-grid {
  display: grid;
  grid-template-columns: repeat(auto-fill, minmax(150px, 1fr));
  gap: 6px;
}
.motor {
  position: relative;
  line-height: 1.26;
  background: var(--surface-2);
  border: 1px solid var(--line);
  border-radius: 7px;
  padding: 6px 8px;
}
.motor.stale { border-color: rgba(208,59,59,0.55); }
.motor.stale::after {
  content: "";
  position: absolute;
  top: 8px;
  right: 7px;
  width: 6px;
  height: 6px;
  border-radius: 50%;
  background: var(--crit);
}
.m-head { display: flex; align-items: baseline; justify-content: space-between; gap: 8px; padding-right: 9px; }
.m-name { color: var(--ink-2); font-size: 12px; font-weight: 600; overflow: hidden; text-overflow: ellipsis; white-space: nowrap; }
.m-idx { color: var(--muted); font-size: 10px; font-variant-numeric: tabular-nums; }
.m-rows { border-top: 1px solid var(--grid); padding-top: 3px; margin-top: 3px; }
.m-rows > div { display: grid; grid-template-columns: 26px minmax(0, 1fr) 26px; align-items: baseline; gap: 4px; font-size: 11px; }
.m-rows span { color: var(--muted); }
.m-rows b { color: var(--ink-2); font-weight: 500; font-variant-numeric: tabular-nums; text-align: right; overflow: hidden; text-overflow: ellipsis; }
.m-rows i { font-style: normal; color: var(--muted); font-size: 10px; text-align: right; }
.m-foot { display: flex; align-items: center; justify-content: space-between; gap: 4px; margin-top: 3px; padding-top: 3px; border-top: 1px solid var(--grid); font-size: 10px; }
.m-foot .rx { color: var(--muted); font-variant-numeric: tabular-nums; }
.motor.stale .m-foot .rx { color: var(--crit); font-weight: 600; }
.m-foot .can { color: var(--muted); font-variant-numeric: tabular-nums; }
.aux { display: grid; grid-template-columns: repeat(auto-fit, minmax(min(100%, 400px), 1fr)); gap: 8px 12px; margin-top: 8px; }
.aux[hidden] { display: none; }
.panel { min-width: 0; border-top: 1px solid var(--grid); padding-top: 5px; }
.aux-grid {
  display: grid;
  grid-template-columns: repeat(auto-fill, minmax(96px, 1fr));
  gap: 5px;
}
.imu-wrap { display: flex; flex-wrap: wrap; align-items: center; gap: 8px; }
.imu-wrap .aux-grid { flex: 1 1 225px; }
.horizon { width: 62px; height: 62px; flex: 0 0 auto; border-radius: 50%; background: var(--surface-2); }
.scope { padding: 16px; }
.scope-heading, .scope-actions, .scope-tools, .scope-history {
  display: flex; align-items: center; flex-wrap: wrap; gap: 8px 14px;
}
.scope-heading { justify-content: space-between; margin-bottom: 16px; }
.scope-heading h2 { margin: 0; font-size: 20px; }
.scope-actions { gap: 8px; }
.scope-actions button, .scope-tools button, .scope select, .scope input[type="number"],
.scope input[type="search"], .scope-legend button {
  color: var(--ink); background: var(--surface-2); border: 1px solid var(--line);
  border-radius: 6px; min-height: 34px; padding: 5px 9px; font: inherit;
}
.scope button { cursor: pointer; }
.scope button:hover:not(:disabled) { border-color: var(--accent); }
.scope button:focus-visible, .scope input:focus-visible, .scope select:focus-visible {
  outline: 2px solid var(--accent); outline-offset: 2px;
}
.scope button:disabled { opacity: .45; cursor: default; }
.scope-actions .scope-record { background: #29374b; border-color: #405a7a; }
.scope-record.on { background: #3b2e21; color: #ffca81; border-color: #725330; }
#scope-follow[aria-pressed="true"] { border-color: #405a7a; color: #a9ceff; }
.scope-state { color: #85d8a0; font-size: 12px; }
.scope-state.paused { color: #ffca81; }
.scope-layout { display: grid; grid-template-columns: minmax(0, 1fr) minmax(215px, 245px); gap: 16px; }
.scope-view { min-width: 0; }
.scope-tools { min-height: 34px; margin-bottom: 9px; }
.scope-tools label, .scope-history label { display: inline-flex; align-items: center; gap: 6px; color: var(--ink-2); font-size: 12px; }
.scope-tools input[type="number"] { width: 83px; }
.scope-bounds { display: flex; align-items: center; flex-wrap: wrap; gap: 6px; }
.scope-bounds[hidden] { display: none; }
.scope-error { color: #ffad98; font-size: 12px; }
.scope-plot {
  position: relative; min-width: 0; height: clamp(350px, 58vh, 610px);
  overflow: hidden; border: 1px solid var(--line); border-radius: 9px; background: #101318;
}
.scope-plot canvas { width: 100%; height: 100%; display: block; touch-action: none; cursor: crosshair; }
.scope-empty {
  position: absolute; inset: 0; display: grid; place-items: center; pointer-events: none;
  color: var(--ink-2); text-align: center; padding: 36px;
}
.scope-empty[hidden] { display: none; }
.scope-history { margin-top: 9px; min-height: 26px; }
.scope-history label { flex: 1 1 220px; }
.scope-history input { min-width: 0; flex: 1; accent-color: var(--accent); }
.scope-history output { font: 11px ui-monospace, monospace; color: var(--ink-2); }
.scope-legend { display: flex; flex-wrap: wrap; gap: 6px; margin-top: 9px; }
.scope-legend button { display: inline-flex; align-items: center; gap: 7px; min-height: 28px; font-size: 11px; }
.scope-legend b { font-family: ui-monospace, monospace; font-weight: normal; }
.scope-swatch { width: 11px; height: 3px; flex: none; border-radius: 2px; }
.scope-picker { min-width: 0; padding-left: 15px; border-left: 1px solid var(--line); }
.scope-picker h3 { font-size: 14px; margin: 0 0 8px; }
.scope-picker select, .scope-picker input[type="search"] { width: 100%; margin-bottom: 7px; }
.scope-list { max-height: clamp(280px, 52vh, 555px); overflow: auto; padding-right: 4px; scrollbar-width: thin; }
.scope-list label {
  display: flex; align-items: center; gap: 7px; min-height: 29px; padding: 3px 4px;
  border-bottom: 1px solid var(--line); cursor: pointer; font-size: 12px; overflow-wrap: anywhere;
}
.scope-list label:hover { background: var(--surface-2); }
.scope-list input { accent-color: var(--accent); flex: none; margin: 0; }
.scope-channel-unit { color: var(--muted); font: 10px ui-monospace, monospace; margin-left: auto; }
.scope-picker .hint { margin-top: 6px; display: block; }
@media (max-width: 850px) {
  .scope-layout { grid-template-columns: minmax(0, 1fr); }
  .scope-picker { padding: 10px 0 0; border-left: 0; border-top: 1px solid var(--line); }
  .scope-list { max-height: 240px; }
}
.raw { margin-top: 18px; border: 1px solid var(--line); border-radius: 10px; background: var(--surface); padding: 10px 14px; }
.raw summary { cursor: pointer; color: var(--ink-2); font-size: 12px; }
.raw pre { margin: 10px 0 0; max-height: 320px; overflow: auto; color: var(--ink-2); font-family: ui-monospace, SFMono-Regular, Menlo, monospace; font-size: 11px; line-height: 1.45; }
@media (max-width: 640px) {
  .top { padding: 12px 14px; }
  main { padding: 12px 14px 32px; }
  .card { padding: 14px; }
  .motor-grid { grid-template-columns: repeat(auto-fill, minmax(140px, 1fr)); }
}
</style>
</head>
<body>
<header class="top">
  <div class="brand">
    <h1>Heavy Robot</h1>
    <span class="sub">EtherCAT process data</span>
  </div>
  <div class="topline">
    <span id="conn" class="pill neutral"><b aria-hidden="true">&#8226;</b>CONNECTING</span>
    <span class="meta">cycle <b id="cycle">&mdash;</b> &micro;s</span>
    <span class="meta">slaves <b id="slave-count">&mdash;</b></span>
    <span class="meta">updated <b id="age">&mdash;</b></span>
  </div>
</header>
<main>
  <section class="card scope" aria-labelledby="vision-title">
    <div class="scope-heading">
      <h2 id="vision-title">视觉目标调试（Yaw / Pitch）</h2>
      <div class="scope-actions">
        <span class="scope-state" id="vision-state" role="status">未发送</span>
      </div>
    </div>
    <div class="scope-tools">
      <label>Yaw 目标 <input id="vision-yaw-deg" type="number" step="0.1" value="0"> °</label>
      <label>Pitch 目标 <input id="vision-pitch-deg" type="number" step="0.1" value="0"> °</label>
      <button id="vision-send" type="button">发送一次</button>
      <button id="vision-repeat" type="button">持续发送</button>
      <button id="vision-stop" type="button">停止 / 交还摇杆</button>
      <span class="scope-error" id="vision-error" role="status"></span>
    </div>
    <div class="hint">模拟视觉相对增量输入：每次发送把 yaw / pitch 增量加到当前实测角度上（不累加上一次目标）；“持续发送”每 50 ms 刷新一次以保持接管。停止刷新后超时自动交还摇杆（默认 1 s）。也可直接 POST /api/vision?yaw=&lt;rad&gt;&amp;pitch=&lt;rad&gt; 或 clear=1。</div>
  </section>
  <section class="card scope" id="trends" aria-labelledby="scope-title">
    <div class="scope-heading">
      <h2 id="scope-title">遥测示波器</h2>
      <div class="scope-actions">
        <span class="scope-state" id="scope-recording" role="status">采集中</span>
        <button class="scope-record" id="scope-pause" type="button" aria-pressed="false">停止采集</button>
        <button id="scope-save" type="button" title="下载当前时间窗口中已选通道的 CSV" disabled>保存 CSV</button>
        <button id="scope-follow" type="button" aria-pressed="true">跟随最新</button>
        <button id="scope-speed-unit" type="button" aria-pressed="false">速度 rad/s</button>
      </div>
    </div>
    <div class="scope-layout">
      <div class="scope-view">
        <div class="scope-tools">
          <label>时间跨度 <input id="scope-duration" type="number" min="0.1" max="300" step="any" value="10"> s</label>
          <label>纵轴单位 <select id="scope-axis-unit" disabled><option>—</option></select></label>
          <label>范围
            <select id="scope-axis-mode" disabled>
              <option value="auto">自动</option>
              <option value="manual">手动</option>
            </select>
          </label>
          <div id="scope-bounds" class="scope-bounds" hidden>
            <label>下限 <input id="scope-min" type="number" step="any"></label>
            <label>上限 <input id="scope-max" type="number" step="any"></label>
            <button id="scope-apply-range" type="button">应用</button>
          </div>
          <span class="scope-error" id="scope-error" role="status"></span>
        </div>
        <div class="scope-plot">
          <canvas id="scope-canvas" aria-label="选中遥测通道的历史曲线"></canvas>
          <div class="scope-empty" id="scope-empty">连接主站后可选择通道</div>
        </div>
        <div class="scope-history">
          <label>历史位置 <input id="scope-history" type="range" min="0" max="1" step="0.01" value="0" disabled></label>
          <output id="scope-range">等待采样</output>
          <span class="hint" id="scope-buffer">缓冲 0 s</span>
        </div>
        <div class="hint">滚轮缩放时间，拖动曲线区回看。不同单位独立缩放，纵轴标注当前所选单位。</div>
        <div class="scope-legend" id="scope-legend" aria-label="已选通道和读数"></div>
      </div>
      <aside class="scope-picker" aria-label="选择示波器通道">
        <h3>通道</h3>
        <select id="scope-group" aria-label="通道分组"><option value="">所有通道</option></select>
        <input id="scope-search" type="search" placeholder="按电机名或参数查找" aria-label="搜索通道">
        <div class="scope-list" id="scope-list"></div>
        <span class="hint" id="scope-count">已选 0 路</span>
      </aside>
    </div>
  </section>
  <div id="slaves" aria-live="off"></div>
  <details id="raw-box" class="raw">
    <summary>Raw JSON</summary>
    <pre id="raw"></pre>
  </details>
</main>
<script>
"use strict";
const root = document.getElementById("slaves");
const connEl = document.getElementById("conn");
const cycleEl = document.getElementById("cycle");
const countEl = document.getElementById("slave-count");
const ageEl = document.getElementById("age");
const rawBox = document.getElementById("raw-box");
const rawPre = document.getElementById("raw");

const AL_STATES = {
  1: { label: "INIT", cls: "crit", icon: "&#10005;" },
  2: { label: "PREOP", cls: "serious", icon: "!" },
  4: { label: "SAFEOP", cls: "warn", icon: "!" },
  8: { label: "OP", cls: "good", icon: "&#10003;" }
};
const SWITCHES = { 0: "N/A", 1: "UP", 2: "DOWN", 3: "MIDDLE" };
const cards = new Map();
let last = null;
let lastAt = 0;

function esc(value) {
  return String(value).replace(/[&<>"]/g, function (ch) {
    return { "&": "&amp;", "<": "&lt;", ">": "&gt;", "\"": "&quot;" }[ch];
  });
}
function fmt(value, digits) {
  const n = Number(value);
  return Number.isFinite(n) ? n.toFixed(digits === undefined ? 3 : digits) : "—";
}
function pill(text, cls, icon) {
  return '<span class="pill ' + (cls || "neutral") + '">' +
    (icon ? '<b aria-hidden="true">' + icon + "</b>" : "") + esc(text) + "</span>";
}
function setField(el, name, value) {
  const cache = el._fields || (el._fields = {});
  const node = cache[name] || (cache[name] = el.querySelector('[data-f="' + name + '"]'));
  if (node) {
    const text = String(value);
    if (node.textContent !== text) node.textContent = text;
  }
}
function setConn(label, cls, icon) {
  connEl.className = "pill " + cls;
  connEl.innerHTML = (icon ? '<b aria-hidden="true">' + icon + "</b>" : "") + esc(label);
}
function statHtml(key, value, unit) {
  return '<div class="stat"><span class="k">' + esc(key) + '</span><span class="v">' +
    esc(value) + (unit ? "<i>" + esc(unit) + "</i>" : "") + "</span></div>";
}

function ensureCard(index, slave) {
  let card = cards.get(index);
  if (card) return card;
  const el = document.createElement("section");
  el.className = "card";
  el.innerHTML =
    '<div class="card-head">' +
      '<div class="card-title"><h2 data-f="name"></h2><div class="sub" data-f="sub"></div></div>' +
      '<div class="pills" data-f="status"></div>' +
    "</div>" +
    '<div class="stats" data-f="stats"></div>' +
    '<div class="sect">' +
      '<div class="sect-head"><h3>Motors</h3><span class="hint" data-f="motor-hint"></span></div>' +
      '<div class="motor-grid" data-f="motors"></div>' +
    "</div>" +
    '<div class="aux" data-f="aux"></div>';
  root.appendChild(el);
  card = {
    el: el,
    motorsEl: el.querySelector('[data-f="motors"]'),
    auxEl: el.querySelector('[data-f="aux"]'),
    motorCount: -1,
    motorEls: [],
    auxBuilt: false
  };
  cards.set(index, card);
  return card;
}

function buildAux(card, index, blocks, control) {
  const hasRemote = !!(blocks.gimbal || blocks.chassis || blocks.remote_stick || blocks.remote_switch);
  const hasImu = !!blocks.imu;
  let html = "";
  if (blocks.gantry) {
    html += '<div class="panel"><div class="sect-head"><h3>龙门架</h3></div>' +
      '<div class="aux-grid" data-f="gantry"></div></div>';
  }
  if (hasRemote) {
    html += '<div class="panel"><div class="sect-head"><h3>Remote</h3>' +
      '<span class="hint">reported in the slave TX image</span></div><div class="aux-grid">';
    if (blocks.gimbal) {
      html += '<div class="stat"><span class="k">Gimbal yaw</span>' +
        '<span class="v"><b data-f="gimbal">—</b><i>rad</i></span></div>';
    }
    if (blocks.chassis) {
      ["x", "y", "z"].forEach(function (axis) {
        html += '<div class="stat"><span class="k">Chassis ' + axis.toUpperCase() +
          '</span><span class="v"><b data-f="chassis-' + axis + '">—</b></span></div>';
      });
    }
    if (blocks.remote_stick) {
      html += '<div class="stat"><span class="k">Left stick Y (ch3)</span>' +
        '<span class="v"><b data-f="left-y-raw">—</b></span></div>';
    }
    if (blocks.remote_switch) {
      html += '<div class="stat"><span class="k">Left switch</span><span class="v">' +
        '<span class="pill neutral" data-f="switch">—</span></span></div>';
    }
    html += "</div></div>";
  }
  if (hasImu) {
    html += '<div class="panel"><div class="sect-head"><h3>IMU</h3>' +
      '<span class="hint" data-f="imu-state">—</span></div>' +
      '<div class="imu-wrap">' +
      '<svg class="horizon" viewBox="-66 -66 132 132" role="img" aria-label="roll and pitch indicator">' +
      '<defs><clipPath id="horizon-clip-' + index + '"><circle r="58"/></clipPath></defs>' +
      '<g clip-path="url(#horizon-clip-' + index + ')">' +
      '<g data-f="horizon">' +
      '<rect x="-100" y="-100" width="200" height="100" fill="#233240"/>' +
      '<rect x="-100" y="0" width="200" height="100" fill="#2a2320"/>' +
      '<line x1="-100" y1="0" x2="100" y2="0" stroke="#c3c2b7" stroke-width="1.5"/>' +
      "</g></g>" +
      '<circle r="58" fill="none" stroke="#383835" stroke-width="1.5"/>' +
      '<line x1="-12" y1="0" x2="12" y2="0" stroke="#f0efec" stroke-width="2"/>' +
      '<circle r="3" fill="#f0efec"/>' +
      "</svg>" +
      '<div class="aux-grid">' +
      '<div class="stat"><span class="k">Roll</span><span class="v"><b data-f="roll">—</b><i>&deg;</i></span></div>' +
      '<div class="stat"><span class="k">Pitch</span><span class="v"><b data-f="pitch">—</b><i>&deg;</i></span></div>' +
      '<div class="stat"><span class="k">Yaw</span><span class="v"><b data-f="yaw">—</b><i>&deg;</i></span></div>' +
      '<div class="stat"><span class="k">Yaw rate</span><span class="v"><b data-f="yaw-rate">—</b><i>&deg;/s</i></span></div>' +
      "</div></div></div>";
  }
  if (control && control.target_rad !== undefined) {
    html += '<div class="panel"><div class="sect-head"><h3>目标跟踪</h3>' +
      '<span class="hint" data-f="vision-state">—</span></div><div class="aux-grid">' +
      '<div class="stat"><span class="k">控制目标</span>' +
      '<span class="v"><b data-f="target-rad">—</b><i>rad</i></span></div>' +
      '<div class="stat"><span class="k">最近视觉目标</span>' +
      '<span class="v"><b data-f="vision-target">—</b><i>rad</i></span></div>' +
      "</div></div>";
  }
  card.auxEl.innerHTML = html;
  card.auxEl.hidden = !html;
  card.auxBuilt = true;
}

function renderMotors(card, block) {
  const items = block && block.items ? block.items : [];
  if (card.motorCount !== items.length) {
    card.motorsEl.innerHTML = "";
    card.motorEls = items.map(function () {
      const el = document.createElement("div");
      el.className = "motor";
      el.innerHTML =
        '<div class="m-head"><span class="m-name" data-f="name"></span>' +
        '<span class="m-idx" data-f="idx"></span></div>' +
        '<div class="m-rows">' +
          '<div><span>pos</span><b data-f="pos"></b><i>rad</i></div>' +
          '<div><span>vel</span><b data-f="vel"></b><i data-f="vel-unit"></i></div>' +
          '<div data-f="fvel-row"><span>vel_f</span><b data-f="filtered_vel"></b><i data-f="filtered_vel-unit"></i></div>' +
          '<div><span>cmd</span><b data-f="cmd"></b><i data-f="cmd-unit"></i></div>' +
          '<div><span data-f="tlabel">tor</span><b data-f="tor"></b><i data-f="unit"></i></div>' +
          '<div><span>total</span><b data-f="total"></b><i>rad</i></div>' +
        "</div>" +
        '<div class="m-foot"><span class="rx" data-f="rx"></span>' +
        '<span class="can" data-f="can"></span></div>';
      card.motorsEl.appendChild(el);
      return el;
    });
    card.motorCount = items.length;
  }
  items.forEach(function (motor, i) {
    const el = card.motorEls[i];
    const current = motor.unit === "A";
    el.classList.toggle("stale", motor.rx === 0);
    setField(el, "name", motor.name);
    setField(el, "idx", "M" + motor.i);
    setField(el, "pos", fmt(motor.pos, 3));
    const velocity = scopeValue(motor.vel, "rad/s");
    const velocityUnit = scopeUnit("rad/s");
    setField(el, "vel", fmt(velocity, 3));
    setField(el, "vel-unit", velocityUnit);
    const hasFiltered = motor.filtered_vel !== undefined;
    const filteredRow = el.querySelector('[data-f="fvel-row"]');
    if (filteredRow) filteredRow.hidden = !hasFiltered;
    if (hasFiltered) {
      setField(el, "filtered_vel", fmt(scopeValue(motor.filtered_vel, "rad/s"), 3));
      setField(el, "filtered_vel-unit", scopeUnit("rad/s"));
    }
    setField(el, "cmd", fmt(motor.cmd, 3));
    setField(el, "cmd-unit", current ? "A" : "N·m");
    setField(el, "tor", fmt(motor.tor, 3));
    setField(el, "total", fmt(motor.total, 3));
    setField(el, "tlabel", current ? "cur" : "tor");
    setField(el, "unit", current ? "A" : "N·m");
    setField(el, "rx", motor.rx === 0 ? "NO RX" : "rx " + motor.rx);
    setField(el, "can", motor.can.n === 0 ? "CAN —" : "CAN " + motor.can.avg_us + " µs");
    el.title = motor.name + " · pos " + motor.pos + " rad · vel " + fmt(velocity, 3) +
      " " + velocityUnit + (hasFiltered ? " · vel_f " +
        fmt(scopeValue(motor.filtered_vel, "rad/s"), 3) + " " + scopeUnit("rad/s") : "") +
      " · cmd " + motor.cmd + " · " + motor.unit + " " + motor.tor +
      " · rx " + motor.rx + " · CAN avg " + motor.can.avg_us +
      " µs, max idle " + motor.can.idle_max;
  });
}

function renderSlave(index, slave, cycleUs) {
  const card = ensureCard(index, slave);
  const blocks = {};
  (slave.blocks || []).forEach(function (block) { blocks[block.kind] = block; });
  const header = blocks.header || {};
  const al = AL_STATES[slave.link.al_code] || { label: slave.link.al || "?", cls: "neutral", icon: "•" };

  card.el.classList.toggle("offline", !slave.valid);
  setField(card.el, "name", slave.name);
  setField(card.el, "sub", slave.motor_count + " motors · cycle " + cycleUs + " µs");

  let status = pill(al.label, al.cls, al.icon);
  status += pill(slave.link.up ? "LINK UP" : "LINK DOWN",
    slave.link.up ? "good" : "crit", slave.link.up ? "&#10003;" : "&#10005;");
  let wcCls = "neutral", wcIcon = "";
  if (slave.link.wc === "COMPLETE") { wcCls = "good"; wcIcon = "&#10003;"; }
  else if (slave.link.al === "OP") { wcCls = slave.link.wc === "ZERO" ? "crit" : "warn"; wcIcon = "!"; }
  status += pill("WC " + slave.link.wc, wcCls, wcIcon);
  if (header.cmd_valid !== undefined) {
    status += pill(header.cmd_valid ? "CMD VALID" : "CMD STALE",
      header.cmd_valid ? "good" : "warn", header.cmd_valid ? "&#10003;" : "!");
  }
  if (header.robot_enabled !== undefined) {
    status += pill(header.robot_enabled ? "ROBOT ENABLED" : "ROBOT DISABLED",
      header.robot_enabled ? "good" : "neutral", header.robot_enabled ? "&#10003;" : "");
  }
  if (blocks.imu && header.imu_valid !== undefined) {
    status += pill(header.imu_valid ? "IMU VALID" : "IMU INVALID",
      header.imu_valid ? "good" : "warn", header.imu_valid ? "&#10003;" : "!");
  }
  const ctl = slave.control;
  if (ctl) {
    status += pill(ctl.armed ? "ARMED" : "DISARMED",
      ctl.armed ? "good" : "warn", ctl.armed ? "&#10003;" : "!");
    status += pill(ctl.active ? "OUTPUT ON" : "OUTPUT OFF",
      ctl.active ? "good" : "neutral", ctl.active ? "&#10003;" : "");
    status += pill(ctl.remote_valid ? "REMOTE VALID" : "REMOTE INVALID",
      ctl.remote_valid ? "good" : "warn", ctl.remote_valid ? "&#10003;" : "!");
  }
  card.el.querySelector('[data-f="status"]').innerHTML = status;

  card.el.querySelector('[data-f="stats"]').innerHTML =
    statHtml("jitter max", slave.link.jitter_us, "µs") +
    statHtml("overruns", slave.link.overruns) +
    statHtml("WC counter", slave.link.counter) +
    statHtml("TX seq", header.seq === undefined ? "—" : header.seq) +
    statHtml("RX seq", header.rx_seq === undefined ? "—" : header.rx_seq) +
    statHtml("slave uptime", header.time_ms === undefined ? "—" : (header.time_ms / 1000).toFixed(1), "s");

  setField(card.el, "motor-hint", "slots 0–" + Math.max(0, slave.motor_count - 1));
  renderMotors(card, blocks.motors);

  if (!card.auxBuilt) buildAux(card, index, blocks, ctl);
  if (blocks.gantry) {
    const g = blocks.gantry;
    let info = statHtml("零点", g.zeroed ? "已确认" : "未确认") +
      statHtml("状态", g.state) + statHtml("动作阶段", g.phase) + statHtml("故障", g.fault) +
      statHtml("配置", g.configured ? "有效" : "无效") +
      statHtml("升降轴接管", g.owns_axes ? "是" : "否") +
      statHtml("允许输出", g.output_allowed ? "是" : "否") +
      statHtml("同步误差", fmt(g.sync_mm, 2), "mm");
    g.position_mm.forEach(function (position, i) {
      const valid = (g.feedback_mask & (1 << i)) !== 0;
      const axis = (i < 2 ? "前组 " : "后组 ") + (i % 2 + 1);
      info += statHtml(axis + "位置", valid && g.zeroed ? fmt(position, 2) : "—", "mm") +
        statHtml(axis + "速度", valid ? fmt(g.velocity_mm_s[i], 2) : "—", "mm/s");
    });
    if (g.fault !== "-") {
      info += statHtml("故障同步误差", fmt(g.fault_sync_mm, 2), "mm") +
        statHtml("故障位置误差", fmt(g.fault_pos_err_mm, 2), "mm") +
        statHtml("故障速度", fmt(g.fault_vel_mm_s, 2), "mm/s");
    }
    card.auxEl.querySelector('[data-f="gantry"]').innerHTML = info +
      statHtml("反馈掩码", g.feedback_mask) + statHtml("最近结果", g.result || "—");
  }
  if (blocks.gimbal) setField(card.auxEl, "gimbal", fmt(blocks.gimbal.yaw, 3));
  if (blocks.chassis) {
    setField(card.auxEl, "chassis-x", fmt(blocks.chassis.x, 3));
    setField(card.auxEl, "chassis-y", fmt(blocks.chassis.y, 3));
    setField(card.auxEl, "chassis-z", fmt(blocks.chassis.z, 3));
  }
  if (blocks.remote_stick) {
    /* Show the normalized stick the controller uses, not the 1024 raw centre. */
    setField(card.auxEl, "left-y-raw",
      blocks.remote_stick.left_y !== undefined
        ? fmt(blocks.remote_stick.left_y, 3) : "—");
  }
  if (blocks.remote_switch) {
    const left = Number(blocks.remote_switch.left) || 0;
    setField(card.auxEl, "switch", SWITCHES[left] || ("LEFT " + left));
  }
  if (blocks.imu) {
    const roll = Number(blocks.imu.roll) || 0;
    const pitch = Number(blocks.imu.pitch) || 0;
    const yaw = Number(blocks.imu.yaw) || 0;
    /* Prefer the full-precision degree fields the master sends. */
    const rollDeg = blocks.imu.roll_deg !== undefined
      ? Number(blocks.imu.roll_deg) || 0 : roll * 180 / Math.PI;
    const pitchDeg = blocks.imu.pitch_deg !== undefined
      ? Number(blocks.imu.pitch_deg) || 0 : pitch * 180 / Math.PI;
    const yawDeg = blocks.imu.yaw_deg !== undefined
      ? Number(blocks.imu.yaw_deg) || 0 : yaw * 180 / Math.PI;
    setField(card.auxEl, "roll", fmt(rollDeg, 2));
    setField(card.auxEl, "pitch", fmt(pitchDeg, 2));
    setField(card.auxEl, "yaw", fmt(yawDeg, 2));
    const yawRate = blocks.imu.yaw_rate !== undefined
      ? Number(blocks.imu.yaw_rate) || 0 : 0;
    setField(card.auxEl, "yaw-rate", fmt(yawRate * 180 / Math.PI, 1));
    const horizon = card.auxEl.querySelector('[data-f="horizon"]');
    if (horizon) {
      horizon.setAttribute("transform",
        "translate(0 " + (pitchDeg * 1.1).toFixed(1) + ") rotate(" + (-rollDeg).toFixed(1) + ")");
    }
    const imuState = card.auxEl.querySelector('[data-f="imu-state"]');
    if (imuState) {
      const ok = header.imu_valid === 1;
      imuState.textContent = ok ? "valid" : "invalid";
      imuState.className = "hint " + (ok ? "good-text" : "warn-text");
    }
  }
  if (ctl && ctl.target_rad !== undefined) {
    setField(card.auxEl, "target-rad", fmt(ctl.target_rad, 3));
    setField(card.auxEl, "vision-target", fmt(ctl.vision_target_rad, 4));
    const state = card.auxEl.querySelector('[data-f="vision-state"]');
    if (state) {
      state.textContent = ctl.vision_active ? "vision active" : "stick";
      state.className = "hint " + (ctl.vision_active ? "good-text" : "");
    }
  }
}

function render(data) {
  last = data;
  cycleEl.textContent = data.cycle_us;
  countEl.textContent = data.slave_count;
  (data.slaves || []).forEach(function (slave, index) {
    renderSlave(index, slave, data.cycle_us);
  });
  for (const entry of cards) {
    if (entry[0] >= (data.slaves || []).length) {
      entry[1].el.remove();
      cards.delete(entry[0]);
    }
  }
  recordScope(data);
  if (rawBox.open) rawPre.textContent = JSON.stringify(data, null, 2);
}

const SCOPE_SECONDS = 300;
const SCOPE_CAPACITY = 12000;
const RAD_S_TO_RPM = 60 / (2 * Math.PI);
const SCOPE_COLORS = [
  "#66b8ff", "#ffb454", "#55dbad", "#f08bd6", "#d1aa57", "#ad9bff",
  "#e66b76", "#68dbe4", "#a8d961", "#fa987e", "#8ca8ff", "#ffda79"
];
const MOTOR_FIELDS = {
  pos: ["位置", "rad"], vel: ["速度", "rad/s"],
  filtered_vel: ["滤波速度", "rad/s"], cmd: ["命令"], tor: ["反馈"],
  total: ["累计位置", "rad"], rx: ["接收帧数"], valid: ["反馈有效"]
};
const CAN_FIELDS = {
  n: ["CAN 样本数"], dt_us: ["CAN 最近周期", "µs"], avg_us: ["CAN 平均周期", "µs"],
  step_us: ["CAN 基准周期", "µs"], min_us: ["CAN 最小周期", "µs"],
  max_us: ["CAN 最大周期", "µs"], multi: ["CAN 多帧次数"], idle_max: ["CAN 最大空闲周期数"]
};
const BLOCK_LABELS = {
  header: "网关", gimbal: "云台遥控", chassis: "底盘遥控", remote_stick: "摇杆",
  remote_switch: "拨杆", imu: "IMU"
};
const BLOCK_FIELDS = {
  header: { time_ms: ["运行时间", "ms"], age_ms: ["快照延迟", "ms"] },
  gimbal: { yaw: ["偏航"] },
  imu: {
    roll: ["横滚", "rad"], pitch: ["俯仰", "rad"], yaw: ["偏航", "rad"],
    roll_deg: ["横滚", "°"], pitch_deg: ["俯仰", "°"], yaw_deg: ["偏航", "°"],
    yaw_rate: ["偏航角速度", "rad/s"]
  }
};
const CONTROL_FIELDS = {
  wheel_rpm: ["目标轮速", "rad/s"], wheel_current: ["轮电流", "A"], gimbal_torque: ["云台力矩", "N·m"],
  vision_active: ["视觉接管"], target_rad: ["控制目标", "rad"], vision_target_rad: ["视觉目标", "rad"]
};
const scope = {
  channels: new Map(), selected: new Set(), manual: new Map(),
  times: new Float64Array(SCOPE_CAPACITY), segments: new Uint32Array(SCOPE_CAPACITY),
  head: 0, size: 0, origin: null, segment: 0, colorIndex: 0,
  duration: 10, following: true, paused: false, rpm: false, end: 0, axis: "",
  hover: null, drag: null, frame: 0, geometry: null, domains: new Map()
};
const scopeEl = {};
for (const id of ["canvas", "empty", "pause", "save", "recording", "follow", "speed-unit", "duration",
  "axis-unit", "axis-mode", "bounds", "min", "max", "apply-range", "error",
  "history", "range", "buffer", "legend", "group", "search", "list", "count"]) {
  scopeEl[id] = document.getElementById("scope-" + id);
}
const scopeContext = scopeEl.canvas.getContext("2d");

function scopeUnit(unit) {
  return unit === "rad/s" && scope.rpm ? "rpm" : unit;
}

function scopeValue(value, unit) {
  return unit === "rad/s" && scope.rpm ? value * RAD_S_TO_RPM : value;
}

function describeScopeChannels(data, emit) {
  const whole = "主站";
  emit("master:cycle_us", whole, "PDO 周期", "µs", data.cycle_us);
  emit("master:slave_count", whole, "从站数", "", data.slave_count);

  function fields(prefix, group, values, labels, valid, defaultUnit = "") {
    for (const [key, value] of Object.entries(values || {})) {
      const [label, unit = defaultUnit] = labels[key] || [key];
      if (Array.isArray(value)) {
        value.forEach((item, index) => emit(prefix + key + ":" + index, group,
          label + " " + (index + 1), unit,
          valid ? (key === "wheel_rpm" && typeof item === "number" ? item / RAD_S_TO_RPM : item) : null));
      } else if (typeof value === "number" || typeof value === "boolean" || value === null) {
        emit(prefix + key, group, label, unit, valid ? value : null);
      }
    }
  }

  (data.slaves || []).forEach((slave, index) => {
    const prefix = "s" + index + ":";
    const name = slave.name || ("从站 " + index);
    const blockMap = Object.fromEntries((slave.blocks || []).map(block => [block.kind, block]));
    const own = name + " · 状态";
    emit(prefix + "motor_count", own, "电机数", "", slave.motor_count);
    emit(prefix + "valid", own, "快照有效", "", slave.valid);
    fields(prefix + "link:", own, slave.link, { jitter_us: ["最大抖动", "µs"] }, true);
    fields(prefix + "control:", name + " · 控制", slave.control, CONTROL_FIELDS, true);

    for (const motor of blockMap.motors?.items || []) {
      const motorPrefix = prefix + "m" + motor.i + ":";
      const title = motor.name || ("M" + motor.i);
      const unit = motor.unit === "A" ? "A" : "N·m";
      const valid = motor.valid === undefined ? motor.rx > 0 : !!motor.valid;
      for (const [key, [label, fieldUnit = unit]] of Object.entries(MOTOR_FIELDS)) {
        if (motor[key] === undefined) continue;
        const usable = valid || key === "cmd" || key === "rx" || key === "valid";
        const seriesUnit = key === "rx" || key === "valid" ? "" : fieldUnit;
        emit(motorPrefix + key, name + " · 电机", title + " · " + label, seriesUnit,
          usable ? motor[key] : null);
      }
      for (const [key, [label, fieldUnit = ""]] of Object.entries(CAN_FIELDS)) {
        emit(motorPrefix + "can:" + key, name + " · CAN", title + " · " + label, fieldUnit,
          key === "n" || motor.can?.n > 0 ? motor.can?.[key] : null);
      }
    }

    for (const [kind, block] of Object.entries(blockMap)) {
      if (kind === "motors") continue;
      const remoteValid = blockMap.remote_switch?.valid;
      const useValues = kind === "imu" ? !!blockMap.header?.imu_valid :
        !["gimbal", "chassis", "remote_stick"].includes(kind) || remoteValid !== 0;
      fields(prefix + kind + ":", name + " · " + (BLOCK_LABELS[kind] || kind),
        block, BLOCK_FIELDS[kind] || {}, useValues);
    }
  });
}

function scopeIndex(offset) {
  return (scope.head - scope.size + offset + SCOPE_CAPACITY) % SCOPE_CAPACITY;
}

function scopeTime(offset) {
  return scope.times[scopeIndex(offset)];
}

function recordScope(data) {
  const write = !scope.paused;
  const time = performance.now() / 1000;
  const index = scope.head;
  let catalogChanged = false;
  if (write) {
    if (scope.size && time - scopeTime(scope.size - 1) > 1.5) scope.segment++;
    for (const channel of scope.channels.values()) channel.values[index] = NaN;
  }
  describeScopeChannels(data, (key, group, label, unit, value) => {
    let channel = scope.channels.get(key);
    if (!channel) {
      channel = { key, group, label, unit, color: "", values: new Float64Array(SCOPE_CAPACITY).fill(NaN) };
      scope.channels.set(key, channel);
      catalogChanged = true;
    }
    if (write && (typeof value === "boolean" || Number.isFinite(value))) {
      channel.values[index] = Number(value);
    }
  });
  if (write) {
    scope.origin ??= time;
    scope.times[index] = time;
    scope.segments[index] = scope.segment;
    scope.head = (index + 1) % SCOPE_CAPACITY;
    scope.size = Math.min(scope.size + 1, SCOPE_CAPACITY);
    while (scope.size > 1 && time - scopeTime(0) > SCOPE_SECONDS) scope.size--;
  }
  if (catalogChanged) {
    const previous = scopeEl.group.value;
    const groups = new Set([...scope.channels.values()].map(channel => channel.group));
    scopeEl.group.replaceChildren(new Option("所有通道", ""),
      ...[...groups].map(group => new Option(group, group)));
    if (groups.has(previous)) scopeEl.group.value = previous;
    showScopeChannels();
  }
  if (write || catalogChanged) scheduleScopeDraw();
}

function showScopeChannels() {
  const group = scopeEl.group.value;
  const query = scopeEl.search.value.trim().toLowerCase();
  const list = document.createDocumentFragment();
  for (const channel of scope.channels.values()) {
    if (group && channel.group !== group) continue;
    if (query && !(channel.group + " " + channel.label + " " + channel.key).toLowerCase().includes(query)) continue;
    const label = document.createElement("label");
    const box = document.createElement("input");
    box.type = "checkbox";
    box.dataset.channel = channel.key;
    box.checked = scope.selected.has(channel);
    const unit = document.createElement("span");
    unit.className = "scope-channel-unit";
    unit.textContent = scopeUnit(channel.unit);
    label.append(box, channel.label, unit);
    list.appendChild(label);
  }
  scopeEl.list.replaceChildren(list);
}

function selectScopeChannel(channel, selected) {
  if (selected) {
    if (!channel.color) {
      const index = scope.colorIndex++;
      channel.color = SCOPE_COLORS[index] ||
        "hsl(" + ((index * 137.508) % 360).toFixed(2) + " 74% 69%)";
    }
    scope.selected.add(channel);
  } else {
    scope.selected.delete(channel);
  }
  updateScopeSelection();
}

function updateScopeSelection() {
  const units = [...new Set([...scope.selected].map(channel => channel.unit))];
  if (!units.includes(scope.axis)) scope.axis = units[0] ?? "";
  scopeEl["axis-unit"].replaceChildren(...(units.length ?
    units.map(unit => new Option(scopeUnit(unit) || "无单位", unit)) : [new Option("—", "")]));
  scopeEl["axis-unit"].value = scope.axis;
  scopeEl["axis-unit"].disabled = units.length === 0;
  scopeEl["axis-mode"].disabled = units.length === 0;
  scopeEl.count.textContent = "已选 " + scope.selected.size + " 路";
  scopeEl.legend.replaceChildren(...[...scope.selected].map(channel => {
    const item = document.createElement("button");
    item.type = "button";
    item.dataset.channel = channel.key;
    item.title = channel.group + " · " + channel.label + " · 点击移除";
    const swatch = document.createElement("span");
    swatch.className = "scope-swatch";
    swatch.style.backgroundColor = channel.color;
    channel.readout = document.createElement("b");
    item.append(swatch, channel.label, channel.readout);
    return item;
  }));
  updateScopeAxisControls();
  scheduleScopeDraw();
}

function updateScopeAxisControls() {
  const domain = scope.manual.get(scope.axis);
  scopeEl["axis-mode"].value = domain ? "manual" : "auto";
  scopeEl.bounds.hidden = !domain || scope.selected.size === 0;
  if (domain) {
    scopeEl.min.value = Number(scopeValue(domain[0], scope.axis).toPrecision(8));
    scopeEl.max.value = Number(scopeValue(domain[1], scope.axis).toPrecision(8));
  }
  scopeEl.error.textContent = "";
}

function scopeTimeBounds() {
  if (!scope.size) return {from: 0, to: scope.duration, earliest: 0, latest: 0};
  const earliest = scopeTime(0);
  const latest = scopeTime(scope.size - 1);
  const minimumEnd = Math.min(latest, earliest + scope.duration);
  const end = scope.following ? latest : Math.max(minimumEnd, Math.min(latest, scope.end));
  const from = Math.max(earliest, end - scope.duration);
  return {from, to: Math.max(end, from + scope.duration), earliest, latest};
}

function findScopeSample(time, afterEqual = false) {
  let lo = 0, hi = scope.size;
  while (lo < hi) {
    const middle = (lo + hi) >>> 1;
    const sampleTime = scopeTime(middle);
    if (sampleTime < time || (afterEqual && sampleTime === time)) lo = middle + 1;
    else hi = middle;
  }
  return lo;
}

function scheduleScopeDraw() {
  if (!scope.frame) scope.frame = requestAnimationFrame(drawScope);
}

function scopeLabel(value) {
  if (!Number.isFinite(value)) return "—";
  return Number(value.toPrecision(5)).toString();
}

function drawScope() {
  scope.frame = 0;
  const {from, to, earliest, latest} = scopeTimeBounds();
  const first = findScopeSample(from);
  const visibleEnd = findScopeSample(to, true);
  scopeEl.save.disabled = !scope.selected.size || first === visibleEnd;
  const oldestEnd = Math.min(latest, earliest + scope.duration);
  const travel = latest - oldestEnd;
  scopeEl.history.disabled = travel <= 0;
  scopeEl.history.max = travel > 0 ? travel : 1;
  scopeEl.history.value = Math.max(0, Math.min(travel, to - oldestEnd));
  scopeEl.range.textContent = scope.size ?
    (from - scope.origin).toFixed(2) + " – " + (to - scope.origin).toFixed(2) + " s" : "等待采样";
  scopeEl.buffer.textContent = "缓冲 " + (latest - earliest).toFixed(1) + " s · " + scope.size + " 点";

  const {width, height} = scopeEl.canvas.getBoundingClientRect();
  if (!width || !height) return;
  const dpr = Math.min(2, devicePixelRatio || 1);
  const pixelWidth = Math.round(width * dpr), pixelHeight = Math.round(height * dpr);
  if (scopeEl.canvas.width !== pixelWidth || scopeEl.canvas.height !== pixelHeight) {
    scopeEl.canvas.width = pixelWidth;
    scopeEl.canvas.height = pixelHeight;
  }
  const ctx = scopeContext;
  if (!ctx) return;
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  ctx.clearRect(0, 0, width, height);
  const left = 62, top = 20, right = width - 14, bottom = height - 34;
  if (right <= left || bottom <= top) return;
  const x = time => left + (time - from) / (to - from) * (right - left);
  const y = (value, domain) => bottom - (value - domain[0]) / (domain[1] - domain[0]) * (bottom - top);
  scope.geometry = {left, top, right, bottom, from, to};
  const end = Math.min(scope.size, visibleEnd + 1);
  const domains = new Map();
  for (const channel of scope.selected) {
    if (scope.manual.has(channel.unit)) {
      domains.set(channel.unit, scope.manual.get(channel.unit));
      continue;
    }
    const domain = domains.get(channel.unit) || [Infinity, -Infinity];
    for (let offset = first; offset < visibleEnd; offset++) {
      const value = channel.values[scopeIndex(offset)];
      if (Number.isFinite(value)) {
        domain[0] = Math.min(domain[0], value);
        domain[1] = Math.max(domain[1], value);
      }
    }
    domains.set(channel.unit, domain);
  }
  for (const [unit, domain] of domains) {
    if (scope.manual.has(unit)) continue;
    const [min, max] = domain;
    if (!Number.isFinite(min)) domains.set(unit, [-1, 1]);
    else {
      const padding = min === max ? Math.max(Math.abs(min) * 0.1, 0.01) : (max - min) * 0.08;
      domains.set(unit, [min - padding, max + padding]);
    }
  }
  scope.domains = domains;
  const axisDomain = domains.get(scope.axis);
  ctx.font = "11px ui-monospace, monospace";
  ctx.strokeStyle = "#303943";
  ctx.fillStyle = "#a4adb9";
  ctx.lineWidth = 1;
  ctx.beginPath();
  ctx.textBaseline = "top";
  for (let tick = 0; tick <= 5; tick++) {
    const at = left + tick / 5 * (right - left);
    ctx.moveTo(at, top);
    ctx.lineTo(at, bottom);
    ctx.textAlign = tick === 0 ? "left" : tick === 5 ? "right" : "center";
    if (scope.origin !== null) ctx.fillText((from + tick / 5 * (to - from) - scope.origin).toFixed(2), at, bottom + 8);
  }
  ctx.textBaseline = "middle";
  ctx.textAlign = "right";
  for (let tick = 0; tick <= 5; tick++) {
    const at = top + tick / 5 * (bottom - top);
    ctx.moveTo(left, at);
    ctx.lineTo(right, at);
    if (axisDomain) {
      const value = axisDomain[1] - tick / 5 * (axisDomain[1] - axisDomain[0]);
      ctx.fillText(scopeLabel(scopeValue(value, scope.axis)), left - 6, at);
    }
  }
  ctx.stroke();

  let cursor = null;
  if (scope.hover !== null && first < visibleEnd && scope.hover >= left && scope.hover <= right) {
    const time = from + (scope.hover - left) / (right - left) * (to - from);
    const next = Math.min(visibleEnd - 1, findScopeSample(time));
    cursor = next > first && time - scopeTime(next - 1) < scopeTime(next) - time ? next - 1 : next;
    if (scopeTime(cursor) > to) cursor = null;
  }
  const readout = cursor ?? (first < visibleEnd ? visibleEnd - 1 : null);
  ctx.save();
  ctx.beginPath();
  ctx.rect(left, top, right - left, bottom - top);
  ctx.clip();
  let hasValues = false;
  for (const channel of scope.selected) {
    const domain = domains.get(channel.unit);
    ctx.beginPath();
    ctx.strokeStyle = channel.color;
    ctx.fillStyle = channel.color;
    ctx.lineWidth = 1.55;
    let previousSegment = -1, drawing = false;
    for (let offset = Math.max(0, first - 1); offset < end; offset++) {
      const index = scopeIndex(offset);
      const value = channel.values[index];
      if (!Number.isFinite(value)) {
        drawing = false;
        continue;
      }
      if (offset >= first && offset < visibleEnd) hasValues = true;
      const px = x(scopeTime(offset)), py = y(value, domain);
      const segment = scope.segments[index];
      if (!drawing || segment !== previousSegment) {
        ctx.moveTo(px, py);
        ctx.lineTo(px + 0.35, py);
      } else ctx.lineTo(px, py);
      drawing = true;
      previousSegment = segment;
    }
    ctx.stroke();
    const value = readout === null ? NaN : channel.values[scopeIndex(readout)];
    channel.readout.textContent = scopeLabel(scopeValue(value, channel.unit)) + " " + scopeUnit(channel.unit);
    if (cursor !== null && Number.isFinite(value)) {
      ctx.beginPath();
      ctx.arc(x(scopeTime(cursor)), y(value, domain), 3.2, 0, 2 * Math.PI);
      ctx.fill();
    }
  }
  ctx.restore();
  if (cursor !== null) {
    const px = x(scopeTime(cursor));
    ctx.strokeStyle = "#8393a4";
    ctx.beginPath();
    ctx.moveTo(px, top);
    ctx.lineTo(px, bottom);
    ctx.stroke();
    ctx.fillStyle = "#d4dce5";
    ctx.textAlign = px < (left + right) / 2 ? "left" : "right";
    ctx.fillText((scopeTime(cursor) - scope.origin).toFixed(3) + " s", px + (ctx.textAlign === "left" ? 5 : -5), 10);
  }
  scopeEl.empty.hidden = hasValues;
  scopeEl.empty.textContent = !scope.channels.size ? "连接主站后可选择通道" :
    scope.selected.size === 0 ? "在通道列表中勾选要显示的信号" : "当前时间范围没有有效采样";
}

scopeEl.group.addEventListener("change", showScopeChannels);
scopeEl.search.addEventListener("input", showScopeChannels);
scopeEl.list.addEventListener("change", event => {
  const channel = scope.channels.get(event.target.dataset.channel);
  if (channel) selectScopeChannel(channel, event.target.checked);
});
scopeEl.legend.addEventListener("click", event => {
  const button = event.target.closest("button[data-channel]");
  const channel = button && scope.channels.get(button.dataset.channel);
  if (channel) {
    selectScopeChannel(channel, false);
    showScopeChannels();
  }
});
scopeEl.save.addEventListener("click", () => {
  const {from, to} = scopeTimeBounds();
  const first = findScopeSample(from);
  const end = findScopeSample(to, true);
  if (!scope.selected.size || first === end) return;

  const channels = [...scope.selected];
  const header = ["time_s", "segment"];
  for (const channel of channels) {
    const unit = scopeUnit(channel.unit);
    const name = channel.key + " " + channel.group + " · " + channel.label + (unit ? " [" + unit + "]" : "");
    header.push('"' + name.replaceAll('"', '""') + '"');
  }
  const rows = [header.join(",")];
  for (let offset = first; offset < end; offset++) {
    const index = scopeIndex(offset);
    const row = [(scope.times[index] - scope.origin).toFixed(6), scope.segments[index]];
    for (const channel of channels) {
      const value = channel.values[index];
      row.push(Number.isFinite(value) ? scopeValue(value, channel.unit) : "");
    }
    rows.push(row.join(","));
  }

  const csv = new Blob(["\uFEFF", rows.join("\r\n"), "\r\n"], {type: "text/csv;charset=utf-8"});
  const url = URL.createObjectURL(csv);
  const link = document.createElement("a");
  link.href = url;
  link.download = "telemetry-" + new Date().toISOString().replace(/:/g, "-") + ".csv";
  document.body.appendChild(link);
  link.click();
  link.remove();
  setTimeout(() => URL.revokeObjectURL(url), 1000);
});
scopeEl.pause.addEventListener("click", () => {
  scope.paused = !scope.paused;
  if (!scope.paused) scope.segment++;
  scopeEl.pause.textContent = scope.paused ? "继续采集" : "停止采集";
  scopeEl.pause.setAttribute("aria-pressed", scope.paused);
  scopeEl.pause.classList.toggle("on", scope.paused);
  scopeEl.recording.textContent = scope.paused ? "采集已停止" : "采集中";
  scopeEl.recording.classList.toggle("paused", scope.paused);
  scheduleScopeDraw();
});

function setScopeFollowing(following) {
  scope.following = following;
  scopeEl.follow.setAttribute("aria-pressed", following);
}

scopeEl.follow.addEventListener("click", () => {
  setScopeFollowing(true);
  scheduleScopeDraw();
});
scopeEl["speed-unit"].addEventListener("click", () => {
  scope.rpm = !scope.rpm;
  scopeEl["speed-unit"].textContent = "速度 " + scopeUnit("rad/s");
  scopeEl["speed-unit"].setAttribute("aria-pressed", scope.rpm);
  showScopeChannels();
  updateScopeSelection();
  (last?.slaves || []).forEach((slave, index) => {
    const card = cards.get(index);
    if (card) renderMotors(card, (slave.blocks || []).find(block => block.kind === "motors"));
  });
});
scopeEl.duration.addEventListener("change", () => {
  scope.duration = Math.min(SCOPE_SECONDS, Math.max(0.1, scopeEl.duration.valueAsNumber || scope.duration));
  scopeEl.duration.value = scope.duration;
  scheduleScopeDraw();
});
scopeEl.history.addEventListener("input", () => {
  const {earliest, latest} = scopeTimeBounds();
  setScopeFollowing(false);
  scope.end = Math.min(latest, earliest + scope.duration) + scopeEl.history.valueAsNumber;
  scheduleScopeDraw();
});
scopeEl["axis-unit"].addEventListener("change", () => {
  scope.axis = scopeEl["axis-unit"].value;
  updateScopeAxisControls();
  scheduleScopeDraw();
});
scopeEl["axis-mode"].addEventListener("change", () => {
  if (scopeEl["axis-mode"].value === "manual") {
    scope.manual.set(scope.axis, scope.domains.get(scope.axis) || [-1, 1]);
  } else scope.manual.delete(scope.axis);
  updateScopeAxisControls();
  scheduleScopeDraw();
});
scopeEl["apply-range"].addEventListener("click", () => {
  const min = scopeEl.min.valueAsNumber, max = scopeEl.max.valueAsNumber;
  if (!Number.isFinite(min) || !Number.isFinite(max) || !(min < max) || !Number.isFinite(max - min)) {
    scopeEl.error.textContent = "纵轴上限必须大于下限";
    return;
  }
  const factor = scopeValue(1, scope.axis);
  scope.manual.set(scope.axis, [min / factor, max / factor]);
  updateScopeAxisControls();
  scheduleScopeDraw();
});
scopeEl.canvas.addEventListener("pointerdown", event => {
  const geometry = scope.geometry;
  if (!scope.size || !geometry || event.button !== 0) return;
  scope.drag = {x: event.clientX, end: geometry.to, width: geometry.right - geometry.left, moved: false};
  scopeEl.canvas.setPointerCapture(event.pointerId);
});
scopeEl.canvas.addEventListener("pointermove", event => {
  scope.hover = event.clientX - scopeEl.canvas.getBoundingClientRect().left;
  if (scope.drag) {
    const dx = scope.drag.x - event.clientX;
    if (scope.drag.moved || Math.abs(dx) >= 2) {
      scope.drag.moved = true;
      setScopeFollowing(false);
      scope.end = scope.drag.end + dx / scope.drag.width * scope.duration;
    }
  }
  scheduleScopeDraw();
});
scopeEl.canvas.addEventListener("lostpointercapture", () => { scope.drag = null; });
scopeEl.canvas.addEventListener("pointerleave", () => {
  scope.hover = null;
  scheduleScopeDraw();
});
scopeEl.canvas.addEventListener("wheel", event => {
  const geometry = scope.geometry;
  if (!scope.size || !geometry) return;
  event.preventDefault();
  const x = event.clientX - scopeEl.canvas.getBoundingClientRect().left;
  const ratio = Math.max(0, Math.min(1, (x - geometry.left) / (geometry.right - geometry.left)));
  const anchor = geometry.from + ratio * scope.duration;
  const next = scope.duration * (event.deltaY > 0 ? 1.25 : 0.8);
  scope.duration = Math.max(0.1, Math.min(SCOPE_SECONDS, Number(next.toFixed(3))));
  if (!scope.following) scope.end = anchor + (1 - ratio) * scope.duration;
  scopeEl.duration.value = scope.duration;
  scheduleScopeDraw();
}, {passive: false});
new ResizeObserver(scheduleScopeDraw).observe(scopeEl.canvas);
updateScopeSelection();

const visionYawDeg = document.getElementById("vision-yaw-deg");
const visionPitchDeg = document.getElementById("vision-pitch-deg");
const visionState = document.getElementById("vision-state");
const visionError = document.getElementById("vision-error");
let visionTimer = null;
let visionGeneration = 0;

function stopVisionTimer() {
  visionGeneration++;
  if (visionTimer !== null) {
    clearTimeout(visionTimer);
    visionTimer = null;
  }
}

async function postVision(query) {
  const response = await fetch("/api/vision?" + query, {method: "POST"});
  if (!response.ok) {
    const text = (await response.text()).trim();
    throw new Error(text || ("status " + response.status));
  }
}

function visionQuery(yawDeg, pitchDeg) {
  return "yaw=" + encodeURIComponent(String(yawDeg * Math.PI / 180)) +
    "&pitch=" + encodeURIComponent(String(pitchDeg * Math.PI / 180));
}

function readVisionInputs() {
  const yaw = visionYawDeg.valueAsNumber;
  const pitch = visionPitchDeg.valueAsNumber;
  if (!Number.isFinite(yaw) || !Number.isFinite(pitch)) {
    visionError.textContent = "请输入有效的 yaw / pitch 目标角度";
    return null;
  }
  return {yaw: yaw, pitch: pitch};
}

async function visionTick(query, label, generation) {
  if (generation !== visionGeneration) return;
  try {
    await postVision(query);
    if (generation !== visionGeneration) return;
    visionState.textContent = "持续发送 " + label;
    visionError.textContent = "";
  } catch (error) {
    if (generation !== visionGeneration) return;
    visionState.textContent = "发送失败";
    visionError.textContent = error.message;
  }
  if (generation === visionGeneration) {
    visionTimer = setTimeout(() => visionTick(query, label, generation), 50);
  }
}

document.getElementById("vision-send").addEventListener("click", async function () {
  const delta = readVisionInputs();
  if (!delta) return;
  stopVisionTimer();
  visionError.textContent = "";
  try {
    await postVision(visionQuery(delta.yaw, delta.pitch));
    visionState.textContent = "已设 Yaw " + delta.yaw.toFixed(2) +
      "° / Pitch " + delta.pitch.toFixed(2) + "°";
  } catch (error) {
    visionState.textContent = "发送失败";
    visionError.textContent = error.message;
  }
});

document.getElementById("vision-repeat").addEventListener("click", function () {
  const delta = readVisionInputs();
  if (!delta) return;
  stopVisionTimer();
  const label = "Yaw " + delta.yaw.toFixed(2) + "° / Pitch " +
    delta.pitch.toFixed(2) + "° / 50ms";
  visionState.textContent = "发送中";
  visionError.textContent = "";
  const generation = visionGeneration;
  visionTick(visionQuery(delta.yaw, delta.pitch), label, generation);
});

document.getElementById("vision-stop").addEventListener("click", async function () {
  stopVisionTimer();
  try {
    await postVision("clear=1");
    visionState.textContent = "已停止";
    visionError.textContent = "";
  } catch (error) {
    visionState.textContent = "发送失败";
    visionError.textContent = error.message;
  }
});

window.addEventListener("pagehide", function () {
  if (visionTimer !== null) {
    stopVisionTimer();
    fetch("/api/vision?clear=1", {method: "POST", keepalive: true}).catch(() => {});
  }
});

let source = null;
function connectEvents() {
  if (source) source.close();
  source = new EventSource("/api/events");
  source.onopen = function () { setConn("LIVE", "good", "&#10003;"); };
  source.onmessage = function (event) {
    try {
      render(JSON.parse(event.data));
      lastAt = Date.now();
      setConn("LIVE", "good", "&#10003;");
    } catch (error) {
      setConn("BAD DATA", "crit", "&#10005;");
    }
  };
  source.onerror = function () { setConn("RECONNECTING", "warn", "!"); };
}
connectEvents();

setInterval(async function () {
  if (Date.now() - lastAt < 2500) return;
  try {
    const response = await fetch("/api/state", { cache: "no-store" });
    if (!response.ok) throw new Error("status " + response.status);
    render(await response.json());
    lastAt = Date.now();
    setConn("POLLING", "warn", "!");
  } catch (error) {
    if (Date.now() - lastAt > 6000) setConn("DISCONNECTED", "crit", "&#10005;");
  }
}, 1000);

setInterval(function () {
  ageEl.textContent = lastAt ? ((Date.now() - lastAt) / 1000).toFixed(1) + "s" : "—";
}, 250);

rawBox.addEventListener("toggle", function () {
  if (rawBox.open && last) rawPre.textContent = JSON.stringify(last, null, 2);
});
</script>
</body>
</html>
)HR_HTML";
	return {page, sizeof(page) - 1U};
}

} // namespace hr
