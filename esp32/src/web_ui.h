#pragma once
#include <pgmspace.h>

const char WEB_UI_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1.0, maximum-scale=1.0, user-scalable=no">
<title>M5 Robot Control</title>
<style>
  :root {
    --bg: #0f172a;
    --card: #1e293b;
    --border: #334155;
    --accent: #38bdf8;
    --danger: #ef4444;
    --warn: #f59e0b;
    --ok: #22c55e;
    --text: #f1f5f9;
    --muted: #94a3b8;
  }
  * { box-sizing: border-box; user-select: none; -webkit-user-select: none; touch-action: manipulation; }
  body {
    margin: 0; padding: 12px;
    font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, sans-serif;
    background: var(--bg); color: var(--text);
    display: flex; flex-direction: column; align-items: center;
    min-height: 100vh;
  }
  .container { width: 100%; max-width: 520px; display: flex; flex-direction: column; gap: 12px; }
  header {
    display: flex; justify-content: space-between; align-items: center; flex-wrap: wrap; gap: 6px;
    background: var(--card); border: 1px solid var(--border);
    border-radius: 12px; padding: 10px 14px;
  }
  h1 { margin: 0; font-size: 1.1rem; letter-spacing: 0.4px; }
  .status { display: flex; align-items: center; gap: 10px; font-size: 0.82rem; color: var(--muted); }
  .dot { width: 10px; height: 10px; border-radius: 50%; background: var(--ok); display: inline-block; }
  .dot.err { background: var(--danger); }

  .alert {
    display: none; align-items: center; justify-content: space-between; gap: 10px;
    background: rgba(239, 68, 68, 0.2); border: 1px solid var(--danger);
    border-radius: 12px; padding: 10px 14px; font-size: 0.9rem; font-weight: 600; color: #fecaca;
  }
  .alert.show { display: flex; }

  .card {
    background: var(--card); border: 1px solid var(--border);
    border-radius: 14px; padding: 14px;
  }
  .hidden { display: none; }
  .section-title {
    font-size: 0.8rem; text-transform: uppercase; letter-spacing: 1px;
    color: var(--muted); margin: 0 0 10px 0; display: flex; justify-content: space-between; align-items: center;
  }

  .drive-area { display: flex; flex-direction: column; align-items: center; gap: 12px; }
  .mode-bar { display: grid; grid-template-columns: repeat(3, 1fr); gap: 6px; width: 100%; margin-bottom: 10px; }
  .mode-bar button.active-mode { background: var(--accent); color: #0f172a; border-color: var(--accent); }
  .sticks-row { display: flex; align-items: center; justify-content: center; gap: 12px; width: 100%; }
  .stick-col { display: flex; flex-direction: column; align-items: center; gap: 6px; }
  .stick-label { font-size: 0.72rem; text-transform: uppercase; letter-spacing: 0.8px; color: var(--muted); }
  #joyWrap {
    position: relative; width: 210px; height: 210px;
    border-radius: 50%; background: radial-gradient(circle, #1e293b 0%, #0f172a 100%);
    border: 2px solid var(--border); touch-action: none;
    display: flex; align-items: center; justify-content: center;
  }
  #joyWrap::before, #joyWrap::after {
    content: ""; position: absolute; background: rgba(148, 163, 184, 0.15);
  }
  #joyWrap::before { width: 1px; height: 100%; }
  #joyWrap::after { height: 1px; width: 100%; }
  .joy-lbl {
    position: absolute; pointer-events: none;
    font-size: 0.68rem; color: rgba(148, 163, 184, 0.65); font-weight: 600;
  }
  .joy-lbl.top { top: 6px; left: 50%; transform: translateX(-50%); }
  .joy-lbl.bot { bottom: 6px; left: 50%; transform: translateX(-50%); }
  .joy-lbl.left { left: 8px; top: 50%; transform: translateY(-50%); }
  .joy-lbl.right { right: 8px; top: 50%; transform: translateY(-50%); }
  #joyKnob {
    width: 66px; height: 66px; border-radius: 50%;
    background: linear-gradient(145deg, #38bdf8, #0284c7);
    box-shadow: 0 6px 18px rgba(56, 189, 248, 0.35);
    position: absolute; transform: translate(0px, 0px);
    pointer-events: none;
  }
  .sticks-row.twin #joyWrap { width: min(156px, 42vw); height: min(156px, 42vw); }
  .sticks-row.twin #joyKnob { width: 50px; height: 50px; }
  #steerWrap {
    position: relative; width: min(156px, 42vw); height: 86px; border-radius: 43px;
    background: radial-gradient(circle, #1e293b 0%, #0f172a 100%);
    border: 2px solid var(--border); touch-action: none;
    display: flex; align-items: center; justify-content: center;
  }
  #steerWrap::before {
    content: ""; position: absolute; width: 1px; height: 100%; background: rgba(148, 163, 184, 0.15);
  }
  #steerKnob {
    width: 50px; height: 50px; border-radius: 50%;
    background: linear-gradient(145deg, #38bdf8, #0284c7);
    box-shadow: 0 6px 18px rgba(56, 189, 248, 0.35);
    position: absolute; transform: translateX(0px); pointer-events: none;
  }

  .rot-row { width: 100%; display: grid; grid-template-columns: 1fr 1fr 1fr; gap: 8px; }
  .rot-row.single-stop { grid-template-columns: 1fr; }
  .turn-row { width: 100%; display: grid; grid-template-columns: repeat(5, 1fr); gap: 6px; margin-top: 8px; }
  .toggle-row { display: grid; grid-template-columns: 1fr 1fr; gap: 8px; margin-top: 10px; }

  button {
    background: #334155; color: var(--text); border: 1px solid #475569;
    border-radius: 10px; padding: 11px 8px; font-size: 0.9rem; font-weight: 600;
    cursor: pointer; transition: transform 0.05s, background 0.1s;
  }
  button.sm { padding: 8px 6px; font-size: 0.8rem; }
  button:active, button.active { background: var(--accent); color: #0f172a; transform: scale(0.97); }
  button.on { background: rgba(34, 197, 94, 0.22); border-color: var(--ok); color: #bbf7d0; }
  button.stop { background: var(--danger); border-color: #f87171; color: #fff; }
  button.stop:active { background: #dc2626; }

  .imu-grid { display: grid; grid-template-columns: 104px 1fr; gap: 14px; align-items: center; }
  .compass {
    width: 100px; height: 100px; border-radius: 50%;
    border: 2px solid var(--border); background: #0f172a;
    position: relative; display: flex; align-items: center; justify-content: center;
  }
  .compass svg { width: 92px; height: 92px; }
  .imu-stats { display: grid; grid-template-columns: 1fr 1fr; gap: 6px 10px; font-size: 0.85rem; }
  .stat { background: #0f172a; border: 1px solid var(--border); border-radius: 8px; padding: 6px 8px; }
  .stat b { display: block; font-size: 0.7rem; color: var(--muted); font-weight: 500; }
  .stat span { font-variant-numeric: tabular-nums; font-weight: 700; font-size: 0.95rem; }

  .slider-row { display: flex; align-items: center; gap: 10px; margin-top: 8px; }
  .slider-row label { min-width: 72px; font-size: 0.85rem; color: var(--muted); }
  .slider-row input[type=range] { flex: 1; accent-color: var(--accent); }
  .slider-row span { min-width: 42px; text-align: right; font-variant-numeric: tabular-nums; font-size: 0.85rem; }

  .preset-row { display: grid; grid-template-columns: 1fr 1fr; gap: 8px; margin-top: 10px; }
  .preset-row3 { display: grid; grid-template-columns: repeat(3, 1fr); gap: 8px; margin-top: 10px; }
  .led-pickers { display: grid; grid-template-columns: 1fr 1fr; gap: 10px; }
  .led-pickers label {
    display: flex; align-items: center; justify-content: space-between;
    background: #0f172a; border: 1px solid var(--border); border-radius: 10px; padding: 8px 12px;
    font-size: 0.85rem; color: var(--muted);
  }
  .led-pickers input[type=color] {
    width: 42px; height: 28px; border: none; background: transparent; cursor: pointer;
  }
  .led-presets { display: grid; grid-template-columns: repeat(5, 1fr); gap: 6px; margin-top: 10px; }
  .badge { font-size: 0.72rem; padding: 3px 8px; border-radius: 999px; border: 1px solid var(--border); background: #0f172a; color: var(--muted); font-weight: 600; }
  .badge.app { border-color: var(--ok); color: #bbf7d0; }
  .badge.boot { border-color: var(--warn); color: #fde68a; }
  .badge.stock { border-color: var(--accent); color: #bae6fd; }
  .ota-bar { width: 100%; height: 8px; border-radius: 4px; background: #0f172a; border: 1px solid var(--border); overflow: hidden; margin: 10px 0 6px; }
  .ota-fill { height: 100%; width: 0%; background: var(--accent); transition: width 0.2s; }
  .file-row { display: flex; gap: 8px; align-items: center; margin-top: 8px; }
  .file-row input[type=file] { flex: 1; min-width: 0; font-size: 0.78rem; color: var(--muted); background: #0f172a; border: 1px solid var(--border); border-radius: 8px; padding: 6px; }
  .hint { text-align: center; font-size: 0.75rem; color: var(--muted); margin-top: 6px; }
</style>
</head>
<body>
<div class="container">
  <header>
    <h1 id="robotTitle">M5 Robot</h1>
    <div class="status">
      <span id="batt">Bat: --%</span>
      <span><i id="connDot" class="dot"></i> <span id="connTxt">Ready</span></span>
    </div>
  </header>

  <div id="safetyAlert" class="alert">
    <span id="safetyMsg">SAFETY STOP</span>
    <button class="sm stop" onclick="resetSafety()">Reset</button>
  </div>

  <div class="card">
    <div class="section-title">
      <span>Omnidirectional Drive</span>
      <span id="vecTxt">X:0 Y:0 Z:0</span>
    </div>
    <div class="mode-bar">
      <button id="modeSteer" class="sm" onclick="setDriveMode('steer')">Steer</button>
      <button id="modeStrafe" class="sm" onclick="setDriveMode('strafe')">Strafe</button>
      <button id="modeTwin" class="sm" onclick="setDriveMode('twin')">Twin-Stick</button>
    </div>
    <div class="drive-area">
      <div id="sticksRow" class="sticks-row">
        <div class="stick-col">
          <div id="joyWrap">
            <span id="lblTop" class="joy-lbl top">FWD</span>
            <span id="lblBot" class="joy-lbl bot">REV</span>
            <span id="lblLeft" class="joy-lbl left">STEER L</span>
            <span id="lblRight" class="joy-lbl right">STEER R</span>
            <div id="joyKnob"></div>
          </div>
          <span id="leftStickLbl" class="stick-label hidden">Move / Strafe</span>
        </div>
        <div id="steerCol" class="stick-col hidden">
          <div id="steerWrap">
            <span class="joy-lbl left">&#8634; L</span>
            <span class="joy-lbl right">R &#8635;</span>
            <div id="steerKnob"></div>
          </div>
          <span class="stick-label">Steer / Rotate</span>
        </div>
      </div>
      <div id="rotRow" class="rot-row">
        <button id="btnAuxL">&#9664; Strafe L</button>
        <button id="btnStop" class="stop">STOP</button>
        <button id="btnAuxR">Strafe R &#9654;</button>
      </div>
    </div>
    <div class="turn-row">
      <button class="sm" onclick="turnBy(-90)">-90&deg;</button>
      <button class="sm" onclick="turnBy(-45)">-45&deg;</button>
      <button class="sm" onclick="turnBy(180)">180&deg;</button>
      <button class="sm" onclick="turnBy(45)">+45&deg;</button>
      <button class="sm" onclick="turnBy(90)">+90&deg;</button>
    </div>
    <div class="slider-row">
      <label for="maxSpeed">Max Speed</label>
      <input id="maxSpeed" type="range" min="20" max="100" value="60">
      <span id="maxSpeedVal">60%</span>
    </div>
    <div id="keyHint" class="hint">Keyboard: W/S throttle, A/D steer, Q/E strafe, Space stop</div>
  </div>

  <div class="card">
    <div class="section-title">
      <span>IMU &amp; Stabilization</span>
      <button class="sm" onclick="calibrateImu()">Zero / Calibrate</button>
    </div>
    <div class="imu-grid">
      <div class="compass">
        <svg viewBox="0 0 100 100">
          <circle cx="50" cy="50" r="44" fill="none" stroke="#334155" stroke-width="2"/>
          <text x="50" y="16" text-anchor="middle" fill="#94a3b8" font-size="10">0&deg;</text>
          <text x="86" y="53" text-anchor="middle" fill="#94a3b8" font-size="9">90</text>
          <text x="50" y="92" text-anchor="middle" fill="#94a3b8" font-size="9">180</text>
          <text x="14" y="53" text-anchor="middle" fill="#94a3b8" font-size="9">270</text>
          <g id="needle" transform="rotate(0 50 50)">
            <polygon points="50,18 56,52 50,46 44,52" fill="#38bdf8"/>
            <polygon points="50,82 54,52 50,56 46,52" fill="#475569"/>
            <circle cx="50" cy="50" r="4" fill="#f1f5f9"/>
          </g>
        </svg>
      </div>
      <div class="imu-stats">
        <div class="stat"><b>HEADING</b><span id="hdgVal">0.0&deg;</span></div>
        <div class="stat"><b>TILT</b><span id="tiltVal">0.0&deg;</span></div>
        <div class="stat"><b>PITCH</b><span id="pitchVal">0.0&deg;</span></div>
        <div class="stat"><b>ROLL</b><span id="rollVal">0.0&deg;</span></div>
      </div>
    </div>
    <div class="toggle-row">
      <button id="btnHH" class="sm on" onclick="toggleHH()">Heading Hold: ON</button>
      <button id="btnSafe" class="sm on" onclick="toggleSafe()">Tilt/Hit Stop: ON</button>
    </div>
  </div>

  <div id="servoCard" class="card hidden">
    <div class="section-title">
      <span>Gripper &amp; Servos</span>
    </div>
    <div class="slider-row">
      <label for="servo0">Servo 0</label>
      <input id="servo0" type="range" min="0" max="180" value="90">
      <span id="servo0Val">90&deg;</span>
    </div>
    <div class="preset-row">
      <button onclick="setServo(0, 10)">Gripper Open (10&deg;)</button>
      <button onclick="setServo(0, 90)">Gripper Close (90&deg;)</button>
    </div>
    <div class="slider-row" style="margin-top:12px;">
      <label for="servo1">Servo 1</label>
      <input id="servo1" type="range" min="0" max="180" value="90">
      <span id="servo1Val">90&deg;</span>
    </div>
  </div>

  <div id="ledCard" class="card hidden">
    <div class="section-title">
      <span>BugC2 RGB LEDs</span>
    </div>
    <div class="led-pickers">
      <label>Left LED <input id="ledL" type="color" value="#001828"></label>
      <label>Right LED <input id="ledR" type="color" value="#001828"></label>
    </div>
    <div class="led-presets">
      <button class="sm" onclick="setLeds('000000','000000')">Off</button>
      <button class="sm" onclick="setLeds('004060','004060')">Cyan</button>
      <button class="sm" onclick="setLeds('005000','005000')">Green</button>
      <button class="sm" onclick="setLeds('600000','000060')">R / B</button>
      <button class="sm" onclick="setLeds('404040','404040')">White</button>
    </div>
  </div>

  <div id="tuneCard" class="card hidden">
    <div class="section-title">
      <span>STM32 Motor Tuning (0xA3)</span>
      <button class="sm" onclick="applyTunePreset(0,0,100,0,4)">Reset</button>
    </div>
    <div class="toggle-row" style="margin-top:0; margin-bottom:10px;">
      <button id="btnBrake" class="sm" onclick="toggleBrake()">Active Brake: OFF</button>
      <button id="btnVcomp" class="sm" onclick="toggleVcomp()">Volt Comp: OFF</button>
    </div>
    <div class="slider-row">
      <label for="tuneDb">Deadband</label>
      <input id="tuneDb" type="range" min="0" max="60" value="0">
      <span id="tuneDbVal">0%</span>
    </div>
    <div class="slider-row">
      <label for="tuneSlew">Slew Ramp</label>
      <input id="tuneSlew" type="range" min="1" max="100" value="100">
      <span id="tuneSlewVal">Instant</span>
    </div>
    <div class="slider-row">
      <label for="tuneFilt">ADC Filter</label>
      <input id="tuneFilt" type="range" min="1" max="7" value="4">
      <span id="tuneFiltVal">4</span>
    </div>
    <div class="preset-row3">
      <button class="sm" onclick="applyTunePreset(0,0,100,0,4)">Stock</button>
      <button class="sm" onclick="applyTunePreset(1,8,12,1,4)">Smooth</button>
      <button class="sm" onclick="applyTunePreset(1,12,45,1,4)">Snappy</button>
    </div>
  </div>

  <div id="chgBoostCard" class="card hidden">
    <div class="section-title">
      <span>RoverC Battery Charging</span>
      <span id="chgBoostBadge" class="badge">100 mA Safe</span>
    </div>
    <button id="btnChgBoost" style="width:100%;" onclick="toggleChargeBoost()">Charge Boost (280mA): OFF</button>
    <div id="chgBoostHint" class="hint" style="text-align:left; margin-top:6px;">
      Enable only while docked with rear switch ON. Auto-resets to 100 mA on boot or unplug.
    </div>
  </div>

  <div id="otaCard" class="card">
    <div class="section-title">
      <span>STM32 I2C Bootloader</span>
      <span id="stm32Badge" class="badge">--</span>
    </div>
    <div class="preset-row">
      <button id="btnFlashBundled" class="sm" onclick="flashBundledStm32()">Flash Bundled FW</button>
      <button id="btnCatchBoot" class="sm" onclick="catchStm32Boot()">Recovery Catch (5s)</button>
    </div>
    <div class="file-row">
      <input id="stm32File" type="file" accept=".bin">
      <button id="btnFlashFile" class="sm" onclick="flashUploadedStm32()">Upload .bin</button>
    </div>
    <div class="ota-bar"><div id="otaFill" class="ota-fill"></div></div>
    <div id="otaMsg" class="hint" style="text-align:left; margin-top:2px;">Idle</div>
  </div>
</div>

<script>
  const sticksRow = document.getElementById('sticksRow');
  const joyWrap = document.getElementById('joyWrap');
  const joyKnob = document.getElementById('joyKnob');
  const steerCol = document.getElementById('steerCol');
  const steerWrap = document.getElementById('steerWrap');
  const steerKnob = document.getElementById('steerKnob');
  const leftStickLbl = document.getElementById('leftStickLbl');
  const lblTop = document.getElementById('lblTop');
  const lblBot = document.getElementById('lblBot');
  const lblLeft = document.getElementById('lblLeft');
  const lblRight = document.getElementById('lblRight');
  const rotRow = document.getElementById('rotRow');
  const btnAuxL = document.getElementById('btnAuxL');
  const btnAuxR = document.getElementById('btnAuxR');
  const keyHint = document.getElementById('keyHint');
  const modeBtns = {
    steer: document.getElementById('modeSteer'),
    strafe: document.getElementById('modeStrafe'),
    twin: document.getElementById('modeTwin')
  };
  const maxSpeedEl = document.getElementById('maxSpeed');
  const maxSpeedVal = document.getElementById('maxSpeedVal');
  const vecTxt = document.getElementById('vecTxt');
  const connDot = document.getElementById('connDot');
  const connTxt = document.getElementById('connTxt');
  const battEl = document.getElementById('batt');
  const robotTitle = document.getElementById('robotTitle');
  const servoCard = document.getElementById('servoCard');
  const ledCard = document.getElementById('ledCard');
  const ledL = document.getElementById('ledL');
  const ledR = document.getElementById('ledR');
  const needle = document.getElementById('needle');
  const hdgVal = document.getElementById('hdgVal');
  const tiltVal = document.getElementById('tiltVal');
  const pitchVal = document.getElementById('pitchVal');
  const rollVal = document.getElementById('rollVal');
  const btnHH = document.getElementById('btnHH');
  const btnSafe = document.getElementById('btnSafe');
  const safetyAlert = document.getElementById('safetyAlert');
  const safetyMsg = document.getElementById('safetyMsg');

  let state = { x: 0, y: 0, z: 0 };
  let hhOn = true;
  let safeOn = true;
  let isBugC = false;
  let driveMode = 'steer';
  try {
    const saved = localStorage.getItem('driveMode');
    if (saved === 'steer' || saved === 'strafe' || saved === 'twin') driveMode = saved;
  } catch {}
  let activePointerL = null;
  let activePointerR = null;
  let sending = false;
  let lastSent = { x: 0, y: 0, z: 0 };

  maxSpeedEl.addEventListener('input', () => {
    maxSpeedVal.textContent = maxSpeedEl.value + '%';
  });

  function steerMax() {
    const v = parseInt(maxSpeedEl.value, 10);
    return isBugC ? Math.min(36, Math.round(v * 0.45)) : Math.round(v * 0.8);
  }

  function getJoyRadius() {
    return Math.max(24, (joyWrap.clientWidth - joyKnob.offsetWidth) / 2);
  }

  function getSteerRadius() {
    return Math.max(24, (steerWrap.clientWidth - steerKnob.offsetWidth) / 2 - 4);
  }

  function updateKnob(nx, ny) {
    const r = getJoyRadius();
    joyKnob.style.transform = `translate(${nx * r}px, ${ny * r}px)`;
  }

  function updateSteerKnob(nx) {
    const r = getSteerRadius();
    steerKnob.style.transform = `translateX(${nx * r}px)`;
  }

  function setDriveMode(mode) {
    if (mode !== 'steer' && mode !== 'strafe' && mode !== 'twin') mode = 'steer';
    driveMode = mode;
    try { localStorage.setItem('driveMode', mode); } catch {}

    activePointerL = null;
    activePointerR = null;
    state = { x: 0, y: 0, z: 0 };
    updateKnob(0, 0);
    updateSteerKnob(0);
    sendDrive(true);

    Object.keys(modeBtns).forEach(k => {
      modeBtns[k].classList.toggle('active-mode', k === mode);
    });

    const isTwin = (mode === 'twin');
    sticksRow.classList.toggle('twin', isTwin);
    steerCol.classList.toggle('hidden', !isTwin);
    leftStickLbl.classList.toggle('hidden', !isTwin);
    rotRow.classList.toggle('single-stop', isTwin);
    btnAuxL.classList.toggle('hidden', isTwin);
    btnAuxR.classList.toggle('hidden', isTwin);
    btnAuxL.classList.remove('active');
    btnAuxR.classList.remove('active');

    if (mode === 'steer') {
      lblTop.textContent = 'FWD';
      lblBot.textContent = 'REV';
      lblLeft.textContent = 'STEER L';
      lblRight.textContent = 'STEER R';
      btnAuxL.innerHTML = '&#9664; Strafe L';
      btnAuxR.innerHTML = 'Strafe R &#9654;';
      keyHint.textContent = 'Keyboard: W/S throttle, A/D steer, Q/E strafe, Space stop';
    } else if (mode === 'strafe') {
      lblTop.textContent = 'FWD';
      lblBot.textContent = 'REV';
      lblLeft.textContent = 'STRAFE L';
      lblRight.textContent = 'STRAFE R';
      btnAuxL.innerHTML = '&#8634; Spin L';
      btnAuxR.innerHTML = 'Spin R &#8635;';
      keyHint.textContent = 'Keyboard: W/A/S/D move & strafe, Q/E rotate, Space stop';
    } else {
      lblTop.textContent = 'FWD';
      lblBot.textContent = 'REV';
      lblLeft.textContent = 'L';
      lblRight.textContent = 'R';
      keyHint.textContent = 'Keyboard: W/A/S/D move & strafe, Q/E steer, Space stop';
    }
  }

  function handleLeftPointer(e) {
    const rect = joyWrap.getBoundingClientRect();
    const cx = rect.left + rect.width / 2;
    const cy = rect.top + rect.height / 2;
    const r = getJoyRadius();
    let dx = (e.clientX - cx) / r;
    let dy = (e.clientY - cy) / r;
    const mag = Math.hypot(dx, dy);
    if (mag > 1) { dx /= mag; dy /= mag; }
    updateKnob(dx, dy);
    const scale = parseInt(maxSpeedEl.value, 10);
    if (driveMode === 'steer') {
      state.y = Math.round(-dy * scale);
      state.z = Math.round(dx * steerMax());
    } else {
      state.x = Math.round(dx * scale);
      state.y = Math.round(-dy * scale);
    }
  }

  joyWrap.addEventListener('pointerdown', (e) => {
    activePointerL = e.pointerId;
    joyWrap.setPointerCapture(e.pointerId);
    handleLeftPointer(e);
  });
  joyWrap.addEventListener('pointermove', (e) => {
    if (e.pointerId !== activePointerL) return;
    handleLeftPointer(e);
  });
  function releaseLeftJoy(e) {
    if (e.pointerId !== activePointerL) return;
    activePointerL = null;
    updateKnob(0, 0);
    if (driveMode === 'steer') {
      state.y = 0; state.z = 0;
    } else {
      state.x = 0; state.y = 0;
    }
    sendDrive(true);
  }
  joyWrap.addEventListener('pointerup', releaseLeftJoy);
  joyWrap.addEventListener('pointercancel', releaseLeftJoy);

  function handleRightPointer(e) {
    const rect = steerWrap.getBoundingClientRect();
    const cx = rect.left + rect.width / 2;
    const r = getSteerRadius();
    let dx = (e.clientX - cx) / r;
    if (dx > 1) dx = 1;
    if (dx < -1) dx = -1;
    updateSteerKnob(dx);
    state.z = Math.round(dx * steerMax());
  }

  steerWrap.addEventListener('pointerdown', (e) => {
    activePointerR = e.pointerId;
    steerWrap.setPointerCapture(e.pointerId);
    handleRightPointer(e);
  });
  steerWrap.addEventListener('pointermove', (e) => {
    if (e.pointerId !== activePointerR) return;
    handleRightPointer(e);
  });
  function releaseRightJoy(e) {
    if (e.pointerId !== activePointerR) return;
    activePointerR = null;
    updateSteerKnob(0);
    state.z = 0;
    sendDrive(true);
  }
  steerWrap.addEventListener('pointerup', releaseRightJoy);
  steerWrap.addEventListener('pointercancel', releaseRightJoy);

  function bindHoldButton(id, onDown, onUp) {
    const btn = document.getElementById(id);
    btn.addEventListener('pointerdown', (e) => { e.preventDefault(); btn.classList.add('active'); onDown(); });
    const up = () => { btn.classList.remove('active'); onUp(); sendDrive(true); };
    btn.addEventListener('pointerup', up);
    btn.addEventListener('pointerleave', up);
    btn.addEventListener('pointercancel', up);
  }
  bindHoldButton('btnAuxL', () => {
    const scale = parseInt(maxSpeedEl.value, 10);
    if (driveMode === 'steer') state.x = -scale;
    else state.z = -scale;
  }, () => {
    if (driveMode === 'steer') state.x = 0;
    else state.z = 0;
  });
  bindHoldButton('btnAuxR', () => {
    const scale = parseInt(maxSpeedEl.value, 10);
    if (driveMode === 'steer') state.x = scale;
    else state.z = scale;
  }, () => {
    if (driveMode === 'steer') state.x = 0;
    else state.z = 0;
  });

  document.getElementById('btnStop').addEventListener('click', () => {
    state = { x: 0, y: 0, z: 0 };
    updateKnob(0, 0);
    updateSteerKnob(0);
    fetch('/api/stop', { method: 'POST' }).catch(() => {});
  });

  function turnBy(deg) {
    state = { x: 0, y: 0, z: 0 };
    updateKnob(0, 0);
    updateSteerKnob(0);
    fetch(`/api/turn?deg=${deg}`, { method: 'POST' }).catch(() => {});
  }

  function calibrateImu() {
    fetch('/api/calibrate', { method: 'POST' }).catch(() => {});
  }

  function toggleHH() {
    hhOn = !hhOn;
    fetch(`/api/config?hh=${hhOn ? 1 : 0}`, { method: 'POST' }).catch(() => {});
    renderToggles();
  }

  function toggleSafe() {
    safeOn = !safeOn;
    fetch(`/api/config?safe=${safeOn ? 1 : 0}`, { method: 'POST' }).catch(() => {});
    renderToggles();
  }

  function resetSafety() {
    fetch('/api/config?reset_safety=1', { method: 'POST' }).catch(() => {});
  }

  function renderToggles() {
    btnHH.textContent = `Heading Hold: ${hhOn ? 'ON' : 'OFF'}`;
    btnHH.classList.toggle('on', hhOn);
    btnSafe.textContent = `Tilt/Hit Stop: ${safeOn ? 'ON' : 'OFF'}`;
    btnSafe.classList.toggle('on', safeOn);
  }

  const keys = {};
  function recomputeKeys() {
    const s = parseInt(maxSpeedEl.value, 10);
    const ka = (keys['KeyD'] || keys['ArrowRight'] ? 1 : 0) - (keys['KeyA'] || keys['ArrowLeft'] ? 1 : 0);
    const ky = (keys['KeyW'] || keys['ArrowUp'] ? 1 : 0) - (keys['KeyS'] || keys['ArrowDown'] ? 1 : 0);
    const kq = (keys['KeyE'] ? 1 : 0) - (keys['KeyQ'] ? 1 : 0);
    if (driveMode === 'steer') {
      if (activePointerL === null) {
        state.y = ky * s;
        state.z = ka * steerMax();
        updateKnob(ka * 0.8, -ky * 0.8);
      }
      state.x = kq * s;
    } else {
      if (activePointerL === null) {
        state.x = ka * s;
        state.y = ky * s;
        updateKnob(ka * 0.8, -ky * 0.8);
      }
      if (activePointerR === null) {
        state.z = kq * (driveMode === 'twin' ? steerMax() : s);
        updateSteerKnob(kq * 0.8);
      }
    }
  }
  window.addEventListener('keydown', (e) => {
    if (e.code === 'Space') { e.preventDefault(); state = {x:0,y:0,z:0}; updateKnob(0,0); updateSteerKnob(0); fetch('/api/stop', {method:'POST'}).catch(()=>{}); return; }
    if (!keys[e.code]) { keys[e.code] = true; recomputeKeys(); }
  });
  window.addEventListener('keyup', (e) => {
    if (keys[e.code]) { keys[e.code] = false; recomputeKeys(); sendDrive(true); }
  });

  async function sendDrive(force = false) {
    vecTxt.textContent = `X:${state.x} Y:${state.y} Z:${state.z}`;
    const moving = (state.x !== 0 || state.y !== 0 || state.z !== 0);
    const changed = (state.x !== lastSent.x || state.y !== lastSent.y || state.z !== lastSent.z);
    if (!force && !moving && !changed) return;
    if (sending && !force) return;
    sending = true;
    try {
      const res = await fetch(`/api/drive?x=${state.x}&y=${state.y}&z=${state.z}`, { method: 'POST' });
      if (res.ok) {
        lastSent = { ...state };
        connDot.classList.remove('err');
        connTxt.textContent = 'Connected';
      }
    } catch {
      connDot.classList.add('err');
      connTxt.textContent = 'Offline';
    } finally {
      sending = false;
    }
  }

  setInterval(() => sendDrive(false), 80);

  function setServo(ch, angle) {
    const el = document.getElementById('servo' + ch);
    const val = document.getElementById('servo' + ch + 'Val');
    el.value = angle;
    val.innerHTML = angle + '&deg;';
    fetch(`/api/servo?ch=${ch}&angle=${angle}`, { method: 'POST' }).catch(() => {});
  }
  ['0', '1'].forEach(ch => {
    const el = document.getElementById('servo' + ch);
    const val = document.getElementById('servo' + ch + 'Val');
    el.addEventListener('input', () => { val.innerHTML = el.value + '&deg;'; });
    el.addEventListener('change', () => setServo(ch, el.value));
  });

  function setLeds(lHex, rHex) {
    ledL.value = '#' + lHex;
    ledR.value = '#' + rHex;
    fetch(`/api/led?l=${lHex}&r=${rHex}`, { method: 'POST' }).catch(() => {});
  }
  [ledL, ledR].forEach(el => {
    el.addEventListener('change', () => {
      setLeds(ledL.value.slice(1), ledR.value.slice(1));
    });
  });

  const tuneCard = document.getElementById('tuneCard');
  const btnBrake = document.getElementById('btnBrake');
  const btnVcomp = document.getElementById('btnVcomp');
  const tuneDb = document.getElementById('tuneDb');
  const tuneDbVal = document.getElementById('tuneDbVal');
  const tuneSlew = document.getElementById('tuneSlew');
  const tuneSlewVal = document.getElementById('tuneSlewVal');
  const tuneFilt = document.getElementById('tuneFilt');
  const tuneFiltVal = document.getElementById('tuneFiltVal');
  const chgBoostCard = document.getElementById('chgBoostCard');
  const chgBoostBadge = document.getElementById('chgBoostBadge');
  const btnChgBoost = document.getElementById('btnChgBoost');
  const chgBoostHint = document.getElementById('chgBoostHint');
  let chgBoostOn = false;
  const stm32Badge = document.getElementById('stm32Badge');
  const btnFlashBundled = document.getElementById('btnFlashBundled');
  const btnCatchBoot = document.getElementById('btnCatchBoot');
  const btnFlashFile = document.getElementById('btnFlashFile');
  const stm32File = document.getElementById('stm32File');
  const otaFill = document.getElementById('otaFill');
  const otaMsg = document.getElementById('otaMsg');
  let localOtaLock = false;

  let tuneState = { brake: 0, db: 0, slew: 100, vcomp: 0, filt: 4 };
  let tuneBusy = false;

  function renderTuning() {
    btnBrake.textContent = `Active Brake: ${tuneState.brake ? 'ON' : 'OFF'}`;
    btnBrake.classList.toggle('on', !!tuneState.brake);
    btnVcomp.textContent = `Volt Comp: ${tuneState.vcomp ? 'ON' : 'OFF'}`;
    btnVcomp.classList.toggle('on', !!tuneState.vcomp);
    tuneDb.value = tuneState.db;
    tuneDbVal.textContent = `${tuneState.db}%`;
    tuneSlew.value = tuneState.slew;
    tuneSlewVal.textContent = (tuneState.slew >= 100) ? 'Instant' : `${tuneState.slew}%/10ms`;
    tuneFilt.value = tuneState.filt;
    tuneFiltVal.textContent = String(tuneState.filt);
  }

  function sendTuning(params) {
    Object.assign(tuneState, params);
    renderTuning();
    const q = Object.keys(params).map(k => `${k}=${params[k]}`).join('&');
    fetch(`/api/tuning?${q}`, { method: 'POST' }).catch(() => {});
  }

  function toggleBrake() { sendTuning({ brake: tuneState.brake ? 0 : 1 }); }
  function toggleVcomp() { sendTuning({ vcomp: tuneState.vcomp ? 0 : 1 }); }
  function applyTunePreset(brake, db, slew, vcomp, filt) {
    tuneBusy = false;
    sendTuning({ brake, db, slew, vcomp, filt });
  }

  [
    [tuneDb, 'db', v => `${v}%`],
    [tuneSlew, 'slew', v => (v >= 100 ? 'Instant' : `${v}%/10ms`)],
    [tuneFilt, 'filt', v => String(v)]
  ].forEach(([el, key, fmt]) => {
    const lbl = document.getElementById(el.id + 'Val');
    el.addEventListener('pointerdown', () => { tuneBusy = true; });
    el.addEventListener('input', () => {
      tuneBusy = true;
      const v = parseInt(el.value, 10);
      tuneState[key] = v;
      lbl.textContent = fmt(v);
    });
    el.addEventListener('change', () => {
      tuneBusy = false;
      sendTuning({ [key]: parseInt(el.value, 10) });
    });
    el.addEventListener('pointerup', () => { tuneBusy = false; });
    el.addEventListener('pointercancel', () => { tuneBusy = false; });
  });

  let statusBusy = false;
  async function pollStatus() {
    if (statusBusy) return;
    statusBusy = true;
    try {
      const res = await fetch('/api/status');
      if (res.ok) {
        const d = await res.json();
        isBugC = (d.robot === 'BugC2');
        robotTitle.textContent = d.robot;
        document.title = d.robot + ' Control';
        servoCard.classList.toggle('hidden', !d.has_servos);
        ledCard.classList.toggle('hidden', !d.has_leds);
        tuneCard.classList.toggle('hidden', !d.custom_fw);
        if (d.custom_fw && !tuneBusy) {
          tuneState = { brake: d.brake, db: d.db, slew: d.slew, vcomp: d.vcomp, filt: d.filt };
          renderTuning();
        }

        let batTxt = `Bat: ${d.battery}%`;
        if (d.charge) {
          batTxt += (d.charge === 'CHG' ? ' ⚡CHG' : ` ${d.charge}`);
        }
        if (d.base_v > 0) {
          batTxt += ` | Base: ${d.base_v.toFixed(2)}V`;
        } else if (d.current_ma !== 0) {
          batTxt += ` (${d.current_ma >= 0 ? '+' : ''}${d.current_ma}mA)`;
        }
        battEl.textContent = batTxt;

        connDot.classList.remove('err');
        connTxt.textContent = d.turning ? 'Turning...' : 'Connected';

        needle.setAttribute('transform', `rotate(${d.heading} 50 50)`);
        hdgVal.innerHTML = d.heading.toFixed(1) + '&deg;';
        tiltVal.innerHTML = d.tilt.toFixed(1) + '&deg;';
        pitchVal.innerHTML = d.pitch.toFixed(1) + '&deg;';
        rollVal.innerHTML = d.roll.toFixed(1) + '&deg;';

        hhOn = d.hh;
        safeOn = d.safe;
        renderToggles();

        if (d.tripped) {
          safetyMsg.textContent = `SAFETY STOP (${d.reason})`;
          safetyAlert.classList.add('show');
        } else {
          safetyAlert.classList.remove('show');
        }

        const modeMap = {
          app: ['App (0xA3)', 'app'],
          boot: ['Bootloader (0xB0)', 'boot'],
          stock: [`Stock (0x${(d.stm32_sig || 0).toString(16).toUpperCase()})`, 'stock'],
          none: ['Not Found', '']
        };
        const bm = modeMap[d.stm32_mode] || ['Unknown', ''];
        stm32Badge.textContent = bm[0];
        stm32Badge.className = 'badge ' + bm[1];
        if (d.bundled_bytes) {
          btnFlashBundled.textContent = `Flash Bundled (${(d.bundled_bytes / 1024).toFixed(1)}KB)`;
        }
        if (d.ota_busy || !localOtaLock) {
          if (typeof d.ota_pct === 'number') otaFill.style.width = d.ota_pct + '%';
          if (d.ota_msg) otaMsg.textContent = d.ota_msg;
        }
        const lock = !!(d.ota_busy || localOtaLock);
        btnFlashBundled.disabled = lock;
        btnCatchBoot.disabled = lock;
        btnFlashFile.disabled = lock;

        chgBoostCard.classList.toggle('hidden', !d.has_chg_boost);
        if (d.has_chg_boost) {
          chgBoostOn = !!d.chg_boost;
          btnChgBoost.textContent = `Charge Boost (280mA): ${chgBoostOn ? 'ON' : 'OFF'}`;
          btnChgBoost.classList.toggle('on', chgBoostOn);
          chgBoostBadge.textContent = chgBoostOn ? '280 mA Boost' : '100 mA Safe';
          chgBoostBadge.className = 'badge ' + (chgBoostOn ? 'boot' : 'app');
        }
      }
    } catch {
      connDot.classList.add('err');
      connTxt.textContent = 'Offline';
    } finally {
      statusBusy = false;
    }
  }

  async function flashBundledStm32() {
    localOtaLock = true;
    otaFill.style.width = '5%';
    otaMsg.textContent = 'Flashing bundled STM32 firmware over I2C...';
    try {
      const res = await fetch('/api/stm32/flash_bundled', { method: 'POST' });
      const j = await res.json();
      otaFill.style.width = j.ok ? '100%' : '0%';
      otaMsg.textContent = (j.ok ? 'OK: ' : 'Error: ') + j.msg;
    } catch {
      otaMsg.textContent = 'Request error while flashing STM32';
    } finally {
      localOtaLock = false;
      pollStatus();
    }
  }

  async function flashUploadedStm32() {
    const f = stm32File.files && stm32File.files[0];
    if (!f) { otaMsg.textContent = 'Select a stamped STM32 OTA .bin file first'; return; }
    localOtaLock = true;
    otaFill.style.width = '5%';
    otaMsg.textContent = `Uploading ${f.name} (${f.size} B) & flashing...`;
    try {
      const fd = new FormData();
      fd.append('firmware', f, f.name);
      const res = await fetch('/api/stm32/flash', { method: 'POST', body: fd });
      const j = await res.json();
      otaFill.style.width = j.ok ? '100%' : '0%';
      otaMsg.textContent = (j.ok ? 'OK: ' : 'Error: ') + j.msg;
    } catch {
      otaMsg.textContent = 'Upload/flash request failed';
    } finally {
      localOtaLock = false;
      pollStatus();
    }
  }

  async function catchStm32Boot() {
    localOtaLock = true;
    otaFill.style.width = '10%';
    otaMsg.textContent = 'Polling 0x38 for 5s (power-cycle robot base now)...';
    try {
      const res = await fetch('/api/stm32/catch', { method: 'POST' });
      const j = await res.json();
      otaFill.style.width = j.ok ? '100%' : '0%';
      otaMsg.textContent = j.msg;
    } catch {
      otaMsg.textContent = 'Recovery catch request failed';
    } finally {
      localOtaLock = false;
      pollStatus();
    }
  }

  async function toggleChargeBoost() {
    const next = !chgBoostOn;
    try {
      const res = await fetch(`/api/config?chg_boost=${next ? 1 : 0}`, { method: 'POST' });
      const j = await res.json();
      if (!j.ok && j.msg) chgBoostHint.textContent = j.msg;
      else chgBoostHint.textContent = 'Enable only while docked with rear switch ON. Auto-resets to 100 mA on boot or unplug.';
    } catch {
      chgBoostHint.textContent = 'Request failed';
    }
    pollStatus();
  }
  setDriveMode(driveMode);
  pollStatus();
  setInterval(pollStatus, 250);
</script>
</body>
</html>
)rawliteral";
