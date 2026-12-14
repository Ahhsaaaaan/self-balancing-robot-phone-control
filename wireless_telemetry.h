#pragma once

#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include "config.h"

struct WirelessSnapshot {
  char     state[16];
  float    angleDeg;
  float    accelAngleDeg;
  float    gyroRateDps;
  float    pidOutput;
  int32_t  leftPwm;
  int32_t  rightPwm;
  int32_t  leftCounts;
  int32_t  rightCounts;
  float    leftRpm;
  float    rightRpm;
  uint32_t loopDtUs;
  uint32_t loopExecUs;
  float    kp;
  float    ki;
  float    kd;
  float    offsetDeg;
  bool     velFbEnabled;
  float    velKp;
  float    velKi;
  float    targetRpm;
  float    targetTurn;
};

static const char DASHBOARD_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,viewport-fit=cover">
<title>Self-Balancing Robot (Phone Tilt)</title>
<style>
  :root{--tap:36px}
  @media (pointer:coarse){:root{--tap:44px}}
  body{font-family:system-ui,-apple-system,sans-serif;background:#0f172a;color:#e2e8f0;margin:0;padding:14px;max-width:720px;margin-inline:auto;overflow-wrap:break-word}
  h2,h3{margin:0 0 10px;display:flex;justify-content:space-between;align-items:center;gap:8px;flex-wrap:wrap;text-wrap:balance}
  h2{font-size:1.2rem}
  h3{font-size:1rem;margin-bottom:8px}
  .badge{padding:4px 10px;border-radius:999px;font-size:.8rem;font-weight:700;background:#334155}
  .BALANCING{background:#16a34a;color:#fff}.FALLEN{background:#ca8a04;color:#fff}
  .STOPPED{background:#dc2626;color:#fff}.IMU_FAULT{background:#991b1b;color:#fff}
  .STANDING_UP{background:#2563eb;color:#fff}
  .grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(140px,1fr));gap:8px;margin-bottom:12px}
  .card,.panel{background:#1e293b;border-radius:10px;padding:10px}
  .panel{padding:12px;margin-bottom:12px}
  .lbl{font-size:.75rem;color:#94a3b8}.val{font-size:1.15rem;font-weight:700;font-variant-numeric:tabular-nums;margin-top:2px}
  .row{display:flex;gap:8px;flex-wrap:wrap;margin-bottom:10px;align-items:center}
  button{border:0;border-radius:8px;padding:10px 14px;min-height:var(--tap);min-width:var(--tap);font-weight:700;cursor:pointer;color:#fff;background:#2563eb;font-size:.9rem}
  button.stop{background:#dc2626;flex:1}button.arm{background:#16a34a;flex:1}
  button.sec{background:#475569}
  button.drive-off{background:#475569;flex:1}
  button.drive-on{background:#16a34a;flex:1}
  .trow{display:grid;grid-template-columns:76px 1fr 70px;gap:8px;align-items:center;margin-bottom:8px}
  input[type=number],input[type=text],input:not([type]){background:#0f172a;color:#f8fafc;border:1px solid #334155;border-radius:6px;padding:7px;min-height:var(--tap);font-size:.95rem;width:100%;box-sizing:border-box}
  label.chk{display:inline-flex;align-items:center;gap:6px;min-height:var(--tap);font-size:.9rem;cursor:pointer;user-select:none}
  .sfield{display:flex;flex-direction:column;gap:3px;min-width:74px;flex:1}
  .sfield label{font-size:.75rem;color:#94a3b8}
  .tilt-box{display:flex;gap:12px;align-items:center;flex-wrap:wrap;margin:8px 0}
  .pad{position:relative;width:124px;height:124px;flex:0 0 124px;background:#0f172a;border:1px solid #334155;border-radius:12px;overflow:hidden}
  .pad-x{position:absolute;left:0;right:0;top:50%;height:1px;background:#334155}
  .pad-y{position:absolute;top:0;bottom:0;left:50%;width:1px;background:#334155}
  .pad-dot{position:absolute;left:50%;top:50%;width:16px;height:16px;border-radius:50%;background:#16a34a;transform:translate(-50%,-50%);box-shadow:0 0 8px rgba(22,163,74,.6)}
  .tilt-stats{flex:1;min-width:170px;display:flex;flex-direction:column;gap:4px;font-size:.82rem;color:#cbd5e1;font-variant-numeric:tabular-nums}
  .help{background:#451a03;border:1px solid #b45309;color:#fde68a;border-radius:8px;padding:10px;font-size:.82rem;line-height:1.4;margin-top:8px;display:none}
  .help code{background:#0f172a;color:#f8fafc;padding:2px 5px;border-radius:4px;overflow-wrap:anywhere}
  .log{font-size:.8rem;color:#94a3b8;min-height:18px}
</style>
</head>
<body>
<h2>Self-Balancing Robot <span id="st" class="badge">--</span></h2>

<div class="row">
  <button class="stop" onclick="emergencyStop()">STOP (s)</button>
  <button class="arm" onclick="sendCmd('r')">ARM (r)</button>
  <button onclick="sendCmd('u')">Stand Up (u)</button>
  <button class="sec" onclick="sendCmd('c')">Calibrate (c)</button>
  <button class="sec" onclick="sendCmd('z')">Zero Enc (z)</button>
</div>

<div class="panel">
  <h3>Phone Tilt Drive <span id="tiltBadge" class="badge">OFF</span></h3>
  <div class="row">
    <button id="tiltBtn" class="drive-off" onclick="toggleTiltDrive()">Tilt Drive: OFF</button>
    <button class="sec" onclick="calibrateRest()">Calibrate Rest</button>
  </div>
  <div class="row">
    <div class="sfield"><label for="maxRpm">Max RPM</label><input id="maxRpm" type="number" value="60" min="10" max="150" step="5"></div>
    <div class="sfield"><label for="maxTurn">Max Turn</label><input id="maxTurn" type="number" value="180" min="40" max="280" step="10"></div>
    <div class="sfield"><label for="deadPitch">Pitch Dead (&deg;)</label><input id="deadPitch" type="number" value="4" min="1" max="15" step="1"></div>
    <div class="sfield"><label for="deadRoll">Roll Dead (&deg;)</label><input id="deadRoll" type="number" value="6" min="1" max="20" step="1"></div>
  </div>
  <div class="row">
    <label class="chk"><input id="invPitch" type="checkbox"> Invert Pitch</label>
    <label class="chk"><input id="invRoll" type="checkbox"> Invert Roll</label>
  </div>
  <div class="tilt-box">
    <div class="pad" aria-label="2D phone tilt joystick gauge">
      <div class="pad-x"></div>
      <div class="pad-y"></div>
      <div id="padDot" class="pad-dot"></div>
    </div>
    <div class="tilt-stats">
      <div id="tiltPitch">Pitch: -- | Rest: --</div>
      <div id="tiltRoll">Roll: -- | Rest: --</div>
      <div id="tiltCmd">Cmd: 0.0 RPM | Turn: 0 PWM</div>
    </div>
  </div>
  <div id="sensorHelp" class="help">
    <strong>Android Chrome blocked phone motion sensors on HTTP.</strong><br>
    1. Open <code>chrome://flags/#unsafely-treat-insecure-origin-as-secure</code> in Chrome.<br>
    2. Paste <code>http://192.168.4.1</code> into the text box, set to <b>Enabled</b>, and tap <b>Relaunch</b>.<br>
    <div class="row" style="margin-top:8px;margin-bottom:0">
      <button class="sec" onclick="copyText('chrome://flags/#unsafely-treat-insecure-origin-as-secure')">Copy Flags URL</button>
      <button class="sec" onclick="copyText('http://192.168.4.1')">Copy Origin</button>
    </div>
  </div>
</div>

<div class="grid">
  <div class="card"><div class="lbl">Angle / Accel</div><div class="val" id="ang">--</div></div>
  <div class="card"><div class="lbl">Gyro (deg/s)</div><div class="val" id="gyr">--</div></div>
  <div class="card"><div class="lbl">PID Output</div><div class="val" id="pid">--</div></div>
  <div class="card"><div class="lbl">PWM (L, R)</div><div class="val" id="pwm">--</div></div>
  <div class="card"><div class="lbl">RPM (L, R)</div><div class="val" id="rpm">--</div></div>
  <div class="card"><div class="lbl">Target RPM / Turn</div><div class="val" id="trpm">0.0 / 0</div></div>
  <div class="card"><div class="lbl">Enc (L, R)</div><div class="val" id="enc">--</div></div>
  <div class="card"><div class="lbl">Loop dt / exec</div><div class="val" id="dt">--</div></div>
  <div class="card"><div class="lbl">Velocity FB</div><div class="val" id="vfb">--</div></div>
</div>

<div class="panel">
  <div class="trow"><label for="kp">Kp</label><input id="kp" type="number" step="1"><button onclick="setGain('p','kp')">Set</button></div>
  <div class="trow"><label for="ki">Ki</label><input id="ki" type="number" step="5"><button onclick="setGain('i','ki')">Set</button></div>
  <div class="trow"><label for="kd">Kd</label><input id="kd" type="number" step="0.1"><button onclick="setGain('d','kd')">Set</button></div>
  <div class="trow"><label for="off">Offset</label><input id="off" type="number" step="0.1"><button onclick="setGain('o','off')">Set</button></div>
  <div class="trow"><label for="vkp">Vel Kp</label><input id="vkp" type="number" step="0.005"><button onclick="setGain('vp','vkp')">Set</button></div>
  <div class="trow"><label for="vki">Vel Ki</label><input id="vki" type="number" step="0.005"><button onclick="setGain('vi','vki')">Set</button></div>
  <div class="row" style="margin-bottom:0">
    <button class="sec" onclick="sendCmd('v1')">VelFB ON (v1)</button>
    <button class="sec" onclick="sendCmd('v0')">VelFB OFF (v0)</button>
  </div>
</div>

<div class="row">
  <input id="raw" placeholder="Raw command e.g. p115, vp0.07, m40, y150" onkeydown="if(event.key==='Enter')sendRaw()">
  <button onclick="sendRaw()">Send</button>
</div>
<div class="log" id="msg">Connecting...</div>

<script>
let synced = false;
let pollBusy = false;
let driveBusy = false;
let lastVfb = 1;

// Phone tilt control state
let sensorListening = false;
let sensorAlive = false;
let sensorTimer = null;
let rawPitchDeg = null;
let rawRollDeg = null;
let restPitchDeg = null;
let restRollDeg = null;
let calibrateNext = false;
let tiltActive = false;
let cmdRpm = 0;
let cmdTurn = 0;

function wrap180(a){
  return ((a + 540) % 360) - 180;
}

function applyAxis(deltaDeg, dead, maxTilt, maxOut){
  if(deltaDeg === null) return 0;
  const absD = Math.abs(deltaDeg);
  if(absD <= dead) return 0;
  const frac = Math.min(1, (absD - dead) / Math.max(4, maxTilt - dead));
  return (deltaDeg > 0 ? 1 : -1) * frac * maxOut;
}

function updateTiltUI(dPitch, dRoll){
  const maxRpm = Math.max(10, Math.min(150, parseFloat(document.getElementById('maxRpm').value) || 60));
  const maxTurn = Math.max(40, Math.min(280, parseFloat(document.getElementById('maxTurn').value) || 180));
  const deadP = Math.max(1, Math.min(15, parseFloat(document.getElementById('deadPitch').value) || 4));
  const deadR = Math.max(1, Math.min(20, parseFloat(document.getElementById('deadRoll').value) || 6));

  cmdRpm  = applyAxis(dPitch, deadP, Math.max(deadP + 8, 30), maxRpm);
  cmdTurn = applyAxis(dRoll,  deadR, Math.max(deadR + 8, 35), maxTurn);

  const dot = document.getElementById('padDot');
  const xPct = 50 + (cmdTurn / maxTurn) * 44;
  const yPct = 50 - (cmdRpm / maxRpm) * 44;
  dot.style.left = xPct.toFixed(1) + '%';
  dot.style.top = yPct.toFixed(1) + '%';
  dot.style.background = (cmdRpm === 0 && cmdTurn === 0) ? '#64748b' : (cmdRpm >= 0 ? '#16a34a' : '#ca8a04');

  const pTxt = rawPitchDeg !== null ? rawPitchDeg.toFixed(1) + '\u00B0' : '--';
  const rpTxt = restPitchDeg !== null ? restPitchDeg.toFixed(1) + '\u00B0' : '--';
  const rTxt = rawRollDeg !== null ? rawRollDeg.toFixed(1) + '\u00B0' : '--';
  const rrTxt = restRollDeg !== null ? restRollDeg.toFixed(1) + '\u00B0' : '--';
  const dpTxt = dPitch !== null ? (dPitch >= 0 ? '+' : '') + dPitch.toFixed(1) + '\u00B0' : '--';
  const drTxt = dRoll !== null ? (dRoll >= 0 ? '+' : '') + dRoll.toFixed(1) + '\u00B0' : '--';

  document.getElementById('tiltPitch').textContent = 'Pitch: ' + pTxt + ' (Rest ' + rpTxt + ', \u0394 ' + dpTxt + ')';
  document.getElementById('tiltRoll').textContent  = 'Roll:  ' + rTxt + ' (Rest ' + rrTxt + ', \u0394 ' + drTxt + ')';
  document.getElementById('tiltCmd').textContent   = 'Cmd: ' + cmdRpm.toFixed(1) + ' RPM | Turn: ' + Math.round(cmdTurn) + ' PWM';
}

function onPhoneOrientation(pitchDeg, rollDeg){
  if(typeof pitchDeg !== 'number' || Number.isNaN(pitchDeg)) return;
  if(typeof rollDeg !== 'number' || Number.isNaN(rollDeg)) rollDeg = 0;

  sensorAlive = true;
  document.getElementById('sensorHelp').style.display = 'none';
  rawPitchDeg = pitchDeg;
  rawRollDeg = rollDeg;

  if(calibrateNext || restPitchDeg === null || restRollDeg === null){
    restPitchDeg = pitchDeg;
    restRollDeg = rollDeg;
    calibrateNext = false;
    document.getElementById('msg').textContent =
      'Rest calibrated: Pitch ' + restPitchDeg.toFixed(1) + '\u00B0, Roll ' + restRollDeg.toFixed(1) + '\u00B0';
  }

  let dPitch = wrap180(restPitchDeg - rawPitchDeg);
  let dRoll  = wrap180(rawRollDeg - restRollDeg);
  if(document.getElementById('invPitch').checked) dPitch = -dPitch;
  if(document.getElementById('invRoll').checked)  dRoll  = -dRoll;
  updateTiltUI(dPitch, dRoll);
}

function handleOrientation(e){
  if(typeof e.beta === 'number' && !Number.isNaN(e.beta)){
    const g = (typeof e.gamma === 'number' && !Number.isNaN(e.gamma)) ? e.gamma : 0;
    onPhoneOrientation(e.beta, g);
  }
}

function handleMotion(e){
  if(sensorAlive && rawPitchDeg !== null) return;
  const g = e.accelerationIncludingGravity;
  if(g && typeof g.y === 'number' && typeof g.z === 'number'){
    const pitch = Math.atan2(g.y, g.z) * (180 / Math.PI);
    const roll  = (typeof g.x === 'number') ? Math.atan2(-g.x, g.z) * (180 / Math.PI) : 0;
    onPhoneOrientation(pitch, roll);
  }
}

function ensureSensors(){
  if(!sensorListening){
    sensorListening = true;
    window.addEventListener('deviceorientation', handleOrientation, true);
    window.addEventListener('devicemotion', handleMotion, true);
  }
  clearTimeout(sensorTimer);
  sensorTimer = setTimeout(() => {
    if(!sensorAlive){
      document.getElementById('sensorHelp').style.display = 'block';
      document.getElementById('tiltBadge').textContent = 'NO SENSOR';
      document.getElementById('tiltBadge').className = 'badge FALLEN';
    }
  }, 1200);
}

function calibrateRest(){
  ensureSensors();
  if(rawPitchDeg !== null && rawRollDeg !== null){
    restPitchDeg = rawPitchDeg;
    restRollDeg = rawRollDeg;
    calibrateNext = false;
    updateTiltUI(0, 0);
    if(tiltActive) sendDrive(0, 0, false);
    document.getElementById('msg').textContent =
      'Rest calibrated: Pitch ' + restPitchDeg.toFixed(1) + '\u00B0, Roll ' + restRollDeg.toFixed(1) + '\u00B0';
  } else {
    calibrateNext = true;
    document.getElementById('msg').textContent = 'Waiting for phone sensor sample to calibrate...';
  }
}

function setTiltActive(on){
  tiltActive = on;
  const btn = document.getElementById('tiltBtn');
  const bdg = document.getElementById('tiltBadge');
  if(on){
    btn.textContent = 'Tilt Drive: ON';
    btn.className = 'drive-on';
    bdg.textContent = 'ACTIVE';
    bdg.className = 'badge BALANCING';
  } else {
    btn.textContent = 'Tilt Drive: OFF';
    btn.className = 'drive-off';
    bdg.textContent = sensorAlive ? 'OFF' : (sensorListening ? 'WAITING' : 'OFF');
    bdg.className = 'badge';
  }
}

function toggleTiltDrive(){
  if(!tiltActive){
    ensureSensors();
    if(rawPitchDeg !== null && (restPitchDeg === null || restRollDeg === null)){
      restPitchDeg = rawPitchDeg;
      restRollDeg = rawRollDeg;
    } else if(restPitchDeg === null || restRollDeg === null){
      calibrateNext = true;
    }
    if(!lastVfb) sendCmd('v1');
    setTiltActive(true);
  } else {
    stopTiltDrive(true);
  }
}

function stopTiltDrive(sendZero){
  setTiltActive(false);
  if(sendZero) sendDrive(0, 0, true);
}

async function sendDrive(rpm, turn, keepalive){
  if(driveBusy && !keepalive) return;
  driveBusy = true;
  try{
    await fetch('/api/drive?v=' + encodeURIComponent(rpm.toFixed(1)) + '&t=' + encodeURIComponent(turn.toFixed(0)), { keepalive: !!keepalive });
  }catch(e){}
  finally{ driveBusy = false; }
}

function emergencyStop(){
  stopTiltDrive(true);
  sendCmd('s');
}

function copyText(txt){
  if(navigator.clipboard && navigator.clipboard.writeText){
    navigator.clipboard.writeText(txt).then(()=>{
      document.getElementById('msg').textContent = 'Copied: ' + txt;
    }).catch(()=>{ prompt('Copy:', txt); });
  } else {
    prompt('Copy:', txt);
  }
}

async function sendCmd(c){
  try{
    const r = await fetch('/api/cmd?c='+encodeURIComponent(c));
    document.getElementById('msg').textContent = 'Sent: '+c+' ('+await r.text()+')';
  }catch(e){ document.getElementById('msg').textContent='Send failed'; }
}
function setGain(prefix, id){
  const v = document.getElementById(id).value;
  if(v !== '') sendCmd(prefix + v);
}
function sendRaw(){
  const el = document.getElementById('raw');
  if(el.value.trim()){ sendCmd(el.value.trim()); el.value=''; }
}
async function poll(){
  if(pollBusy) return;
  pollBusy = true;
  try{
    const r = await fetch('/api/status');
    const d = await r.json();
    const st = document.getElementById('st');
    st.textContent = d.state;
    st.className = 'badge ' + d.state;
    document.getElementById('ang').textContent = d.ang.toFixed(2)+' / '+d.acc.toFixed(2);
    document.getElementById('gyr').textContent = d.gyr.toFixed(2);
    document.getElementById('pid').textContent = d.pid.toFixed(1);
    document.getElementById('pwm').textContent = d.lpwm+', '+d.rpwm;
    document.getElementById('rpm').textContent = d.lrpm.toFixed(1)+', '+d.rrpm.toFixed(1);
    document.getElementById('trpm').textContent = (d.trpm || 0).toFixed(1)+' / '+Math.round(d.turn || 0);
    document.getElementById('enc').textContent = d.lcnt+', '+d.rcnt;
    document.getElementById('dt').textContent  = d.dt+' / '+d.exec+' us';
    lastVfb = d.vfb;
    document.getElementById('vfb').textContent = d.vfb ? 'ON' : 'OFF';
    if(!synced){
      document.getElementById('kp').value = d.kp;
      document.getElementById('ki').value = d.ki;
      document.getElementById('kd').value = d.kd;
      document.getElementById('off').value = d.off;
      document.getElementById('vkp').value = d.vkp;
      document.getElementById('vki').value = d.vki;
      synced = true;
    }
  }catch(e){}
  finally{ pollBusy = false; }
}

document.addEventListener('visibilitychange', () => {
  if(document.hidden && tiltActive) stopTiltDrive(true);
});
window.addEventListener('pagehide', () => {
  if(tiltActive) stopTiltDrive(true);
});

setInterval(() => {
  if(tiltActive && restPitchDeg !== null && restRollDeg !== null){
    sendDrive(cmdRpm, cmdTurn, false);
  }
}, 80);

ensureSensors();
setInterval(poll, 150);
poll();
</script>
</body>
</html>
)rawliteral";

class WirelessDashboard {
public:
  void begin() {
    if (!WIFI_AP_ENABLED) return;
    xTaskCreatePinnedToCore(
      taskEntry,
      "WiFiDash",
      6144,
      this,
      1,
      &_taskHandle,
      0  // Core 0 keeps Wi-Fi off Core 1's 200 Hz control loop
    );
  }

  void updateSnapshot(const char* stateStr,
                      float angleDeg,
                      float accelAngleDeg,
                      float gyroRateDps,
                      float pidOutput,
                      int32_t leftPwm,
                      int32_t rightPwm,
                      int32_t leftCounts,
                      int32_t rightCounts,
                      float leftRpm,
                      float rightRpm,
                      uint32_t loopDtUs,
                      uint32_t loopExecUs,
                      float kp,
                      float ki,
                      float kd,
                      float offsetDeg,
                      bool velFbEnabled,
                      float velKp,
                      float velKi,
                      float targetRpm,
                      float targetTurn) {
    if (!WIFI_AP_ENABLED) return;
    portENTER_CRITICAL(&_mux);
    snprintf(_snap.state, sizeof(_snap.state), "%s", stateStr);
    _snap.angleDeg      = angleDeg;
    _snap.accelAngleDeg = accelAngleDeg;
    _snap.gyroRateDps   = gyroRateDps;
    _snap.pidOutput     = pidOutput;
    _snap.leftPwm       = leftPwm;
    _snap.rightPwm      = rightPwm;
    _snap.leftCounts    = leftCounts;
    _snap.rightCounts   = rightCounts;
    _snap.leftRpm       = leftRpm;
    _snap.rightRpm      = rightRpm;
    _snap.loopDtUs      = loopDtUs;
    _snap.loopExecUs    = loopExecUs;
    _snap.kp            = kp;
    _snap.ki            = ki;
    _snap.kd            = kd;
    _snap.offsetDeg     = offsetDeg;
    _snap.velFbEnabled  = velFbEnabled;
    _snap.velKp         = velKp;
    _snap.velKi         = velKi;
    _snap.targetRpm     = targetRpm;
    _snap.targetTurn    = targetTurn;
    portEXIT_CRITICAL(&_mux);
  }

  bool popCommand(char* outBuf, size_t maxLen) {
    if (!WIFI_AP_ENABLED || !_hasPendingCmd) return false;
    portENTER_CRITICAL(&_mux);
    bool popped = false;
    if (_hasPendingCmd) {
      snprintf(outBuf, maxLen, "%s", _pendingCmd);
      _hasPendingCmd = false;
      popped = true;
    }
    portEXIT_CRITICAL(&_mux);
    return popped;
  }

  bool popDriveCommand(float& outRpm, float& outTurn) {
    if (!WIFI_AP_ENABLED || !_hasPendingDrive) return false;
    portENTER_CRITICAL(&_mux);
    bool popped = false;
    if (_hasPendingDrive) {
      outRpm = _pendingDriveRpm;
      outTurn = _pendingTurnPwm;
      _hasPendingDrive = false;
      popped = true;
    }
    portEXIT_CRITICAL(&_mux);
    return popped;
  }

private:
  WebServer        _server{80};
  portMUX_TYPE     _mux = portMUX_INITIALIZER_UNLOCKED;
  WirelessSnapshot _snap = {};
  char             _pendingCmd[48] = {};
  volatile bool    _hasPendingCmd = false;
  float            _pendingDriveRpm = 0.0f;
  float            _pendingTurnPwm = 0.0f;
  volatile bool    _hasPendingDrive = false;
  TaskHandle_t     _taskHandle = nullptr;

  static void taskEntry(void* arg) {
    static_cast<WirelessDashboard*>(arg)->runTask();
  }

  void runTask() {
    WiFi.mode(WIFI_AP);
    WiFi.softAP(WIFI_AP_SSID, WIFI_AP_PASSWORD);
    WiFi.setSleep(false);
    WiFi.setTxPower(WIFI_POWER_5dBm);  // Lower peak TX current for 2-3 m range

    Serial.printf("[WIFI] AP '%s' started. Connect & open http://%s\n",
                  WIFI_AP_SSID,
                  WiFi.softAPIP().toString().c_str());

    _server.on("/", HTTP_GET, [this]() {
      _server.send_P(200, "text/html", DASHBOARD_HTML);
    });

    _server.on("/api/status", HTTP_GET, [this]() {
      WirelessSnapshot s;
      portENTER_CRITICAL(&_mux);
      s = _snap;
      portEXIT_CRITICAL(&_mux);

      char json[460];
      snprintf(json, sizeof(json),
        "{\"state\":\"%s\",\"ang\":%.2f,\"acc\":%.2f,\"gyr\":%.2f,"
        "\"pid\":%.1f,\"lpwm\":%ld,\"rpwm\":%ld,\"lcnt\":%ld,\"rcnt\":%ld,"
        "\"lrpm\":%.1f,\"rrpm\":%.1f,\"dt\":%lu,\"exec\":%lu,"
        "\"kp\":%.2f,\"ki\":%.2f,\"kd\":%.2f,\"off\":%.2f,\"vfb\":%d,"
        "\"vkp\":%.3f,\"vki\":%.3f,\"trpm\":%.1f,\"turn\":%.0f}",
        s.state, s.angleDeg, s.accelAngleDeg, s.gyroRateDps,
        s.pidOutput, (long)s.leftPwm, (long)s.rightPwm,
        (long)s.leftCounts, (long)s.rightCounts,
        s.leftRpm, s.rightRpm,
        (unsigned long)s.loopDtUs, (unsigned long)s.loopExecUs,
        s.kp, s.ki, s.kd, s.offsetDeg, s.velFbEnabled ? 1 : 0,
        s.velKp, s.velKi, s.targetRpm, s.targetTurn);
      _server.send(200, "application/json", json);
    });

    _server.on("/api/drive", HTTP_GET, [this]() {
      if (!_server.hasArg("v") && !_server.hasArg("t")) {
        _server.send(400, "text/plain", "missing v or t");
        return;
      }
      float rpm  = _server.hasArg("v") ? _server.arg("v").toFloat() : 0.0f;
      float turn = _server.hasArg("t") ? _server.arg("t").toFloat() : 0.0f;
      portENTER_CRITICAL(&_mux);
      _pendingDriveRpm = rpm;
      _pendingTurnPwm  = turn;
      _hasPendingDrive = true;
      portEXIT_CRITICAL(&_mux);
      _server.send(200, "text/plain", "OK");
    });

    _server.on("/api/cmd", HTTP_GET, [this]() {
      if (!_server.hasArg("c")) {
        _server.send(400, "text/plain", "missing c");
        return;
      }
      String c = _server.arg("c");
      c.trim();
      if (c.length() == 0) {
        _server.send(400, "text/plain", "empty");
        return;
      }

      bool queued = false;
      portENTER_CRITICAL(&_mux);
      if (!_hasPendingCmd) {
        snprintf(_pendingCmd, sizeof(_pendingCmd), "%s", c.c_str());
        _hasPendingCmd = true;
        queued = true;
      }
      portEXIT_CRITICAL(&_mux);

      _server.send(queued ? 200 : 503, "text/plain", queued ? "OK" : "BUSY");
    });

    _server.begin();

    for (;;) {
      _server.handleClient();
      vTaskDelay(pdMS_TO_TICKS(5));
    }
  }
};
