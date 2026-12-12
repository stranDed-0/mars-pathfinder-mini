#include <WiFi.h>
#include <ESPmDNS.h>
#include <WebServer.h>
#include <Wire.h>
#include <Adafruit_INA219.h>
#include <VL53L0X.h>
#include <math.h>

// ======== Wi-Fi Credentials ========
const char* ssid     = "Phone 333";
const char* password = "huunma12";
const char* camIP    = "10.17.215.8";  // Your ESP32-CAM IP

// ======== Tunables (override with PlatformIO build_flags, e.g. -DRAMP_MS=200) ========
#ifndef ROVER_HOSTNAME
#define ROVER_HOSTNAME "rover"   // mDNS name -> http://rover.local/
#endif
#ifndef RAMP_MS
#define RAMP_MS 300              // ms for a full 0->255 PWM swing; 0 = ramping off
#endif
#ifndef LOW_BAT_V
#define LOW_BAT_V 7.0f           // 2S pack, 3.5 V/cell -> "lowBat" in /telemetry
#endif

// ======== TB6612FNG Pins ========
const int PWMA = 25;
const int AIN1 = 26;
const int AIN2 = 27;

const int PWMB = 14;
const int BIN1 = 32;
const int BIN2 = 33;

// ======== I2C Sensors ========
const uint8_t MPU_ADDR = 0x68;
Adafruit_INA219 ina219;
VL53L0X tof;

bool inaReady = false;
bool tofReady = false;
bool mpuReady = false;

// ======== Safety & State ========
WebServer server(80);
unsigned long lastCmdTime = 0;
unsigned long lastSensorTime = 0;
const unsigned long FAILSAFE_MS = 600;
const uint16_t OBSTACLE_STOP_MM = 180; // Auto-stop forward drive under 18 cm

bool isMoving = false;
bool movingForward = false;
bool autoStopEnabled = true;

// Cached telemetry
float packV = 0, packI = 0, packP = 0;
uint16_t distMM = 0;
float pitchDeg = 0, rollDeg = 0;

// ======== Motor Helpers ========
void setLeft(int dir, int spd) {
  if (dir > 0)      { digitalWrite(AIN1, HIGH); digitalWrite(AIN2, LOW);  }
  else if (dir < 0) { digitalWrite(AIN1, LOW);  digitalWrite(AIN2, HIGH); }
  else              { digitalWrite(AIN1, LOW);  digitalWrite(AIN2, LOW);  }
  analogWrite(PWMA, spd);
}

void setRight(int dir, int spd) {
  if (dir > 0)      { digitalWrite(BIN1, HIGH); digitalWrite(BIN2, LOW);  }
  else if (dir < 0) { digitalWrite(BIN1, LOW);  digitalWrite(BIN2, HIGH); }
  else              { digitalWrite(BIN1, LOW);  digitalWrite(BIN2, LOW);  }
  analogWrite(PWMB, spd);
}

// ======== Soft-start / soft-stop ramp ========
// Operator commands only set a *target*; updateRamp() slews the real PWM toward it, so a
// start, a stop or a reversal never hits the 2S pack as a step load. Values are signed
// (+forward / -reverse), so a reversal ramps down through zero before the direction flips.
// Failsafes (link watchdog, ToF auto-stop) call stopMotors(), which is a HARD stop with
// no ramp - they must stop the rover now, not 300 ms from now.
const unsigned long RAMP_TICK_MS = 5;   // ramp update period
int   tgtL = 0, tgtR = 0;               // commanded speed, -255..255
float outL = 0, outR = 0;               // speed currently driven, -255..255
unsigned long lastRampMs = 0;

static inline int spdOf(float o) { return (int)(fabsf(o) + 0.5f); }
static inline int dirOf(float o) { return spdOf(o) == 0 ? 0 : (o > 0 ? 1 : -1); } // 0 = coast

static float approach(float cur, float tgt, float step) {
  if (fabsf(tgt - cur) <= step) return tgt;
  return cur + (tgt > cur ? step : -step);
}

void stopMotors() {           // HARD stop (failsafes, setup)
  tgtL = tgtR = 0;
  outL = outR = 0;
  setLeft(0, 0);
  setRight(0, 0);
  isMoving = false;
  movingForward = false;
}

void softStop() {             // operator stop (dir=S): ramp down
  tgtL = tgtR = 0;
}

void updateRamp() {
  unsigned long now = millis();
  unsigned long dt = now - lastRampMs;
  if (dt < RAMP_TICK_MS) return;
  lastRampMs = now;
  if (dt > 2 * RAMP_TICK_MS) dt = 2 * RAMP_TICK_MS;   // a loop stall must never turn into a PWM jump

  float step = (RAMP_MS > 0) ? (255.0f * dt / (float)RAMP_MS) : 510.0f;
  outL = approach(outL, (float)tgtL, step);
  outR = approach(outR, (float)tgtR, step);
  setLeft (dirOf(outL), spdOf(outL));
  setRight(dirOf(outR), spdOf(outR));

  isMoving      = (spdOf(outL) != 0 || spdOf(outR) != 0 || tgtL != 0 || tgtR != 0);
  movingForward = (outL > 0 && outR > 0);   // actual motion, so ToF auto-stop also covers ramp-up
}

// ======== MPU6050 Direct I2C Helpers ========
bool initMPU6050() {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x6B); // PWR_MGMT_1
  Wire.write(0x00); // Wake up
  return (Wire.endTransmission() == 0);
}

void readMPU6050() {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B); // ACCEL_XOUT_H
  if (Wire.endTransmission(false) != 0) return;
  if (Wire.requestFrom(MPU_ADDR, (uint8_t)6) != 6) return;

  int16_t ax = (Wire.read() << 8) | Wire.read();
  int16_t ay = (Wire.read() << 8) | Wire.read();
  int16_t az = (Wire.read() << 8) | Wire.read();

  float fx = ax, fy = ay, fz = az;
  rollDeg  = atan2(fy, fz) * 180.0 / PI;
  pitchDeg = atan2(-fx, sqrt(fy * fy + fz * fz)) * 180.0 / PI;
}

// ======== Sensor Polling ========
void updateSensors() {
  if (inaReady) {
    packV = ina219.getBusVoltage_V();
    packI = ina219.getCurrent_mA();
    packP = ina219.getPower_mW();
  }
  if (tofReady) {
    uint16_t d = tof.readRangeContinuousMillimeters();
    if (!tof.timeoutOccurred()) distMM = d;
  }
  if (mpuReady) {
    readMPU6050();
  }

  // Onboard obstacle failsafe (blocks forward drive only; reverse/turn still work)
  if (autoStopEnabled && movingForward && tofReady && distMM > 20 && distMM < OBSTACLE_STOP_MM) {
    stopMotors();
  }
}

// ======== Embedded Teleop Web App ========
const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html>
<head>
<meta name="viewport" content="width=device-width,initial-scale=1,user-scalable=no">
<title>Rover Teleop</title>
<style>
  body { font-family: system-ui, sans-serif; background: #111; color: #eee; text-align: center; margin: 0; padding: 10px; }
  .cam-wrap { max-width: 420px; margin: 0 auto 8px; background: #000; border: 2px solid #333; border-radius: 8px; overflow: hidden; }
  img { width: 100%; display: block; min-height: 170px; background: #000; }
  .grid { display: grid; grid-template-columns: repeat(3, 1fr); gap: 8px; max-width: 420px; margin: 8px auto; }
  .card { background: #1e1e1e; padding: 7px 6px; border-radius: 8px; border: 1px solid #333; }
  .lbl { font-size: 0.72rem; color: #aaa; }
  .val { font-size: 1.05rem; font-weight: bold; color: #4ade80; }
  .warn { color: #f87171 !important; }
  .pad { display: grid; grid-template-columns: repeat(3, 76px); gap: 8px; justify-content: center; margin: 12px auto; }
  button { height: 60px; font-size: 1.15rem; font-weight: bold; border: none; border-radius: 10px; background: #2d2d2d; color: #fff; cursor: pointer; touch-action: none; }
  button:active { background: #2563eb; }
  .stop { background: #dc2626; }
  .ctrl-row { display: flex; justify-content: center; align-items: center; gap: 12px; margin: 8px auto; flex-wrap: wrap; font-size: 0.85rem; }
  input[type=range] { width: 180px; }
  .small { font-size: 0.75rem; color: #999; margin-top: 4px; }
</style>
</head>
<body>
  <h3 style="margin:2px 0 6px;">Rover Teleop Console</h3>
  <div class="cam-wrap">
    <img id="cam" src="http://%CAM_IP%:81/stream" alt="ESP32-CAM Stream">
  </div>
  <div style="margin-bottom:6px;">
    <input id="camIp" value="%CAM_IP%" style="width:115px;padding:4px;background:#222;color:#fff;border:1px solid #444;border-radius:4px;">
    <button onclick="reloadCam()" style="height:26px;font-size:0.78rem;padding:0 10px;">Reload Cam</button>
  </div>

  <div class="grid">
    <div class="card"><div class="lbl">Battery</div><div id="v" class="val">-- V</div></div>
    <div class="card"><div class="lbl">Current</div><div id="i" class="val">-- mA</div></div>
    <div class="card"><div class="lbl">Power</div><div id="p" class="val">-- W</div></div>
    <div class="card"><div class="lbl">ToF Dist</div><div id="d" class="val">-- mm</div></div>
    <div class="card"><div class="lbl">Pitch</div><div id="pi" class="val">-- &deg;</div></div>
    <div class="card"><div class="lbl">Roll</div><div id="ro" class="val">-- &deg;</div></div>
  </div>

  <div class="ctrl-row">
    <div>Speed: <span id="spdVal">180</span>
      <input id="spd" type="range" min="80" max="255" value="180" oninput="document.getElementById('spdVal').innerText=this.value">
    </div>
    <label><input id="as" type="checkbox" checked onchange="toggleAutoStop()"> ToF Auto-Stop (&lt;18cm)</label>
  </div>

  <div class="pad">
    <div></div>
    <button onpointerdown="startDrive('F')" onpointerup="stopDrive()" onpointerleave="stopDrive()">W / &#8593;</button>
    <div></div>
    <button onpointerdown="startDrive('L')" onpointerup="stopDrive()" onpointerleave="stopDrive()">A / &#8592;</button>
    <button class="stop" onclick="stopDrive()">STOP</button>
    <button onpointerdown="startDrive('R')" onpointerup="stopDrive()" onpointerleave="stopDrive()">D / &#8594;</button>
    <div></div>
    <button onpointerdown="startDrive('B')" onpointerup="stopDrive()" onpointerleave="stopDrive()">S / &#8595;</button>
    <div></div>
  </div>
  <div class="small">Keys: W A S D / Arrows &bull; Space = Stop &bull; 600ms link failsafe active</div>

<script>
  var activeDir = null, timer = null;
  var sendCmd = (dir) => {
    var spd = document.getElementById('spd').value;
    fetch(`/cmd?dir=${dir}&spd=${spd}`).catch(()=>{});
  };
  var startDrive = (dir) => {
    if (activeDir === dir) return;
    activeDir = dir;
    sendCmd(dir);
    clearInterval(timer);
    timer = setInterval(() => { if (activeDir) sendCmd(activeDir); }, 250);
  };
  var stopDrive = () => {
    activeDir = null;
    clearInterval(timer);
    sendCmd('S');
  };
  var toggleAutoStop = () => {
    var on = document.getElementById('as').checked ? 1 : 0;
    fetch(`/autostop?en=${on}`).catch(()=>{});
  };
  var reloadCam = () => {
    var ip = document.getElementById('camIp').value.trim();
    document.getElementById('cam').src = `http://${ip}:81/stream?t=${Date.now()}`;
  };
  var keyMap = { w:'F', ArrowUp:'F', s:'B', ArrowDown:'B', a:'L', ArrowLeft:'L', d:'R', ArrowRight:'R' };
  window.addEventListener('keydown', e => {
    if (e.key === ' ') { stopDrive(); return; }
    if (keyMap[e.key] && !e.repeat) startDrive(keyMap[e.key]);
  });
  window.addEventListener('keyup', e => { if (keyMap[e.key]) stopDrive(); });
  window.addEventListener('blur', stopDrive);

  setInterval(() => {
    fetch('/telemetry').then(r => r.json()).then(t => {
      var vEl = document.getElementById('v');
      vEl.innerText = t.v.toFixed(2) + ' V';
      vEl.classList.toggle('warn', t.v > 0.5 && t.v < 6.6);

      document.getElementById('i').innerText = Math.round(t.i) + ' mA';
      document.getElementById('p').innerText = (t.p / 1000).toFixed(2) + ' W';

      var dEl = document.getElementById('d');
      dEl.innerText = (t.d > 2000 || t.d === 0) ? 'Clear' : (t.d + ' mm');
      dEl.classList.toggle('warn', t.d > 20 && t.d < 180);

      document.getElementById('pi').innerText = t.pitch.toFixed(1) + '°';
      document.getElementById('ro').innerText = t.roll.toFixed(1) + '°';
    }).catch(()=>{});
  }, 400);
</script>
</body>
</html>
)rawliteral";

// ======== HTTP Handlers ========
void handleRoot() {
  String page = INDEX_HTML;
  page.replace("%CAM_IP%", camIP);
  server.send(200, "text/html", page);
}

void handleCmd() {
  String dir = server.arg("dir");
  int spd = constrain(server.arg("spd").toInt(), 0, 255);

  if (dir == "F") {
    if (autoStopEnabled && tofReady && distMM > 20 && distMM < OBSTACLE_STOP_MM) {
      stopMotors();                           // obstacle: hard stop, unchanged behaviour
    } else {
      tgtL = spd; tgtR = spd;
    }
  }
  else if (dir == "B") { tgtL = -spd; tgtR = -spd; }
  else if (dir == "L") { tgtL = -spd; tgtR =  spd; }
  else if (dir == "R") { tgtL =  spd; tgtR = -spd; }
  else                 { softStop(); }        // dir=S: ramp down

  if (tgtL != 0 || tgtR != 0) isMoving = true;  // arm the link watchdog right away
  lastCmdTime = millis();
  server.send(200, "text/plain", "OK");
}

void handleAutoStop() {
  autoStopEnabled = (server.arg("en").toInt() == 1);
  server.send(200, "text/plain", autoStopEnabled ? "ON" : "OFF");
}

void handleTelemetry() {
  bool lowBat = inaReady && packV > 0.5f && packV < LOW_BAT_V;  // v~0 = sensor fault, not a low pack
  String json = "{\"v\":" + String(packV, 2) +
                ",\"i\":" + String(packI, 1) +
                ",\"p\":" + String(packP, 1) +
                ",\"d\":" + String(distMM) +
                ",\"pitch\":" + String(pitchDeg, 1) +
                ",\"roll\":" + String(rollDeg, 1) +
                ",\"lowBat\":" + (lowBat ? "true" : "false") + "}";
  server.send(200, "application/json", json);
}

void setup() {
  Serial.begin(115200);

  pinMode(PWMA, OUTPUT); pinMode(AIN1, OUTPUT); pinMode(AIN2, OUTPUT);
  pinMode(PWMB, OUTPUT); pinMode(BIN1, OUTPUT); pinMode(BIN2, OUTPUT);
  stopMotors();

  Wire.begin(21, 22);
  Wire.setClock(100000); // 100 kHz for rock-solid shared I2C

  inaReady = ina219.begin();
  Serial.println(inaReady ? "INA219  : OK (0x40)" : "INA219  : NOT FOUND");

  tof.setTimeout(200);
  tofReady = tof.init();
  if (tofReady) {
    tof.startContinuous(50);
    Serial.println("VL53L0X : OK (0x29)");
  } else {
    Serial.println("VL53L0X : NOT FOUND");
  }

  mpuReady = initMPU6050();
  Serial.println(mpuReady ? "MPU6050 : OK (0x68)" : "MPU6050 : NOT FOUND");

  WiFi.setHostname(ROVER_HOSTNAME);   // DHCP hostname; must be set before begin()
  WiFi.begin(ssid, password);
  Serial.print("Connecting to WiFi");
  while (WiFi.status() != WL_CONNECTED) {
    delay(400);
    Serial.print(".");
  }
  Serial.println("\nRover Teleop Console: http://" + WiFi.localIP().toString());

  if (MDNS.begin(ROVER_HOSTNAME)) {
    MDNS.addService("http", "tcp", 80);
    Serial.println("mDNS    : http://" ROVER_HOSTNAME ".local/");
  } else {
    Serial.println("mDNS    : FAILED (use the IP above)");
  }

  server.on("/", handleRoot);
  server.on("/cmd", handleCmd);
  server.on("/autostop", handleAutoStop);
  server.on("/telemetry", handleTelemetry);
  server.begin();
  lastRampMs = millis();   // fresh ramp clock: first command after boot must ramp, not jump
}

void loop() {
  server.handleClient();
  updateRamp();

  if (millis() - lastSensorTime >= 100) {
    lastSensorTime = millis();
    updateSensors();
  }

  if (isMoving && (millis() - lastCmdTime > FAILSAFE_MS)) {
    stopMotors();
  }
}
