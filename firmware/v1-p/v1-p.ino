#include <WiFi.h>
#include <WebServer.h>
#include <Wire.h>
#include <Adafruit_INA219.h>
#include <VL53L0X.h>
#include <math.h>

// ======== Wi-Fi Credentials ========
const char* ssid     = "Phone 333";
const char* password = "huunma12";
const char* camIP    = "10.17.215.8";  // Your ESP32-CAM IP

// ======== TB6612FNG Pins ========
const int PWMA = 25;
const int AIN1 = 26;
const int AIN2 = 27;

const int PWMB = 14;
const int BIN1 = 32;
const int BIN2 = 33;

// ======== I2C Sensors ========
// MPU address will be auto-detected (0x68 or 0x69)
uint8_t MPU_ADDR = 0x68;  // Default, will be updated by initMPU6050()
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

void stopMotors() {
  setLeft(0, 0);
  setRight(0, 0);
  isMoving = false;
  movingForward = false;
}

// ======== MPU6050/MPU6500 Direct I2C Helpers ========
bool initMPU6050() {
  // Auto-detect MPU address (0x68 or 0x69)
  const uint8_t possibleAddrs[] = {0x68, 0x69};
  uint8_t foundAddr = 0;
  uint8_t whoami = 0;
  
  for (uint8_t addr : possibleAddrs) {
    Wire.beginTransmission(addr);
    Wire.write(0x75); // WHO_AM_I
    if (Wire.endTransmission(false) != 0) continue;
    if (Wire.requestFrom(addr, (uint8_t)1) != 1) continue;
    whoami = Wire.read();
    if (whoami == 0x68 || whoami == 0x70) {
      foundAddr = addr;
      break;
    }
  }
  
  if (!foundAddr) {
    Serial.println("MPU: NOT FOUND at 0x68 or 0x69");
    return false;
  }
  
  MPU_ADDR = foundAddr;
  Serial.printf("MPU detected: %s (WHO_AM_I=0x%02X @ 0x%02X)\n", whoami == 0x70 ? "MPU6500" : "MPU6050", whoami, MPU_ADDR);

  // Wake up
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x6B); // PWR_MGMT_1
  Wire.write(0x00); // Clear sleep mode
  if (Wire.endTransmission() != 0) return false;
  delay(100); // Wait for oscillator to stabilize

  // Configure sample rate divider (1kHz / (1+9) = 100Hz)
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x19); // SMPLRT_DIV
  Wire.write(0x09);
  if (Wire.endTransmission() != 0) return false;

  // Configure DLPF (Digital Low Pass Filter) - 44Hz bandwidth, 4.9ms delay
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x1A); // CONFIG
  Wire.write(0x03);
  if (Wire.endTransmission() != 0) return false;

  // Configure accelerometer range to ±8g
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x1C); // ACCEL_CONFIG
  Wire.write(0x10); // AFS_SEL = 2 (±8g)
  if (Wire.endTransmission() != 0) return false;

  // Configure gyro range to ±500°/s (not used but good practice)
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x1B); // GYRO_CONFIG
  Wire.write(0x08); // FS_SEL = 1 (±500°/s)
  if (Wire.endTransmission() != 0) return false;

  // Enable interrupt on data ready (optional, not used here)
  // Wire.beginTransmission(MPU_ADDR);
  // Wire.write(0x38); // INT_ENABLE
  // Wire.write(0x01);
  // Wire.endTransmission();

  Serial.println("MPU6050 configured: 100Hz, ±8g, DLPF 44Hz");
  return true;
}

void readMPU6050() {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B); // ACCEL_XOUT_H
  if (Wire.endTransmission(false) != 0) {
    mpuReady = false;
    return;
  }
  if (Wire.requestFrom(MPU_ADDR, (uint8_t)6) != 6) {
    mpuReady = false;
    return;
  }

  int16_t ax = (Wire.read() << 8) | Wire.read();
  int16_t ay = (Wire.read() << 8) | Wire.read();
  int16_t az = (Wire.read() << 8) | Wire.read();

  float fx = ax, fy = ay, fz = az;
  // Accel sensitivity at ±8g = 4096 LSB/g
  fx /= 4096.0; fy /= 4096.0; fz /= 4096.0;

  rollDeg  = atan2(fy, fz) * 180.0 / PI;
  pitchDeg = atan2(-fx, sqrt(fy * fy + fz * fz)) * 180.0 / PI;
}

// ======== Sensor Polling ========
void updateSensors() {
  if (inaReady) {
    packV = ina219.getBusVoltage_V();
    packI = ina219.getCurrent_mA();
    packP = ina219.getPower_mW();
  } else {
    // Try to re-initialize INA219 periodically
    static uint32_t lastInaRetry = 0;
    if (millis() - lastInaRetry > 5000) {
      lastInaRetry = millis();
      inaReady = ina219.begin();
      if (inaReady) Serial.println("INA219  : Recovered (0x40)");
    }
  }

  if (tofReady) {
    uint16_t d = tof.readRangeContinuousMillimeters();
    if (!tof.timeoutOccurred()) {
      distMM = d;
    } else {
      // Sensor timeout - mark as not ready, will retry
      tofReady = false;
      Serial.println("VL53L0X : Timeout - marking offline");
    }
  } else {
    // Try to re-initialize VL53L0X periodically
    static uint32_t lastTofRetry = 0;
    if (millis() - lastTofRetry > 10000) {
      lastTofRetry = millis();
      tof.setTimeout(500);
      tof.setSignalRateLimit(0.1);
      tofReady = tof.init();
      if (tofReady) {
        tof.startContinuous(50);
        Serial.println("VL53L0X : Recovered (0x29)");
      }
    }
  }

  if (mpuReady) {
    readMPU6050();
    // Verify MPU6050 still responding
    static uint32_t lastMpuCheck = 0;
    if (millis() - lastMpuCheck > 5000) {
      lastMpuCheck = millis();
      Wire.beginTransmission(MPU_ADDR);
      Wire.write(0x75); // WHO_AM_I
      uint8_t whoami = 0;
      Wire.beginTransmission(MPU_ADDR);
      Wire.write(0x75); // WHO_AM_I
      if (Wire.endTransmission(false) == 0 && Wire.requestFrom(MPU_ADDR, (uint8_t)1) == 1) {
        whoami = Wire.read();
      }
      if (whoami != 0x68 && whoami != 0x70) {
        mpuReady = false;
        Serial.println("MPU6050 : Lost communication");
      }
    }
  } else {
    // Try to re-initialize MPU6050 periodically
    static uint32_t lastMpuRetry = 0;
    if (millis() - lastMpuRetry > 10000) {
      lastMpuRetry = millis();
      mpuReady = initMPU6050();
      if (mpuReady) Serial.println("MPU : Recovered");
    }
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
void addCORS() {
  server.sendHeader("Access-Control-Allow-Origin", "*");
  server.sendHeader("Access-Control-Allow-Methods", "GET, POST, OPTIONS");
  server.sendHeader("Access-Control-Allow-Headers", "Content-Type");
}

void handleRoot() {
  String page = INDEX_HTML;
  page.replace("%CAM_IP%", camIP);
  addCORS();
  server.send(200, "text/html", page);
}

void handleCmd() {
  String dir = server.arg("dir");
  int spd = constrain(server.arg("spd").toInt(), 0, 255);

  if (dir == "F") {
    if (autoStopEnabled && tofReady && distMM > 20 && distMM < OBSTACLE_STOP_MM) {
      stopMotors();
    } else {
      setLeft(1, spd); setRight(1, spd);
      isMoving = true; movingForward = true;
    }
  }
  else if (dir == "B") { setLeft(-1, spd); setRight(-1, spd); isMoving = true; movingForward = false; }
  else if (dir == "L") { setLeft(-1, spd); setRight( 1, spd); isMoving = true; movingForward = false; }
  else if (dir == "R") { setLeft( 1, spd); setRight(-1, spd); isMoving = true; movingForward = false; }
  else                 { stopMotors(); }

  lastCmdTime = millis();
  addCORS();
  server.send(200, "text/plain", "OK");
}

void handleAutoStop() {
  autoStopEnabled = (server.arg("en").toInt() == 1);
  addCORS();
  server.send(200, "text/plain", autoStopEnabled ? "ON" : "OFF");
}

void handleTelemetry() {
  bool lowBat = (packV > 0.5 && packV < 7.0); // 2S Li-ion: 7.0V = ~3.5V/cell warning
  String json = "{\"v\":" + String(packV, 2) +
                ",\"i\":" + String(packI, 1) +
                ",\"p\":" + String(packP, 1) +
                ",\"d\":" + String(distMM) +
                ",\"pitch\":" + String(pitchDeg, 1) +
                ",\"roll\":" + String(rollDeg, 1) +
                ",\"lowBat\":" + String(lowBat ? "true" : "false") + "}";
  addCORS();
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

  // VL53L0X initialization with diagnostics
  tof.setTimeout(500);
  tof.setSignalRateLimit(0.1);
  tof.setVcselPulsePeriod(VL53L0X::VcselPeriodPreRange, 18);
  tof.setVcselPulsePeriod(VL53L0X::VcselPeriodFinalRange, 14);
  tofReady = tof.init();
  if (tofReady) {
    tof.startContinuous(50);
    Serial.println("VL53L0X : OK (0x29) - continuous 50ms");
  } else {
    Serial.println("VL53L0X : NOT FOUND - check wiring/address");
    // Try to detect if device responds at all
    Wire.beginTransmission(0x29);
    uint8_t err = Wire.endTransmission();
    Serial.printf("VL53L0X I2C ping: %s (err=%d)\n", err == 0 ? "ACK" : "NACK", err);
  }

  mpuReady = initMPU6050();
  Serial.println(mpuReady ? "MPU : OK - configured" : "MPU : NOT FOUND - check wiring/address");
  if (!mpuReady) {
    Wire.beginTransmission(MPU_ADDR);
    uint8_t err = Wire.endTransmission();
    Serial.printf("MPU I2C ping @ 0x%02X: %s (err=%d)\n", MPU_ADDR, err == 0 ? "ACK" : "NACK", err);
  }

  WiFi.begin(ssid, password);
  Serial.print("Connecting to WiFi");
  while (WiFi.status() != WL_CONNECTED) {
    delay(400);
    Serial.print(".");
  }
  Serial.println("\nRover Teleop Console: http://" + WiFi.localIP().toString());

  server.on("/", handleRoot);
  server.on("/cmd", handleCmd);
  server.on("/autostop", handleAutoStop);
  server.on("/telemetry", handleTelemetry);
  server.on("/cmd", HTTP_OPTIONS, []() { addCORS(); server.send(204); });
  server.on("/autostop", HTTP_OPTIONS, []() { addCORS(); server.send(204); });
  server.on("/telemetry", HTTP_OPTIONS, []() { addCORS(); server.send(204); });
  server.on("/", HTTP_OPTIONS, []() { addCORS(); server.send(204); });
  server.begin();
}

void loop() {
  server.handleClient();

  if (millis() - lastSensorTime >= 100) {
    lastSensorTime = millis();
    updateSensors();
  }

  if (isMoving && (millis() - lastCmdTime > FAILSAFE_MS)) {
    stopMotors();
  }
}
