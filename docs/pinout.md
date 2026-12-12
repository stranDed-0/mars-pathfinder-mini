# Mars Pathfinder Mini — Frozen Hardware Pinout

> **⚠️ HARDWARE IS 100% FROZEN**  
> Do NOT modify any GPIO pins, I2C addresses, or component logic in the working baseline firmware. All team changes must go through feature branches + PRs.

---

## Power Distribution

| Source | Path | Destination | Notes |
|--------|------|-------------|-------|
| 2S 18650 Pack (7.4 V–8.4 V) | → LM2596 Buck (set ~5.0 V) + 1000 µF electrolytic on OUT+/OUT- | ESP32 DevKit **VIN** pin, ESP32-CAM **5V** pin | Buck must be tuned to 5.0 V under load before first power-up. |
| 2S 18650 Pack (raw 7.4 V–8.4 V) | → INA219 (high-side sense) → TB6612FNG **VM** | Motor driver supply | INA219 measures pack voltage/current/power before the driver. |

---

## Drivetrain — TB6612FNG Dual H-Bridge

| Function | ESP32 DevKit GPIO | TB6612FNG Pin | Notes |
|----------|-------------------|---------------|-------|
| PWM A (left bank) | **25** | PWMA | 6× N20 motors wired in parallel (two banks: left/right) |
| AIN1 | **26** | AIN1 | Direction control |
| AIN2 | **27** | AIN2 | Direction control |
| PWM B (right bank) | **14** | PWMB | |
| BIN1 | **32** | BIN1 | Direction control |
| BIN2 | **33** | BIN2 | Direction control |
| STBY | — | (tied HIGH on board) | Hardware strapped; not GPIO-controlled. |
| VM | — | (from INA219 OUT) | 7.4 V–8.4 V raw pack. |
| VCC | — | 3V3 / 5V logic | Board-level; verify your carrier. |
| GND | — | Common | All grounds tied together. |

**Motor wiring:**  
- Left bank (3× N20) → AO1 / AO2  
- Right bank (3× N20) → BO1 / BO2  

---

## Shared I²C Bus

| Signal | ESP32 DevKit GPIO | Voltage | Notes |
|--------|-------------------|---------|-------|
| SDA | **21** | 3V3 | 4.7 kΩ pull-ups on board (one set for whole bus) |
| SCL | **22** | 3V3 | 100 kHz clock (`Wire.setClock(100000)`) |
| 3V3 | 3V3 | — | Sensor VCC |
| GND | GND | — | Common ground |

### I²C Devices (addresses fixed by hardware)

| Device | 7-bit Address | Library / Driver | Purpose |
|--------|---------------|------------------|---------|
| **INA219** | `0x40` | `Adafruit_INA219` | Pack voltage, current, power telemetry |
| **VL53L0X** | `0x29` | `VL53L0X` (Pololu) | Time-of-Flight distance (mm), continuous 50 ms mode |
| **MPU6050** | `0x68` | Direct I²C register access | Accelerometer → pitch / roll (no DMP) |

> **Bus stability:** 100 kHz, single pull-up set, all sensors on same 3V3/GND. No multiplexer.

---

## Network / API Contract (Frozen)

| Endpoint | Method | Parameters | Response | Notes |
|----------|--------|------------|----------|-------|
| `/` | GET | — | HTML teleop page | Serves embedded `INDEX_HTML` with `%CAM_IP%` substituted |
| `/cmd` | GET | `dir=F\|B\|L\|R\|S`<br>`spd=0..255` | `OK` (text) | 600 ms link failsafe → auto-stop |
| `/autostop` | GET | `en=1\|0` | `ON` / `OFF` (text) | Toggles ToF forward obstacle stop (<18 cm) |
| `/telemetry` | GET | — | JSON (see below) | Polled at 400 ms by UI |

### `/telemetry` JSON Schema

```json
{
  "v": 7.82,      // Pack voltage (V), 2 decimals
  "i": 1250.5,    // Pack current (mA), 1 decimal
  "p": 9750.0,    // Pack power (mW), 1 decimal
  "d": 450,       // ToF distance (mm), 0 = error, >2000 = clear
  "pitch": 2.3,   // Pitch angle (deg), 1 decimal
  "roll": -1.1    // Roll angle (deg), 1 decimal
}
```

### Network Endpoints (Frozen)

| Device | IP Address | Port | Service |
|--------|------------|------|---------|
| **ESP32 DevKit** | `10.17.215.78` | 80 | HTTP API (`/cmd`, `/telemetry`, `/autostop`, `/`) |
| **ESP32-CAM** | `10.17.215.8` | 81 | MJPEG Stream (`/stream`) |

### ESP32-CAM Stream
- **URL:** `http://10.17.215.8:81/stream`
- **Format:** MJPEG over HTTP
- **Configurable** via the UI’s “Reload Cam” input (stored in browser, not on device).

### ESP32 DevKit API Base
- **Base URL:** `http://10.17.215.78`
- **Endpoints:** `/`, `/cmd`, `/telemetry`, `/autostop`
- **Telemetry Poll:** 400 ms (see API contract above)

---

## Safety & Failsafes (Firmware-Enforced)

| Failsafe | Trigger | Action |
|----------|---------|--------|
| **Link Watchdog** | No `/cmd` for >600 ms | `stopMotors()` |
| **ToF Auto-Stop (forward only)** | `autoStopEnabled=true` AND `movingForward` AND `20 mm < distMM < 180 mm` | `stopMotors()` (reverse/turn still allowed) |
| **Low Voltage Warning** | `packV < 6.6 V` (2S minimum) | UI shows **warn** class (red); firmware continues — no auto-shutdown |
| **Sensor Timeout** | VL53L0X timeout | `distMM` holds last good value; `tofReady=false` |

---

## Physical Layout Notes

- **ESP32 DevKit** mounted upright; USB accessible for serial debug.
- **ESP32-CAM** on separate 5 V rail from same buck; shares ground.
- **TB6612FNG** on perfboard with heatsink on VM tab; motor leads twisted pairs.
- **INA219** on high side between pack + and TB6612FNG VM (sense resistor onboard).
- **VL53L0X** front-facing, recessed 3 mm behind acrylic window.
- **MPU6050** flat on chassis centerline, axes aligned: X forward, Y left, Z up.

---

## Revision History

| Rev | Date | Author | Change |
|-----|------|--------|--------|
| 1.0 | 2026-12-12 | stranDed-0 | Baseline freeze — initial pinout capture from `v1-p.ino` |