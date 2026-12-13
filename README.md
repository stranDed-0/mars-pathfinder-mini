# Mars Pathfinder Mini

> **Tiny rover, frozen hardware, team-friendly firmware & UI. 🚀🔴**

A compact 6-wheel N20 rover built on ESP32 DevKit + ESP32-CAM, with TB6612FNG dual H-bridge, INA219 power monitor, VL53L0X ToF, and MPU6050 IMU — all on a shared I²C bus. The hardware is **100% frozen**; this repo tracks firmware, web UI, and documentation only.

Named in spirit of the **Mars Pathfinder** mission (1997) — small, capable, pioneering.

---

## 📍 Current Status (v1-p baseline)

| Subsystem | Status | Notes |
|-----------|--------|-------|
| **Firmware** | ✅ Flashed & working | `firmware/v1-p/v1-p.ino` — compiles on Arduino/PlatformIO, runs on ESP32 DevKit |
| **Web Teleop UI** | ✅ Embedded in firmware | Served at `/`; extracted to `web/index.html` for standalone dev |
| **Mock Telemetry Mode** | ✅ In `web/index.html` | Auto-enables on `file://` or `localhost` — frontend work without hardware |
| **Camera Stream** | ✅ Working | ESP32-CAM at `http://10.17.215.8:81/stream` (MJPEG) |
| **Telemetry API** | ✅ `/telemetry` JSON | 400 ms poll: voltage, current, power, ToF, pitch, roll |
| **Safety** | ✅ Failsafes active | 600 ms link watchdog, ToF forward auto-stop (<18 cm), low-voltage UI warning |
| **Pinout Docs** | ✅ `docs/pinout.md` | Complete frozen hardware map |

---

## 🔌 Frozen API Contract (Do Not Change Without PR)

All endpoints are served by the ESP32 DevKit on port 80.

| Endpoint | Method | Params | Response | Description |
|----------|--------|--------|----------|-------------|
| `/` | GET | — | `text/html` | Teleop page (embedded `INDEX_HTML`) |
| `/cmd` | GET | `dir=F\|B\|L\|R\|S`<br>`spd=0..255` | `OK` | Drive command; 600 ms watchdog |
| `/autostop` | GET | `en=1\|0` | `ON`/`OFF` | Toggle ToF forward obstacle stop |
| `/telemetry` | GET | — | `application/json` | See schema below |

### `/telemetry` JSON

```json
{
  "v": 7.82,      // Pack voltage (V)
  "i": 1250.5,    // Pack current (mA)
  "p": 9750.0,    // Pack power (mW)
  "d": 450,       // ToF distance (mm); 0=error, >2000=clear
  "pitch": 2.3,   // Pitch (deg)
  "roll": -1.1    // Roll (deg)
}
```

### Camera Stream
- **Fixed URL:** `http://10.17.215.8:81/stream` (MJPEG)
- UI allows runtime IP override (browser-only, not persisted on device).

---

## 🌿 Branch Rules (Mandatory)

1. **`main` is protected** — no direct pushes. Ever.
2. All work happens on **feature branches**: `feat/<short-topic>`, `fix/<short-topic>`, `docs/<short-topic>`.
3. Open a **Pull Request** targeting `main` for every change.
4. PRs require:
   - Clear description of *what* and *why*
   - No hardware/pin changes (hardware is frozen)
   - CI passes (compile check for firmware, lint for web)
5. Squash-merge after approval; delete branch.
6. Tag releases: `v1-p`, `v1-p.1`, `v2.0`, etc.

> **Exception:** Hotfixes to `main` only with maintainer approval + `hotfix/` branch + immediate PR.

---

## 📁 Repository Structure

```
mars-pathfinder-mini/
├── firmware/
│   └── v1-p/
│       └── v1-p.ino          # Baseline working sketch (DO NOT EDIT PINS)
├── web/
│   └── index.html            # Standalone UI with Mock Telemetry Mode
├── docs/
│   └── pinout.md             # Frozen hardware map (power, drivetrain, I²C, API)
├── README.md                 # This file
└── .github/
    ├── ISSUE_TEMPLATE/       # (add later if needed)
    └── workflows/            # (CI to be added)
```

---

## 🚀 Quick Start (Frontend Team)

```bash
# No hardware needed — open directly in browser
cd web
# Double-click index.html  → Mock Telemetry Mode auto-enables
# Or serve locally:
npx serve .     # or: python -m http.server 8000
```

- **Mock Telemetry Mode** toggle appears at top (auto-on for `file://` / `localhost`).
- Generates realistic battery drain, ToF approach, pitch/roll jitter.
- All controls functional; `/cmd` calls fail silently (expected).

---

## 🛠 Firmware Build (PlatformIO)

```ini
# platformio.ini (create in firmware/v1-p/)
[env:esp32dev]
platform = espressif32
board = esp32dev
framework = arduino
lib_deps =
    adafruit/Adafruit INA219@^1.2.0
    pololu/VL53L0X@^1.3.0
monitor_speed = 115200
upload_speed = 921600
```

```bash
cd firmware/v1-p
pio run -t upload
pio device monitor
```

---

## 📋 Open Issues (Team Work)

| # | Title | Area | Priority |
|---|-------|------|----------|
| 1 | Responsive mobile HUD, virtual joystick, camera rotation/fullscreen/snapshot, connection status badge | UI/UX | High |
| 2 | 2S battery gauge (6.6V–8.4V) with low-voltage alert, pitch/roll horizon indicator, ToF proximity bar, CSV logger | Telemetry UX | High |
| 3 | Add mDNS (`rover.local`), PWM soft-start/soft-stop ramping, low-battery warning flag in `/telemetry` | Firmware Polish (No Pin Changes) | Medium |

> See GitHub Issues for full specs. Pick one, branch, PR.

---

## 📄 License

MIT — do whatever, but keep hardware frozen. 🔴🤖
